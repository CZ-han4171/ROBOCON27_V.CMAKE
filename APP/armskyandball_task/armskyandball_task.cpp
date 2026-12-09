#include "armskyandball_task.hpp"
#include "DDPanTilt_solution.hpp"
#include "ArmSkyandBall_solution.hpp"
#include "robot_devices.hpp"
#include "tool.hpp"
#include "fdcan.h"
#include "topics.hpp"
#include "topic_pool.h"

#include <array>
#include <cstddef>
#include <cstdint>

osThreadId_t VPTaskHandle;

// [color: blue, red][field: area ratio, angle degrees, center Y ratio]
volatile float VPVisionValue[2][3]{};
volatile bool VPVisionValid[2][3]{};
volatile uint32_t VPVisionRxCount = 0;
volatile VisionToArmSkyandBall VPVisionLatest{};
volatile uint8_t VPVisionScanColor = 0; // 0 = blue, 1 = red
volatile uint32_t VPVisionScanAcceptedCount = 0;
volatile bool VPStartVisionTest = false;

// ---------- DDPT 测试调试观察变量 ----------
volatile float VPleftMotorSumPos_rad = 0.0f;
volatile float VPrightMotorSumPos_rad = 0.0f;
volatile float VPpitchTarget_rad = 0.0f;
volatile float VPyawTarget_rad = 0.0f;
volatile float VPpitchActual_rad = 0.0f;
volatile float VPyawActual_rad = 0.0f;
volatile float VPEVPTarget_meter = 0.0f;
volatile float VPEClawTarget_meter = 0.0f;
volatile float VPEVPActual_meter = 0.0f;
volatile float VPEClawActual_meter = 0.0f;
volatile float VPEClawActual_speed = 0.0f;
volatile float VPMLTarget_meter = 0.0f;
volatile float VPMLActual_meter = 0.0f;
volatile float VPDLActual_meter = 0.0f;
volatile float VPDLTarget_meter = 0.0f;
volatile float VPDLLeftActual_meter = 0.0f;
volatile float VPDLRightActual_meter = 0.0f;
volatile float VPDLLeftCurrent = 0.0f;
volatile float VPDLRightCurrent = 0.0f;
volatile bool VPisFinished = false;
volatile uint32_t VPtestState = 0; // 0=归位 1=运动 2=停顿 3=超时
volatile uint32_t VPstepIndex = 0;

// ---------- 机械臂各电机在线状态（true=在线 false=离线）----------
volatile bool VP_L_MotorOnline = false;   // 差速云台左
volatile bool VP_R_MotorOnline = false;   // 差速云台右
volatile bool EVP_MotorOnline = false;    // EVP 前伸
volatile bool EClaw_MotorOnline = false;  // EClaw 前伸
volatile bool DL_L_MotorOnline = false;   // 二级抬升左
volatile bool DL_R_MotorOnline = false;   // 二级抬升右
volatile bool ML_L_MotorOnline = false;   // 微动抬升左
volatile bool ML_R_MotorOnline = false;   // 微动抬升右
volatile bool Claw_MotorOnline = false;   // 顶部夹爪

// ---------- CAN1 总线错误诊断观察量 ----------
extern uint32_t error_state; // Canbus.cpp 中 BUS_OFF/ERROR_PASSIVE 中断记录
volatile uint32_t CAN1_ECR = 0;        // 错误计数寄存器原值
volatile uint32_t CAN1_REC = 0;        // 接收错误计数 (0~127)
volatile uint32_t CAN1_TEC = 0;        // 发送错误计数 (0~255)
volatile uint32_t CAN1_RP = 0;         // 接收错误被动标志 (REC>=128 置1)
volatile uint32_t CAN1_BO = 0;         // 总线关闭标志 (非0=Bus Off)
volatile uint32_t CAN1_errorState = 0; // error_state 的镜像，方便一起采样

namespace {

enum class DDPTTestState : uint32_t { kHome = 0, kMove, kDwell, kTimeout };

constexpr std::array<std::array<float, 2>, 5> kDDPTTestPoints{{
    {0.0f * kDegToRad, 0.0f * kDegToRad},
    {0.0f * kDegToRad, 0.0f * kDegToRad},
    {0.0f * kDegToRad,0.0f * kDegToRad},
    {0.0f * kDegToRad, 0.0f * kDegToRad},
    {0.0f * kDegToRad, 0.0f * kDegToRad},
}};

constexpr std::array<std::array<float, 3>, 5> kExtensionTestPoints{{
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
}};

constexpr uint32_t kDwellTime_ms = 3000;
constexpr uint32_t kMoveTimeout_ms = 8000; 
constexpr uint32_t kTaskPeriod_ms = 1;
constexpr bool kEnableLegacyMotionTest = false;

TypedTopicSubscriber<VisionToArmSkyandBall> vision_sub("arm_vision", 32);

void processVisionTopic(uint8_t& scan_color, Arm_SkyandBall::VisionMode mode)
{
        const uint8_t selected_color = VPVisionScanColor;
        if (selected_color != scan_color) {
            scan_color = selected_color;
            arm_skyandball.clearVisionData();
        }

        VisionToArmSkyandBall vision{};
        for (unsigned i = 0; i < 32 && vision_sub.TryGet(&vision); ++i) {
            if (vision.color > 1 || vision.id < 0x10 || vision.id > 0x12)
                continue;

            const auto field = vision.id - 0x10;
            VPVisionValue[vision.color][field] = vision.valid ? vision.value : 0.0f;
            VPVisionValid[vision.color][field] = vision.valid;
            VPVisionLatest.id = vision.id;
            VPVisionLatest.color = vision.color;
            VPVisionLatest.valid = vision.valid;
            VPVisionLatest.value = vision.value;
            VPVisionRxCount = VPVisionRxCount + 1U;

            if (vision.color != scan_color)
                continue;
            const bool scan = mode == Arm_SkyandBall::VisionMode::SCAN;
            const bool track = mode == Arm_SkyandBall::VisionMode::TRACK;
            if ((!scan || vision.id != 0x11) &&
                (!track || (vision.id != 0x11 && vision.id != 0x12)))
                continue;
            if (!vision.valid) {
                arm_skyandball.clearVisionData();
                continue;
            }

            // In TRACK, only a new center measurement advances the frame history.
            if (track && (vision.id != 0x12 || !VPVisionValid[scan_color][1]))
                continue;

            Arm_SkyandBall::VisionData_ArmSkyandBall frame{};
            frame.yaw_rad = VPVisionValue[scan_color][1] * kDegToRad;
            if (scan)
                frame.isSkyBlockDetected = true;
            else
                frame.measure_persent = vision.value;

            if (arm_skyandball.getVisionData(frame) && scan)
                VPVisionScanAcceptedCount = VPVisionScanAcceptedCount + 1U;
        }

}

} // namespace

void VPTask(void *argument) {
    arm_skyandball.init();
    TickType_t currentTime = xTaskGetTickCount();
    TickType_t phaseStartTime = currentTime;

    DDPTTestState state = DDPTTestState::kHome;
    size_t step = 0;
    uint8_t scan_color = VPVisionScanColor;

    for (;;) {
        const bool start_vision_test = VPStartVisionTest;
        processVisionTopic(scan_color, arm_skyandball.activeVisionMode());

        if (!kEnableLegacyMotionTest || start_vision_test) {
            arm_skyandball.dispatchAction(start_vision_test
                ? Arm_SkyandBall::ActionSign::TEST
                : Arm_SkyandBall::ActionSign::NONE);
        } else if (kEnableLegacyMotionTest) switch (state) {
            case DDPTTestState::kHome:
                DD_pantilt.setAxisPos({0.0f, 0.0f}, 1.0f);
                arm_skyandballs_axes.setAxisPos({0.0f,  0.0f, 0.0f}, 3.0f);
                if (DD_pantilt.AutoHome_complete) {
                    VP_L_motor_controller.MotorCurrentCtrl(0.0f);
                    VP_R_motor_controller.MotorCurrentCtrl(0.0f);

                    phaseStartTime = currentTime;
                    state = DDPTTestState::kMove;
                }
                DL.setAxisPos({0.0f}, 1.0f);
                break;

            case DDPTTestState::kMove:
                // DD_pantilt.setAxisPos({VPpitchTarget_rad, VPyawTarget_rad}, 1.0f);
                DL.setAxisPos({0.1f}, 5.0f);
                arm_skyandballs_axes.setAxisPos(
                    {VPEVPTarget_meter, VPMLTarget_meter, 0.0f}, 3.0f);
                VPisFinished = DL.AutoHome_complete &&
                                DL.getAxisfinish()  &&
                                (arm_skyandballs_axes.AutoHome_complete &&
                                arm_skyandballs_axes.getAxisfinish());
                if (VPisFinished) {
                    phaseStartTime = currentTime;
                    state = DDPTTestState::kDwell;
                } else if (currentTime - phaseStartTime > pdMS_TO_TICKS(kMoveTimeout_ms)) {
                    state = DDPTTestState::kTimeout;
                }

                break;

            case DDPTTestState::kDwell:
                // DD_pantilt.setAxisPos({VPpitchTarget_rad, VPyawTarget_rad}, 1.0f);
                DL.setAxisPos({0.1f}, 5.0f);
                arm_skyandballs_axes.setAxisPos(
                    {VPEVPTarget_meter, VPMLTarget_meter, 0.0f}, 3.0f);
                if (currentTime - phaseStartTime > pdMS_TO_TICKS(kDwellTime_ms)) {
                    step = (step + 1) % kDDPTTestPoints.size();
                    phaseStartTime = currentTime;
                    state = DDPTTestState::kMove;
                }
                break;

            case DDPTTestState::kTimeout:
            default: {
                //DD_pantilt.setAxisPos({VPpitchActual_rad, VPyawActual_rad}, 1.0f);
                DL.setAxisPos({0.1f}, 5.0f);
                const auto axes_pos = arm_skyandballs_axes.getAxisPos();
                arm_skyandballs_axes.setAxisPos(axes_pos);
                break;
            }
        }

        if (kEnableLegacyMotionTest && !start_vision_test &&
            (state == DDPTTestState::kMove || state == DDPTTestState::kDwell)) {
            VPpitchTarget_rad = kDDPTTestPoints[step][0];
            VPyawTarget_rad = kDDPTTestPoints[step][1];
            VPEVPTarget_meter = kExtensionTestPoints[step][0];
            VPEClawTarget_meter = kExtensionTestPoints[step][1];
            VPMLTarget_meter = kExtensionTestPoints[step][2];
        }
        auto axis_pos = DD_pantilt.getAxisPos();
        auto EClaw_pos = EClaw.getAxisPos();
        auto EClaw_speed = EClaw.getAxisSpeed();
        VPpitchActual_rad = axis_pos[0];
        VPyawActual_rad = axis_pos[1];
        const auto axes_pos = arm_skyandballs_axes.getAxisPos();
        VPEVPActual_meter = axes_pos[Arm_SkyandBall::kEVP];
        VPEClawActual_speed = EClaw_speed[0];
        VPEClawActual_meter = EClaw_pos[0];
        VPMLActual_meter = axes_pos[2];
        VPDLActual_meter = DL.getAxisPos()[0];
        VPDLTarget_meter = DL.Axis_traget_pos_[0];
        VPDLLeftActual_meter = DL.Axis_actual_pos_optimizer_in_[0];
        VPDLRightActual_meter = DL.Axis_actual_pos_optimizer_in_[1];
        VPDLLeftCurrent = DL_L_motor.current_;
        VPDLRightCurrent = DL_R_motor.current_;
        VPleftMotorSumPos_rad = VP_L_motor_controller.getMotorSumPos_rad();
        VPrightMotorSumPos_rad = VP_R_motor_controller.getMotorSumPos_rad();
        VPtestState = static_cast<uint32_t>(state);
        VPstepIndex = step;

        VP_L_MotorOnline = !VP_L_motor.isOffline();
        VP_R_MotorOnline = !VP_R_motor.isOffline();
        EVP_MotorOnline = !EVP_motor.isOffline();
        EClaw_MotorOnline = !EClaw_motor.isOffline();
        DL_L_MotorOnline = !DL_L_motor.isOffline();
        DL_R_MotorOnline = !DL_R_motor.isOffline();
        ML_L_MotorOnline = !ML_L_motor.isOffline();
        ML_R_MotorOnline = !ML_R_motor.isOffline();
        Claw_MotorOnline = !Claw_motor.isOffline();

        CAN1_ECR = hfdcan1.Instance->ECR;
        CAN1_REC = (CAN1_ECR >> 8) & 0x7F;
        CAN1_TEC = CAN1_ECR & 0xFF;
        CAN1_RP = (CAN1_ECR >> 15) & 0x1;
        CAN1_BO = hfdcan1.Instance->PSR & 0x80;
        CAN1_errorState = error_state;

        vTaskDelayUntil(&currentTime, kTaskPeriod_ms);
    }
}
