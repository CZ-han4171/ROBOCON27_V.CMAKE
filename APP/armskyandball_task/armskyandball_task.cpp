#include "armskyandball_task.hpp"
#include "DDPanTilt_solution.hpp"
#include "ArmSkyandBall_solution.hpp"
#include "robot_devices.hpp"
#include "tool.hpp"
#include "fdcan.h"

#include <array>
#include <cstddef>
#include <cstdint>

osThreadId_t VPTaskHandle;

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
    {45.0f * kDegToRad, 0.0f * kDegToRad},
    {90.0f * kDegToRad, 90.0f * kDegToRad},
    {135.0f * kDegToRad, 180.0f * kDegToRad},
    {90.0f * kDegToRad, 270.0f * kDegToRad},
    {45.0f * kDegToRad, 0.0f * kDegToRad},
}};

constexpr std::array<std::array<float, 3>, 5> kExtensionTestPoints{{
    {0.30f, 0.3f, 0.015f},
    {0.30f, 0.3f, 0.015f},
    {0.00f, 0.0f, 0.0f},
    {0.15f, 0.15f, 0.015f},
    {0.00f, 0.10f, 0.00f},
}};

constexpr uint32_t kDwellTime_ms = 3000;
constexpr uint32_t kMoveTimeout_ms = 8000; 
constexpr uint32_t kTaskPeriod_ms = 1;

} // namespace

void VPTask(void *argument) {
    arm_skyandball.init();
    TickType_t currentTime = xTaskGetTickCount();
    TickType_t phaseStartTime = currentTime;

    DDPTTestState state = DDPTTestState::kHome;
    size_t step = 0;

    for (;;) {
        switch (state) {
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

        if (state == DDPTTestState::kMove || state == DDPTTestState::kDwell) {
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
