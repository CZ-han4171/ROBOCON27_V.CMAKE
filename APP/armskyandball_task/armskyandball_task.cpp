#include "armskyandball_task.hpp"
#include "DDPanTilt_solution.hpp"
#include "ArmSkyandBall_solution.hpp"
#include "robot_devices.hpp"
#include "stm32h7xx_hal_gpio.h"
#include "tool.hpp"
#include "fdcan.h"
#include "topics.hpp"
#include "topic_pool.h"

#include <cstdint>

osThreadId_t VPTaskHandle;
constexpr uint32_t kTaskPeriod_ms = 1;
volatile float VPVisionValue[2][3]{};
volatile bool VPVisionValid[2][3]{};
volatile uint32_t VPVisionRxCount = 0;
volatile VisionToArmSkyandBall VPVisionLatest{};
volatile uint32_t VPVisionScanAcceptedCount = 0;
volatile bool VPStartVisionTest = false;
volatile uint32_t VPActionState = 0;    // 0=IDLE, 1=RUNNING, 2=FINISHED, 3=TIMEOUT
volatile uint32_t VPActionFrame = 0;    // 1-based command index; 0=no action
volatile uint32_t VPTimeoutFrame = 0;   // Latched on timeout; cleared on next action
volatile Arm_SkyandBall::ActionSign VPRequestedAction = Arm_SkyandBall::ActionSign::NONE;

// ---------- DDPT 测试调试观察变量 ----------
volatile float VPleftMotorSumPos_rad = 0.0f;
volatile float VPrightMotorSumPos_rad = 0.0f;
volatile float VPpitchActual_rad = 0.0f;
volatile float VPyawActual_rad = 0.0f;
volatile float VPEVPActual_meter = 0.0f;
volatile float VPEClawActual_meter = 0.0f;
volatile float VPEClawActual_speed = 0.0f;
volatile float VPEClawTarget_speed = 0.0f;
volatile float VPMLActual_meter = 0.0f;
volatile float VPDLActual_meter = 0.0f;
volatile float VPDLTarget_meter = 0.0f;
volatile float VPDLLeftActual_meter = 0.0f;
volatile float VPDLRightActual_meter = 0.0f;
volatile float VPDLLeftCurrent = 0.0f;
volatile float VPDLRightCurrent = 0.0f;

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
volatile bool VPR_HOME = false;
volatile bool VP_HOME = false;
volatile bool DL_HOME = false;
volatile bool EClaw_HOME = false;
volatile bool EVP_HOME = false;
volatile bool ML_HOME = false;
volatile bool Claw_HOME = false;
volatile bool ArmAxes_HOME = false;
volatile bool All_HOME = false;
volatile bool VP_FINISH = false;
volatile bool DL_FINISH = false;
volatile bool EClaw_FINISH = false;
volatile bool ArmAxes_FINISH = false;
volatile uint32_t VPTimeoutUnfinishedMask = 0; // VP=1, DL=2, EClaw=4, ArmAxes=8

// ---------- CAN1 总线错误诊断观察量 ----------
extern uint32_t error_state; // Canbus.cpp 中 BUS_OFF/ERROR_PASSIVE 中断记录
volatile uint32_t CAN1_ECR = 0;        // 错误计数寄存器原值
volatile uint32_t CAN1_REC = 0;        // 接收错误计数 (0~127)
volatile uint32_t CAN1_TEC = 0;        // 发送错误计数 (0~255)
volatile uint32_t CAN1_RP = 0;         // 接收错误被动标志 (REC>=128 置1)
volatile uint32_t CAN1_BO = 0;         // 总线关闭标志 (非0=Bus Off)
volatile uint32_t CAN1_errorState = 0; // error_state 的镜像，方便一起采样

TypedTopicSubscriber<Camera::Frame> vision_sub("arm_vision", 32);
static TypedTopicSubscriber<pub_arm_skyandball> control_sub(kArmControlTopic, 32);
void processVisionDataFirst()
{
    using Color = Arm_SkyandBall::Color;
    static Color detected = Color::NONE;
    Camera::Frame vision{};
    if (!vision_sub.TryGet(&vision)) return;
    ++VPVisionRxCount;
    Camera::Frame next{};
    for (unsigned i = 1; i < 32 && vision_sub.TryGet(&next); ++i) {
        vision = next;
        ++VPVisionRxCount;
    }

    for (unsigned i = 0; i < 2; ++i) {
        const auto& slot = vision.slots[i];
        VPVisionValue[i][0] = slot.area;
        VPVisionValue[i][1] = slot.angle;
        VPVisionValue[i][2] = slot.center;
        VPVisionValid[i][0] = slot.valid1;
        VPVisionValid[i][1] = slot.valid2;
        VPVisionValid[i][2] = slot.valid3;
    }

    const auto& blue = vision.slots[0];
    const auto& red = vision.slots[1];
    const bool has_blue = blue.valid1 && blue.area >= tolerance_persent_ && blue.area <= 1.0f;
    const bool has_red = red.valid1 && red.area >= tolerance_persent_ && red.area <= 1.0f;
    if (!has_blue && !has_red) detected = Color::NONE;
    else if (!has_red || (has_blue && blue.area > red.area)) detected = Color::BLUE;
    else if (!has_blue || red.area > blue.area) detected = Color::RED;
    else if (detected == Color::NONE) detected = Color::BLUE; // First tie

    Arm_SkyandBall::VisionData_ArmSkyandBall frame{};
    frame.color = detected;
    Camera::Data selected{};
    if (detected != Color::NONE) {
        selected = detected == Color::BLUE ? blue : red;
        if (selected.valid2) frame.yaw_rad = selected.angle * kDegToRad;
        if (selected.valid3) frame.measure_persent = selected.center;
    }
    VPVisionLatest.id = selected.id;
    VPVisionLatest.color = selected.color;
    VPVisionLatest.valid1 = selected.valid1;
    VPVisionLatest.valid2 = selected.valid2;
    VPVisionLatest.valid3 = selected.valid3;
    VPVisionLatest.area = selected.area;
    VPVisionLatest.angle = selected.angle;
    VPVisionLatest.center = selected.center;

    if (arm_skyandball.getVisionData(frame))
        ++VPVisionScanAcceptedCount;
}

void VPTask(void *argument) {
    arm_skyandball.init();
    TickType_t currentTime = xTaskGetTickCount();
    auto previous_action_state = Arm_SkyandBall::State::IDLE;
    bool sdPressed = false;

    for (;;) {
        // processVisionDataFirst();  // Topic
        arm_skyandball.processVisionDataFirst();  // Direct UART
        pub_arm_skyandball cmd{};
        if (control_sub.TryGet(&cmd)) {
            VPRequestedAction = cmd.actionsign;
            if (cmd.permited != sdPressed) {
                sdPressed = cmd.permited;
                arm_skyandball.setHandleCommit(sdPressed);
            }
        }
        const bool start_vision_test = VPStartVisionTest;
        arm_skyandball.dispatchAction(start_vision_test
            ? Arm_SkyandBall::ActionSign::TEST
            : VPRequestedAction);
        const auto action_state = arm_skyandball.actionState();
        VP_FINISH = DD_pantilt.isFinish();
        DL_FINISH = DL.optimizer_.Getfinish();
        EClaw_FINISH = EClaw.optimizer_.Getfinish();
        ArmAxes_FINISH = arm_skyandballs_axes.optimizer_.Getfinish();
        VPActionState = static_cast<uint32_t>(action_state);
        VPActionFrame = arm_skyandball.actionFrame();
        if (action_state == Arm_SkyandBall::State::TIMEOUT &&
            previous_action_state != Arm_SkyandBall::State::TIMEOUT)
        {
            VPTimeoutFrame = VPActionFrame;
            VPTimeoutUnfinishedMask = (VP_FINISH ? 0U : 1U) |
                (DL_FINISH ? 0U : 2U) | (EClaw_FINISH ? 0U : 4U) |
                (ArmAxes_FINISH ? 0U : 8U);
        }
        else if (action_state == Arm_SkyandBall::State::RUNNING &&
                 previous_action_state != Arm_SkyandBall::State::RUNNING)
            VPTimeoutFrame = 0;
        previous_action_state = action_state;
        auto axis_pos = DD_pantilt.getAxisPos();
        auto EClaw_pos = EClaw.getAxisPos();
        auto EClaw_speed = EClaw.getAxisSpeed();
        VPpitchActual_rad = axis_pos[0];
        VPyawActual_rad = axis_pos[1];
        const auto axes_pos = arm_skyandballs_axes.getAxisPos();
        VPEVPActual_meter = axes_pos[Arm_SkyandBall::kEVP];
        VPEClawActual_speed = EClaw_speed[0];
        VPEClawTarget_speed = EClaw.Axis_traget_speed_[0];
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

        VP_L_MotorOnline = !VP_L_motor.isOffline();
        VP_R_MotorOnline = !VP_R_motor.isOffline();
        EVP_MotorOnline = !EVP_motor.isOffline();
        EClaw_MotorOnline = !EClaw_motor.isOffline();
        DL_L_MotorOnline = !DL_L_motor.isOffline();
        DL_R_MotorOnline = !DL_R_motor.isOffline();
        ML_L_MotorOnline = !ML_L_motor.isOffline();
        ML_R_MotorOnline = !ML_R_motor.isOffline();
        Claw_MotorOnline = !Claw_motor.isOffline();
        VPR_HOME = DD_pantilt.AutoHome_complete;
        VP_HOME = DD_pantilt.AutoHome_complete;
        DL_HOME = DL.AutoHome_complete;
        EClaw_HOME = EClaw.AutoHome_complete;
        EVP_HOME = !arm_skyandballs_axes.auto_home_params_[Arm_SkyandBall::kEVP].is_auto_home;
        ML_HOME = !arm_skyandballs_axes.auto_home_params_[Arm_SkyandBall::kML].is_auto_home;
        Claw_HOME = !arm_skyandballs_axes.auto_home_params_[Arm_SkyandBall::kClaw].is_auto_home;
        ArmAxes_HOME = arm_skyandballs_axes.AutoHome_complete;
        All_HOME = VP_HOME && DL_HOME && EClaw_HOME && ArmAxes_HOME;

        CAN1_ECR = hfdcan1.Instance->ECR;
        CAN1_REC = (CAN1_ECR >> 8) & 0x7F;
        CAN1_TEC = CAN1_ECR & 0xFF;
        CAN1_RP = (CAN1_ECR >> 15) & 0x1;
        CAN1_BO = hfdcan1.Instance->PSR & 0x80;
        CAN1_errorState = error_state;
        // HAL_GPIO_WritePin(GPIOG, GPIO_PIN_8|GPIO_PIN_7|GPIO_PIN_6|GPIO_PIN_5|GPIO_PIN_4|GPIO_PIN_3, GPIO_PIN_SET);
        vTaskDelayUntil(&currentTime, kTaskPeriod_ms);
    }
}
