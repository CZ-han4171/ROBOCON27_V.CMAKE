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
// volatile VisionToArmSkyandBall VPVisionLatest{};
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
volatile bool Claw_FINISH = false;
volatile bool EVPML_FINISH = false;
volatile float VPClawTarget_meter = 0.0f;
volatile float VPClawActual_meter = 0.0f;
volatile float VPClawRef_meter = 0.0f;
volatile float VPClawError_meter = 0.0f;
volatile float VPClawOutput_mps = 0.0f;
volatile bool ArmAxes_FINISH = false;
volatile uint32_t VPTimeoutUnfinishedMask = 0; // VP=1, DL=2, EClaw=4, ArmAxes=8
volatile bool VPPermitted = false;
volatile uint32_t VPCommandRxCount = 0;
// ---------- CAN1 总线错误诊断观察量 ----------
extern uint32_t error_state; // Canbus.cpp 中 BUS_OFF/ERROR_PASSIVE 中断记录
volatile uint32_t CAN1_ECR = 0;        // 错误计数寄存器原值
volatile uint32_t CAN1_REC = 0;        // 接收错误计数 (0~127)
volatile uint32_t CAN1_TEC = 0;        // 发送错误计数 (0~255)
volatile uint32_t CAN1_RP = 0;         // 接收错误被动标志 (REC>=128 置1)
volatile uint32_t CAN1_BO = 0;         // 总线关闭标志 (非0=Bus Off)
volatile uint32_t CAN1_errorState = 0; // error_state 的镜像，方便一起采样
extern UartStateMachine Board_Communication;
static TypedTopicSubscriber<pub_arm_skyandball> control_sub("control_armskyandball", 2);

volatile uint8_t VPDebugTargetType   = 0;
volatile uint8_t VPDebugTargetAction = 0;
volatile uint8_t VPDebugTeamColor    = 1;
volatile bool VPDebugPermitted       = false;
volatile bool VPDebugTrigger         = true;

volatile uint8_t VPDebugResult       = 0;

void VPTask(void *argument) {
    arm_skyandball.init();
    TickType_t currentTime = xTaskGetTickCount();
    auto previous_action_state = Arm_SkyandBall::State::IDLE;

    for (;;) {
        // processVisionDataFirst();  // Topic
        arm_skyandball.processVisionDataFirst();  // Direct UART
        pub_arm_skyandball cmd{};
        bool received = false;
        if (VPDebugTrigger)
        {
            cmd.target_type   = VPDebugTargetType;
            cmd.target_action = VPDebugTargetAction;
            cmd.teamcolor     = VPDebugTeamColor;
            cmd.permitted     = VPDebugPermitted;
            VPDebugTrigger = false;
            received = true;
        }
        else
        {
            received = control_sub.TryGet(&cmd);
        }
        if (received)
        {
            VPCommandRxCount++;
            VPPermitted = cmd.permitted;
            if(cmd.teamcolor <= static_cast<uint8_t>(Arm_SkyandBall::Color::BLUE) && cmd.teamcolor > 0)
            {
                arm_skyandball.setTeamColor(static_cast<Arm_SkyandBall::Color>(cmd.teamcolor));
            }
            if(cmd.target_action <= 4 - cmd.target_type && cmd.target_type <= 1)
            {
                VPRequestedAction = static_cast<Arm_SkyandBall::ActionSign>(cmd.target_action == 0 ? 0 : cmd.target_action + 4 * cmd.target_type);
                arm_skyandball.setHandleCommit(cmd.permitted);
            }
        }
        const bool start_vision_test = VPStartVisionTest;
        if (received) VPDebugResult = static_cast<uint8_t>(VPRequestedAction);
        const bool finished = arm_skyandball.dispatchAction(start_vision_test ? Arm_SkyandBall::ActionSign::TEST : VPRequestedAction);
        if(finished)
        {
            const uint8_t done = (1U << 1) |
                (arm_skyandball.GetGrabRejected() << 2) |
                (arm_skyandball.GetFlipRejected() << 3) |
                (arm_skyandball.GetGrabBallRejected() << 4);
            Board_Communication.sendStruct(done, 0x05);
        }
        VPRequestedAction = Arm_SkyandBall::ActionSign::NONE;
        const auto action_state = arm_skyandball.actionState();
        VP_FINISH = DD_pantilt.isFinish();
        DL_FINISH = DL.optimizer_.Getfinish();
        EClaw_FINISH = EClaw.optimizer_.Getfinish();
        Claw_FINISH = arm_skyandball.getClawFinish();
        EVPML_FINISH = arm_skyandballs_axes.optimizer_.Getfinish();
        ArmAxes_FINISH = EVPML_FINISH && Claw_FINISH;
        // Position planner targets and output retain their last values in MIT mode.
        const float claw_target = Claw.Axis_traget_pos_optimizer_in_[0];
        const float claw_actual = Claw.Axis_actual_pos_optimizer_in_[0];
        VPClawTarget_meter = claw_target;
        VPClawActual_meter = claw_actual;
        VPClawRef_meter = Claw.optimizer_.GetPosRef()[0];
        VPClawError_meter = claw_target - claw_actual;
        VPClawOutput_mps = Claw.optimizer_.GetSpeedOutput()[0];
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
        VPMLActual_meter = axes_pos[Arm_SkyandBall::kML];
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
        Claw_HOME = Claw.AutoHome_complete;
        ArmAxes_HOME = arm_skyandballs_axes.AutoHome_complete;
        All_HOME = VP_HOME && DL_HOME && EClaw_HOME && Claw_HOME && ArmAxes_HOME;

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
