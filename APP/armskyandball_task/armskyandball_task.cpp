#include "armskyandball_task.hpp"
#include "DDPanTilt_solution.hpp"
#include "ArmSkyandBall_solution.hpp"
#include "robot_devices.hpp"
#include "tool.hpp"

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
volatile bool VPisFinished = false;
volatile uint32_t VPtestState = 0; // 0=归位 1=运动 2=停顿 3=超时
volatile uint32_t VPstepIndex = 0;

namespace {

// DDPT 测试工作流状态
enum class DDPTTestState : uint32_t { kHome = 0, kMove, kDwell, kTimeout };

// 测试角度点 {pitch, yaw}，单位 rad，需在 robot_setup.cpp 配置的限位内
constexpr std::array<std::array<float, 2>, 5> kDDPTTestPoints{{
    {45.0f * kDegToRad, 0.0f * kDegToRad},
    {90.0f * kDegToRad, 90.0f * kDegToRad},
    {135.0f * kDegToRad, 180.0f * kDegToRad},
    {90.0f * kDegToRad, 270.0f * kDegToRad},
    {45.0f * kDegToRad, 0.0f * kDegToRad},
}};

constexpr uint32_t kDwellTime_ms = 3000;   // 每个角度到位后的停顿时长
constexpr uint32_t kMoveTimeout_ms = 8000; // 单步运动超时保护
constexpr uint32_t kTaskPeriod_ms = 1;

} // namespace

void VPTask(void *argument) {
    TickType_t currentTime = xTaskGetTickCount();
    TickType_t phaseStartTime = currentTime;

    DDPTTestState state = DDPTTestState::kHome;
    size_t step = 0;

    for (;;) {
        switch (state) {
            case DDPTTestState::kHome:
                // setAxisPos 内部执行堵转归位，归位完成后才开始测试序列
                DD_pantilt.setAxisPos({0.0f, 0.0f});
                if (DD_pantilt.AutoHome_complete) {
                    phaseStartTime = currentTime;
                    state = DDPTTestState::kMove;
                }
                break;

            case DDPTTestState::kMove:
                DD_pantilt.setAxisPos({VPpitchTarget_rad, VPyawTarget_rad});
                VPisFinished = DD_pantilt.isFinish();
                if (VPisFinished) {
                    phaseStartTime = currentTime;
                    state = DDPTTestState::kDwell;
                } else if (currentTime - phaseStartTime > pdMS_TO_TICKS(kMoveTimeout_ms)) {
                    state = DDPTTestState::kTimeout;
                }
                break;

            case DDPTTestState::kDwell:
                // 到位后继续下发同一目标保持位置，停顿几秒再切下一个角度
                DD_pantilt.setAxisPos({VPpitchTarget_rad, VPyawTarget_rad});
                if (currentTime - phaseStartTime > pdMS_TO_TICKS(kDwellTime_ms)) {
                    step = (step + 1) % kDDPTTestPoints.size();
                    phaseStartTime = currentTime;
                    state = DDPTTestState::kMove;
                }
                break;

            case DDPTTestState::kTimeout:
            default:
                // 超时后保持当前实际位置，避免云台一直顶着到不了的目标
                DD_pantilt.setAxisPos({VPpitchActual_rad, VPyawActual_rad});
                break;
        }

        // 更新当前目标与调试观察量
        if (state == DDPTTestState::kMove || state == DDPTTestState::kDwell) {
            VPpitchTarget_rad = kDDPTTestPoints[step][0];
            VPyawTarget_rad = kDDPTTestPoints[step][1];
        }
        const auto axis_pos = DD_pantilt.getAxisPos();
        VPpitchActual_rad = axis_pos[0];
        VPyawActual_rad = axis_pos[1];
        VPleftMotorSumPos_rad = VP_L_motor_controller.getMotorSumPos_rad();
        VPrightMotorSumPos_rad = VP_R_motor_controller.getMotorSumPos_rad();
        VPtestState = static_cast<uint32_t>(state);
        VPstepIndex = step;

        vTaskDelayUntil(&currentTime, kTaskPeriod_ms);
    }
}
