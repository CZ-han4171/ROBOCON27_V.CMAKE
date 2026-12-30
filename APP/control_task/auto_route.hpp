#pragma once
#include <cstdint>
#include <cmath>

enum class StepType : uint8_t { Move, Climb, Slope, Done };
enum class PickAction : uint8_t { None, Land_41, Land_43, Land_44, Land_45, Sky_11, Sky_12 };

struct RouteStep {
    StepType   type;
    float      x, y, yaw;
    PickAction on_enter;        // 进入本步时发（None = 不发）
    bool       wait_enter_done; // 这个动作是否等 done 
    PickAction on_arrive_1;     // 到位后先发
    PickAction on_arrive_2;     // 再发（None = 没有）
    bool       wait_arrive_done;// 到位后的每条是否都各自等 done 
    float      delay_s;         // 到位后延时
};

inline constexpr RouteStep kRoute[] = {
    // 1
    {StepType::Move, 0.146f, -8.700f, static_cast<float>(M_PI / 2.0), PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 2
    {StepType::Move, 1.655f, -9.200f, static_cast<float>(M_PI / 2.0), PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 3
   // {StepType::Slope, 1.655f, -8.700f, static_cast<float>(M_PI / 2.0), PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 4
    {StepType::Move, 1.655f, -3.850f, static_cast<float>(M_PI / 2.0), PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 5  到位 L{4,1} → L{4,4}（各等 done）
    {StepType::Move, 2.480f, -3.850f, 0.0f, PickAction::None, false, PickAction::Land_41, PickAction::Land_44, true, 0.0f},
    // 6  到位 L{4,3} → L{4,5}
    {StepType::Move, 3.020f, -2.675f, 0.0f, PickAction::None, false, PickAction::Land_43, PickAction::Land_45, true, 0.0f},
    // 7  到位 S11（等 done）
    {StepType::Move, 2.480f, -3.850f, static_cast<float>(M_PI), PickAction::None, false, PickAction::Sky_11, PickAction::None, true, 0.0f},
    // 8  途中 S11 等 done；到位 S11 不等，延时 1 s
    {StepType::Move, 2.917f, -2.917f, static_cast<float>(M_PI * 3.0 / 4.0), PickAction::Sky_11, true, PickAction::Sky_11, PickAction::None, false, 1.0f},
    // 9  到位 L{4,1} → L{4,4}
    {StepType::Move, 2.480f, -3.850f, 0.0f, PickAction::None, false, PickAction::Land_41, PickAction::Land_44, true, 0.0f},
    // 10
    {StepType::Move, 2.998f, -3.850f, 0.0f, PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 11
    {StepType::Move, 2.998f, -7.500f, 0.0f, PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 12
    {StepType::Move, 2.998f, -7.500f, static_cast<float>(M_PI), PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 13 途中 L{4,3} 等 done；到位 L{4,5} 等 done
    {StepType::Move, 4.580f, -7.625f, static_cast<float>(M_PI), PickAction::Land_43, true, PickAction::Land_45, PickAction::None, true, 0.0f},
    // 14
    {StepType::Move, 2.998f, -7.500f, static_cast<float>(M_PI), PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 15 到位 S11（等 done）
    {StepType::Move, 2.480f, -3.850f, static_cast<float>(M_PI), PickAction::None, false, PickAction::Sky_11, PickAction::None, true, 0.0f},
    // 16
    {StepType::Move, 2.998f, -7.500f, static_cast<float>(M_PI), PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 17 原地转0
    {StepType::Move, 2.998f, -7.500f, 0.0f, PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 18 途中 S11 等 done；到位 S11 不等，延时 1 s
    {StepType::Move, 4.682f, -7.382f, static_cast<float>(-M_PI / 4.0), PickAction::Sky_11, true, PickAction::Sky_11, PickAction::None, false, 1.0f},
    // 19
    {StepType::Move, 2.998f, -7.500f, static_cast<float>(M_PI), PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 20 到位 S12（等 done）
    {StepType::Move, 2.480f, -3.850f, static_cast<float>(M_PI), PickAction::None, false, PickAction::Sky_12, PickAction::None, true, 0.0f},
    // 21 先走到 (2.672,-5.150,0)，再 AUTOUP
    {StepType::Climb, 2.672f, -5.150f, 0.0f, PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 22 途中 S12 等 done；到位 S12 不等，延时 0.5 s
    {StepType::Move, 4.702f, -5.150f, 0.0f, PickAction::Sky_12, true, PickAction::Sky_12, PickAction::None, false, 0.5f},
    // 23 终点
    {StepType::Move, 4.502f, -5.150f, 0.0f, PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
    // 24 结束
    {StepType::Done, 0.0f, 0.0f, 0.0f, PickAction::None, false, PickAction::None, PickAction::None, false, 0.0f},
};