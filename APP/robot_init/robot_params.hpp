/**
 * @file robot_devices.hpp
 * @author CZhan
 * @brief
 * @version 1.0
 * @date 2026-11-20
 *
 * @copyright
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#pragma once

#include <array>
#include "main.h"

#define chassis_lift_DOWN_COMPENSATE 0.004f
#define chassis_lift_max_front_height 0.0169f
#define chassis_lift_max_hind_height 0.0063f
#define chassis_lift_MIDDLE 0.0f
#define chassis_lift_DOWN (0.3f + chassis_lift_DOWN_COMPENSATE)
#define chassis_lift_front_UP -0.015f
#define chassis_lift_hind_UP -0.005f
#define chassis_lift_limit_min -0.02f
#define chassis_lift_limit_max 0.33f

#define MAX_VELOCITY_LINEAR 1.8f // 最大速度，单位m/s，根据实际情况调整
#define MAX_VELOCITY_ANGULAR 3.14f // 最大速度，单位rad/s，根据实际情况调整
#define MAX_ACCELERATION_LINEAR 1.5f
#define MAX_ACCELERATION_ANGULAR M_PI*1.2f

#define MAX_VELOCITY_STAIR_HIGHT 1.0f // 上台阶最大低速
#define MAX_VELOCITY_STAIR_LOW 0.58f // 上台阶最大低速
#define MAX_ACCELERATION_STAIR 1.6f //自动上下台阶加速度

constexpr auto PointTrack_List = std::array{
    std::array{0.146f, -8.240f, static_cast<float>(M_PI/2.0f)},
    
    std::array{2.698f, -3.850f, 0.0f},
    std::array{3.020f, -2.675f, 0.0f},

    std::array{2.698f, -3.850f, static_cast<float>(M_PI)},
    std::array{2.917f, -2.917f, static_cast<float>(M_PI*3.0f/4.0f)},

    std::array{2.698f, -3.850f, 0.0f},
    std::array{4.580f, -7.625f, static_cast<float>(M_PI)},

    std::array{2.698f, -3.850f, static_cast<float>(M_PI)},
    std::array{4.682f, -7.382f, static_cast<float>(-M_PI/4.0f)},

    std::array{2.672f, -5.150f, 0.0f},
    std::array{4.702f, -5.150f, 0.0f},
};


