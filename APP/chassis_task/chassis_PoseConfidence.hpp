/**
 * @file chassis_lift_solution.hpp
 * @author CZhan
 * @brief 
 * @version 1.0
 * @date 2026-11-19
 *
 * @copyright Copyright (c) 2026
 *
 * @attention : 
 * @note :
 * @versioninfo :
 */
#pragma once
#include "optional"
#include <cstddef>
#include <stdbool.h>
#include <stdint.h>

struct PoseConfidence {
    float x{0.0f};
    float y{0.0f};
    float yaw{0.0f};

    bool online{false};
    bool available{false};
};

static float CalcConfidence(float error,
                            float good,
                            float bad)
{
    if(!std::isfinite(error) || bad <= good){
        return 0.0f;
    }

    error = fabsf(error);

    return std::clamp(
        (bad - error) / (bad - good),
        0.0f,
        1.0f
    );
}