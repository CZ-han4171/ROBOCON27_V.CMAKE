/**
 * @file BlockPicker_solution.hpp
 * @author ErenH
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

#include "MotorControl.hpp"
#include "Axis.hpp"

class BlockPicker
{
public:
    enum class Cup
    {
        First = 0,
        Second = 1
    };
    enum Index
    {
        kLift = 0,
        kExtend1 = 1,
        kExtend2 = 2,
        kAlign1 = 3,
        kAlign2 = 4,
        kCount = 5
    };

    struct Geometry
    {
        float extend_mm_per_rev;
        float lift_mm_per_rev;
        float extend_stroke_mm;
        float lift_stroke_mm;

        Geometry(float extend_per_rev = 112.0f, float lift_per_rev = 154.6f,
                 float extend_stroke = 207.8f, float lift_stroke = 100.0f)
            : extend_mm_per_rev(extend_per_rev), lift_mm_per_rev(lift_per_rev),
              extend_stroke_mm(extend_stroke), lift_stroke_mm(lift_stroke) {}
    };

    BlockPicker(GeneralAxis<5, 5> &axis, const Geometry &geometry = Geometry())
        : axis_(axis), geometry_(geometry) {}

    void setLiftSpeed(float m_s)
    {
        speed_cmd_[kLift] = m_s;
        axis_.setAxisSpeed(speed_cmd_);
    }

    void setExtendSpeed(Cup cup, float m_s)
    {
        if (cup == Cup::First)
        {
            speed_cmd_[kExtend1] = m_s;
        }
        else
        {
            speed_cmd_[kExtend2] = m_s;
        }
        axis_.setAxisSpeed(speed_cmd_);
    }

    void setAlignSpeed(Cup cup, float rad_s)
    {
        if (cup == Cup::First)
        {
            speed_cmd_[kAlign1] = rad_s;
        }
        else
        {
            speed_cmd_[kAlign2] = rad_s;
        }
        axis_.setAxisSpeed(speed_cmd_);
    }

    void stop()
    {
        speed_cmd_[kLift] = 0.0f;
        speed_cmd_[kExtend1] = 0.0f;
        speed_cmd_[kExtend2] = 0.0f; 
        speed_cmd_[kAlign1] = 0.0f;
        speed_cmd_[kAlign2] = 0.0f;
        axis_.setAxisSpeed(speed_cmd_);
    }

private:
    GeneralAxis<5, 5> &axis_;
    Geometry geometry_;
    std::array<float, kCount> speed_cmd_{}; 
};