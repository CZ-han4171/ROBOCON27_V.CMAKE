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
#include <functional>

class BlockPicker
{
public:
    enum class Cup
    {
        First = 0,
        Second = 1
    };
    enum LinearIndex
    {
        kLift = 0,
        kExtend1 = 1,
        kExtend2 = 2,
        kLinearCount = 3
    };
    enum RotaryIndex
    {
        kAlign1 = 0,
        kAlign2 = 1,
        kRotaryCount = 2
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

   BlockPicker(GeneralAxis<3, 3> &lin, GeneralAxis<2, 2> &rot,
            const Geometry &geometry = Geometry())
    : lin_(lin), rot_(rot), geometry_(geometry) {}

    void setLiftSpeed(float m_s)
    {
        lin_speed_cmd_[kLift] = m_s;
        lin_.setAxisSpeed(lin_speed_cmd_);
    }

    void setExtendSpeed(Cup cup, float m_s)
    {
        if (cup == Cup::First)
        {
            lin_speed_cmd_[kExtend1] = m_s;
        }
        else
        {
            lin_speed_cmd_[kExtend2] = m_s;
        }
        lin_.setAxisSpeed(lin_speed_cmd_);
    }

    void setAlignSpeed(Cup cup, float rad_s)
    {
        if (cup == Cup::First)
        {
            rot_speed_cmd_[kAlign1] = rad_s;
        }
        else
        {
            rot_speed_cmd_[kAlign2] = rad_s;
        }
        rot_.setAxisSpeed(rot_speed_cmd_);
    }

    void setLiftPos(float m)
    {
       lin_pos_cmd_[kLift] = m;
        lin_.setAxisPos(lin_pos_cmd_);
    }
    
    void setExtendPos(Cup cup, float m)
    {
        if (cup == Cup::First)
        {
            lin_pos_cmd_[kExtend1] = m;
        }
        else
        {
            lin_pos_cmd_[kExtend2] = m;
        }
        lin_.setAxisPos(lin_pos_cmd_);
    }

    void setAlignPos(Cup cup, float rad)
    {
        if (cup == Cup::First)
        {
            rot_pos_cmd_[kAlign1] = rad;
        }
        else
        {
            rot_pos_cmd_[kAlign2] = rad;
        }
        rot_.setAxisPos(rot_pos_cmd_);
    }

    void stop()
    {
        lin_speed_cmd_[kLift] = 0.0f;
        lin_speed_cmd_[kExtend1] = 0.0f;
        lin_speed_cmd_[kExtend2] = 0.0f;
        rot_speed_cmd_[kAlign1] = 0.0f;
        rot_speed_cmd_[kAlign2] = 0.0f;
        lin_.setAxisSpeed(lin_speed_cmd_);
        rot_.setAxisSpeed(rot_speed_cmd_);
    }

    bool isAtTarget()
    {
        const auto lp = lin_.getAxisPos();
        for (std::size_t i = 0; i < kLinearCount; ++i)
        {
            if (fabsf(lp[i] - lin_pos_cmd_[i]) > tol_lin_)
            {
                return false;
            }
        }

        const auto rp = rot_.getAxisPos();
        for (std::size_t i = 0; i < kRotaryCount; ++i)
        {
            if (fabsf(rp[i] - rot_pos_cmd_[i]) > tol_rot_)
            {
                return false;
            }
        }

        return true;
    }

    enum class Step { kIdle, kRunning, kDone, kFault };
    
    enum class Action { kPickExtend, kPickBack, kPlaceExtend, kPlaceBack};

    struct StepDef {
        float  lift_m;
        float  extend_m;
        float  align_rad;
        bool   align_from_cmd;
        int8_t pump;          // 0=不动 1=开 2=关
        bool   wait_motion;
        uint16_t tmo;
    };

    static constexpr float kNoMove = 1.0e9f;
    
     static constexpr StepDef kPickExtendTable[] = {
      //   lift      extend     align      fromCmd pump wait  tmo
        {  kNoMove,  kNoMove,  0.0f,      false,  0,   true,  3000 }, // 1 回中点
        { /*-0.030f*/kNoMove,   kNoMove,  kNoMove,   false,  0,   true,  1000 }, // 2 升降到吸取位
        {  kNoMove,  0.199f,  kNoMove,    true,   0,   true,  5000 }, // 3 伸出+转取块角
        {  kNoMove,  kNoMove,  kNoMove,   false,  1,   false,  300 }, // 4 开泵
        
    };
     static constexpr StepDef kPickBackTable[] = {
      //   lift      extend     align      fromCmd pump wait  tmo
        {  /*0.0f*/kNoMove,     kNoMove,  kNoMove,   false,  0,   true,  1000 }, // 1 升到最高
        {  kNoMove,  0.001f,     0.0f,   false,  0,   true,  5000 }, // 2 回中点 缩回
    };
    static constexpr StepDef kPlaceExtendTable[] = {
      //   lift      extend     align     fromCmd pump wait  tmo
        {  kNoMove,  0.199f,  kNoMove,    true,   0,   true,  5000 }, // 1 伸出+转取块角
    };
     static constexpr StepDef kPlaceBackTable[] = {
      //   lift      extend     align     fromCmd pump wait  tmo
        { /*-0.030f*/kNoMove,   kNoMove,  kNoMove,   false,  0,   true,  4000 }, // 1 升降到吸取位
        {  kNoMove,  kNoMove,  kNoMove,   false,  2,   false,  300 }, // 2 关泵
        {  /*0.0f*/kNoMove,     kNoMove,  kNoMove,   false,  0,   true,  1000 }, // 3 升到最高
        {  kNoMove,  0.001f,      0.0f,   false,  0,   true,  5000 }, // 4 缩回
    };
    struct PickCmd
    {
        float pick_angle_rad = 0.0f;
    };

    void start(Action action, const PickCmd &cmd)
    {
        action_  = action;
        cmd_     = cmd;
        step_idx_ = 0;
        step_ms_  = 0;
        step_     = Step::kRunning;     
        lin_pos_cmd_ = lin_.getAxisPos();
        rot_pos_cmd_ = rot_.getAxisPos();
        hold_done_ = false;
    }

    void update()
    {
        if (step_ == Step::kIdle)
        {
            if (!hold_done_)
            {
                lin_pos_cmd_ = lin_.getAxisPos();
                rot_pos_cmd_ = rot_.getAxisPos();
                hold_done_ = true;
            }
            lin_.setAxisPos(lin_pos_cmd_);
            rot_.setAxisPos(rot_pos_cmd_);
            return;
        }
        if (step_ == Step::kFault)
            return;

        if (step_ == Step::kDone)
        {
            if (!hold_done_)
            {
                lin_pos_cmd_ = lin_.getAxisPos();
                rot_pos_cmd_ = rot_.getAxisPos();
                hold_done_ = true;
            }
            lin_.setAxisPos(lin_pos_cmd_);
            rot_.setAxisPos(rot_pos_cmd_);
            return;
        }
        const StepDef &d = table()[step_idx_];

        if (step_ms_ == 0)
        {
            if (d.lift_m < kNoMove * 0.5f)
                lin_pos_cmd_[kLift] = d.lift_m;
            if (d.extend_m < kNoMove * 0.5f)
            {
                lin_pos_cmd_[kExtend1] = d.extend_m;
                lin_pos_cmd_[kExtend2] = d.extend_m;
            }
            if (d.align_from_cmd)
            {
                rot_pos_cmd_[kAlign1] = cmd_.pick_angle_rad;
                rot_pos_cmd_[kAlign2] = cmd_.pick_angle_rad;
            }
            else if (d.align_rad < kNoMove * 0.5f)
            {
                rot_pos_cmd_[kAlign1] = d.align_rad;
                rot_pos_cmd_[kAlign2] = d.align_rad;
            }
            if (d.pump == 1 && pump_ctl_)
                pump_ctl_(true);
            if (d.pump == 2 && pump_ctl_)
                pump_ctl_(false);
        }
        lin_.setAxisPos(lin_pos_cmd_);
        rot_.setAxisPos(rot_pos_cmd_);

        if (d.wait_motion)
        {
            if (isAtTarget())
            {
                advance();
                return;
            }
            if (step_ms_ > d.tmo)
            {
                stop();
                step_ = Step::kFault;
                return;
            }
        }
        else
        {
            if (step_ms_ > d.tmo)
            {
                advance();
                return;
            }
        }

        ++step_ms_;
    }

    void advance()
    {
        ++step_idx_;
        step_ms_ = 0;
        if (step_idx_ >= table_len()) step_ = Step::kDone;
    }

   const StepDef *table() const
{
    switch (action_)
    {
    case Action::kPickBack:    return kPickBackTable;
    case Action::kPlaceExtend: return kPlaceExtendTable;
    case Action::kPlaceBack:   return kPlaceBackTable;
    case Action::kPickExtend:
    default:                   return kPickExtendTable;
    }
}

std::size_t table_len() const
{
    switch (action_)
    {
    case Action::kPickBack:    return sizeof(kPickBackTable)    / sizeof(StepDef);
    case Action::kPlaceExtend: return sizeof(kPlaceExtendTable) / sizeof(StepDef);
    case Action::kPlaceBack:   return sizeof(kPlaceBackTable)   / sizeof(StepDef);
    case Action::kPickExtend:
    default:                   return sizeof(kPickExtendTable)  / sizeof(StepDef);
    }
}

    bool isDone() const
    {
        return step_ == Step::kDone;
    }
    
    bool isFault() const { return step_ == Step::kFault; }
    
    uint8_t stepIndex() const { return static_cast<uint8_t>(step_idx_); } 
    
    void abort()
    {
        stop();
        hold_done_ = false;
        step_ = Step::kIdle;
        step_ms_ = 0;
    }

private:
   GeneralAxis<3, 3> &lin_;
    GeneralAxis<2, 2> &rot_;
    Geometry geometry_;
    float tol_lin_ = 0.005f;
    float tol_rot_ = 0.02f;
    bool hold_done_ = false;
    std::array<float, kLinearCount> lin_speed_cmd_{};
    std::array<float, kLinearCount> lin_pos_cmd_{};
    std::array<float, kRotaryCount> rot_speed_cmd_{};
    std::array<float, kRotaryCount> rot_pos_cmd_{};
    Step step_ = Step::kIdle;
    PickCmd cmd_{};
    uint16_t step_ms_ = 0;
    std::function<void(bool)> pump_ctl_;
    Action action_ = Action::kPickExtend;     
    std::size_t step_idx_ = 0;       
};