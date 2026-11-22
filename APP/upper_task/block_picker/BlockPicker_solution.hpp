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
    
    enum class Action { kPick, kPlace };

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
    
     static constexpr StepDef kPickTable[] = {
      //   lift      extend     align                 fromCmd pump wait  tmo
        {  kNoMove,  kNoMove,  (float)(M_PI / 2.0),   false,  0,   true,  1500 }, // 1 调整到90°
        { -0.030f,   kNoMove,  kNoMove            ,   false,  0,   true,  1000 }, // 2 升降到吸取位
        {  kNoMove,  0.2078f,  kNoMove            ,   true,   0,   true,  2000 }, // 3 伸出+转取块角
        {  kNoMove,  kNoMove,  kNoMove            ,   false,  1,   false,  300 }, // 4 开泵
        {  0.0f,     kNoMove,  kNoMove            ,   false,  0,   true,  1000 }, // 5 升到最高
        {  kNoMove,  kNoMove,  (float)(M_PI / 2.0),   false,  0,   true,  1500 }, // 6 调整到90°
        {  kNoMove,  0.0f,     kNoMove            ,   false,  0,   true,  2000 }, // 7 缩回
    };

    static constexpr StepDef kPlaceTable[] = {
      //   lift      extend     align                 fromCmd pump wait  tmo
        {  kNoMove,  0.2078f,  kNoMove            ,   true,   0,   true,  2000 }, // 1 伸出+转取块角
        { -0.030f,   kNoMove,  kNoMove            ,   false,  0,   true,  1000 }, // 2 升降到吸取位
        {  kNoMove,  kNoMove,  kNoMove            ,   false,  2,   false,  300 }, // 3 关泵
        {  kNoMove,  0.0f,     kNoMove            ,   false,  0,   true,  2000 }, // 4 缩回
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
    }

    void update()
    {
        if (step_ == Step::kIdle || step_ == Step::kDone || step_ == Step::kFault) return;

        const StepDef &d = table()[step_idx_];

        if (step_ms_ == 0) {
            if (d.lift_m   < kNoMove * 0.5f) setLiftPos(d.lift_m);
            if (d.extend_m < kNoMove * 0.5f) {
                setExtendPos(Cup::First,  d.extend_m);
                setExtendPos(Cup::Second, d.extend_m);
            }
            if (d.align_from_cmd) {
                setAlignPos(Cup::First,  cmd_.pick_angle_rad);
                setAlignPos(Cup::Second, cmd_.pick_angle_rad);
            } else if (d.align_rad < kNoMove * 0.5f) {
                setAlignPos(Cup::First,  d.align_rad);
                setAlignPos(Cup::Second, d.align_rad);
            }
            if (d.pump == 1 && pump_ctl_) pump_ctl_(true);
            if (d.pump == 2 && pump_ctl_) pump_ctl_(false);
        }

        const bool finished = d.wait_motion
                              ? (isAtTarget() || step_ms_ > d.tmo)
                              : (step_ms_ > d.tmo);
        if (finished) { advance(); return; } 

        ++step_ms_;
    }

    void advance()
    {
        ++step_idx_;
        step_ms_ = 0;
        if (step_idx_ >= table_len()) step_ = Step::kDone;
    }

    const StepDef *table() const { return action_ == Action::kPick ? kPickTable : kPlaceTable; }
    std::size_t table_len() const {
        return action_ == Action::kPick ? (sizeof(kPickTable)/sizeof(StepDef))
                                        : (sizeof(kPlaceTable)/sizeof(StepDef));
    }

    bool isDone() const
    {
        return step_ == Step::kDone;
    }

    void abort()
    {
        stop();
        step_ = Step::kIdle;
        step_ms_ = 0;
    }

private:
   GeneralAxis<3, 3> &lin_;
    GeneralAxis<2, 2> &rot_;
    Geometry geometry_;
    float tol_lin_ = 0.002f;
    float tol_rot_ = 0.01f;
    std::array<float, kLinearCount> lin_speed_cmd_{};
    std::array<float, kLinearCount> lin_pos_cmd_{};
    std::array<float, kRotaryCount> rot_speed_cmd_{};
    std::array<float, kRotaryCount> rot_pos_cmd_{};
    Step step_ = Step::kIdle;
    PickCmd cmd_{};
    uint16_t step_ms_ = 0;
    std::function<void(bool)> pump_ctl_;
    Action action_ = Action::kPick;     
    std::size_t step_idx_ = 0;       
};