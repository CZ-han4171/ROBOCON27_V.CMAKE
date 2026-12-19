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
    enum ExtendIndex
    {
        kExtend1 = 0,
        kExtend2 = 1,
        kExtendCount = 2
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

   BlockPicker(GeneralAxis<1,1> &lift, GeneralAxis<2,2> &ext, GeneralAxis<2,2> &rot,
            const Geometry &geometry = Geometry())
    : lift_(lift), ext_(ext), rot_(rot), geometry_(geometry) {}

    void setLiftSpeed(float m_s)
    {
        lift_speed_cmd_ = m_s;
        lift_.setAxisSpeed({lift_speed_cmd_});
    }

    void setExtendSpeed(Cup cup, float m_s)
    {
        ext_speed_cmd_[(cup == Cup::First) ? kExtend1 : kExtend2] = m_s;
        ext_.setAxisSpeed(ext_speed_cmd_);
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
        lift_pos_cmd_ = m;
        lift_.setAxisPos({lift_pos_cmd_});
    }
    
    void setExtendPos(Cup cup, float m)
    {
        ext_pos_cmd_[(cup == Cup::First) ? kExtend1 : kExtend2] = m;
        ext_.setAxisPos(ext_pos_cmd_);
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
        lift_speed_cmd_ = 0.0f;
        ext_speed_cmd_[kExtend1] = 0.0f;
        ext_speed_cmd_[kExtend2] = 0.0f;
        rot_speed_cmd_[kAlign1] = 0.0f;
        rot_speed_cmd_[kAlign2] = 0.0f;
        lift_.setAxisSpeed({lift_speed_cmd_});
        ext_.setAxisSpeed(ext_speed_cmd_);
        rot_.setAxisSpeed(rot_speed_cmd_);
    }

    
    enum class Step { kIdle, kRunning, kDone, kFault };
    
    enum class Action { kPickExtend, kPickBack, kPlaceExtend, kPlaceBack};

    struct StepDef {
        float  lift_m;
        float  extend1_m;
        float  extend2_m;
        float  align_rad;
        bool   align_from_cmd;
        int8_t pump1;         // 0=不动 1=开 2=关  
        int8_t pump2;         // 0=不动 1=开 2=关  
        bool   wait_motion;
        uint16_t tmo;
        bool   extend_from_cmd;
    };

    static constexpr float kNoMove = 1.0e9f;
    static constexpr float kExtendPreset[2] = { 0.001f, 0.199f };  // m
    static constexpr float kAlignPreset[3]  = { 0.0f,  1.57f, -1.57f  };  // rad
    static constexpr float kLiftPreset[2]   = { 0.0f,  -0.050f };  // m
    struct ActionPreset
    {
        Action action;
        float angle_rad;
    };
    static constexpr ActionPreset kActionPreset[6] = {
        {Action::kPickExtend, 1.57f},   
        {Action::kPickExtend, -1.57f}, 
        {Action::kPlaceExtend, 1.57f},  
        {Action::kPlaceExtend, -1.57f}, 
        {Action::kPickBack, 0.0f},     
        {Action::kPlaceBack, 0.0f},    
    };
    static constexpr uint8_t kPresetLen[5] = {
    sizeof(kExtendPreset) / sizeof(kExtendPreset[0]),   
    sizeof(kAlignPreset)  / sizeof(kAlignPreset[0]),   
    sizeof(kLiftPreset)   / sizeof(kLiftPreset[0]),   
    2, 
    6,
};
    static constexpr StepDef kPickExtendTable[] = {
      //   lift      extend1     extend2     align      fromCmd pump1 pump2 wait  tmo   extCmd
        {  kNoMove,  kNoMove,    kNoMove,    0.0f,      false,   0,     0,  true,  3000, false}, // 1 回中点
        { -0.050f,   kNoMove,    kNoMove,    kNoMove,   false,  0,     0,  true,  2500 , false}, // 2 升降到吸取位
        {  kNoMove,  kNoMove,    kNoMove,    kNoMove,    true,   0,     0,  true,  5000, true}, // 3 伸出+转取块角
        {  kNoMove,  kNoMove,    kNoMove,    kNoMove,   false,  1,     1,  false,  300 , false}, // 4 开泵
        
    };

     static constexpr StepDef kPickBackTable[] = {
      //   lift      extend1     extend2     align      fromCmd pump1 pump2 wait  tmo   extCmd
        {  0.0f,     kNoMove,    kNoMove,    kNoMove,   false,  0,     0,  true,  2500 , false}, // 1 升到最高
        {  kNoMove,  kNoMove,   kNoMove,         0.0f,   false,  0,     0,  true,  5000 , false}, // 2 回中点 缩回
        {  kNoMove,  0.001f,     0.001f,         0.0f,   false,  0,     0,  true,  5000 , false}
    };

    static constexpr StepDef kPlaceExtendTable[] = {
      //   lift      extend1     extend2     align      fromCmd pump1 pump2 wait  tmo   extCmd
        { kNoMove, kNoMove, kNoMove, kNoMove, false, 0,0, true, 5000, true},
        { kNoMove, kNoMove, kNoMove, kNoMove, true,  0,0, true, 5000, false}
    };  

     static constexpr StepDef kPlaceBackTable[] = {
      //   lift      extend1     extend2     align      fromCmd pump1 pump2 wait  tmo   extCmd
        { -0.050f,   kNoMove,    kNoMove,    kNoMove,   false,  0,     0,  true,  4000, false}, // 1 升降到吸取位
        {  kNoMove,  kNoMove,    kNoMove,    kNoMove,   false,  2,     2,  false,  300 , false}, // 2 关泵
        {  0.0f,     kNoMove,    kNoMove,    kNoMove,   false,  0,     0,  true,  2500 , false}, // 3 升到最高
        {  kNoMove,  0.001f,     0.001f,        0.0f,   false,  0,     0,  true,  5000 , false}, // 4 缩回
    };

    struct PickCmd
    {
        float pick_angle_rad = 0.0f;
        float extend1_m      = 0.0f;  
        float extend2_m      = 0.0f; 
    };

    void ConfigPump(std::function<void(Cup, bool)> f) { pump_ctl_ = f; }
    
    void setManualTarget(uint8_t id, uint8_t cmd)
{
    if ((step_ != Step::kIdle && step_ != Step::kDone) || id > 4 || cmd >= kPresetLen[id])
        return;

    if (id == 0)
        ext_pos_cmd_[kExtend1] = ext_pos_cmd_[kExtend2] = kExtendPreset[cmd];
    else if (id == 1)
        rot_pos_cmd_[kAlign1] = rot_pos_cmd_[kAlign2] = kAlignPreset[cmd];
    else if (id == 2)
        lift_pos_cmd_ = kLiftPreset[cmd];
    else if (id == 3)
    {
        if (pump_ctl_)
        {
            pump_ctl_(Cup::First,  cmd == 1);
            pump_ctl_(Cup::Second, cmd == 1);
        }
    }
    else if (id == 4)
    {
        const auto &a = kActionPreset[cmd];
        start(a.action, {a.angle_rad, 0.198f, 0.198f});
    }
}

    void start(Action action, const PickCmd &cmd)
    {
        action_ = action;
        cmd_ = cmd;
        step_idx_ = 0;
        step_ms_  = 0;
        step_     = Step::kRunning;    
        lift_pos_cmd_ = lift_.getAxisPos()[0]; 
        ext_pos_cmd_ = ext_.getAxisPos();
        rot_pos_cmd_ = rot_.getAxisPos();
        hold_done_ = false;
    }

    void update()
    {
        if (step_ == Step::kDone || step_ == Step::kFault || step_ == Step::kIdle)
        {
            if (!hold_done_)
            {
                lift_pos_cmd_ = lift_.getAxisPos()[0];
                ext_pos_cmd_  = ext_.getAxisPos();
                rot_pos_cmd_  = rot_.getAxisPos();
                hold_done_ = true;
            }
            lift_.setAxisPos({lift_pos_cmd_});
            ext_.setAxisPos(ext_pos_cmd_);
            rot_.setAxisPos(rot_pos_cmd_);
            return;
        }
        const StepDef &d = table()[step_idx_];

        if (step_ms_ == 0)
        {
            if (d.lift_m < kNoMove * 0.5f)
                lift_pos_cmd_ = d.lift_m;
            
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
            if (d.extend_from_cmd)
            {
                ext_pos_cmd_[kExtend1] = cmd_.extend1_m;
                ext_pos_cmd_[kExtend2] = cmd_.extend2_m;
            }
            else
            {
                if (d.extend1_m < kNoMove * 0.5f)
                    ext_pos_cmd_[kExtend1] = d.extend1_m;
                if (d.extend2_m < kNoMove * 0.5f)
                    ext_pos_cmd_[kExtend2] = d.extend2_m;
            }
            if (d.pump1 == 1 && pump_ctl_) pump_ctl_(Cup::First,  true);
            if (d.pump1 == 2 && pump_ctl_) pump_ctl_(Cup::First,  false);
            if (d.pump2 == 1 && pump_ctl_) pump_ctl_(Cup::Second, true);
            if (d.pump2 == 2 && pump_ctl_) pump_ctl_(Cup::Second, false);
        }
        lift_.setAxisPos({lift_pos_cmd_});
        ext_.setAxisPos(ext_pos_cmd_);
        rot_.setAxisPos(rot_pos_cmd_);

        if (d.wait_motion)
        {
             if (lift_.getAxisfinish() && ext_.getAxisfinish() && rot_.getAxisfinish())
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
        if (step_idx_ >= table_len())
            step_ = Step::kDone;
    }

    const StepDef *table() const
    {
        switch (action_)
        {
        case Action::kPickBack:
            return kPickBackTable;
        case Action::kPlaceExtend:
            return kPlaceExtendTable;
        case Action::kPlaceBack:
            return kPlaceBackTable;
        case Action::kPickExtend:
        default:
            return kPickExtendTable;
        }
    }

    std::size_t table_len() const
    {
        switch (action_)
        {
        case Action::kPickBack:
            return sizeof(kPickBackTable) / sizeof(StepDef);
        case Action::kPlaceExtend:
            return sizeof(kPlaceExtendTable) / sizeof(StepDef);
        case Action::kPlaceBack:
            return sizeof(kPlaceBackTable) / sizeof(StepDef);
        case Action::kPickExtend:
        default:
            return sizeof(kPickExtendTable) / sizeof(StepDef);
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
    GeneralAxis<1, 1> &lift_;
    GeneralAxis<2, 2> &ext_;
    GeneralAxis<2, 2> &rot_;
    Geometry geometry_;
    bool hold_done_ = false;
    float lift_pos_cmd_ = 0.0f;
    std::array<float, 2> ext_pos_cmd_{}; 
    float lift_speed_cmd_ = 0.0f;
    std::array<float, 2> ext_speed_cmd_{};
    std::array<float, 2> rot_pos_cmd_{};
    std::array<float, 2> rot_speed_cmd_{};
    Step step_ = Step::kIdle;
    PickCmd cmd_{};
    uint16_t step_ms_ = 0;
    std::function<void(Cup, bool)> pump_ctl_;
    Action action_ = Action::kPickExtend;
    std::size_t step_idx_ = 0;
};