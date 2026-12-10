#pragma once

#include "DDPanTilt_solution.hpp"
#include "Axis.hpp"
#include "pid_controller.hpp"
#include "tool.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <math.h>
#include <optional>
class Arm_SkyandBall
{
public:
    Arm_SkyandBall(DD_PanTilt& DD_pantilt,GeneralAxis<1,2> &DL, GeneralAxis<1,1>& EClaw, GeneralAxis<3,4>& arm_skyandballs_axes)
    : DD_pantilt_(DD_pantilt), DL_(DL), EClaw_(EClaw), arm_skyandballs_axes_(arm_skyandballs_axes) {}
    enum class ActionSign : uint8_t {NONE = 0, GRAB_SKYBLOCK = 1, GRAB_BALL = 2, FLIP_SKYBLOCK = 3, TEST = 4};
    enum Axis_Index : uint8_t {kEVP = 0, kML = 1, kClaw = 2, kAxisCount = 3};
    enum class State : uint8_t {IDLE, RUNNING, FINISHED, TIMEOUT};
    enum class Suction : uint8_t {ON, OFF};
    enum class VisionMode : uint8_t {NONE, SCAN, TRACK};

    struct Command
    {
        float pitch_rad = M_PI;
        float yaw_rad = 0.0f;
        float DL_meter = 0.0f;
        float ML_meter = 0.0f;
        float EVP_meter = 0.0f;
        float EClaw_meter = 0.0f;
        float Claw_meter = 0.0f;
        float Common_T_s = 1.0f;
        float Timeout_s = 3000.0f;
        float suction_s = 0.0f;
        Suction suction = Suction::OFF;
        std::optional<VisionMode> visionmode = VisionMode::NONE;
    };
    
    struct VisionData_ArmSkyandBall
    {
        std::optional<float> yaw_rad;
        std::optional<bool> isSkyBlockDetected;
        std::optional<float> measure_persent;
    };

    void init()
    {
        PID_Init(&tracking_pid_);
    }

    void setTarget(const Command& command)
    {
        lastcommand_ = command;

        DD_pantilt_.setAxisPos({lastcommand_.pitch_rad, lastcommand_.yaw_rad}, lastcommand_.Common_T_s);
        DL_.setAxisPos({lastcommand_.DL_meter}, lastcommand_.Common_T_s);
        EClaw_.setAxisPos({lastcommand_.EClaw_meter}, lastcommand_.Common_T_s);
        arm_skyandballs_axes_.setAxisPos({lastcommand_.EVP_meter, lastcommand_.ML_meter, lastcommand_.Claw_meter}, lastcommand_.Common_T_s);
        isAxesFinished_ = false;

    }

    bool isAxesFinish()
    {
        isAxesFinished_ = (DD_pantilt_.isFinish() && DL_.optimizer_.Getfinish() && EClaw_.optimizer_.Getfinish() && arm_skyandballs_axes_.optimizer_.Getfinish());
        return isAxesFinished_;
    }

    void stop()
    {     
        if(!isStopped_)
        {
            DD_pantilt_.UpdateAxisData();
            DL_.UpdateAxisData();
            EClaw_.UpdateAxisData();
            arm_skyandballs_axes_.UpdateAxisData();

            const std::array<float,2> VP_pos = DD_pantilt_.getAxisPos();
            const std::array<float,3> axes_pos = arm_skyandballs_axes_.getAxisPos();
            const std::array<float,1> EClaw_pos = EClaw_.getAxisPos();
            stopCommand_ = {0.0};
            stopCommand_.pitch_rad = VP_pos[0];
            stopCommand_.yaw_rad = VP_pos[1];
            stopCommand_.EVP_meter = axes_pos[kEVP];
            stopCommand_.EClaw_meter = EClaw_pos[0];
            stopCommand_.DL_meter = DL_.getAxisPos()[0];
            stopCommand_.ML_meter = axes_pos[kML];
            stopCommand_.Claw_meter = axes_pos[kClaw];
            isStopped_ = true;
        }
        setTarget(stopCommand_);
    }
    
    bool getVisionData(VisionData_ArmSkyandBall visiondata_armskyandball)
    {
        if((visiondata_armskyandball.isSkyBlockDetected.value_or(false) && visiondata_armskyandball.yaw_rad.has_value()) ||
            visiondata_armskyandball.measure_persent.has_value())
            {
                last_visiondata_armskyandball_ = visiondata_armskyandball_;
                visiondata_armskyandball_ = visiondata_armskyandball;
                trackHasMeasurement_ |= visiondata_armskyandball.measure_persent.has_value();
                return true;
            }
        else return false;
    }

    bool processVisionData(Command& next_command)
    {
        if(visiondata_armskyandball_.isSkyBlockDetected.value_or(false) && visiondata_armskyandball_.yaw_rad.has_value())
        {
            stop();
            EClaw_.UpdateAxisData();
            arm_skyandballs_axes_.UpdateAxisData();
            next_command.yaw_rad = *visiondata_armskyandball_.yaw_rad;
            next_command.EClaw_meter = EClaw_.getAxisPos()[0];
            next_command.EVP_meter = EClaw_.getAxisPos()[0] += 0.1f;
            noSkyBlockDetectedDuringScan_ = false;
            return true;
        }
        else if((visiondata_armskyandball_.measure_persent.has_value() && 
                fabsf(*visiondata_armskyandball_.measure_persent - SkyBlockCenter_persent) <= tolerance_persent_ &&
                 visiondata_armskyandball_.yaw_rad.has_value()) &&
                 (last_visiondata_armskyandball_.measure_persent.has_value() && 
                fabsf(*last_visiondata_armskyandball_.measure_persent - SkyBlockCenter_persent) <= tolerance_persent_))
        {
            stop();
            EClaw_.UpdateAxisData();
            arm_skyandballs_axes_.UpdateAxisData();
            next_command.yaw_rad = *visiondata_armskyandball_.yaw_rad;
            next_command.EVP_meter = EClaw_.getAxisPos()[0] -= 0.10f;
            next_command.EClaw_meter = EClaw_.getAxisPos()[0];
            
            return true;
        }
        else return false;
    }

    void clearVisionData()
    {
        visiondata_armskyandball_.isSkyBlockDetected.reset();
        visiondata_armskyandball_.yaw_rad.reset();
        visiondata_armskyandball_.measure_persent.reset();
        last_visiondata_armskyandball_.isSkyBlockDetected.reset();
        last_visiondata_armskyandball_.yaw_rad.reset();
        last_visiondata_armskyandball_.measure_persent.reset();
    }

    void scanning(float extend_meter_limit, float extend_speed,float pos_tolerance)
    {
        EClaw_.UpdateAxisData();
        float current_pos_meter = EClaw_.getAxisPos()[0];
        if(current_pos_meter >= extend_meter_limit)
        {
            isScanReachLimit = true;
        }
        if(isScanReachLimit && current_pos_meter <= pos_tolerance)
        {
            isScanReachLimit = false;
            ScanCounter_ ++;
        }
        if(isScanReachLimit)  EClaw_.setAxisSpeed({-extend_speed});
        else EClaw_.setAxisSpeed({extend_speed});
        if(ScanCounter_) noSkyBlockDetectedDuringScan_ = true;
    }

    void Tracking(float search_limit_meter)
    {
        if(!visiondata_armskyandball_.measure_persent.has_value())
        {
            EClaw_.UpdateAxisData();
            const bool searching = !trackHasMeasurement_ &&
                EClaw_.getAxisPos()[0] < search_limit_meter;
            EClaw_.setAxisSpeed({searching ? 0.08f : 0.0f});
            return;
        }
        float error_persent = SkyBlockCenter_persent - *visiondata_armskyandball_.measure_persent;
        if(*visiondata_armskyandball_.measure_persent <= tolerance_persent_)
        {
            EClaw_.setAxisSpeed({0.03f});
        }
        else if(std::fabs(error_persent) <= tolerance_persent_)
        {
            EClaw_.setAxisSpeed({0.0f});
        }
        else
        {
            float tracking_speed = PID_Calculate(&tracking_pid_, *visiondata_armskyandball_.measure_persent, SkyBlockCenter_persent);
            EClaw_.setAxisSpeed({tracking_speed});
        }    
    }

    template <std::size_t N>
    void actionchaint_translator(std::array<Command, N>& commands)
    {
        if(N == 0) return;

        switch (chain_state_){
            case State::IDLE:
                    clearVisionData();
                    trackHasMeasurement_ = false;
                    stop();
                    isStopped_ = false;
                    commands_ = commands.data();
                    commandCount_ = N;
                    stepIndex_ = 0;
                    stepAxesStartTick_ = xTaskGetTickCount();
                    stepSuctionStartTick_ = 0;
                    setTarget(commands[stepIndex_]);
                    isTimeout_ = false;
                    isAxesFinished_ = false;
                    chain_state_ = State::RUNNING;
                    break;
            case State::RUNNING: {
                if (stepIndex_ >= commandCount_) {
                    chain_state_ = State::FINISHED;
                    break;
                }

                if(commands[stepIndex_].visionmode != VisionMode::NONE)
                {
                    if(stepIndex_ + 1 >= commandCount_)
                    {
                        chain_state_ = State::TIMEOUT;
                        break;
                    }
                    Command next = commands[stepIndex_ + 1];
                    bool isVisionProcessFinished = processVisionData(next);
                    if(isVisionProcessFinished)
                    {
                        ++stepIndex_;
                        stepSuctionStartTick_ = 0;
                        stepAxesStartTick_ = xTaskGetTickCount();
                        clearVisionData();
                        setTarget(next);
                        break;
                    }
                    else if(commands[stepIndex_].visionmode == VisionMode::SCAN) scanning(commands[stepIndex_].EClaw_meter, 0.03f, 0.005);
                    else if(commands[stepIndex_].visionmode == VisionMode::TRACK) Tracking(commands[stepIndex_].EClaw_meter);
                }    
                else if(!isAxesFinish())
                {
                    setTarget(lastcommand_);
                }

                if (isAxesFinish() && commands[stepIndex_].visionmode == VisionMode::NONE) {
                    if(stepSuctionStartTick_ == 0)
                    {
                        setSuction(commands[stepIndex_].suction);
                        stepSuctionStartTick_ = xTaskGetTickCount();
                    }
                }

                else
                {
                    const float elapsed_task_s = static_cast<float>(xTaskGetTickCount() - stepAxesStartTick_) * (static_cast<float>(portTICK_PERIOD_MS) / 1000.0f);
                    chain_state_ = (elapsed_task_s >= commands[stepIndex_].Timeout_s) ? State::TIMEOUT : State::RUNNING;
                    break;
                }
                
                const float elapsed_suction_s = static_cast<float>(xTaskGetTickCount() - stepSuctionStartTick_) * (static_cast<float>(portTICK_PERIOD_MS) / 1000.0f);
                
                if(elapsed_suction_s >= commands[stepIndex_].suction_s)
                {
                    ++stepIndex_;
                    stepSuctionStartTick_ = 0;
                    if(stepIndex_ >= commandCount_)
                    {
                        chain_state_ = State::FINISHED;
                    }
                    else
                    {
                        setTarget(commands[stepIndex_]);
                        stepAxesStartTick_ = xTaskGetTickCount();
                    }
                }
                break;
            }
            case State::FINISHED:
                    setTarget(lastcommand_);
                    break;
            case State::TIMEOUT:
                    stop();
                    isTimeout_ = true;
                    break;
            default:
                    stop();
                    break;
        }
    }

    State actionState() const { return chain_state_; }
    uint32_t actionFrame() const
    {
        return commandCount_ == 0 ? 0U
            : (stepIndex_ < commandCount_ ? stepIndex_ + 1U : commandCount_);
    }

    VisionMode activeVisionMode() const
    {
        if (chain_state_ != State::RUNNING || stepIndex_ >= commandCount_)
            return VisionMode::NONE;
        return commands_[stepIndex_].visionmode.value_or(VisionMode::NONE);
    }

    void dispatchAction(ActionSign sign)
    {
        const bool HOME = DD_pantilt_.AutoHome_complete && DL_.AutoHome_complete && arm_skyandballs_axes_.AutoHome_complete && EClaw_.AutoHome_complete;
        if(HOME)
        {
            const bool isChanged = sign != lastSign_;
            lastSign_ =  sign;
            if(isChanged && sign != ActionSign::NONE)
            {
                Sign_ = sign;
                isStopped_ = false;
                chain_state_ = State::IDLE;
            }
            
            switch(Sign_)
            {
                case ActionSign::NONE:
                    break;
                case ActionSign::GRAB_BALL:
                    actionchaint_translator(grab_ball_chain);
                    break;
                case ActionSign::GRAB_SKYBLOCK:
                    actionchaint_translator(grab_skyblock_chain);
                    break;
                case ActionSign::FLIP_SKYBLOCK:
                    actionchaint_translator(flip_skyblock_chain);
                    break;
                case ActionSign::TEST:
                    actionchaint_translator(vision_test_chain_);
                    break;
            }
        }
        if (!HOME) {
            setTarget(Command{});
            return;
        }
    }

    void setSuction(Suction suction)
    {
        suction_ = suction;
        switch (suction_)
        {
        case Suction::ON:
            
            break;
        
        case Suction::OFF:
            
            break;
        default:
            break;
        }

    }

   bool noVisionDetectedafterScan()
   {
        return noSkyBlockDetectedDuringScan_;
   }

private:
    DD_PanTilt& DD_pantilt_;
    GeneralAxis<1,2>& DL_;
    GeneralAxis<1,1>& EClaw_;
    GeneralAxis<3,4>& arm_skyandballs_axes_;
    bool isAxesFinished_ = false;

    bool isStopped_ = false;
    Command stopCommand_ = {0.0f};

    Command lastcommand_ = {0.0f};

    Suction suction_ = Suction::OFF;

    State chain_state_ = State::IDLE;
    ActionSign lastSign_ = ActionSign::NONE;
    ActionSign Sign_ = ActionSign::NONE;
    uint8_t stepIndex_ = 0;
    TickType_t stepAxesStartTick_ = 0;
    TickType_t stepSuctionStartTick_ = 0;
    bool isTimeout_ = false;
    const Command* commands_ = nullptr;

    uint8_t commandCount_ = 0;
    std::array<Command, 5> grab_ball_chain{
        Command{.DL_meter = 0.03f, .EClaw_meter = 0.001f, .Claw_meter = 0.020f, .Common_T_s = 6.0f},
        Command{.DL_meter = 0.60f, .EClaw_meter = 0.3f, .Claw_meter = 0.020f, .Common_T_s = 6.0f},
        Command{.DL_meter = 0.60f, .EClaw_meter = 0.3f, .Claw_meter = 0.043f, .Common_T_s = 2.0f},
        Command{.DL_meter = 0.60f, .EClaw_meter = 0.0f, .Claw_meter = 0.043f, .Common_T_s = 2.0f},
        Command{.DL_meter = 0.03f, .EClaw_meter = 0.0f, .Claw_meter = 0.020f, .Common_T_s = 2.0f}
    };
    std::array<Command, 5> grab_skyblock_chain{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.03f, .Common_T_s = 0.3f},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.03f,.EClaw_meter = 0.38f, .Common_T_s = 13.0f, .visionmode = VisionMode::TRACK},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.03f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.720f, .EVP_meter = 0.3f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.03f,}
    };
    std::array<Command, 3> vision_test_chain_{
        Command{.DL_meter = 0.03f, .Common_T_s = 3.0f, .Timeout_s = 26.0f},
        Command{.DL_meter = 0.03f, .EClaw_meter = 0.38f, .Common_T_s = 13.0f, .visionmode = VisionMode::TRACK},
        Command{.DL_meter = 0.03f, .Common_T_s = 2.0f , .Timeout_s = 20.0f}
    };
    std::array<Command,10> flip_skyblock_chain{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.730f, .Common_T_s = 3.0f},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.730f, .EVP_meter = 0.1f, .EClaw_meter = 0.3f, .Common_T_s = 10.0f, .Timeout_s = 12.0f, .visionmode = VisionMode::NONE},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.725f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        Command{.pitch_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.715f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        Command{.pitch_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.715f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.020f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .ML_meter = 0.040f, .EVP_meter = 0.0f, .EClaw_meter = 0.3f, .Claw_meter = 0.020f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .ML_meter = 0.0f, .EClaw_meter = 0.3f, .Claw_meter = 0.043f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .ML_meter = 0.0f, .EClaw_meter = 0.0f, .Claw_meter = 0.043f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.030f, .ML_meter = 0.0f, .EClaw_meter = 0.0f, .Claw_meter = 0.020f, .suction = Suction::OFF},
    };

    /*视觉接进来的信号*/
    VisionData_ArmSkyandBall visiondata_armskyandball_{};
    VisionData_ArmSkyandBall last_visiondata_armskyandball_{};
    bool trackHasMeasurement_ = false;
    uint32_t ScanCounter_ = 0;
    bool isScanReachLimit = false;
    bool noSkyBlockDetectedDuringScan_ =false;
    inline static float tolerance_persent_ = 0.01f;
    inline static float SkyBlockCenter_persent = 0.8f;
    PID_t tracking_pid_{.Kp = 0.6, .Ki = 0.2f, .Kd = 0.0f, .MaxOut = 0.05};
    float setYaw(const Command& command)
    {
        return visiondata_armskyandball_.yaw_rad.value_or(command.yaw_rad);
    }
    float setVisionEVP(const Command& command)
    {
        if (!visiondata_armskyandball_.isSkyBlockDetected.value_or(false)) return command.EVP_meter;
        else
        {
            EClaw_.UpdateAxisData();
            float SkyBlockdetectedPos = EClaw_.getAxisPos()[0];
            SkyBlockdetectedPos += 0.1f;
            return SkyBlockdetectedPos;
        }
    }
};
