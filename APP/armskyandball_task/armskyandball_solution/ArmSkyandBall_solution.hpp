#pragma once

#include "DDPanTilt_solution.hpp"
#include "Axis.hpp"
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
    Arm_SkyandBall(DD_PanTilt& DD_pantilt,GeneralAxis<1,2> &DL,GeneralAxis<4,5>& arm_skyandballs_axes)
    : DD_pantilt_(DD_pantilt), DL_(DL), arm_skyandballs_axes_(arm_skyandballs_axes) {}
    enum class ActionSign : uint8_t {NONE, GRAB_SKYBLOCK, GRAB_BALL, FLIP_SKYBLOCK};
    enum Axis_Index : uint8_t {kEVP = 0, kEClaw = 1, kML = 2, kClaw = 3, kAxisCount = 4};
    enum class State : uint8_t {IDLE, RUNNING, FINISHED, TIMEOUT};
    enum class Suction : uint8_t {ON, OFF};
    struct Command
    {
        float pitch_rad;
        float yaw_rad;
        float DL_meter;
        float ML_meter;
        float EVP_meter;
        float EClaw_meter;
        float Claw_meter;
        float Common_T_s = 1.0f;
        float Timeout_s = 10.0f;
        float suction_s = 0.0f;
        Suction suction = Suction::OFF;
    };
    
    void setTarget(const Command& command)
    {
        lastcommand_ = command;
        DD_pantilt_.setAxisPos({lastcommand_.pitch_rad, setYaw(lastcommand_)}, lastcommand_.Common_T_s);
        DL_.setAxisPos({lastcommand_.DL_meter}, lastcommand_.Common_T_s);
        arm_skyandballs_axes_.setAxisPos({lastcommand_.EVP_meter, lastcommand_.EClaw_meter, lastcommand_.ML_meter, lastcommand_.Claw_meter}, lastcommand_.Common_T_s);
        isAxesFinished_ = false;
    }

    bool isAxesFinish()
    {
        isAxesFinished_ = (DD_pantilt_.isFinish() && DL_.optimizer_.Getfinish() && arm_skyandballs_axes_.optimizer_.Getfinish());
        return isAxesFinished_;
    }

    void stop()
    {     
        if(!isStopped_)
        {
            DD_pantilt_.UpdateAxisData();
            DL_.UpdateAxisData();
            arm_skyandballs_axes_.UpdateAxisData();

            const std::array<float,2> VP_pos = DD_pantilt_.getAxisPos();
            const std::array<float,4> axes_pos = arm_skyandballs_axes_.getAxisPos();
            stopCommand_ = {0.0};
            stopCommand_.pitch_rad = VP_pos[0];
            stopCommand_.yaw_rad = VP_pos[1];
            stopCommand_.EVP_meter = axes_pos[kEVP];
            stopCommand_.EClaw_meter = axes_pos[kEClaw];
            stopCommand_.DL_meter = DL_.getAxisPos()[0];
            stopCommand_.ML_meter = axes_pos[kML];
            stopCommand_.Claw_meter = axes_pos[kClaw];
            isStopped_ = true;
        }
        setTarget(stopCommand_);
    }
    

    template <std::size_t N>
    void actionchaint_translator(const std::array<Command, N>& commands)
    {
        if(N == 0) return;

        switch (chain_state_){
            case State::IDLE:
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

                if (isAxesFinish()) {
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
                    setTarget(commands[commandCount_ - 1]);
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

    void dispatchAction(ActionSign sign)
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

    void setVisionYaw(float vision_yaw_rad)
    {
        vision_yaw_rad_ = vision_yaw_rad;
    }

    void clearVisionYaw()
    {
        vision_yaw_rad_ = std::nullopt;
    }
private:
    DD_PanTilt& DD_pantilt_;
    GeneralAxis<1,2>& DL_;
    GeneralAxis<4,5>& arm_skyandballs_axes_;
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
    size_t commandCount_ = 0;
    std::array<Command, 5> grab_ball_chain{
        Command{.DL_meter = 0.03f, .EClaw_meter = 0.001f, .Claw_meter = 0.020f},
        Command{.DL_meter = 0.73f, .EClaw_meter = 0.3f, .Claw_meter = 0.020f},
        Command{.DL_meter = 0.730f, .EClaw_meter = 0.3f, .Claw_meter = 0.043f},
        Command{.DL_meter = 0.730f, .EClaw_meter = 0.0f, .Claw_meter = 0.043f},
        Command{.DL_meter = 0.03f, .EClaw_meter = 0.0f, .Claw_meter = 0.020f}
    };
    std::array<Command, 4> grab_skyblock_chain{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.03f,},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.01f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.720f, .EVP_meter = 0.3f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.03f,}
    };
    std::array<Command,10> flip_skyblock_chain{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.730f,},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.725f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        Command{.pitch_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.715f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        Command{.pitch_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.715f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.020f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .ML_meter = 0.050f, .EVP_meter = 0.0f, .EClaw_meter = 0.3f, .Claw_meter = 0.020f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .ML_meter = 0.0f, .EClaw_meter = 0.3f, .Claw_meter = 0.043f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .ML_meter = 0.0f, .EClaw_meter = 0.0f, .Claw_meter = 0.043f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.030f, .ML_meter = 0.0f, .EClaw_meter = 0.0f, .Claw_meter = 0.020f, .suction = Suction::OFF},
    };
    std::optional<float> vision_yaw_rad_ = std::nullopt;
    float setYaw(const Command& command)
    {
        return vision_yaw_rad_.value_or(command.yaw_rad);
    }
};
