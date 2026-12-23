#pragma once

#include "DDPanTilt_solution.hpp"
#include "Axis.hpp"
#include "pid_controller.hpp"
#include "tool.hpp"
#include "uart_struct.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <math.h>
#include <optional>

inline static float tolerance_persent_ = 0.05f;
inline static float SkyBlockCenter_persent = 0.85f;
inline static float SkyBlockdetected_persent = 0.20f;
inline static float tolerance_45degere = 0.001f;
class Arm_SkyandBall
{
public:
    Arm_SkyandBall(DD_PanTilt& DD_pantilt,GeneralAxis<1,2> &DL, GeneralAxis<1,1>& EClaw, GeneralAxis<3,4>& arm_skyandballs_axes, Camera& camera)
    : DD_pantilt_(DD_pantilt), DL_(DL), EClaw_(EClaw), arm_skyandballs_axes_(arm_skyandballs_axes),camera_(camera){}
    enum class ActionSign : uint8_t {NONE = 0, GRAB_SKYBLOCK = 1, GRAB_BALL = 2, FLIP_SKYBLOCK = 3, TEST = 4, RESET = 5, GRAB_SKYBLOCK_1 = 6};
    enum Axis_Index : uint8_t {kEVP = 0, kML = 1, kClaw = 2, kAxisCount = 3};
    enum class State : uint8_t {IDLE, RUNNING, FINISHED, TIMEOUT};
    enum class Suction : uint8_t {ON, OFF};
    enum class VisionMode : uint8_t {NONE, SCAN, TRACK};
    enum class Color : uint8_t {NONE = 0, RED = 1, BLUE = 2};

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
        VisionMode visionmode = VisionMode::NONE;
        bool isClearedVisionData = true;
        bool isClearedOnlyYAW = true; 
        bool isClearedOnlyEClaw = false;
        bool isHandleContorled = false;
    };
    
    struct VisionData_ArmSkyandBall
    {
        Color color = Color::NONE;
        std::optional<float> yaw_rad;
        std::optional<float> measure_persent;
    };

    void init()
    {
        PID_Init(&tracking_pid_);
    }

    void setTarget(const Command& command, bool fromVision = false)
    {
        lastcommand_ = command;
        if (command.isClearedVisionData)
        {
            held_yaw_rad_.reset();
            held_eclaw_meter_.reset();
            held_evp_meter_.reset();
        }
        else
        {
            if (command.isClearedOnlyYAW) held_yaw_rad_.reset();
            if (command.isClearedOnlyEClaw) held_eclaw_meter_.reset();
            if (fromVision)
            {
                if (!command.isClearedOnlyYAW)  held_yaw_rad_ = command.yaw_rad;
                if (!command.isClearedOnlyEClaw) held_eclaw_meter_ = command.EClaw_meter;
                held_evp_meter_ = command.EVP_meter;
            }
            else
            {
                lastcommand_.yaw_rad =held_yaw_rad_.value_or(command.yaw_rad);
                lastcommand_.EClaw_meter = held_eclaw_meter_.value_or(command.EClaw_meter);
                lastcommand_.EVP_meter = held_evp_meter_.value_or(command.EVP_meter);
            }
        }
        holdNonTrackingAxes();
        EClaw_.setAxisPos({lastcommand_.EClaw_meter},lastcommand_.Common_T_s);
        isAxesFinished_ = false;
    }

    void holdNonTrackingAxes()
    {
        DD_pantilt_.setAxisPos({lastcommand_.pitch_rad, lastcommand_.yaw_rad}, lastcommand_.Common_T_s);
        DL_.setAxisPos({lastcommand_.DL_meter}, lastcommand_.Common_T_s);
        arm_skyandballs_axes_.setAxisPos({lastcommand_.EVP_meter, lastcommand_.ML_meter, lastcommand_.Claw_meter}, lastcommand_.Common_T_s);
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
        const Color detected = visiondata_armskyandball.color;
        if (currentcolor_ != detected) clearVisionData();
        currentcolor_ = detected;
        if(visiondata_armskyandball.yaw_rad.has_value() || visiondata_armskyandball.measure_persent.has_value())
            {
                last_visiondata_armskyandball_ = visiondata_armskyandball_;
                visiondata_armskyandball_ = visiondata_armskyandball;
                trackHasMeasurement_ |= visiondata_armskyandball.measure_persent.has_value();
                return true;
            }
        clearVisionData();
        return false;
    }

    void processVisionDataFirst()
    {
        Camera::Frame vision{};
        taskENTER_CRITICAL();
        bool updated = camera_.getMessage(vision);
        taskEXIT_CRITICAL();
        if(!updated) return;
        VPVisionRxCount++;
        for (unsigned i = 0; i < 2; ++i)
        {
            const auto& slot = vision.slots[i];
            VPVisionValue_[i][0] = slot.area;
            VPVisionValue_[i][1] = slot.angle;
            VPVisionValue_[i][2] = slot.center;
            VPVisionValid_[i][0] = slot.valid1;
            VPVisionValid_[i][1] = slot.valid2;
            VPVisionValid_[i][2] = slot.valid3;
        }

        const Camera::Data blue = vision.slots[0];
        const Camera::Data red = vision.slots[1];
        const bool has_blue = blue.valid1 && blue.area >= tolerance_persent_ && blue.area <= 1.0f;
        const bool has_red = red.valid1 && red.area >= tolerance_persent_ && red.area <= 1.0f;

        VisionData_ArmSkyandBall frame{};
        if (has_blue && (!has_red || blue.area > red.area))
            frame.color = Color::BLUE;
        else if (has_red && (!has_blue || red.area > blue.area))
            frame.color = Color::RED;
        else
            frame.color = Color::NONE;

        detected_ = frame.color;
        if (frame.color != Color::NONE)
        {
            const auto& selected = frame.color == Color::BLUE ? blue : red;
            if (selected.valid2)
            {
                float yaw = selected.angle * kDegToRad;
                const auto& previous = visiondata_armskyandball_.yaw_rad;
                const float limit = 45.0f * kDegToRad;
                if (frame.color == visiondata_armskyandball_.color && previous &&
                    fabsf(fabsf(*previous) - limit) <= tolerance_45degere &&
                    fabsf(fabsf(yaw) - limit) <= tolerance_45degere)
                    yaw = copysignf(yaw, *previous);
                frame.yaw_rad = yaw;
            }
            if (selected.valid3)
                frame.measure_persent = selected.center;
        }
        getVisionData(frame);
    }

    bool processVisionData(Command& next_command, VisionMode mode)
    {
        
        if(currentcolor_ != Color::NONE && (Sign_ == ActionSign::TEST ||  (currentcolor_ == teamcolor_ && Sign_ == ActionSign::GRAB_SKYBLOCK)))
        {
            if(mode == VisionMode::SCAN &&
                    visiondata_armskyandball_.yaw_rad.has_value() &&
                    visiondata_armskyandball_.measure_persent.has_value() &&
                    fabsf(*visiondata_armskyandball_.measure_persent - SkyBlockdetected_persent) <= tolerance_persent_)
            {
                stop();
                EClaw_.UpdateAxisData();
                arm_skyandballs_axes_.UpdateAxisData();
                next_command.yaw_rad = *visiondata_armskyandball_.yaw_rad;
                if (!next_command.isClearedOnlyEClaw) next_command.EClaw_meter = EClaw_.getAxisPos()[0];
                next_command.EVP_meter = EClaw_.getAxisPos()[0] + 0.1f;
                noSkyBlockDetectedDuringScan_ = false;
                return true;
            }
            else if(mode == VisionMode::TRACK &&
                    (visiondata_armskyandball_.measure_persent.has_value() &&
                    fabsf(*visiondata_armskyandball_.measure_persent - SkyBlockCenter_persent) <= tolerance_persent_ &&
                    visiondata_armskyandball_.yaw_rad.has_value()) &&
                    (last_visiondata_armskyandball_.measure_persent.has_value() &&
                    fabsf(*last_visiondata_armskyandball_.measure_persent - SkyBlockCenter_persent) <= tolerance_persent_))
            {
                stop();
                EClaw_.UpdateAxisData();
                arm_skyandballs_axes_.UpdateAxisData();
                next_command.yaw_rad = -*visiondata_armskyandball_.yaw_rad;
                next_command.EVP_meter = EClaw_.getAxisPos()[0] - 0.10f;
                if (!next_command.isClearedOnlyEClaw) next_command.EClaw_meter = EClaw_.getAxisPos()[0] - 0.18f;

                return true;
            }
        }
        else if(currentcolor_ != teamcolor_ && currentcolor_ != Color::NONE && (Sign_ == ActionSign::FLIP_SKYBLOCK || Sign_ == ActionSign::GRAB_SKYBLOCK))
        {
            if(mode == VisionMode::SCAN &&
                    visiondata_armskyandball_.yaw_rad.has_value() &&
                    visiondata_armskyandball_.measure_persent.has_value() &&
                    fabsf(*visiondata_armskyandball_.measure_persent - SkyBlockdetected_persent) <= tolerance_persent_)
            {
                stop();
                EClaw_.UpdateAxisData();
                arm_skyandballs_axes_.UpdateAxisData();
                next_command.yaw_rad = *visiondata_armskyandball_.yaw_rad;
                if (!next_command.isClearedOnlyEClaw) next_command.EClaw_meter = EClaw_.getAxisPos()[0];
                next_command.EVP_meter = EClaw_.getAxisPos()[0] + 0.1f;
                noSkyBlockDetectedDuringScan_ = false;
                return true;
            }
            else if(mode == VisionMode::TRACK &&
                    (visiondata_armskyandball_.measure_persent.has_value() &&
                    fabsf(*visiondata_armskyandball_.measure_persent - SkyBlockCenter_persent) <= tolerance_persent_ &&
                    visiondata_armskyandball_.yaw_rad.has_value()) &&
                    (last_visiondata_armskyandball_.measure_persent.has_value() &&
                    fabsf(*last_visiondata_armskyandball_.measure_persent - SkyBlockCenter_persent) <= tolerance_persent_))
            {
                stop();
                EClaw_.UpdateAxisData();
                arm_skyandballs_axes_.UpdateAxisData();
                next_command.yaw_rad = -*visiondata_armskyandball_.yaw_rad;
                next_command.EVP_meter = EClaw_.getAxisPos()[0] - 0.10f;
                if (!next_command.isClearedOnlyEClaw) next_command.EClaw_meter = EClaw_.getAxisPos()[0] - 0.18f;
                
                return true;
            }
        }
        return false;
    }

    void clearVisionData()
    {
        visiondata_armskyandball_.color = Color::NONE;
        visiondata_armskyandball_.yaw_rad.reset();
        visiondata_armskyandball_.measure_persent.reset();
        last_visiondata_armskyandball_.color = Color::NONE;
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

    void Tracking(float Limit_meter)
    {
        EClaw_.UpdateAxisData();

        const float current_pos = EClaw_.getAxisPos()[0];
        float tracking_speed = 0.0f;
        if (!visiondata_armskyandball_.measure_persent.has_value())
        {
            if (!trackHasMeasurement_) tracking_speed = 0.15f;
        }
        else
        {
            const float measure =  *visiondata_armskyandball_.measure_persent;
            if (measure <= tolerance_persent_) tracking_speed = 0.15f;
            else
            {
                tracking_speed = PID_Calculate(
                    &tracking_pid_,
                    measure,
                    SkyBlockCenter_persent);
            }
        }
        if (current_pos >= Limit_meter && tracking_speed > 0.0f) tracking_speed = 0.0f;
        if (current_pos <= 0.0f && tracking_speed < 0.0f) tracking_speed = 0.0f;
        EClaw_.setAxisSpeed({tracking_speed});
    }

    template <std::size_t N>
    void actionchaint_translator(std::array<Command, N>& commands)
    {
        if(N == 0) return;

        switch (chain_state_){
            case State::IDLE:
                    isHandlecommit_ = false;
                    clearVisionData();
                    trackHasMeasurement_ = false;
                    currentcolor_ = Color::NONE;
                    ScanCounter_ = 0;
                    noSkyBlockDetectedDuringScan_ = false;
                    isScanReachLimit = false;
                    stop();
                    isStopped_ = false;
                    commands_ = commands.data();
                    commandCount_ = N;
                    stepIndex_ = 0;
                    stepAxesStartTick_ = xTaskGetTickCount();
                    stepSuctionStartTick_ = 0;

                    if (ChangeChainVisionProtect_ &&
                        Sign_ == ActionSign::GRAB_SKYBLOCK_1 &&
                        next_step.has_value())
                    {
                        setTarget(*next_step, true);
                    }
                    else
                    {
                        setTarget(commands[stepIndex_]);
                    }

                    ChangeChainVisionProtect_ = false;
                    next_step.reset();

                    isTimeout_ = false;
                    isAxesFinished_ = false;
                    chain_state_ = State::RUNNING;
                    break;
            case State::RUNNING: {
                const bool flip_same_color = Sign_ == ActionSign::FLIP_SKYBLOCK && currentcolor_ == teamcolor_;
                const bool grab_other_color = Sign_ == ActionSign::GRAB_SKYBLOCK && currentcolor_ != Color::NONE && teamcolor_ != Color::NONE && currentcolor_ != teamcolor_;
                if (!next_step.has_value() && stepIndex_ < commandCount_ &&
                    commands[stepIndex_].visionmode != VisionMode::NONE &&
                    currentcolor_ != Color::NONE && teamcolor_ != Color::NONE && (flip_same_color || grab_other_color)) {
                    if(grab_other_color)
                    {
                        Command next = grab_skyblock_chain_1[0];
                        if (processVisionData(next, commands[stepIndex_].visionmode))
                        {
                            next_step = next;
                            ChangeChainVisionProtect_ = true;
                            Sign_ = ActionSign::GRAB_SKYBLOCK_1;
                            chain_state_ = State::IDLE;
                            break;
                        }
                    }
                    else 
                    {
                        Sign_ = ActionSign::RESET;
                        chain_state_ = State::IDLE;
                        break;
                    }
                }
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
                    if (!next_step.has_value() && !grab_other_color)
                    {
                        Command next = commands[stepIndex_ + 1];
                        if (processVisionData(next, commands[stepIndex_].visionmode))
                            next_step = next;
                    }

                    if (next_step.has_value())
                    {
                        if (next_step->isHandleContorled)
                        {
                            if (!isHandlecommit_)
                            {
                                stop();
                                break;
                            }
                            isHandlecommit_ = false;
                        }

                        ++stepIndex_;
                        stepSuctionStartTick_ = 0;
                        stepAxesStartTick_ = xTaskGetTickCount();
                        isStopped_ = false;
                        clearVisionData();
                        setTarget(*next_step, true);
                        next_step.reset();
                        break;
                    }
                    holdNonTrackingAxes();
                    if(commands[stepIndex_].visionmode == VisionMode::SCAN) scanning(commands[stepIndex_].EClaw_meter, 0.03f, 0.005f);
                    else if(commands[stepIndex_].visionmode == VisionMode::TRACK) Tracking(commands[stepIndex_].EClaw_meter);
                }    
                else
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
                    if (stepIndex_ + 1 < commandCount_ && commands[stepIndex_ + 1].isHandleContorled)
                    {
                        if (!isHandlecommit_) break;
                        isHandlecommit_ = false;
                    }

                    ++stepIndex_;
                    stepSuctionStartTick_ = 0;

                    if (stepIndex_ >= commandCount_)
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
                    Sign_ = ActionSign::NONE;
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

    void dispatchAction(ActionSign sign)
    {
        const bool HOME = DD_pantilt_.AutoHome_complete && DL_.AutoHome_complete && arm_skyandballs_axes_.AutoHome_complete && EClaw_.AutoHome_complete;
        if(HOME)
        {
            const bool isChanged = sign != lastSign_;
            lastSign_ =  sign;
            if(isChanged && sign != ActionSign::NONE&& (chain_state_ != State::RUNNING || sign == ActionSign::RESET))
            {
                Sign_ = sign;
                isStopped_ = false;
                chain_state_ = State::IDLE;
            }
            
            switch(Sign_)
            {
                case ActionSign::NONE:
                    actionchaint_translator(reset_chain_);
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
                case ActionSign::RESET:
                    actionchaint_translator(reset_chain_);
                    break;
                case ActionSign::GRAB_SKYBLOCK_1:
                    actionchaint_translator(grab_skyblock_chain_1);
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
            HAL_GPIO_WritePin(GPIOG,GPIO_PIN_5,GPIO_PIN_SET);
            break;
        
        case Suction::OFF:
            HAL_GPIO_WritePin(GPIOG,GPIO_PIN_5,GPIO_PIN_RESET);
            break;
        default:
            break;
        }

    }

    void setTeamColor(Color teamcolor)
    {
        teamcolor_ = teamcolor;
    }
    bool noVisionDetectedafterScan()
    {
        return noSkyBlockDetectedDuringScan_;
    } 
    void setHandleCommit(bool isHandlecommit)
    {
        isHandlecommit_ = isHandlecommit;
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

    std::array<Command, 1> reset_chain_{
        Command{.Common_T_s = 3.0f}
    };

    
    std::array<Command, 8> grab_ball_chain{
        Command{.DL_meter = 0.30f, .EClaw_meter = 0.412f, .Claw_meter = 0.025f, .Common_T_s = 1.8f},
        Command{.DL_meter = 0.30f, .EClaw_meter = 0.412f, .Claw_meter = 0.025f, .Common_T_s = 1.5f},
        Command{.DL_meter = 0.30f, .EClaw_meter = 0.0f, .Claw_meter = 0.025f, .Common_T_s = 1.5f,},
        Command{.DL_meter = 0.555f, .EClaw_meter = 0.412f, .Claw_meter = 0.025f, .Common_T_s = 1.8f, .isHandleContorled = true},
        Command{.DL_meter = 0.555f, .EClaw_meter = 0.412f, .Claw_meter = 0.045f, .Common_T_s = 1.0f, .suction_s = 0.5f, .isHandleContorled = true},
        Command{.DL_meter = 0.705f, .EClaw_meter = 0.412f, .Claw_meter = 0.0f, .Common_T_s = 0.5f},
        Command{.DL_meter = 0.705f, .EClaw_meter = 0.0f, .Claw_meter = 0.0f, .Common_T_s = 1.0f},
        Command{.DL_meter = 0.0f, .EClaw_meter = 0.0f, .Claw_meter = 0.0f, .Common_T_s = 1.5f}
    };
    std::array<Command, 9> grab_skyblock_chain{
        Command{.DL_meter = 0.025f, .Common_T_s = 1.0f, .Timeout_s = 26.0f},
        Command{.DL_meter = 0.025f, .EClaw_meter = 0.412f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .visionmode = VisionMode::TRACK},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.025f, .Common_T_s = 2.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 2.0f, .suction_s = 0.5f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.53f, .Common_T_s = 3.0f, .suction = Suction::ON,  .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .EVP_meter = 0.3f, .Common_T_s = 3.0f, .suction = Suction::ON, .isHandleContorled = true},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .EVP_meter = 0.3f, .Common_T_s = 1.0f, .suction_s = 0.5f, .suction = Suction::OFF, .isHandleContorled = true},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Common_T_s = 2.0f,},
        Command{.Common_T_s = 1.0f,}
    };
    std::array<Command, 5> vision_test_chain_{
        Command{.DL_meter = 0.01f, .Common_T_s = 3.0f, .Timeout_s = 26.0f},
        Command{.DL_meter = 0.01f, .EClaw_meter = 0.38f, .Claw_meter = 0.043f, .Common_T_s = 13.0f, .visionmode = VisionMode::TRACK},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f,.DL_meter = 0.01f, .Common_T_s = 2.0f , .Timeout_s = 20.0f,.suction_s = 10.0f, .suction = Suction::ON},
        Command{.Claw_meter = 0.020f, .suction = Suction::OFF,},
        Command{.ML_meter = 0.040f, .Claw_meter = 0.020f,.suction = Suction::OFF,},
    };
    std::array<Command,14> flip_skyblock_chain{
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.010f, .Common_T_s = 3.0f},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.730f, .EVP_meter = 0.1f, .EClaw_meter = 0.3f, .Common_T_s = 10.0f, .Timeout_s = 12.0f, .visionmode = VisionMode::TRACK},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.725f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        // Command{.pitch_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.715f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .suction_s = 2.0f, .suction = Suction::ON},
        // Command{.pitch_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.715f, .EVP_meter = 0.3f, .EClaw_meter = 0.1f, .Claw_meter = 0.020f, .suction = Suction::OFF},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .ML_meter = 0.040f, .EVP_meter = 0.0f, .EClaw_meter = 0.3f, .Claw_meter = 0.020f, .suction = Suction::OFF},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .ML_meter = 0.0f, .EClaw_meter = 0.3f, .Claw_meter = 0.043f, .suction = Suction::OFF},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.715f, .ML_meter = 0.0f, .EClaw_meter = 0.0f, .Claw_meter = 0.043f, .suction = Suction::OFF},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.030f, .ML_meter = 0.0f, .EClaw_meter = 0.0f, .Claw_meter = 0.020f, .suction = Suction::OFF},
        Command{.DL_meter = 0.073f, .Common_T_s = 1.5f, .Timeout_s = 26.0f},
        Command{.DL_meter = 0.073f, .EClaw_meter = 0.412f, .Claw_meter = 0.043f, .Common_T_s = 3.0f, .visionmode = VisionMode::TRACK,.isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.73f, .Common_T_s = 2.0f, .Timeout_s = 20.0f,.suction_s = 1.0f, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.73f, .Common_T_s = 2.0f, .Timeout_s = 20.0f,.suction_s = 1.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.73f, .Claw_meter = 0.043f, .Common_T_s = 2.0f, .Timeout_s = 20.0f,.suction_s = 2.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.69f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.043f, .Common_T_s = 2.0f, .suction_s = 1.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.69f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.017f, .Common_T_s = 2.0f,.suction_s = 1.0f, .suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.69f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.suction_s = 1.0f, .suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.69f, .ML_meter = 0.044f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.69f, .ML_meter = 0.044f, .EVP_meter = 0.0f, .EClaw_meter = 0.40f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.69f,.ML_meter = 0.0f,  .EClaw_meter = 0.40f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.53f,  .EClaw_meter = 0.24f, .Claw_meter = 0.043f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.53f,  .EClaw_meter = 0.0f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.0f,  .EClaw_meter = 0.0f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
    };

    std::array<Command, 13> grab_skyblock_chain_1   //翻对方面朝上的在地上的天空块
    {
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.026f, .Common_T_s = 2.0f, .Timeout_s = 20.0f,.suction_s = 1.0f, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 2.0f, .Timeout_s = 20.0f,.suction_s = 0.5f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 2.0f, .Timeout_s = 20.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.043f, .Common_T_s = 2.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.017f, .Common_T_s = 2.0f,.suction_s = 0.5f, .suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.008f, .Common_T_s = 2.0f, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .ML_meter = 0.044f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .ML_meter = 0.044f, .EVP_meter = 0.0f, .EClaw_meter = 0.05f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f,.ML_meter = 0.0f,  .EClaw_meter = 0.40f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false, .isHandleContorled = true},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f,  .EClaw_meter = 0.4f, .Claw_meter = 0.043f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false, .isHandleContorled = true},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f,  .EClaw_meter = 0.0f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.0f,  .EClaw_meter = 0.0f, .Claw_meter = 0.00f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
    };

    std::array<Command, 12> flip_skyblock_chain_1{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.026f, .Common_T_s = 2.0f, .Timeout_s = 20.0f,.suction_s = 1.0f, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 2.0f, .Timeout_s = 20.0f,.suction_s = 1.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 2.0f, .Timeout_s = 20.0f,.suction_s = 2.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.043f, .Common_T_s = 2.0f, .suction_s = 1.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.017f, .Common_T_s = 2.0f,.suction_s = 1.0f, .suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.suction_s = 1.0f, .suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .ML_meter = 0.044f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .ML_meter = 0.044f, .EVP_meter = 0.0f, .EClaw_meter = 0.24f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.53f,.ML_meter = 0.0f,  .EClaw_meter = 0.40f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false,},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.53f,  .EClaw_meter = 0.4f, .Claw_meter = 0.043f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false, .isHandleContorled = true},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.53f,  .EClaw_meter = 0.0f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.0f,  .EClaw_meter = 0.0f, .Claw_meter = 0.00f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
    };

    /*视觉接进来的信号*/
    VisionData_ArmSkyandBall visiondata_armskyandball_{};
    VisionData_ArmSkyandBall last_visiondata_armskyandball_{};
    bool trackHasMeasurement_ = false;
    uint32_t ScanCounter_ = 0;
    bool isScanReachLimit = false;
    bool noSkyBlockDetectedDuringScan_ =false;
    
    PID_t tracking_pid_{.Kp = 1.8, .Ki = 0.6f, .Kd = 0.0f, .MaxOut = 0.15};

    Color currentcolor_ = Color::NONE;
    Color teamcolor_ = Color::BLUE;

    std::optional<float> held_yaw_rad_;
    std::optional<float> held_eclaw_meter_;
    std::optional<float> held_evp_meter_;

    Camera& camera_;
    Color detected_ = Color::NONE;
    float VPVisionValue_[2][3]{};
    bool VPVisionValid_[2][3]{}; 

    /*手动控制部分可关闭*/
    bool isHandlecommit_ = false;
    std::optional<Command> next_step;
    bool ChangeChainVisionProtect_ = false;
    uint32_t VPVisionRxCount = 0;
};
