// #pragma once

// #include "DDPanTilt_solution.hpp"
// #include "Axis.hpp"
// #include "pid_controller.hpp"
// #include "stm32h7xx_hal_gpio.h"
// #include "tool.hpp"
// #include "uart_struct.hpp"

// #include "FreeRTOS.h"
// #include "task.h"

// #include <array>
// #include <cmath>
// #include <cstddef>
// #include <cstdint>
// #include <math.h>
// #include <optional>

// inline static float tolerance_persent_ = 0.05f;
// inline static float SkyBlockCenter_GRAP_persent = 0.85f;
// inline static float SkyBlockCenter_FLIP_persent = 0.90f;
// inline static float SkyBlockdetected_persent = 0.20f;
// inline static float tolerance_45degere = 0.001f;
// class Arm_SkyandBall
// {
// public:
//     Arm_SkyandBall(DD_PanTilt& DD_pantilt,GeneralAxis<1,2> &DL, GeneralAxis<1,1>& EClaw,GeneralAxis<1, 1>&Claw, GeneralAxis<2,3>& arm_skyandballs_axes, Camera& camera)
//     : DD_pantilt_(DD_pantilt), DL_(DL), EClaw_(EClaw), Claw_(Claw),arm_skyandballs_axes_(arm_skyandballs_axes),camera_(camera){}
//     enum class ActionSign : uint8_t {NONE = 0, GRAB_SKYBLOCK_OURSELVES = 1, GRAB_BALL = 2, FLIP_SKYBLOCK_OPPEONENT = 3, TEST = 4, RESET = 5, GRAB_SKYBLOCK_OPPEONENT = 6, FLIP_SKYBLOCK_OURSELVES = 7, GRAB_SKYBLOCK_BOTH = 8, STORE_SKYBLOCKS = 9};
//     enum Axis_Index : uint8_t {kEVP = 0, kML = 1, kAxisCount = 2};
//     enum class State : uint8_t {IDLE, RUNNING, FINISHED, TIMEOUT};
//     enum class Suction : uint8_t {ON, OFF};
//     enum class VisionMode : uint8_t {NONE, SCAN, TRACK};
//     enum class Color : uint8_t {NONE = 0, RED = 1, BLUE = 2, BOTH = 3};
//     enum class ClawMode : uint8_t {POSITION = 0, MIT = 1};

//     struct Command
//     {
//         float pitch_rad = M_PI;
//         float yaw_rad = 0.0f;
//         float DL_meter = 0.0f;
//         float ML_meter = 0.0f;
//         float EVP_meter = 0.0f;
//         float EClaw_meter = 0.0f;
//         float Claw_meter = 0.0f;
//         float Common_T_s = 1.0f;
//         float Timeout_s = 3000.0f;
//         float suction_s = 0.0f;
//         Suction suction = Suction::OFF;
//         VisionMode visionmode = VisionMode::NONE;
//         bool isClearedVisionData = true;
//         bool isClearedOnlyYAW = true; 
//         bool isClearedOnlyEClaw = false;
//         bool isHandleContorled = false;
//     };
    
//     struct VisionData_ArmSkyandBall
//     {
//         Color color = Color::NONE;
//         std::optional<float> yaw_rad;
//         std::optional<float> measure_persent;
//     };

//     struct Store
//     {
//         std::optional<Color> topsurface_claw_color;
//         std::optional<Color> topsurface_ddpt_color;
//         uint8_t count = 0;
//     };

//     void init()
//     {
//         PID_Init(&tracking_pid_);
//     }

//     void setTarget(const Command& command, bool fromVision = false)
//     {
//         lastcommand_ = command;
//         if (command.isClearedVisionData)
//         {
//             held_yaw_rad_.reset();
//             held_eclaw_meter_.reset();
//             held_evp_meter_.reset();
//         }
//         else
//         {
//             if (command.isClearedOnlyYAW) held_yaw_rad_.reset();
//             if (command.isClearedOnlyEClaw) held_eclaw_meter_.reset();
//             if (fromVision)
//             {
//                 if (!command.isClearedOnlyYAW)  held_yaw_rad_ = command.yaw_rad;
//                 if (!command.isClearedOnlyEClaw) held_eclaw_meter_ = command.EClaw_meter;
//                 held_evp_meter_ = command.EVP_meter;
//             }
//             else
//             {
//                 lastcommand_.yaw_rad =held_yaw_rad_.value_or(command.yaw_rad);
//                 lastcommand_.EClaw_meter = held_eclaw_meter_.value_or(command.EClaw_meter);
//                 lastcommand_.EVP_meter = held_evp_meter_.value_or(command.EVP_meter);
//             }
//         }
//         holdNonTrackingAxes();
//         EClaw_.setAxisPos({lastcommand_.EClaw_meter},lastcommand_.Common_T_s);
//         isAxesFinished_ = false;
//     }

//     void holdNonTrackingAxes()
//     {
//         DD_pantilt_.setAxisPos({lastcommand_.pitch_rad, lastcommand_.yaw_rad}, lastcommand_.Common_T_s);
//         DL_.setAxisPos({lastcommand_.DL_meter}, lastcommand_.Common_T_s);
//         claw_mit_.pos = lastcommand_.Claw_meter;
//         if(lastcommand_.Claw_meter < Claw_.getAxisPos()[0]) claw_mit_.torque = -8.0f;
//         Claw_.setAxisMit({claw_mit_});
//         claw_isfinished_ = fabsf(Claw_.getAxisPos()[0] - claw_mit_.pos) < 0.005f && fabsf(Claw_.getAxisSpeed()[0]) < 0.05f;
//         arm_skyandballs_axes_.setAxisPos({lastcommand_.EVP_meter, lastcommand_.ML_meter}, lastcommand_.Common_T_s);
//     }

//     bool isAxesFinish()
//     {
//         isAxesFinished_ = (DD_pantilt_.isFinish() && DL_.optimizer_.Getfinish() && EClaw_.optimizer_.Getfinish() &&claw_isfinished_ && arm_skyandballs_axes_.optimizer_.Getfinish());
//         return isAxesFinished_;
//     }

//     void stop()
//     {     
//         if(!isStopped_)
//         {
//             DD_pantilt_.UpdateAxisData();
//             DL_.UpdateAxisData();
//             EClaw_.UpdateAxisData();
//             arm_skyandballs_axes_.UpdateAxisData();

//             const std::array<float,2> VP_pos = DD_pantilt_.getAxisPos();
//             Claw_.UpdateAxisData();
//             const std::array<float,2> axes_pos = arm_skyandballs_axes_.getAxisPos();
//             const std::array<float,1> EClaw_pos = EClaw_.getAxisPos();
//             stopCommand_ = {0.0};
//             stopCommand_.pitch_rad = VP_pos[0];
//             stopCommand_.yaw_rad = VP_pos[1];
//             stopCommand_.EVP_meter = axes_pos[kEVP];
//             stopCommand_.EClaw_meter = EClaw_pos[0];
//             stopCommand_.DL_meter = DL_.getAxisPos()[0];
//             stopCommand_.ML_meter = axes_pos[kML];
//             stopCommand_.Claw_meter = Claw_.getAxisPos()[0];
//             isStopped_ = true;
//         }
//         setTarget(stopCommand_);
//     }

//     bool getVisionData(VisionData_ArmSkyandBall visiondata_armskyandball)
//     {
//         const Color detected = visiondata_armskyandball.color;
//         if (currentcolor_ != detected) clearVisionData();
//         currentcolor_ = detected;
//         if(visiondata_armskyandball.yaw_rad.has_value() || visiondata_armskyandball.measure_persent.has_value())
//             {
//                 last_visiondata_armskyandball_ = visiondata_armskyandball_;
//                 visiondata_armskyandball_ = visiondata_armskyandball;
//                 trackHasMeasurement_ |= visiondata_armskyandball.measure_persent.has_value();
//                 return true;
//             }
//         clearVisionData();
//         return false;
//     }

//     void processVisionDataFirst()
//     {
//         Camera::Frame vision{};
//         taskENTER_CRITICAL();
//         bool updated = camera_.getMessage(vision);
//         taskEXIT_CRITICAL();
//         if(!updated) return;
//         VPVisionRxCount++;
//         for (unsigned i = 0; i < 2; ++i)
//         {
//             const auto& slot = vision.slots[i];
//             VPVisionValue_[i][0] = slot.area;
//             VPVisionValue_[i][1] = slot.angle;
//             VPVisionValue_[i][2] = slot.center;
//             VPVisionValid_[i][0] = slot.valid1;
//             VPVisionValid_[i][1] = slot.valid2;
//             VPVisionValid_[i][2] = slot.valid3;
//         }

//         const Camera::Data blue = vision.slots[0];
//         const Camera::Data red = vision.slots[1];
//         const bool has_blue = blue.valid1 && blue.area >= tolerance_persent_ && blue.area <= 1.0f;
//         const bool has_red = red.valid1 && red.area >= tolerance_persent_ && red.area <= 1.0f;

//         VisionData_ArmSkyandBall frame{};
//         if (has_blue && !has_red)
//             frame.color = Color::BLUE;
//         else if (has_red && !has_blue)
//             frame.color = Color::RED;
//         else if (has_red && has_blue)
//             frame.color = Color::BOTH;
//         else
//             frame.color = Color::NONE;

//         detected_ = frame.color;
//         if (frame.color != Color::NONE)
//         {
//             const auto& selected = frame.color == Color::BLUE ? blue : red;
//             if (selected.valid2)
//             {
//                 float yaw = selected.angle * kDegToRad;
//                 const auto& previous = visiondata_armskyandball_.yaw_rad;
//                 const float limit = 45.0f * kDegToRad;
//                 if (frame.color == visiondata_armskyandball_.color && previous &&
//                     fabsf(fabsf(*previous) - limit) <= tolerance_45degere &&
//                     fabsf(fabsf(yaw) - limit) <= tolerance_45degere)
//                     yaw = copysignf(yaw, *previous);
//                 frame.yaw_rad = yaw;
//             }
//             if (selected.valid3)
//                 frame.measure_persent = selected.center;
//         }
//         getVisionData(frame);
//     }

//     bool processVisionData(Command& next_command, VisionMode mode)
//     {
//         const float center = Sign_ == ActionSign::FLIP_SKYBLOCK_OPPEONENT
//             ? SkyBlockCenter_FLIP_persent : SkyBlockCenter_GRAP_persent;
        
//         if(currentcolor_ != Color::NONE && (Sign_ == ActionSign::TEST ||
//             (Sign_ == ActionSign::GRAB_SKYBLOCK_BOTH && currentcolor_ == Color::BOTH) ||
//             (Sign_ == ActionSign::GRAB_SKYBLOCK_OURSELVES && (currentcolor_ == teamcolor_ || currentcolor_ == Color::BOTH))))
//         {
//             if(mode == VisionMode::SCAN &&
//                     visiondata_armskyandball_.yaw_rad.has_value() &&
//                     visiondata_armskyandball_.measure_persent.has_value() &&
//                     fabsf(*visiondata_armskyandball_.measure_persent - SkyBlockdetected_persent) <= tolerance_persent_)
//             {
//                 stop();
//                 EClaw_.UpdateAxisData();
//                 arm_skyandballs_axes_.UpdateAxisData();
//                 next_command.yaw_rad = *visiondata_armskyandball_.yaw_rad;
//                 if (!next_command.isClearedOnlyEClaw) next_command.EClaw_meter = EClaw_.getAxisPos()[0];
//                 next_command.EVP_meter = EClaw_.getAxisPos()[0] + 0.1f;
//                 noSkyBlockDetectedDuringScan_ = false;
//                 return true;
//             }
//             else if(mode == VisionMode::TRACK &&
//                     (visiondata_armskyandball_.measure_persent.has_value() &&
//                     fabsf(*visiondata_armskyandball_.measure_persent - center) <= tolerance_persent_ &&
//                     visiondata_armskyandball_.yaw_rad.has_value()) &&
//                     (last_visiondata_armskyandball_.measure_persent.has_value() &&
//                     fabsf(*last_visiondata_armskyandball_.measure_persent - center) <= tolerance_persent_))
//             {
//                 stop();
//                 EClaw_.UpdateAxisData();
//                 arm_skyandballs_axes_.UpdateAxisData();
//                 next_command.yaw_rad = -*visiondata_armskyandball_.yaw_rad;
//                 next_command.EVP_meter = EClaw_.getAxisPos()[0] - 0.10f;
//                 if (!next_command.isClearedOnlyEClaw) next_command.EClaw_meter = EClaw_.getAxisPos()[0] - 0.18f;

//                 return true;
//             }
//         }
//         else if(currentcolor_ != teamcolor_ && currentcolor_ != Color::NONE && (Sign_ == ActionSign::FLIP_SKYBLOCK_OPPEONENT || Sign_ == ActionSign::GRAB_SKYBLOCK_OURSELVES))
//         {
//             if(mode == VisionMode::SCAN &&
//                     visiondata_armskyandball_.yaw_rad.has_value() &&
//                     visiondata_armskyandball_.measure_persent.has_value() &&
//                     fabsf(*visiondata_armskyandball_.measure_persent - SkyBlockdetected_persent) <= tolerance_persent_)
//             {
//                 stop();
//                 EClaw_.UpdateAxisData();
//                 arm_skyandballs_axes_.UpdateAxisData();
//                 next_command.yaw_rad = *visiondata_armskyandball_.yaw_rad;
//                 if (!next_command.isClearedOnlyEClaw) next_command.EClaw_meter = EClaw_.getAxisPos()[0];
//                 next_command.EVP_meter = EClaw_.getAxisPos()[0] + 0.1f;
//                 noSkyBlockDetectedDuringScan_ = false;
//                 return true;
//             }
//             else if(mode == VisionMode::TRACK &&
//                     (visiondata_armskyandball_.measure_persent.has_value() &&
//                     fabsf(*visiondata_armskyandball_.measure_persent - center) <= tolerance_persent_ &&
//                     visiondata_armskyandball_.yaw_rad.has_value()) &&
//                     (last_visiondata_armskyandball_.measure_persent.has_value() &&
//                     fabsf(*last_visiondata_armskyandball_.measure_persent - center) <= tolerance_persent_))
//             {
//                 stop();
//                 EClaw_.UpdateAxisData();
//                 arm_skyandballs_axes_.UpdateAxisData();
//                 next_command.yaw_rad = -*visiondata_armskyandball_.yaw_rad;
//                 next_command.EVP_meter = EClaw_.getAxisPos()[0] - 0.10f;
//                 if (!next_command.isClearedOnlyEClaw) next_command.EClaw_meter = EClaw_.getAxisPos()[0] - 0.18f;
                
//                 return true;
//             }
//         }
//         return false;
//     }

//     void clearVisionData()
//     {
//         visiondata_armskyandball_.color = Color::NONE;
//         visiondata_armskyandball_.yaw_rad.reset();
//         visiondata_armskyandball_.measure_persent.reset();
//         last_visiondata_armskyandball_.color = Color::NONE;
//         last_visiondata_armskyandball_.yaw_rad.reset();
//         last_visiondata_armskyandball_.measure_persent.reset();
//     }

//     void scanning(float extend_meter_limit, float extend_speed,float pos_tolerance)
//     {
//         EClaw_.UpdateAxisData();
//         float current_pos_meter = EClaw_.getAxisPos()[0];
//         if(current_pos_meter >= extend_meter_limit)
//         {
//             isScanReachLimit = true;
//         }
//         if(isScanReachLimit && current_pos_meter <= pos_tolerance)
//         {
//             isScanReachLimit = false;
//             ScanCounter_ ++;
//         }
//         if(isScanReachLimit)  EClaw_.setAxisSpeed({-extend_speed});
//         else EClaw_.setAxisSpeed({extend_speed});
//         if(ScanCounter_) noSkyBlockDetectedDuringScan_ = true;
//     }

//     void Tracking(float Limit_meter)
//     {
//         EClaw_.UpdateAxisData();

//         const float current_pos = EClaw_.getAxisPos()[0];
//         float tracking_speed = 0.0f;
//         if (!visiondata_armskyandball_.measure_persent.has_value())
//         {
//             if (!trackHasMeasurement_) tracking_speed = 0.25f;
//         }
//         else
//         {
//             const float measure =  *visiondata_armskyandball_.measure_persent;
//             if (measure <= tolerance_persent_) tracking_speed = 0.15f;
//             else
//             {
//                 tracking_speed = PID_Calculate(
//                     &tracking_pid_,
//                     measure,
//                     Sign_ == ActionSign::FLIP_SKYBLOCK_OPPEONENT ? SkyBlockCenter_FLIP_persent : SkyBlockCenter_GRAP_persent);
//             }
//         }
//         if (current_pos >= Limit_meter && tracking_speed > 0.0f) tracking_speed = 0.0f;
//         if (current_pos <= 0.0f && tracking_speed < 0.0f) tracking_speed = 0.0f;
//         EClaw_.setAxisSpeed({tracking_speed});
//     }

//     template <std::size_t N>
//     void actionchaint_translator(std::array<Command, N>& commands)
//     {
//         if(N == 0) return;

//         switch (chain_state_){
//             case State::IDLE:
//                     isHandlecommit_ = false;
//                     clearVisionData();
//                     trackHasMeasurement_ = false;
//                     currentcolor_ = Color::NONE;
//                     ScanCounter_ = 0;
//                     noSkyBlockDetectedDuringScan_ = false;
//                     isScanReachLimit = false;
//                     stop();
//                     isStopped_ = false;
//                     commands_ = commands.data();
//                     commandCount_ = N;
//                     stepIndex_ = 0;
//                     stepAxesStartTick_ = xTaskGetTickCount();
//                     stepSuctionStartTick_ = 0;

//                     if (ChangeChainVisionProtect_ &&
//                         (Sign_ == ActionSign::GRAB_SKYBLOCK_OPPEONENT || Sign_ == ActionSign::GRAB_SKYBLOCK_BOTH) &&
//                         next_step.has_value())
//                     {
//                         setTarget(*next_step, true);
//                     }
//                     else
//                     {
//                         setTarget(commands[stepIndex_]);
//                     }

//                     ChangeChainVisionProtect_ = false;
//                     next_step.reset();

//                     isTimeout_ = false;
//                     isAxesFinished_ = false;
//                     chain_state_ = State::RUNNING;
//                     break;
//             case State::RUNNING: {
//                 const bool flip_same_color = Sign_ == ActionSign::FLIP_SKYBLOCK_OPPEONENT && currentcolor_ == teamcolor_;
//                 const bool grab_other_color = Sign_ == ActionSign::GRAB_SKYBLOCK_OURSELVES && currentcolor_ != Color::NONE && teamcolor_ != Color::NONE && currentcolor_ != teamcolor_;
//                 if (!next_step.has_value() && stepIndex_ < commandCount_ &&
//                     commands[stepIndex_].visionmode != VisionMode::NONE &&
//                     currentcolor_ != Color::NONE && teamcolor_ != Color::NONE && (flip_same_color || grab_other_color)) {
//                     if(grab_other_color)
//                     {
//                         const bool both = currentcolor_ == Color::BOTH;
//                         Command next = both ? grab_skyblock_chain_both_[0] : grab_skyblock_chain_opponent_[0];
//                         if (processVisionData(next, commands[stepIndex_].visionmode))
//                         {
//                             next_step = next;
//                             ChangeChainVisionProtect_ = true;
//                             Sign_ = both ? ActionSign::GRAB_SKYBLOCK_BOTH : ActionSign::GRAB_SKYBLOCK_OPPEONENT;
//                             chain_state_ = State::IDLE;
//                             break;
//                         }
//                     }
//                     else 
//                     {
//                         Sign_ = ActionSign::FLIP_SKYBLOCK_OURSELVES;
//                         chain_state_ = State::IDLE;
//                         break;
//                     }
//                 }
//                 if (stepIndex_ >= commandCount_) {
//                     chain_state_ = State::FINISHED;
//                     break;
//                 }

//                 if(commands[stepIndex_].visionmode != VisionMode::NONE)
//                 {
//                     if(stepIndex_ + 1 >= commandCount_)
//                     {
//                         chain_state_ = State::TIMEOUT;
//                         break;
//                     }
//                     if (!next_step.has_value() && !grab_other_color)
//                     {
//                         Command next = commands[stepIndex_ + 1];
//                         if (processVisionData(next, commands[stepIndex_].visionmode))
//                             next_step = next;
//                     }

//                     if (next_step.has_value())
//                     {
//                         if (next_step->isHandleContorled)
//                         {
//                             if (!isHandlecommit_)
//                             {
//                                 stop();
//                                 break;
//                             }
//                             isHandlecommit_ = false;
//                         }

//                         ++stepIndex_;
//                         stepSuctionStartTick_ = 0;
//                         stepAxesStartTick_ = xTaskGetTickCount();
//                         isStopped_ = false;
//                         clearVisionData();
//                         setTarget(*next_step, true);
//                         next_step.reset();
//                         break;
//                     }
//                     holdNonTrackingAxes();
//                     if(commands[stepIndex_].visionmode == VisionMode::SCAN) scanning(commands[stepIndex_].EClaw_meter, 0.03f, 0.005f);
//                     else if(commands[stepIndex_].visionmode == VisionMode::TRACK) Tracking(commands[stepIndex_].EClaw_meter);
//                 }    
//                 else
//                 {
//                     setTarget(lastcommand_);
//                 }

//                 if (isAxesFinish() && commands[stepIndex_].visionmode == VisionMode::NONE) {
//                     if(stepSuctionStartTick_ == 0)
//                     {
//                         setSuction(commands[stepIndex_].suction);
//                         stepSuctionStartTick_ = xTaskGetTickCount();
//                     }
//                 }

//                 else
//                 {
//                     const float elapsed_task_s = static_cast<float>(xTaskGetTickCount() - stepAxesStartTick_) * (static_cast<float>(portTICK_PERIOD_MS) / 1000.0f);
//                     chain_state_ = (elapsed_task_s >= commands[stepIndex_].Timeout_s) ? State::TIMEOUT : State::RUNNING;
//                     break;
//                 }
                
//                 const float elapsed_suction_s = static_cast<float>(xTaskGetTickCount() - stepSuctionStartTick_) * (static_cast<float>(portTICK_PERIOD_MS) / 1000.0f);
                
//                 if(elapsed_suction_s >= commands[stepIndex_].suction_s)
//                 {
//                     if (stepIndex_ + 1 < commandCount_ && commands[stepIndex_ + 1].isHandleContorled)
//                     {
//                         if (!isHandlecommit_) break;
//                         isHandlecommit_ = false;
//                     }

//                     ++stepIndex_;
//                     stepSuctionStartTick_ = 0;

//                     if (stepIndex_ >= commandCount_)
//                     {
//                         chain_state_ = State::FINISHED;
//                     }
//                     else
//                     {
//                         setTarget(commands[stepIndex_]);
//                         stepAxesStartTick_ = xTaskGetTickCount();
//                     }
//                 }
//                 break;
//             }
//             case State::FINISHED:
//                     setTarget(lastcommand_);
//                     Sign_ = ActionSign::NONE;
//                     break;
//             case State::TIMEOUT:
//                     stop();
//                     isTimeout_ = true;
//                     break;
//             default:
//                     stop();
//                     break;
//         }
//     }

//     State actionState() const { return chain_state_; }
//     uint32_t actionFrame() const
//     {
//         return commandCount_ == 0 ? 0U
//             : (stepIndex_ < commandCount_ ? stepIndex_ + 1U : commandCount_);
//     }

//     void dispatchAction(ActionSign sign)
//     {
//         const bool HOME = DD_pantilt_.AutoHome_complete && DL_.AutoHome_complete && Claw_.AutoHome_complete && arm_skyandballs_axes_.AutoHome_complete && EClaw_.AutoHome_complete;
//         if(HOME)
//         {
//             const bool isChanged = sign != lastSign_;
//             lastSign_ =  sign;
//             if(isChanged && sign != ActionSign::NONE&& (chain_state_ != State::RUNNING || sign == ActionSign::RESET))
//             {
//                 Sign_ = sign;
//                 isStopped_ = false;
//                 chain_state_ = State::IDLE;
//             }
            
//             switch(Sign_)
//             {
//                 case ActionSign::NONE:
//                     actionchaint_translator(reset_chain_);
//                     break;
//                 case ActionSign::GRAB_BALL:
//                     actionchaint_translator(grab_ball_chain);
//                     break;
//                 case ActionSign::GRAB_SKYBLOCK_OURSELVES:
//                     actionchaint_translator(grab_skyblock_chain_ourselves_);
//                     break;
//                 case ActionSign::FLIP_SKYBLOCK_OPPEONENT:
//                     actionchaint_translator(flip_skyblock_chain_opponent_);
//                     break;
//                 case ActionSign::TEST:
//                     actionchaint_translator(vision_test_chain_);
//                     break;
//                 case ActionSign::RESET:
//                     actionchaint_translator(reset_chain_);
//                     break;
//                 case ActionSign::GRAB_SKYBLOCK_OPPEONENT:
//                     actionchaint_translator(grab_skyblock_chain_opponent_);
//                     break;
//                 case ActionSign::FLIP_SKYBLOCK_OURSELVES:
//                     actionchaint_translator(flip_skyblock_chain_ourselves_);
//                     break;
//                 case ActionSign::GRAB_SKYBLOCK_BOTH:
//                     actionchaint_translator(grab_skyblock_chain_both_);
//                     break;
//                 case ActionSign::STORE_SKYBLOCKS:
//                     actionchaint_translator(status_skyblocks_chain_O_O_);
//                     break;
//             }
//         }
//         isLishton_ = HOME && chain_state_ == State::RUNNING &&
//                      (Sign_ == ActionSign::FLIP_SKYBLOCK_OPPEONENT ||
//                       Sign_ == ActionSign::FLIP_SKYBLOCK_OURSELVES) &&
//                      stepIndex_ < commandCount_ &&
//                      commands_[stepIndex_].visionmode == VisionMode::TRACK;
//         Light();
//         if (!HOME) {
//             setTarget(Command{});
//             return;
//         }
//     }

//     void setSuction(Suction suction)
//     {
//         suction_ = suction;
//         switch (suction_)
//         {
//         case Suction::ON:
//             HAL_GPIO_WritePin(GPIOG,GPIO_PIN_5,GPIO_PIN_SET);
//             break;
        
//         case Suction::OFF:
//             HAL_GPIO_WritePin(GPIOG,GPIO_PIN_5,GPIO_PIN_RESET);
//             break;
//         default:
//             break;
//         }

//     }

//     void setTeamColor(Color teamcolor)
//     {
//         teamcolor_ = teamcolor;
//     }
//     bool noVisionDetectedafterScan()
//     {
//         return noSkyBlockDetectedDuringScan_;
//     } 
//     void setHandleCommit(bool isHandlecommit)
//     {
//         isHandlecommit_ = isHandlecommit;
//     }
//     bool getClawFinish() const
//     {
//         return claw_isfinished_;
//     }
// private:
//     DD_PanTilt& DD_pantilt_;
//     GeneralAxis<1,2>& DL_;
//     GeneralAxis<1,1>& EClaw_;
//     AxisBase<1, 1>& Claw_;
//     bool claw_isfinished_ = false;
//     bool claw_mit_active_ = false;
//     MitParam claw_mit_{0.0f, 0.0f, 0.0f, 300.0f, 20.0f};

//     GeneralAxis<2, 3>& arm_skyandballs_axes_;
//     bool isAxesFinished_ = false;

//     bool isStopped_ = false;
//     Command stopCommand_ = {0.0f};

//     Command lastcommand_ = {0.0f};

//     Suction suction_ = Suction::OFF;

//     State chain_state_ = State::IDLE;
//     ActionSign lastSign_ = ActionSign::NONE;
//     ActionSign Sign_ = ActionSign::NONE;
//     uint8_t stepIndex_ = 0;
//     TickType_t stepAxesStartTick_ = 0;
//     TickType_t stepSuctionStartTick_ = 0;
//     bool isTimeout_ = false;
//     const Command* commands_ = nullptr;

//     uint8_t commandCount_ = 0;

//     /*单次操作*/
//     std::array<Command, 1> reset_chain_{
//         Command{.Common_T_s = 3.0f}
//     };
    
//     std::array<Command, 8> grab_ball_chain{
//         Command{.DL_meter = 0.30f, .EClaw_meter = 0.412f, .Claw_meter = 0.025f, .Common_T_s = 1.8f,},
//         Command{.DL_meter = 0.30f, .EClaw_meter = 0.412f, .Claw_meter = 0.025f, .Common_T_s = 1.5f,},
//         Command{.DL_meter = 0.30f, .EClaw_meter = 0.0f, .Claw_meter = 0.025f, .Common_T_s = 1.0f,},
//         Command{.DL_meter = 0.555f, .EClaw_meter = 0.412f, .Claw_meter = 0.025f, .Common_T_s = 1.0f, .isHandleContorled = true},
//         Command{.DL_meter = 0.555f, .EClaw_meter = 0.412f, .Claw_meter = 0.045f, .Common_T_s = 1.0f, .suction_s = 0.5f, .isHandleContorled = true},
//         Command{.DL_meter = 0.705f, .EClaw_meter = 0.412f, .Claw_meter = 0.0f, .Common_T_s = 0.5f},
//         Command{.DL_meter = 0.705f, .EClaw_meter = 0.0f, .Claw_meter = 0.0f, .Common_T_s = 1.0f},
//         Command{.DL_meter = 0.0f, .EClaw_meter = 0.0f, .Claw_meter = 0.0f, .Common_T_s = 1.5f}
//     };
//     std::array<Command, 10> grab_skyblock_chain_ourselves_{
//         Command{.DL_meter = 0.025f, .Common_T_s = 0.5f, .Timeout_s = 26.0f},
//         Command{.DL_meter = 0.025f, .EClaw_meter = 0.412f, .Claw_meter = 0.043f, .Common_T_s = 1.0f, .visionmode = VisionMode::TRACK},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.025f, .Common_T_s = 1.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 1.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.53f, .Common_T_s = 1.2f, .suction = Suction::ON,  .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .EVP_meter = 0.0f, .Common_T_s = 0.5f, .suction = Suction::ON, .isHandleContorled = true},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .EVP_meter = 0.3f, .Common_T_s = 0.8f, .suction = Suction::ON,},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .EVP_meter = 0.3f, .Common_T_s = 1.0f, .suction_s = 0.8f, .suction = Suction::OFF, .isHandleContorled = true},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Common_T_s = 1.0f,},
//         Command{.Common_T_s = 1.0f,}
//     };
//     std::array<Command, 5> vision_test_chain_{
//         Command{.DL_meter = 0.01f, .Common_T_s = 3.0f, .Timeout_s = 26.0f},
//         Command{.DL_meter = 0.01f, .EClaw_meter = 0.38f, .Claw_meter = 0.043f, .Common_T_s = 13.0f, .visionmode = VisionMode::TRACK},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f,.DL_meter = 0.01f, .Common_T_s = 2.0f , .Timeout_s = 20.0f,.suction_s = 10.0f, .suction = Suction::ON},
//         Command{.Claw_meter = 0.020f, .suction = Suction::OFF,},
//         Command{.ML_meter = 0.040f, .Claw_meter = 0.020f,.suction = Suction::OFF,},
//     };
//     std::array<Command,14> flip_skyblock_chain_opponent_{
//         Command{.DL_meter = 0.735f, .Common_T_s = 1.0f, .Timeout_s = 26.0f},
//         Command{.DL_meter = 0.735f, .EClaw_meter = 0.41f, .Claw_meter = 0.043f, .Common_T_s = 0.8f, .visionmode = VisionMode::TRACK,.isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Claw_meter = 0.043f, .Common_T_s = 1.0f, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.700f, .Claw_meter = 0.043f, .Common_T_s = 0.5f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Claw_meter = 0.043f, .Common_T_s = 0.5f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.725f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.043f, .Common_T_s = 0.5f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.725f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.017f, .Common_T_s = 0.5f,.suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.725f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.007f, .Common_T_s = 0.5f,.suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.725f, .ML_meter = 0.044f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.007f, .Common_T_s = 0.5f,.isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.725f, .ML_meter = 0.044f, .EVP_meter = 0.0f, .EClaw_meter = 0.15f, .Claw_meter = 0.007f, .Common_T_s = 1.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.460f,.ML_meter = 0.0f,  .EClaw_meter = 0.15f, .Claw_meter = 0.007f, .Common_T_s = 1.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.460f,  .EClaw_meter = 0.15f, .Claw_meter = 0.043f, .Common_T_s = 1.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.460f,  .EClaw_meter = 0.0f, .Claw_meter = 0.007f, .Common_T_s = 1.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.0f,  .EClaw_meter = 0.0f, .Claw_meter = 0.007f, .Common_T_s = 1.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
//     };

//     std::array<Command, 12> grab_skyblock_chain_opponent_   //翻对方面朝上的在地上的天空块
//     {
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.025f, .Common_T_s = 1.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 1.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 2.0f, .Timeout_s = 20.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.043f, .Common_T_s = 2.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.017f, .Common_T_s = 2.0f,.suction_s = 0.5f, .suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.008f, .Common_T_s = 2.0f, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .ML_meter = 0.044f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .ML_meter = 0.044f, .EVP_meter = 0.0f, .EClaw_meter = 0.05f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f,.ML_meter = 0.0f,  .EClaw_meter = 0.40f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false, .isHandleContorled = true},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f,  .EClaw_meter = 0.4f, .Claw_meter = 0.043f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false, .isHandleContorled = true},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f,  .EClaw_meter = 0.0f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.0f,  .EClaw_meter = 0.0f, .Claw_meter = 0.00f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
//     };
//     std::array<Command, 7> grab_skyblock_chain_both_{
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.025f, .Common_T_s = 1.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 1.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.1f, .EVP_meter = 0.00f, .EClaw_meter = 0.0f, .Common_T_s = 2.0f, .suction = Suction::ON, .isClearedVisionData = true, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = true},
//         Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.520f, .EVP_meter = 0.0f,  .Common_T_s = 1.0f, .suction = Suction::ON},
//         Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.520f, .EVP_meter = 0.20f,  .Common_T_s = 1.0f, .suction = Suction::OFF, .isHandleContorled = true},
//         Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.520f, .EVP_meter = 0.00f,  .Common_T_s = 1.0f},
//         Command{.Common_T_s = 1.0f}
//     };
//     std::array<Command, 20> status_skyblocks_chain_O_O_{
//         Command{.DL_meter = 0.025f, .Common_T_s = 0.5f, .Timeout_s = 26.0f},
//         Command{.DL_meter = 0.025f, .EClaw_meter = 0.412f, .Claw_meter = 0.043f, .Common_T_s = 1.0f, .visionmode = VisionMode::TRACK},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.025f, .Common_T_s = 1.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 1.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 2.0f, .Timeout_s = 20.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.043f, .Common_T_s = 2.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.017f, .Common_T_s = 2.0f,.suction_s = 0.5f, .suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.0f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.008f, .Common_T_s = 2.0f, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .ML_meter = 0.044f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
//         Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .ML_meter = 0.044f, .EVP_meter = 0.0f, .EClaw_meter = 0.05f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = true},

//     };
//     std::array<Command, 2> flip_skyblock_chain_ourselves_{
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Common_T_s = 2.0f},
//         Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 2.0f},
//     };

//     /*视觉接进来的信号*/
//     VisionData_ArmSkyandBall visiondata_armskyandball_{};
//     VisionData_ArmSkyandBall last_visiondata_armskyandball_{};
//     bool trackHasMeasurement_ = false;
//     uint32_t ScanCounter_ = 0;
//     bool isScanReachLimit = false;
//     bool noSkyBlockDetectedDuringScan_ =false;
    
//     PID_t tracking_pid_{.Kp = 3.6, .Ki = 1.2f, .Kd = 0.0f, .MaxOut = 0.15};

//     Color currentcolor_ = Color::NONE;
//     Color teamcolor_ = Color::BLUE;

//     std::optional<float> held_yaw_rad_;
//     std::optional<float> held_eclaw_meter_;
//     std::optional<float> held_evp_meter_;

//     Camera& camera_;
//     Color detected_ = Color::NONE;
//     float VPVisionValue_[2][3]{};
//     bool VPVisionValid_[2][3]{}; 
//     bool isLishton_ = false;
//     void Light()
//     {
//         if(isLishton_) HAL_GPIO_WritePin(GPIOG, GPIO_PIN_6, GPIO_PIN_SET);
//         else HAL_GPIO_WritePin(GPIOG, GPIO_PIN_6, GPIO_PIN_RESET);
//     }
//     /*手动控制部分可关闭*/
//     bool isHandlecommit_ = false;
//     std::optional<Command> next_step;
//     bool ChangeChainVisionProtect_ = false;
//     uint32_t VPVisionRxCount = 0;


// };

#pragma once

#include "DDPanTilt_solution.hpp"
#include "Axis.hpp"
#include "pid_controller.hpp"
#include "stm32h7xx_hal_gpio.h"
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
inline static float SkyBlockCenter_GRAP_persent = 0.90f;
inline static float SkyBlockCenter_FLIP_persent = 0.65f;
inline static float SkyBlockdetected_persent = 0.20f;
inline static float tolerance_45degere = 0.001f;

class Arm_SkyandBall
{
public:
    Arm_SkyandBall(DD_PanTilt& DD_pantilt,GeneralAxis<1,2> &DL, GeneralAxis<1,1>& EClaw,GeneralAxis<1, 1>&Claw, GeneralAxis<2,3>& arm_skyandballs_axes, Camera& camera)
    : DD_pantilt_(DD_pantilt), DL_(DL), EClaw_(EClaw), Claw_(Claw),arm_skyandballs_axes_(arm_skyandballs_axes),camera_(camera){}
    enum class ActionSign : uint8_t {NONE = 0, GRAB_SKYBLOCK = 1, STORE_TO_RELEASE_SKYBLOCK = 2, RELEASE_SKYBLOCK= 3, FLIP_SKYBLOCK = 4, GRAB_BALL = 5, STORE_TO_RELEASE_BALL = 6, RELEASE_BALL = 7,  RESET = 8, TEST = 9};
    enum class ChainSign : uint8_t {GRAB_SKYBLOCK_OURSELVES = 0, GRAB_SKYBLOCK_OPPONENT = 1, GRAB_SKYBLOCK_BOTH = 2, 
                                    RELEASE_CLAW_SKYBLOCK_OURSELVES = 3, RELEASE_CLAW_SKYBLOCK_OPPONENT = 4, RELEASE_CLAW_SKYBLOCK_BOTH = 5,
                                    RELEASE_SUCTION_SKYBLOCK_OURSELVES = 6, RELEASE_SUCTION_SKYBLOCK_OPPONENT = 7, RELEASE_SUCTION_SKYBLOCK_BOTH = 8,
                                    FLIP_SKYBLOCK_OPPONENT = 9, FLIP_SKYBLOCK_OURSELVES = 10, FLIP_SKYBLOCK_BOTH = 11, GRAB_BALL = 12, NONE = 13, SUCTION_TO_CLAW = 14};
    enum Axis_Index : uint8_t {kEVP = 0, kML = 1, kAxisCount = 2};
    enum class State : uint8_t {IDLE, RUNNING, FINISHED, TIMEOUT};
    enum class Suction : uint8_t {ON = 0, OFF = 1, HOLD = 3};
    enum class VisionMode : uint8_t {NONE, SCAN, TRACK};
    enum class Color : uint8_t {NONE = 0, RED = 1, BLUE = 2, BOTH = 3};
    enum class TopFace : uint8_t {NONE = 0, OURSELVES = 1, OPPONENENT = 2, BOTH = 3};
    enum class Holder : uint8_t {NONE = 0, CLAW = 1, SUCTION = 2};
    volatile TopFace VPTestFace = TopFace::OURSELVES;
    enum class Feedback : uint8_t 
    {
        NONE                  = 0x00,
        FINISHED              = 0x02,
        GRAB_SKYBLOCK_REJECT  = 0x06,
        FLIP_SKYBLOCK_REJECT  = 0x0A,
        GRAB_BALL_REJECT      = 0x12
    };

    struct Command
    {
        float pitch_rad = M_PI;
        float yaw_rad = 0.0f;
        float DL_meter = 0.0f;
        float ML_meter = 0.0f;
        float EVP_meter = 0.0f;
        float EClaw_meter = 0.0f;
        std::optional<float> Claw_meter;
        float Common_T_s = 1.0f;
        float Timeout_s = 3000.0f;
        float suction_s = 0.0f;
        Suction suction = Suction::HOLD;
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

    struct VisionResult
    {
        std::optional<float> yaw_rad;
        std::optional<float> EVP_meter;
        std::optional<float> EClaw_meter;
        void reset()
        {
            yaw_rad.reset();
            EVP_meter.reset();
            EClaw_meter.reset();
        }
        bool has_value() const
        {
            return yaw_rad.has_value() && EVP_meter.has_value() && EClaw_meter.has_value();
        }
    };
    struct Status
    {
        TopFace claw = TopFace::NONE;
        TopFace suction = TopFace::NONE;
        TopFace face_after_transfer = TopFace::NONE;
        TopFace target = TopFace::NONE;
        bool FetchedBall = false;
        
        Holder releasetarget = Holder::NONE;
        bool grab_skyblock_rejected = false;
        bool flip_rejected = false;
        bool grab_ball_reject = false;
        uint8_t count() const
        {
            return (suction != TopFace::NONE) + (claw != TopFace::NONE);
        }
        bool isClawOccupied() const
        {
            return FetchedBall || claw != TopFace::NONE;
        }
    };

    void init()
    {
        PID_Init(&tracking_pid_);
    }

    void setTarget(const Command& command)
    {
        lastcommand_ = command;
        if (command.isClearedVisionData)
        {
            vision_result_.reset();
        }
        else
        {
            if (command.isClearedOnlyYAW) vision_result_.yaw_rad.reset();
            if (command.isClearedOnlyEClaw) vision_result_.EClaw_meter.reset();
            
            lastcommand_.yaw_rad =vision_result_.yaw_rad.value_or(command.yaw_rad);
            lastcommand_.EClaw_meter = vision_result_.EClaw_meter.value_or(command.EClaw_meter);
            lastcommand_.EVP_meter = vision_result_.EVP_meter.value_or(command.EVP_meter);
        }
        holdNonTrackingAxes();
        EClaw_.setAxisPos({lastcommand_.EClaw_meter},lastcommand_.Common_T_s);
        isAxesFinished_ = false;
    }

    void holdNonTrackingAxes()
    {
        DD_pantilt_.setAxisPos({lastcommand_.pitch_rad, lastcommand_.yaw_rad}, lastcommand_.Common_T_s);
        DL_.setAxisPos({lastcommand_.DL_meter}, lastcommand_.Common_T_s);

        if(lastcommand_.Claw_meter.has_value()) claw_mit_.pos = std::clamp( *lastcommand_.Claw_meter, 0.0f, 0.045f);
        claw_mit_.torque = fabs(claw_mit_.pos - 0.008f) < 0.0001 ? -35.0f : 0.0f;
        Claw_.setAxisMit({claw_mit_});
        claw_isfinished_ = fabsf(Claw_.getAxisPos()[0] - claw_mit_.pos) < 0.008f && fabsf(Claw_.getAxisSpeed()[0]) < 0.05f;
        arm_skyandballs_axes_.setAxisPos({lastcommand_.EVP_meter, lastcommand_.ML_meter}, lastcommand_.Common_T_s);
    }

    bool isAxesFinish()
    {
        isAxesFinished_ = (DD_pantilt_.isFinish() && DL_.optimizer_.Getfinish() && EClaw_.optimizer_.Getfinish() &&claw_isfinished_ && arm_skyandballs_axes_.optimizer_.Getfinish());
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
            Claw_.UpdateAxisData();
            const std::array<float,2> axes_pos = arm_skyandballs_axes_.getAxisPos();
            const std::array<float,1> EClaw_pos = EClaw_.getAxisPos();
            stopCommand_ = {0.0};
            stopCommand_.pitch_rad = VP_pos[0];
            stopCommand_.yaw_rad = VP_pos[1];
            stopCommand_.EVP_meter = axes_pos[kEVP];
            stopCommand_.EClaw_meter = EClaw_pos[0];
            stopCommand_.DL_meter = DL_.getAxisPos()[0];
            stopCommand_.ML_meter = axes_pos[kML];
            if(status_.isClawOccupied()) stopCommand_.Claw_meter.reset();
            else stopCommand_.Claw_meter = Claw_.getAxisPos()[0];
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
        if (has_blue && !has_red)
            frame.color = Color::BLUE;
        else if (has_red && !has_blue)
            frame.color = Color::RED;
        else if (has_red && has_blue)
            frame.color = Color::BOTH;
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

    bool processVisionData(VisionMode mode)
    {
        if (currentcolor_ == Color::NONE) return false;
        if (!visiondata_armskyandball_.yaw_rad.has_value() || !visiondata_armskyandball_.measure_persent.has_value()) return false;
        const float center = Sign_ == ActionSign::FLIP_SKYBLOCK ? SkyBlockCenter_FLIP_persent : SkyBlockCenter_GRAP_persent;
        switch (mode)
        {
            case VisionMode::SCAN:
            {
                if (!(fabsf(*visiondata_armskyandball_.measure_persent - SkyBlockdetected_persent) <= tolerance_persent_)) return false;
                break;
            }

            case VisionMode::TRACK:
            {
                if (!last_visiondata_armskyandball_.measure_persent.has_value()) return false;
                if (!(fabsf(*visiondata_armskyandball_.measure_persent - center) <= tolerance_persent_)) return false; 
                if (!(fabsf(*last_visiondata_armskyandball_.measure_persent - center) <= tolerance_persent_)) return false;
                break;
            }
            default:
                return false;
        }
        const TopFace face = GetTargetChain();
        if(face == TopFace::NONE) return false;
        stop();
        EClaw_.UpdateAxisData();
        arm_skyandballs_axes_.UpdateAxisData();
        const float eclaw_pos = EClaw_.getAxisPos()[0];
        if (mode == VisionMode::SCAN)
        {
            vision_result_.yaw_rad = *visiondata_armskyandball_.yaw_rad;
            vision_result_.EVP_meter = eclaw_pos + 0.08f;
            vision_result_.EClaw_meter = eclaw_pos;
            noSkyBlockDetectedDuringScan_ = false;
        }
        else
        {
            vision_result_.yaw_rad = -*visiondata_armskyandball_.yaw_rad;
            vision_result_.EVP_meter = eclaw_pos - 0.10f;
            vision_result_.EClaw_meter = eclaw_pos - 0.18f;
        }
        status_.target = face;
        return true;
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
            if (!trackHasMeasurement_) tracking_speed = 0.2f;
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
                    Sign_ == ActionSign::FLIP_SKYBLOCK ? SkyBlockCenter_FLIP_persent : SkyBlockCenter_GRAP_persent);
            }
        }
        if (current_pos >= Limit_meter && tracking_speed > 0.0f) tracking_speed = 0.0f;
        if (current_pos <= 0.0f && tracking_speed < 0.0f) tracking_speed = 0.0f;
        EClaw_.setAxisSpeed({tracking_speed});
    }

    TopFace GetTargetChain() const
    {
        if(teamcolor_ == Color::NONE) return TopFace::NONE;
        if(currentcolor_ == Color::NONE) return TopFace::NONE;
        if(currentcolor_ == Color::BOTH) return TopFace::BOTH;
        return currentcolor_ == teamcolor_ ? TopFace::OURSELVES : TopFace::OPPONENENT;
    }
    void GrabChainChoose(TopFace blockface)
    {
        const TopFace future_claw = status_.suction != TopFace::NONE ? status_.face_after_transfer : status_.claw;
        if(status_.FetchedBall && (status_.suction != TopFace::NONE || blockface == TopFace::OPPONENENT))
        {
            status_.grab_skyblock_rejected = true;
            actionchaint_translator(grab_skyblock_chain_reset_);
            return;
        }
        if (status_.count() == 1 && future_claw != TopFace::OURSELVES && blockface == TopFace::OPPONENENT)
        {
            status_.grab_skyblock_rejected = true;
            actionchaint_translator(grab_skyblock_chain_reset_);
            return;
        }
        if(status_.count() == 1 && status_.suction != TopFace::NONE){
            const VisionResult saved_vision = vision_result_;
            actionchaint_translator(suction_to_claw_chain_);
            vision_result_ = saved_vision;
            if (chain_state_ != State::FINISHED) return;
            status_.claw = status_.face_after_transfer;
            status_.suction = TopFace::NONE;
            status_.face_after_transfer = TopFace::NONE;
            chain_state_ = State::IDLE;
            return;
        }
        switch(blockface)
        {
            case TopFace::NONE:
                return;
            case TopFace::OURSELVES:
                actionchaint_translator(grab_skyblock_chain_ourselves_);
                if(chain_state_ == State::FINISHED)
                {
                    status_.suction = TopFace::OURSELVES;
                    status_.face_after_transfer = TopFace::OPPONENENT;
                    Sign_ = ActionSign::NONE;
                }
                break;
            case TopFace::OPPONENENT:
                if(status_.claw != TopFace::NONE)
                {
                    actionchaint_translator(grab_skyblock_chain_ourselves_);
                    if(chain_state_ == State::FINISHED)
                    {
                        status_.suction = TopFace::OPPONENENT;
                        status_.face_after_transfer = TopFace::OURSELVES;
                        Sign_ = ActionSign::NONE;
                    }
                }
                else{
                    actionchaint_translator(grab_skyblock_chain_opponent_);
                    if(chain_state_ == State::FINISHED)
                    {
                        status_.claw = TopFace::OURSELVES;
                        status_.suction = TopFace::NONE;
                        status_.face_after_transfer = TopFace::NONE;
                        Sign_ = ActionSign::NONE;
                    }
                }
                break;
            case TopFace::BOTH:
                actionchaint_translator(grab_skyblock_chain_both_);
                if(chain_state_ == State::FINISHED) 
                {
                    status_.suction = TopFace::OURSELVES;
                    status_.face_after_transfer = TopFace::BOTH;
                    Sign_ = ActionSign::NONE;
                }
                break;
        }
    }
    bool GetGrabRejected() const
    {
        return status_.grab_skyblock_rejected;
    }
    void FlipChainChoose(TopFace blockface)
    {
        switch(blockface)
        {
            case TopFace::NONE:
                return;
            case TopFace::OURSELVES:
                actionchaint_translator(flip_skyblock_chain_reset_);
                break;
            case TopFace::OPPONENENT:
                if(status_.count() != 0 || status_.FetchedBall)
                {
                    status_.flip_rejected = true;
                    actionchaint_translator(flip_skyblock_chain_reset_);
                }
                else actionchaint_translator(flip_skyblock_chain_opponent_);
                break;
            case TopFace::BOTH:
                if(status_.suction != TopFace::NONE && status_.isClawOccupied())
                {
                    status_.flip_rejected = true;
                    actionchaint_translator(flip_skyblock_chain_reset_);
                    return;
                } 
                if(status_.suction != TopFace::NONE)
                {
                    actionchaint_translator(suction_to_claw_chain_);
                    if (chain_state_ != State::FINISHED) return;
                    status_.claw = status_.face_after_transfer;
                    status_.suction = TopFace::NONE;
                    status_.face_after_transfer = TopFace::NONE;
                    status_.target = TopFace::NONE;
                    chain_state_ = State::IDLE;
                    return;
                }
                actionchaint_translator(flip_skyblock_chain_both_);
                break;
        }
    }
    void StoreToReleaseChainChoose()
    {
        if (status_.suction == TopFace::NONE && (status_.claw == TopFace::OPPONENENT || status_.claw == TopFace::BOTH))
        {
            actionchaint_translator(claw_to_suction_chain_);
            if(chain_state_ != State::FINISHED) return;
            status_.face_after_transfer = status_.claw;
            status_.suction = TopFace::OURSELVES;
            status_.claw = TopFace::NONE;
            chain_state_ = State::IDLE;
        }
        else if(!status_.isClawOccupied() && status_.suction == TopFace::OPPONENENT)
        {
            actionchaint_translator(suction_to_claw_chain_);
            if(chain_state_ != State::FINISHED) return;
            status_.claw = status_.face_after_transfer;
            status_.suction = TopFace::NONE;
            status_.face_after_transfer = TopFace::NONE;
            chain_state_ = State::IDLE;
        }
        if(chain_state_ == State::IDLE)
        {
            if(status_.claw == TopFace::OURSELVES) status_.releasetarget = Holder::CLAW;
            else if(status_.suction == TopFace::OURSELVES) status_.releasetarget = Holder::SUCTION;
            else status_.releasetarget = Holder::NONE;
        }
        switch (status_.releasetarget)
        {
            case Holder::CLAW:
                actionchaint_translator(store_to_release_claw_chain_);
                break;

            case Holder::SUCTION:
                if(status_.face_after_transfer == TopFace::BOTH) actionchaint_translator(store_to_release_suction_chain_both_);
                else actionchaint_translator(store_to_release_suction_chain_ourselves_);
                break;

            case Holder::NONE:
                Sign_ = ActionSign::NONE;
                chain_state_ = State::FINISHED;
                break;
        }
    }
    bool GetFlipRejected() const
    {
        return status_.flip_rejected;
    }
    void ReleaseChainChoose()
    {
        switch (status_.releasetarget)
        {
            case Holder::CLAW:
                actionchaint_translator(release_claw_chain_);
                if(chain_state_ == State::FINISHED)
                {
                    status_.claw = TopFace::NONE;
                    status_.releasetarget = Holder::NONE;
                    Sign_ = ActionSign::NONE;
                }
                break;

            case Holder::SUCTION:
                if(status_.face_after_transfer == TopFace::BOTH) actionchaint_translator(release_suction_chain_both_);
                else actionchaint_translator(release_suction_chain_ourselves_);
                if(chain_state_ == State::FINISHED)
                {
                    status_.suction = TopFace::NONE;
                    status_.face_after_transfer = TopFace::NONE;
                    status_.releasetarget = Holder::NONE;
                    Sign_ = ActionSign::NONE;
                }
                break;

            case Holder::NONE:
                Sign_ = ActionSign::NONE;
                chain_state_ = State::FINISHED;
                break;
        }
    }
    bool GetGrabBallRejected() const
    {
        return status_.grab_ball_reject;
    }
    void EnterStep(const Command& cmd)
    {
        stepAxesStartTick_ = xTaskGetTickCount();
        stepSuctionStartTick_ = 0;
        isStopped_ = false;
        last_isHandlecommit_ = true;
        if(cmd.visionmode != VisionMode::NONE)
        {
            clearVisionData();
            vision_result_.reset();
            trackHasMeasurement_ = false;
            currentcolor_ = Color::NONE;
        }
        setTarget(cmd);
    }
    template <std::size_t N>
    void actionchaint_translator(std::array<Command, N>& commands)
    {
        if(N == 0) return;
        switch (chain_state_){
            case State::IDLE:
                    isTimeout_ = false;
                    ScanCounter_ = 0;
                    noSkyBlockDetectedDuringScan_ = false;
                    isScanReachLimit = false;
                    commandCount_ = N;
                    stepIndex_ = 0;
                    EnterStep(commands[stepIndex_]);
                    chain_state_ = State::RUNNING;
                    break;
            case State::RUNNING: {
                if (stepIndex_ >= commandCount_) {
                    chain_state_ = State::FINISHED;
                    break;
                }

                if(commands[stepIndex_].visionmode != VisionMode::NONE)
                {
                    if(!vision_result_.has_value() && !processVisionData(commands[stepIndex_].visionmode))
                    {
                        holdNonTrackingAxes();
                        if(commands[stepIndex_].visionmode ==VisionMode::SCAN) scanning(commands[stepIndex_].EClaw_meter, 0.03f, 0.005f);
                        else if (commands[stepIndex_].visionmode == VisionMode::TRACK) Tracking(commands[stepIndex_].EClaw_meter);
                        break;
                    }
                }   
                else
                {
                    setTarget(lastcommand_);

                    if(!isAxesFinish())
                    {
                        const float elapsed_task_s = static_cast<float>(xTaskGetTickCount() - stepAxesStartTick_) * 
                                                        (static_cast<float>(portTICK_PERIOD_MS) / 1000.0f);
                        if(elapsed_task_s >= commands[stepIndex_].Timeout_s) chain_state_ = State::TIMEOUT;
                        break;
                    }
                    if(stepSuctionStartTick_ == 0)
                    {
                        setSuction(commands[stepIndex_].suction);
                        stepSuctionStartTick_ = xTaskGetTickCount();
                    }

                    const float elapsed_suction_s = static_cast<float>(xTaskGetTickCount() - stepSuctionStartTick_) * 
                                                        (static_cast<float>(portTICK_PERIOD_MS) / 1000.0f);
                    if(elapsed_suction_s < commands[stepIndex_].suction_s) break;
                }
                if(stepIndex_ + 1U >= N)
                {
                    chain_state_ = State::FINISHED;
                    break;
                }
                if(commands[stepIndex_ + 1].isHandleContorled)
                {
                    const bool rising = isHandlecommit_ && !last_isHandlecommit_;
                    last_isHandlecommit_ = isHandlecommit_;
                    if(!rising) break;
                }
                ++stepIndex_;
                EnterStep(commands[stepIndex_]);
                break;
            }
            case State::FINISHED:
                    setTarget(lastcommand_);
                    // Sign_ = ActionSign::NONE;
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

    bool dispatchAction(ActionSign sign)
    {
        const bool HOME = DD_pantilt_.AutoHome_complete && DL_.AutoHome_complete && Claw_.AutoHome_complete && arm_skyandballs_axes_.AutoHome_complete && EClaw_.AutoHome_complete;
        if (!HOME) {
            setTarget(Command{});
            return false;
        }
        const bool isChanged = sign != lastSign_;
        lastSign_ =  sign;
        if(isChanged && sign != ActionSign::NONE&& (Sign_ == ActionSign::NONE || sign == ActionSign::RESET))
        {
            Sign_ = sign;
            isStopped_ = false;
            chain_state_ = State::IDLE;
            status_.target = TopFace::NONE;
            vision_result_.reset();
            status_.grab_skyblock_rejected = false;
            status_.flip_rejected = false;
            status_.grab_ball_reject = false;
            if(Sign_ != ActionSign::RELEASE_SKYBLOCK) status_.releasetarget = Holder::NONE;
            if(!status_.isClawOccupied() && (Sign_ == ActionSign::GRAB_SKYBLOCK || Sign_ == ActionSign::FLIP_SKYBLOCK)) claw_mit_.pos = 0.043f;

        }
        const ActionSign executing = Sign_;
        switch(Sign_)
        {
            case ActionSign::GRAB_SKYBLOCK:
            {
                if(status_.count() == 2)
                {
                    status_.grab_skyblock_rejected = true;
                    chain_state_ = State::FINISHED;
                    Sign_ = ActionSign::NONE;
                    break;
                }
                if(status_.target == TopFace::NONE)
                {
                    setLight();
                    actionchaint_translator(grab_track_chain_);
                    if(chain_state_ != State::FINISHED) break;
                    chain_state_ = State::IDLE;
                    // status_.target = VPTestFace;
                    resetLight();
                }
                GrabChainChoose(status_.target);
                if(chain_state_ == State::FINISHED) Sign_ = ActionSign::NONE;
                break;
            }
            case ActionSign::FLIP_SKYBLOCK:
            {
                if(status_.target == TopFace::NONE)
                {
                    setLight();
                    actionchaint_translator(flip_track_chain_);
                    if(chain_state_ != State::FINISHED) break;
                    chain_state_ = State::IDLE;
                    // status_.target = VPTestFace;
                    resetLight();
                }
                FlipChainChoose(status_.target);
                if(chain_state_ == State::FINISHED) Sign_ = ActionSign::NONE;
                break;
            }
            case ActionSign::STORE_TO_RELEASE_SKYBLOCK:
            {
                StoreToReleaseChainChoose();
                if(chain_state_ == State::FINISHED) Sign_ = ActionSign::NONE;
                break;
            }
            case ActionSign::RELEASE_SKYBLOCK:
            {
                ReleaseChainChoose();
                break;
            }

            case ActionSign::GRAB_BALL:
            {
                if(status_.isClawOccupied())
                {
                    status_.grab_ball_reject = true;
                    chain_state_ = State::FINISHED;
                    Sign_ = ActionSign::NONE;
                    break;
                }
                actionchaint_translator(grab_ball_chain_);
                if(chain_state_ == State::FINISHED)
                {
                    status_.FetchedBall = true;
                    Sign_ = ActionSign::NONE;
                }
                break;
            }

            case ActionSign::STORE_TO_RELEASE_BALL:
            {
                if(!status_.FetchedBall)
                {
                    chain_state_ = State::FINISHED;
                    Sign_ = ActionSign::NONE;
                    break;
                }
                actionchaint_translator(store_to_release_ball_chain_);
                if(chain_state_ == State::FINISHED) Sign_ = ActionSign::NONE;
                break;
            }

            case ActionSign::RELEASE_BALL:
            {
                if(!status_.FetchedBall)
                {
                    chain_state_ = State::FINISHED;
                    Sign_ = ActionSign::NONE;
                    break;
                }
                actionchaint_translator(release_ball_chain_);
                if(chain_state_ == State::FINISHED)
                {
                    status_.FetchedBall = false;
                    Sign_ = ActionSign::NONE;
                }
                break;
            }

            case ActionSign::RESET:
            {
                actionchaint_translator(reset_chain_);
                if(chain_state_ == State::FINISHED)
                {
                    Sign_ = ActionSign::NONE;
                    status_ = Status{};
                }
                break;
            }
            case ActionSign::NONE:
                setTarget(lastcommand_);
                break;
            case ActionSign::TEST:
            {
                actionchaint_translator(vision_test_chain_);
                if(chain_state_ == State::FINISHED) Sign_ = ActionSign::NONE;
                break;
            }
        }
        return executing != ActionSign::NONE && Sign_ == ActionSign::NONE && chain_state_ == State::FINISHED;
    }

    void setSuction(Suction suction)
    {
        if(suction == Suction::HOLD) return;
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
    void setLight()
    {
        HAL_GPIO_WritePin(GPIOG, GPIO_PIN_6, GPIO_PIN_SET);
    }
    void resetLight()
    {
        HAL_GPIO_WritePin(GPIOG, GPIO_PIN_6, GPIO_PIN_RESET);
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
    bool getClawFinish() const
    {
        return claw_isfinished_;
    }
private:
    DD_PanTilt& DD_pantilt_;
    GeneralAxis<1,2>& DL_;
    GeneralAxis<1,1>& EClaw_;
    AxisBase<1, 1>& Claw_;
    bool claw_isfinished_ = false;
    MitParam claw_mit_{-0.0f, 0.0f, 0.0f, 400.0f, 20.0f};

    GeneralAxis<2, 3>& arm_skyandballs_axes_;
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

    uint8_t commandCount_ = 0;

    std::array<Command, 2> reset_chain_{
        Command{.Claw_meter = 0.043, .Common_T_s = 1.0f, .suction = Suction::OFF},
        Command{.Claw_meter = 0.0, .Common_T_s = 1.0f,.suction = Suction::OFF}
    };
    /*吸取天空块*/
    std::array<Command, 2> grab_track_chain_
    {
        Command{.DL_meter = 0.025f, .Common_T_s = 1.5f,},
        Command{.DL_meter = 0.025f,.EClaw_meter = 0.412f,.Common_T_s = 1.0f,.visionmode = VisionMode::TRACK}
        // Command{.DL_meter = 0.025f,.EClaw_meter = 0.412f,.Common_T_s = 1.0f,}
    };

    /*回退原位*/
    std::array<Command, 1> grab_skyblock_chain_reset_{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.38f, .ML_meter = 0.005f, .EClaw_meter = 0.2f,.Common_T_s = 1.2f, .isClearedOnlyEClaw = false}
    };
    std::array<Command, 3> grab_skyblock_chain_ourselves_{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.025f, .Common_T_s = 1.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 1.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f, .DL_meter = 0.38f, .ML_meter = 0.005f, .EClaw_meter = 0.0f,.Common_T_s = 1.2f, .suction = Suction::ON,  .isClearedOnlyEClaw = false},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .EVP_meter = 0.0f, .Common_T_s = 0.5f, .suction = Suction::ON, .isHandleContorled = true},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .EVP_meter = 0.3f, .Common_T_s = 0.8f, .suction = Suction::ON,},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .EVP_meter = 0.3f, .Common_T_s = 1.0f, .suction_s = 0.8f, .suction = Suction::OFF, .isHandleContorled = true},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Common_T_s = 1.0f,},
        // Command{.Common_T_s = 1.0f,}
    };
    std::array<Command, 9> grab_skyblock_chain_opponent_   //翻对方面朝上的在地上的天空块
    {
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.025f, .Common_T_s = 0.1f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 1.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.2f, .Claw_meter = 0.043f, .Common_T_s = 2.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.2f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.18f, .Claw_meter = 0.043f, .Common_T_s = 2.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.2f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.18f, .Claw_meter = 0.017f, .Common_T_s = 2.0f,.suction_s = 0.5f, .suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.2f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.18f, .Claw_meter = 0.008f, .Common_T_s = 2.0f, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.2f, .ML_meter = 0.044f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.2f, .ML_meter = 0.044f, .EVP_meter = 0.0f, .EClaw_meter = 0.1f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.38f, .ML_meter = 0.005f, .EClaw_meter = 0.0f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f,  .EClaw_meter = 0.4f, .Claw_meter = 0.043f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false, .isHandleContorled = true},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f,  .EClaw_meter = 0.0f, .Claw_meter = 0.007f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        // Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.0f,  .EClaw_meter = 0.0f, .Claw_meter = 0.00f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
    };
    std::array<Command, 4> grab_skyblock_chain_both_{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.025f, .Common_T_s = 1.0f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.0f, .Common_T_s = 1.0f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.1f, .EVP_meter = 0.00f, .EClaw_meter = 0.0f, .Common_T_s = 1.0f, .suction = Suction::ON, .isClearedVisionData = true, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = true},
        Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.38f, .ML_meter = 0.005f, .EClaw_meter = 0.0f,.Common_T_s = 1.2f, .suction = Suction::ON, .isClearedOnlyEClaw = false},
        // Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.520f, .EVP_meter = 0.20f,  .Common_T_s = 1.0f, .suction = Suction::OFF, .isHandleContorled = true},
        // Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.520f, .EVP_meter = 0.00f,  .Common_T_s = 1.0f},
        // Command{.Common_T_s = 1.0f}
    };
    /*准备放置天空块*/
    std::array<Command, 2> store_to_release_suction_chain_ourselves_{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .ML_meter = 0.005f, .EVP_meter = 0.0f, .Common_T_s = 1.0f, .suction = Suction::ON},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .ML_meter = 0.005f, .EVP_meter = 0.3f, .Common_T_s = 0.8f, .suction = Suction::ON},
    };
    std::array<Command, 1> store_to_release_suction_chain_both_{
        Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.005f, .EVP_meter = 0.20f,  .Common_T_s = 1.0f, .suction = Suction::ON},
    };
    std::array<Command, 1> store_to_release_claw_chain_{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f, .ML_meter = 0.005f, .EClaw_meter = 0.4f, .Claw_meter = 0.008f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
    };
    /*放置天空块*/
    std::array<Command, 3> release_suction_chain_ourselves_{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .ML_meter = 0.01f, .EVP_meter = 0.3f, .Common_T_s = 1.0f, .suction_s = 0.8f, .suction = Suction::OFF},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .ML_meter = 0.01f, .Common_T_s = 1.0f,},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.38f, .ML_meter = 0.005f, .EClaw_meter = 0.0f, .Claw_meter = 0.00f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
    };
    std::array<Command, 3> release_suction_chain_both_{
        Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.01f, .EVP_meter = 0.20f,  .Common_T_s = 0.0f, .suction = Suction::OFF},
        Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.520f, .ML_meter = 0.01f, .EVP_meter = 0.00f,  .Common_T_s = 1.0f},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.38f, .ML_meter = 0.005f, .EClaw_meter = 0.0f, .Claw_meter = 0.00f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
    };
    std::array<Command, 3> release_claw_chain_{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f,  .EClaw_meter = 0.4f, .Claw_meter = 0.043f, .Common_T_s = 2.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.533f,  .EClaw_meter = 0.0f, .Claw_meter = 0.00f, .Common_T_s = 1.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.38f, .ML_meter = 0.005f, .EClaw_meter = 0.0f, .Claw_meter = 0.00f, .Common_T_s = 1.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
    };
    /*吸盘转到夹爪*/
    std::array<Command, 6> suction_to_claw_chain_
    {
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.0225f, .EVP_meter = 0.18f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 1.0f,},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.0225f, .EVP_meter = 0.18f, .EClaw_meter = 0.1f, .Claw_meter = 0.043f, .Common_T_s = 1.0f, .suction = Suction::OFF},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.0225f, .EVP_meter = 0.18f, .EClaw_meter = 0.1f,  .Claw_meter = 0.008f, .Common_T_s = 1.5f,},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.045f, .EVP_meter = 0.18f, .EClaw_meter = 0.1f, .Claw_meter = 0.008f, .Common_T_s = 1.5f,},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.045f, .EVP_meter = 0.00f, .EClaw_meter = 0.1f, .Claw_meter = 0.008f, .Common_T_s = 0.5f,},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.38f, .ML_meter = 0.005f, .EVP_meter = 0.00f, .EClaw_meter = 0.0f, .Claw_meter = 0.008f, .Common_T_s = 0.5f,},
    };
    /*夹爪到洗盘*/
    std::array<Command, 5> claw_to_suction_chain_
    {
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.045f, .EVP_meter = 0.18f, .EClaw_meter = 0.10f, .Claw_meter = 0.008f, .Common_T_s = 1.0f},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.0225f, .EVP_meter = 0.18f, .EClaw_meter = 0.10f, .Claw_meter = 0.008f, .Common_T_s = 0.5f, .suction = Suction::ON},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.0225f, .EVP_meter = 0.18f, .EClaw_meter = 0.10f, .Claw_meter = 0.043f, .Common_T_s = 0.5f, .suction = Suction::ON},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.5f * M_PI / 180.0f, .DL_meter = 0.53f, .ML_meter = 0.044f, .EVP_meter = 0.0f, .EClaw_meter = 0.10f, .Claw_meter = 0.043f, .Common_T_s = 0.5f, .suction = Suction::ON},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f, .DL_meter = 0.38f, .ML_meter = 0.005f, .EVP_meter = 0.0f, .Claw_meter = 0.043f, .Common_T_s = 1.0f, .suction = Suction::ON}
    };
    /*翻转大地块上的天空块*/
    std::array<Command, 2> flip_track_chain_
    {
        Command{.DL_meter = 0.735f,.Common_T_s = 1.0f,},
        Command{.DL_meter = 0.735f, .EClaw_meter = 0.41f, .Common_T_s = 0.8f, .visionmode = VisionMode::TRACK}
        // Command{.DL_meter = 0.735f, .EClaw_meter = 0.41f, .Common_T_s = 0.8f,}
    };

    std::array<Command,11> flip_skyblock_chain_opponent_{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Claw_meter = 0.043f, .Common_T_s = 1.0f, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.700f, .Claw_meter = 0.043f, .Common_T_s = 0.5f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Claw_meter = 0.043f, .Common_T_s = 0.5f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.725f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.18f, .Claw_meter = 0.043f, .Common_T_s = 0.5f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        // Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.725f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.017f, .Common_T_s = 0.5f,.suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.725f, .ML_meter = 0.045f / 2, .EVP_meter = 0.38f - 0.10f, .EClaw_meter = 0.38f - 0.18f, .Claw_meter = 0.008f, .Common_T_s = 0.5f,.suction = Suction::OFF, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = -11.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.725f, .ML_meter = 0.044f, .EClaw_meter = 0.38f - 0.1f, .Claw_meter = 0.008f, .Common_T_s = 0.5f,.isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.725f, .ML_meter = 0.044f, .EVP_meter = 0.0f, .EClaw_meter = 0.22f, .Claw_meter = 0.008f, .Common_T_s = 0.5f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.460f,.ML_meter = 0.0f,  .EClaw_meter = 0.22f, .Claw_meter = 0.008f, .Common_T_s = 0.5f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.460f,  .EClaw_meter = 0.22f, .Claw_meter = 0.043f, .Common_T_s = 1.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.46f,  .EClaw_meter = 0.0f, .Claw_meter = 0.043f, .Common_T_s = 0.8f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.38f,  .EClaw_meter = 0.0f, .Claw_meter = 0.00f, .Common_T_s = 0.5f,.isClearedVisionData = true, .isClearedOnlyEClaw = false}
    };
    std::array<Command, 2> flip_skyblock_chain_reset_{
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Common_T_s = 2.0f},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.38f, .Common_T_s = 2.0f},
    };

    std::array<Command, 5>flip_skyblock_chain_both_
    {
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Common_T_s = 1.0f, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f, .DL_meter = 0.700f, .Common_T_s = 0.5f, .suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = false, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 90.0f * M_PI / 180.0f, .DL_meter = 0.735f, .Common_T_s = 0.5f,.suction = Suction::ON, .isClearedVisionData = false, .isClearedOnlyYAW = true,.isClearedOnlyEClaw = false},
        Command{.pitch_rad = 90.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.460f, .EVP_meter = 0.15f, .Common_T_s = 1.0f, .suction = Suction::OFF, .isClearedVisionData = true, .isClearedOnlyEClaw = false},
        Command{.pitch_rad = 90.0f * M_PI / 180.0f, .yaw_rad = 0.0f * M_PI / 180.0f, .DL_meter = 0.380f, .EVP_meter = 0.0f, .Common_T_s = 1.0f,.isClearedVisionData = true, .isClearedOnlyEClaw = false},
        // Command{.Common_T_s = 1.0f}
    };
    /*五色石*/
    std::array<Command, 3> grab_ball_chain_{
        Command{.DL_meter = 0.30f, .EClaw_meter = 0.412f, .Claw_meter = 0.025f, .Common_T_s = 1.8f,},
        Command{.DL_meter = 0.30f, .EClaw_meter = 0.412f, .Claw_meter = 0.025f, .Common_T_s = 1.5f,},
        Command{.DL_meter = 0.30f, .EClaw_meter = 0.0f, .Claw_meter = 0.025f, .Common_T_s = 1.0f,},
    };
    std::array<Command, 1> store_to_release_ball_chain_{
        Command{.DL_meter = 0.555f, .EClaw_meter = 0.412f, .Claw_meter = 0.025f, .Common_T_s = 1.0f},
    };
    std::array<Command, 4> release_ball_chain_{
        Command{.DL_meter = 0.555f, .EClaw_meter = 0.412f, .Claw_meter = 0.045f, .Common_T_s = 1.0f, .suction_s = 0.5f},
        Command{.DL_meter = 0.705f, .EClaw_meter = 0.412f, .Claw_meter = 0.0f, .Common_T_s = 0.5f},
        Command{.DL_meter = 0.705f, .EClaw_meter = 0.0f, .Claw_meter = 0.0f, .Common_T_s = 1.0f},
        Command{.DL_meter = 0.38f, .EClaw_meter = 0.0f, .Claw_meter = 0.0f, .Common_T_s = 1.5f}
    };
    
    std::array<Command, 5> vision_test_chain_{
        Command{.DL_meter = 0.01f, .Common_T_s = 3.0f, .Timeout_s = 26.0f},
        Command{.DL_meter = 0.01f, .EClaw_meter = 0.38f, .Claw_meter = 0.043f, .Common_T_s = 13.0f, .visionmode = VisionMode::TRACK},
        Command{.pitch_rad = 180.0f * M_PI / 180.0f,.DL_meter = 0.01f, .Common_T_s = 2.0f , .Timeout_s = 20.0f,.suction_s = 10.0f, .suction = Suction::ON},
        Command{.Claw_meter = 0.020f, .suction = Suction::OFF,},
        Command{.ML_meter = 0.040f, .Claw_meter = 0.020f,.suction = Suction::OFF,},
    };
    
    /*视觉接进来的信号*/
    VisionData_ArmSkyandBall visiondata_armskyandball_{};
    VisionData_ArmSkyandBall last_visiondata_armskyandball_{};
    VisionResult vision_result_{};
    bool trackHasMeasurement_ = false;
    uint32_t ScanCounter_ = 0;
    bool isScanReachLimit = false;
    bool noSkyBlockDetectedDuringScan_ =false;
    
    PID_t tracking_pid_{.Kp = 3.6, .Ki = 0.6f, .Kd = 0.0f, .MaxOut = 0.30};

    Color currentcolor_ = Color::NONE;
    Color teamcolor_ = Color::BLUE;

    Camera& camera_;
    Color detected_ = Color::NONE;
    float VPVisionValue_[2][3]{};
    bool VPVisionValid_[2][3]{}; 

    /*手动控制部分可关闭*/
    bool isHandlecommit_ = false;
    bool last_isHandlecommit_ = false;
    uint32_t VPVisionRxCount = 0;

    Status status_;
};
