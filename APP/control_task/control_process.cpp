#include "ControlOptimize.hpp"
#include "bsp_dwt.h"
#include "chassis_lift_solution.hpp"
#include "chassis_solution.hpp"
#include "host_msgs.hpp"
#include "main.h"
#include "control_task.h"
#include "robot_params.hpp"
#include "pid_controller.hpp"
#include "chassis_task.h"
#include "rm_pocket.hpp"
#include "stm32h723xx.h"
#include "stm32h7xx_hal_gpio.h"
#include "tool.hpp"
#include "topic_pool.hpp"
#include "topics.hpp"
#include "bsp_usart.h"
#include "tracking.h"
#include <cmath>
#include <cstdint>
#include <math.h>
#include "Motor.hpp"
#include "MotorControl.hpp"
#include "Axis.hpp"
#include "Encoder.hpp"
#include "photogate.hpp"
#include "robot_devices.hpp"
#include <algorithm>
#include "uart_struct.hpp"

#include "control_process.hpp"

extern pub_RM_Data control_rm_cmd;
extern pub_RM_Data control_rm_last_cmd;
extern Chassis_data Chassis_actual_data;
extern pub_chassis_cmd chassis_pub_cmd;
extern pub_chassis_cmd chassis_raw_cmd;
extern pub_chassis_cmd chassis_traget_cmd;
extern pub_chassis_lift_cmd chassis_lift_pub_cmd;
extern pub_chassis_lift_cmd chassis_lift_raw_cmd;
extern float control_dt;

extern ChassisLift ChassisLift_solve;

enum ControlMode : size_t{
    Normal = 0,
    Special = 1,
    Debug = 2
};
ControlMode control_mode = ControlMode::Normal;

enum NormalMode : size_t{
    AngleLockCtrl = 0,
    PointtrackCtrl = 1
};
NormalMode normal_mode = NormalMode::AngleLockCtrl;

enum SpecialMode : size_t{
    Stairs = 0,
    SkyAndBall = 1,
    LandBlock = 2
};
enum 
SpecialMode special_mode = SpecialMode::Stairs;

bool is_ClimbingStair_mode{false};
bool is_ClimbingStair_mode_last{false};
bool is_autoHoldUp{false};
uint8_t Stair_count{0};
uint8_t Stair_max{1};
float HoldingUp_Tigger_distance{0.25f};
float HoldingUp_position;

Photogate front_up_judgement(GPIOG,GPIO_PIN_4,0.01f,1);
Photogate hind_up_judgement(GPIOG,GPIO_PIN_8,0.01f,1);
Photogate front_down_judgement(GPIOG,GPIO_PIN_6,0.05f,0);
Photogate hind_down_judgement(GPIOG,GPIO_PIN_5,0.05f,0);

extern OmniChassisAxis<4> OmniChassisAxis_solve;
bool chassis_finish_last = false;
void RM_Data_process(){
    front_up_judgement.Update();
    hind_up_judgement.Update();
    front_down_judgement.Update();
    hind_down_judgement.Update();
    

    if(control_rm_cmd.swB != control_rm_last_cmd.swB){
        if(control_rm_cmd.swB == RM_3_POS_SW_State_t::UP)control_mode = ControlMode::Normal;
        else if(control_rm_cmd.swB == RM_3_POS_SW_State_t::MIDDLE)control_mode = ControlMode::Special;
        else if(control_rm_cmd.swB == RM_3_POS_SW_State_t::DOWN)control_mode = ControlMode::Debug;
    }

    if(control_rm_cmd.swC != control_rm_last_cmd.swC){
        if(control_rm_cmd.swC == RM_3_POS_SW_State_t::UP)special_mode = SpecialMode::Stairs;
        else if(control_rm_cmd.swC == RM_3_POS_SW_State_t::MIDDLE)special_mode = SpecialMode::LandBlock;
        else if(control_rm_cmd.swC == RM_3_POS_SW_State_t::DOWN)special_mode = SpecialMode::SkyAndBall;
    }

    static uint8_t PointTrack_i = 0;
    if(control_mode == ControlMode::Normal){
        if(control_rm_cmd.swE != control_rm_last_cmd.swE && control_rm_cmd.swE == RM_2_POS_SW_State_t::DOWN){
            // if(normal_mode == NormalMode::AngleLockCtrl){
            normal_mode = NormalMode::PointtrackCtrl;
            chassis_pub_cmd.x = PointTrack_List[PointTrack_i][0];
            chassis_pub_cmd.y = PointTrack_List[PointTrack_i][1];
            chassis_pub_cmd.yaw = PointTrack_List[PointTrack_i][2];
            // }
            // else if(normal_mode == NormalMode::PointtrackCtrl)normal_mode = NormalMode::AngleLockCtrl;
        }else if(control_rm_cmd.trimLeft != control_rm_last_cmd.trimLeft){
            normal_mode = NormalMode::AngleLockCtrl;
        }
    }

    if(normal_mode == NormalMode::AngleLockCtrl){
        chassis_pub_cmd.mode = ChassisMode::LockAngle;
        chassis_pub_cmd.vx = JoyToVelocity(control_rm_cmd.joyLVert, kJoyDeadZoneLeft, MAX_VELOCITY_LINEAR);
        chassis_pub_cmd.vy = -JoyToVelocity(control_rm_cmd.joyLHori, kJoyDeadZoneLeft, MAX_VELOCITY_LINEAR);
        chassis_pub_cmd.w = 0.0f;
        chassis_pub_cmd.x = Chassis_actual_data.x;
        chassis_pub_cmd.y = Chassis_actual_data.y;
        // 右杆上推为 0°，向左为正。未达到触发半径时保持上次锁角。
        constexpr float kLockRadius = 500.0f;
        constexpr float kTan22_5 = 0.41421356f;
        const float forward = control_rm_cmd.joyRVert - kJoyCenter;
        const float left = kJoyCenter - control_rm_cmd.joyRHori;
        if(forward * forward + left * left >= kLockRadius * kLockRadius){
        // 用 22.5° 分界线划分八个方向，避免开方和反三角函数。
        if(fabsf(left) <= fabsf(forward) * kTan22_5)
            chassis_pub_cmd.yaw = forward > 0 ? 0.0f : 180.0f * kDegToRad;
        else if(fabsf(forward) <= fabsf(left) * kTan22_5)
            chassis_pub_cmd.yaw = (left > 0 ? 90.0f : -90.0f) * kDegToRad;
        else
            chassis_pub_cmd.yaw = (forward > 0 ? 45.0f : 135.0f) * (left > 0 ? kDegToRad : -kDegToRad);
        }

    }else if(normal_mode == NormalMode::PointtrackCtrl){

        if(OmniChassisAxis_solve.getAxisfinish() && !chassis_finish_last){
            if(PointTrack_i < (PointTrack_List.size() - 1))PointTrack_i++;
            normal_mode = NormalMode::AngleLockCtrl;
        }
        chassis_finish_last = OmniChassisAxis_solve.getAxisfinish();

        chassis_pub_cmd.mode = ChassisMode::PosCtrl;
        chassis_pub_cmd.vx = 0.0f;
        chassis_pub_cmd.vy = 0.0f;
        chassis_pub_cmd.w = 0.0f;
        // if(control_rm_cmd.trimLeft != control_rm_last_cmd.trimLeft){
        //     if(control_rm_cmd.trimLeft == RM_Trim_State_t::UP) chassis_pub_cmd.x += 1.0f;
        //     else if(control_rm_cmd.trimLeft == RM_Trim_State_t::DOWN) chassis_pub_cmd.x -= 1.0f;
        //     else if(control_rm_cmd.trimLeft == RM_Trim_State_t::LEFT) chassis_pub_cmd.y += 1.0f;
        //     else if(control_rm_cmd.trimLeft == RM_Trim_State_t::RIGHT) chassis_pub_cmd.y -= 1.0f;
        // }else if(control_rm_cmd.trimRight != control_rm_last_cmd.trimRight){
        //     chassis_pub_cmd.x = 0.0f;
        //     chassis_pub_cmd.y = 0.0f;
        //     chassis_pub_cmd.yaw = 0.0f;
        // }
    }

    if(control_mode == ControlMode::Debug){
        if(control_rm_cmd.swE != control_rm_last_cmd.swE && control_rm_cmd.swE == RM_2_POS_SW_State_t::DOWN){

        }
    }
    

    if(control_mode == ControlMode::Special){
        switch (special_mode){
            case SpecialMode::Stairs : {
                Stairs_process();
                break;
            }
            case SpecialMode::LandBlock : {
                LandBlock_process();
                break;
            }
            case SpecialMode::SkyAndBall : {
                SkyAndBall_process();
                break;
            }
            default : break;
        }
    }
};

void Stairs_process(){
    static bool is_stair_mode = false;
    if(control_rm_cmd.swA != control_rm_last_cmd.swA){
        if(control_rm_cmd.swA == RM_2_POS_SW_State_t::DOWN)is_stair_mode = true;
        else if(control_rm_cmd.swA == RM_2_POS_SW_State_t::UP)is_stair_mode = false;
    }

    static bool is_auto_stair = false;
    if(control_rm_cmd.swD != control_rm_last_cmd.swD){
        if(control_rm_cmd.swD == RM_2_POS_SW_State_t::DOWN)is_auto_stair = true;
        else if(control_rm_cmd.swD == RM_2_POS_SW_State_t::UP)is_auto_stair = false;
    }

    LiftState state_tmp = ChassisLift_solve.getLiftState();
    static bool is_Up = true;
    if(is_stair_mode){
        chassis_pub_cmd.mode = ChassisMode::LockAngle;
        chassis_pub_cmd.vx = JoyToVelocity(control_rm_cmd.joyLVert, kJoyDeadZoneLeft, MAX_VELOCITY_STAIR);
        chassis_pub_cmd.vy =-JoyToVelocity(control_rm_cmd.joyLHori, kJoyDeadZoneLeft, MAX_VELOCITY_STAIR);
        chassis_pub_cmd.x = Chassis_actual_data.x;
        chassis_pub_cmd.y = Chassis_actual_data.y;
        chassis_lift_pub_cmd.speed_x_ = chassis_pub_cmd.vx * cosf(Chassis_actual_data.yaw) + 
                                        chassis_pub_cmd.vy * sinf(Chassis_actual_data.yaw);
        if(control_rm_last_cmd.swA == RM_2_POS_SW_State_t::UP){
            chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
            chassis_lift_pub_cmd.state_ = LiftState::Crouh;
            chassis_lift_pub_cmd.T = 0.5f;
        }else if(control_rm_cmd.swE != control_rm_last_cmd.swE){
            if(control_rm_cmd.swE == RM_2_POS_SW_State_t::DOWN){
                if(state_tmp == LiftState::Crouh){
                    chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
                    chassis_lift_pub_cmd.state_ = LiftState::HoldUp;
                    chassis_lift_pub_cmd.T = 1.5f;
                }else{
                    chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
                    chassis_lift_pub_cmd.state_ = LiftState::Crouh;
                    chassis_lift_pub_cmd.T = 1.5f;
                }
            }
        }else if(is_auto_stair == true){
            if(state_tmp == LiftState::HoldUp){
                if(front_up_judgement.getRisingEdge()){
                    chassis_lift_pub_cmd.improve = Control_Improvement::SPEEDPLAN;
                    chassis_lift_pub_cmd.state_ = LiftState::HindHold;
                    is_Up = true;
                }
            }else if(state_tmp == LiftState::HindHold){
                if(hind_up_judgement.getRisingEdge() && is_Up == true){
                    chassis_lift_pub_cmd.improve = Control_Improvement::SPEEDPLAN;
                    chassis_lift_pub_cmd.state_ = LiftState::Crouh;
                }else if(front_down_judgement.getRisingEdge() && is_Up == false){
                    // chassis_lift_pub_cmd.state_ = LiftState::HoldUp;
                    // chassis_lift_pub_cmd.T = 0.42f;
                }
            }else if(state_tmp == LiftState::Crouh){
                if(hind_down_judgement.getRisingEdge()){
                    // chassis_lift_pub_cmd.state_ = LiftState::HindHold;
                    // chassis_lift_pub_cmd.T = 0.42f;
                    // is_Up = false;
                }
            }    
        }else if(is_auto_stair == false){
            if(control_rm_cmd.trimLeft != control_rm_last_cmd.trimLeft){
                if(control_rm_cmd.trimLeft == RM_Trim_State_t::UP){
                    if(state_tmp == LiftState::Crouh){
                        chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
                        chassis_lift_pub_cmd.state_ = LiftState::HindHold;
                        chassis_lift_pub_cmd.T = 1.5f;
                    }else if(state_tmp == LiftState::FrontHold){
                        chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
                        chassis_lift_pub_cmd.state_ = LiftState::HoldUp;
                        chassis_lift_pub_cmd.T = 1.5f;
                    }
                }else if(control_rm_cmd.trimLeft == RM_Trim_State_t::DOWN){
                    if(state_tmp == LiftState::HoldUp){
                        chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
                        chassis_lift_pub_cmd.state_ = LiftState::FrontHold;
                        chassis_lift_pub_cmd.T = 1.5f;
                    }else if(state_tmp == LiftState::HindHold){
                        chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
                        chassis_lift_pub_cmd.state_ = LiftState::Crouh;
                        chassis_lift_pub_cmd.T = 1.5f;
                    }
                }
            }else if(control_rm_cmd.trimRight != control_rm_last_cmd.trimRight){
                if(control_rm_cmd.trimRight == RM_Trim_State_t::UP){
                    if(state_tmp == LiftState::Crouh){
                        chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
                        chassis_lift_pub_cmd.state_ = LiftState::FrontHold;
                        chassis_lift_pub_cmd.T = 1.5f;
                    }else if(state_tmp == LiftState::HindHold){
                        chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
                        chassis_lift_pub_cmd.state_ = LiftState::HoldUp;
                        chassis_lift_pub_cmd.T = 1.5f;
                    }
                }else if(control_rm_cmd.trimRight == RM_Trim_State_t::DOWN){
                    if(state_tmp == LiftState::FrontHold){
                        chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
                        chassis_lift_pub_cmd.state_ = LiftState::Crouh;
                        chassis_lift_pub_cmd.T = 1.5f;
                    }else if(state_tmp == LiftState::HoldUp){
                        chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
                        chassis_lift_pub_cmd.state_ = LiftState::HindHold;
                        chassis_lift_pub_cmd.T = 1.5f;
                    }
                }
            }
        }
        
    }else{
        chassis_lift_pub_cmd.improve = Control_Improvement::COSPLAN;
        chassis_lift_pub_cmd.speed_x_ = 0.0f;
        chassis_lift_pub_cmd.state_ = LiftState::Collapse;
        chassis_lift_pub_cmd.T = 1.5f;
    }
    
};

extern uart_LandPicker_cmd land_picker;
void LandBlock_process(){

    static bool is_have_block = false;
    if(control_rm_cmd.swA != control_rm_last_cmd.swA){
        if(control_rm_cmd.swA == RM_2_POS_SW_State_t::DOWN){
            if(is_have_block == false){
                land_picker.sendStruct({4,1});
                is_have_block = true;
            }else if(is_have_block == true){
                land_picker.sendStruct({4,3});
                is_have_block = false;
            }
        }else if(control_rm_cmd.swA == RM_2_POS_SW_State_t::UP){
            if(is_have_block == false){
                land_picker.sendStruct({4,5});
            }else if(is_have_block == true){
                land_picker.sendStruct({4,4});
            }
        }
    }else if(control_rm_cmd.swD != control_rm_last_cmd.swD){
        if(control_rm_cmd.swD == RM_2_POS_SW_State_t::DOWN){
            if(is_have_block == false){
                land_picker.sendStruct({4,0});
                is_have_block = true;
            }else if(is_have_block == true){
                land_picker.sendStruct({4,2});
                is_have_block = false;
            }
        }else if(control_rm_cmd.swD == RM_2_POS_SW_State_t::UP){
            if(is_have_block == false){
                land_picker.sendStruct({4,5});
            }else if(is_have_block == true){
                land_picker.sendStruct({4,4});
            }
        }
    }
};

extern uart_SkyAndBallPicker_cmd sky_ball_picker;
extern uart_Visual_cmd visuaL_frame;
static TypedTopicSubscriber<VisualFrame> VisualFrame_sub("visual_frame", 8);
static VisualFrame VisualFrame_cmd_sub{};
void SkyAndBall_process(){
    if(VisualFrame_sub.TryGet(&VisualFrame_cmd_sub)){
        visuaL_frame.sendStruct(VisualFrame_cmd_sub);
    };

    static bool is_swE_Down = false;
    if(control_rm_cmd.swE != control_rm_last_cmd.swE && control_rm_cmd.swE == RM_2_POS_SW_State_t::DOWN)is_swE_Down = true;
    else is_swE_Down = false;

    static uint8_t mode = 0 ;
    if(control_rm_cmd.swA == RM_2_POS_SW_State_t::DOWN){
        if(control_rm_cmd.swD == RM_2_POS_SW_State_t::UP)mode = 1 ;
        else if(control_rm_cmd.swD == RM_2_POS_SW_State_t::DOWN)mode = 2 ;
    }else mode = 5 ;

    if(is_swE_Down)sky_ball_picker.sendStruct({1,mode,true});
};

// std::array<std::array<float , 3> , 20> PointTrack_List = {
//     {0,0,0},
// }