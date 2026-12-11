/**
 * @file control_task.cpp
 * @author 大帅将军 / lxlx
 * @brief
 * @version 0.3
 * @date 2026-05-28
 *
 * @copyright Copyright (c) 2026
 *
 * @attention
 * @note 
 */

#include "ControlOptimize.hpp"
#include "bsp_dwt.h"
#include "chassis_lift_solution.hpp"
#include "chassis_solution.hpp"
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

osThreadId_t ControlTaskHandle;

// ===== 发布者 =====
TypedTopicPublisher<pub_chassis_cmd> chassis_cmd_pub("chassis_cmd");
pub_chassis_cmd chassis_pub_cmd{};
pub_chassis_cmd chassis_raw_cmd{};
pub_chassis_cmd chassis_traget_cmd{};
float chassis_linear_Acc{1.5f};
float chassis_omega_Acc{M_PI*1.2f};

TypedTopicPublisher<pub_chassis_lift_cmd> chassis_lift_data_pub("chassis_lift_cmd");
pub_chassis_lift_cmd chassis_lift_pub_cmd{};
pub_chassis_lift_cmd chassis_lift_raw_cmd{};

TypedTopicSubscriber<pub_imu_data> imu_data_sub("imu_data",8);
pub_imu_data imu_sub_msg{};

extern ChassisLift ChassisLift_solve;

TypedTopicSubscriber<pub_RM_Data> control_rm_sub("rm", 8);
pub_RM_Data control_rm_cmd{};
pub_RM_Data control_rm_last_cmd{};

TypedTopicSubscriber<Chassis_data> ctrl_chassis_data_sub("chassis_data",8);
Chassis_data Chassis_actual_data{};

pub_chassis_cmd state_now_cmd{};

// enum StairMode{
//     Stair
// }

bool is_ClimbingStair_mode{false};
bool is_ClimbingStair_mode_last{false};
bool is_autoHoldUp{false};
uint8_t Stair_count{0};
uint8_t Stair_max{3};
float HoldingUp_Tigger_distance{0.25f};
float HoldingUp_position;

//debug begin
// ControlOptimizer<1> chassis_omega_optimizer;
// PidParam track_omega{5.30f,0.3f,0.55f,MAX_VELOCITY_ANGULAR*0.75,0.5f*kDegToRad,Integral_Limit};
float chassis_yaw;
LiftState state_tmp;


// uint8_t F9_count = 0;
// uint8_t D15_count = 0;
// bool GPIOF9 = 0;
// bool is_F9 = 0;
// bool GPIOD15 = 0;
// bool is_D15 = 0;
Photogate front_leg_judgement(GPIOG,GPIO_PIN_3,0.03f,1);
Photogate hind_leg_judgement(GPIOG,GPIO_PIN_4,0.03f,1);
float_t debug_dt;
uint32_t debug_DWT_CNT;
float watch[10];
//debug end

void controlInit() {
    if (!chassis_cmd_pub.IsValid()) {
        return;
    }

    if (!control_rm_sub.IsValid()) {
        return;
    }

    if (!ctrl_chassis_data_sub.IsValid()){
        return;
    }

    // chassis_omega_optimizer.init(Control_Improvement::SPEEDPLAN, 
    //                              {M_PI,M_PI,M_PI},
    //                              track_omega);

}

void controlTask(void *argument) {
    TickType_t currentTime = xTaskGetTickCount();
    TickType_t rmUpdateTime = currentTime;
    constexpr TickType_t kRemoteInputTimeout = pdMS_TO_TICKS(500);

    float imu_zero = 0.0f;
    bool imu_init = false;

    control_rm_cmd.joyLHori = kJoyCenter;
    control_rm_cmd.joyLVert = kJoyCenter;
    control_rm_cmd.joyRHori = kJoyCenter;
    control_rm_cmd.joyRVert = kJoyCenter;
    
    controlInit();

    for (;;) {

        debug_dt = DWT_GetDeltaT(&debug_DWT_CNT);

        const TickType_t now = xTaskGetTickCount();

        control_rm_last_cmd = control_rm_cmd;
        if (control_rm_sub.TryGet(&control_rm_cmd)) {
            rmUpdateTime = now;
        } else if (now - rmUpdateTime > kRemoteInputTimeout) {
            control_rm_cmd.joyLHori = kJoyCenter;
            control_rm_cmd.joyLVert = kJoyCenter;
            control_rm_cmd.joyRHori = kJoyCenter;
            control_rm_cmd.joyRVert = kJoyCenter;
        }

        if(imu_data_sub.TryGet(&imu_sub_msg)){
            if(!imu_init){
                imu_zero = imu_sub_msg.yaw_rad;
                imu_init = true;
            }
            chassis_yaw = imu_sub_msg.yaw_rad - imu_zero;
        }

        if(ctrl_chassis_data_sub.TryGet(&Chassis_actual_data))

        {
            front_leg_judgement.Update();
            hind_leg_judgement.Update();
        }

        {
            
            if(control_rm_cmd.swD == RM_2_POS_SW_State_t::UP){
                switch (control_rm_cmd.swB){
                    
                    case RM_3_POS_SW_State_t::UP : {
                        chassis_pub_cmd.mode = ChassisMode::TrajectCtrl;
                        chassis_pub_cmd.traject_object = 0;
                        break;
                    }
                    case RM_3_POS_SW_State_t::MIDDLE : {
                        chassis_pub_cmd.mode = ChassisMode::SpeedCtrl;
                        chassis_traget_cmd.vx = JoyToVelocity(control_rm_cmd.joyLVert, kJoyDeadZoneLeft, MAX_VELOCITY_LINEAR);
                        chassis_traget_cmd.vy = -JoyToVelocity(control_rm_cmd.joyLHori, kJoyDeadZoneLeft, MAX_VELOCITY_LINEAR);
                        chassis_traget_cmd.w    = -JoyToVelocity(control_rm_cmd.joyRHori, kJoyDeadZoneRight, MAX_VELOCITY_ANGULAR);
                        break;
                    }
                    case RM_3_POS_SW_State_t::DOWN : {
                        chassis_pub_cmd.mode = ChassisMode::PosCtrl;
                        chassis_pub_cmd.x = 1.0f;
                        chassis_pub_cmd.y = 1.0f;
                        chassis_pub_cmd.w = 0.0f;
                        break;
                    }
                    default :
                        break;
                }
                

            }else if(control_rm_cmd.swD == RM_2_POS_SW_State_t::DOWN){
                chassis_pub_cmd.mode = ChassisMode::LockAngle;
                chassis_traget_cmd.vx = JoyToVelocity(control_rm_cmd.joyLVert, kJoyDeadZoneLeft, MAX_VELOCITY_STAIR);
                chassis_traget_cmd.vy = 0.0f;
                chassis_traget_cmd.yaw = 0.0f;
            }

            if(fabsf(chassis_traget_cmd.vx - chassis_pub_cmd.vx) > 0.0001f || fabsf(chassis_traget_cmd.vy - chassis_pub_cmd.vy) > 0.0001f){
                float error_x = chassis_traget_cmd.vx - chassis_pub_cmd.vx;
                float error_y = chassis_traget_cmd.vy - chassis_pub_cmd.vy;
                float angle_rad = atan2(error_y, error_x);
                float v_error = sqrtf(error_x*error_x + error_y*error_y);

                float linear_add;
                if(v_error >= chassis_linear_Acc*debug_dt)linear_add = chassis_linear_Acc*debug_dt;
                else linear_add = v_error;

                chassis_pub_cmd.vx += linear_add * cos(angle_rad);
                chassis_pub_cmd.vy += linear_add * sin(angle_rad);
            }else {
                chassis_pub_cmd.vx = chassis_traget_cmd.vx;
                chassis_pub_cmd.vy = chassis_traget_cmd.vy;
            }
            if(fabsf(chassis_traget_cmd.w - chassis_pub_cmd.w) > 0.001f){
                float error_omega = chassis_traget_cmd.w - chassis_pub_cmd.w;

                float omega_add;
                if(fabsf(error_omega) >= chassis_omega_Acc*debug_dt)omega_add = sign(error_omega)*chassis_omega_Acc*debug_dt;
                else omega_add = error_omega;

                chassis_pub_cmd.w += omega_add;
            }else{
                chassis_pub_cmd.w = chassis_traget_cmd.w;
            }
        }

        {
            state_tmp =  ChassisLift_solve.getLiftState();
            if(control_rm_cmd.swD == RM_2_POS_SW_State_t::UP){
                chassis_lift_pub_cmd.speed_x_ = 0.0f;
                chassis_lift_pub_cmd.state_ = LiftState::Collapse;
                chassis_lift_pub_cmd.T = 1.0f;
            }else{
                chassis_lift_pub_cmd.speed_x_ = chassis_pub_cmd.vx;
                if(control_rm_last_cmd.swD == RM_2_POS_SW_State_t::UP){
                    chassis_lift_pub_cmd.state_ = LiftState::Crouh;
                        chassis_lift_pub_cmd.T = 0.5f;
                }else if(control_rm_cmd.swC != control_rm_last_cmd.swC){
                    if(control_rm_last_cmd.swC == RM_3_POS_SW_State_t::MIDDLE){
                        if(control_rm_cmd.swC == RM_3_POS_SW_State_t::UP){
                            chassis_lift_pub_cmd.state_ = LiftState::Crouh;
                            chassis_lift_pub_cmd.T = 1.0f;
                        }else if(control_rm_cmd.swC == RM_3_POS_SW_State_t::DOWN){
                            chassis_lift_pub_cmd.state_ = LiftState::HoldUp;
                            chassis_lift_pub_cmd.T = 1.0f;
                        }
                    }
                }else if(state_tmp == LiftState::HoldUp){
                    if(front_leg_judgement.getPotogate()){
                        chassis_lift_pub_cmd.state_ = LiftState::HindHold;
                        chassis_lift_pub_cmd.T = 0.3f;
                    }
                }else if(state_tmp == LiftState::HindHold){
                    if(hind_leg_judgement.getPotogate()){
                        chassis_lift_pub_cmd.state_ = LiftState::Crouh;
                        chassis_lift_pub_cmd.T = 0.3f;

                        HoldingUp_position = Chassis_actual_data.x;
                        Stair_count++;
                        if(Stair_count < 3)is_autoHoldUp = true;
                        else is_autoHoldUp = false;
                    }
                }else if(state_tmp == LiftState::Crouh && is_autoHoldUp){
                    float delat = Chassis_actual_data.x - HoldingUp_position;
                    if(delat >= HoldingUp_Tigger_distance){
                        chassis_lift_pub_cmd.state_ = LiftState::HoldUp;
                        chassis_lift_pub_cmd.T = 1.0f;
                        is_autoHoldUp = false;
                    }
                }
            }
        }

        {   
            /////////////////debug begin///////////////////////
            // chassis_lift_controller3.MotorMitCtrl({M_PI,0.0f,0.0f,0.0f,1.0f});
            /////////////////debug end///////////////////////
        }

        chassis_lift_data_pub.Publish(chassis_lift_pub_cmd);
        chassis_cmd_pub.Publish(chassis_pub_cmd);

        vTaskDelayUntil(&currentTime, 1);
    }
}
