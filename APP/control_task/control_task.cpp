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
#include "chassis_types.hpp"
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
#include <cstddef>
#include <cstdint>
#include <math.h>
#include "Motor.hpp"
#include "MotorControl.hpp"
#include "Axis.hpp"
#include "Encoder.hpp"
#include "photogate.hpp"
#include "robot_devices.hpp"
#include <algorithm>

#include "control_process.hpp"

osThreadId_t ControlTaskHandle;

// ===== 发布者 =====

// TypedTopicSubscriber<pub_imu_data> imu_data_sub("imu_data",8);
// pub_imu_data imu_sub_msg{};

TypedTopicSubscriber<pub_RM_Data> control_rm_sub("rm", 8);
pub_RM_Data control_rm_cmd{};
pub_RM_Data control_rm_last_cmd{};

TypedTopicSubscriber<Chassis_data> ctrl_chassis_data_sub("chassis_data",8);
Chassis_data Chassis_actual_data{};

TypedTopicPublisher<pub_chassis_cmd> chassis_cmd_pub("chassis_cmd");
pub_chassis_cmd chassis_pub_cmd{};
pub_chassis_cmd chassis_raw_cmd{};
pub_chassis_cmd chassis_traget_cmd{};

TypedTopicPublisher<pub_chassis_lift_cmd> chassis_lift_data_pub("chassis_lift_cmd");
pub_chassis_lift_cmd chassis_lift_pub_cmd{};
pub_chassis_lift_cmd chassis_lift_raw_cmd{};

static TypedTopicSubscriber<pub_chassis_lift_feedback> chassis_lift_feedback_sub("chassis_lift_feedback",8);
pub_chassis_lift_feedback chassis_lift_feedback;

//debug begin
// ControlOptimizer<1> chassis_omega_optimizer;
// PidParam track_omega{5.30f,0.3f,0.55f,MAX_VELOCITY_ANGULAR*0.75,0.5f*kDegToRad,Integral_Limit};
float chassis_yaw;

float_t control_dt;
uint32_t control_DWT_CNT;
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

    if (!chassis_lift_feedback_sub.IsValid()){
        return;
    }
}

void controlTask(void *argument) {
    TickType_t currentTime = xTaskGetTickCount();
    TickType_t rmUpdateTime = currentTime;
    constexpr TickType_t kRemoteInputTimeout = pdMS_TO_TICKS(500);
    bool rm_online = false;

    // float imu_zero = 0.0f;
    // bool imu_init = false;

    control_rm_cmd.joyLHori = kJoyCenter;
    control_rm_cmd.joyLVert = kJoyCenter;
    control_rm_cmd.joyRHori = kJoyCenter;
    control_rm_cmd.joyRVert = kJoyCenter;
    
    controlInit();

    for (;;) {

        control_dt = DWT_GetDeltaT(&control_DWT_CNT);

        const TickType_t now = xTaskGetTickCount();

        control_rm_last_cmd = control_rm_cmd;
        if (control_rm_sub.TryGet(&control_rm_cmd)) {
            rmUpdateTime = now;
            rm_online = true;
        } else if (now - rmUpdateTime > kRemoteInputTimeout) {
            rm_online = false;
            control_rm_cmd.joyLHori = kJoyCenter;
            control_rm_cmd.joyLVert = kJoyCenter;
            control_rm_cmd.joyRHori = kJoyCenter;
            control_rm_cmd.joyRVert = kJoyCenter;
        }
        if(ctrl_chassis_data_sub.TryGet(&Chassis_actual_data)){}
        if(chassis_lift_feedback_sub.TryGet(&chassis_lift_feedback)){}

        RM_Data_process();
        // 失联时摇杆回中仍会保持锁角，切回零速度以停止转向。
        if (!rm_online) chassis_pub_cmd.mode = ChassisMode::SpeedCtrl;

        chassis_lift_data_pub.Publish(chassis_lift_pub_cmd);
        chassis_cmd_pub.Publish(chassis_pub_cmd);

        vTaskDelayUntil(&currentTime, 1);
    }
}
