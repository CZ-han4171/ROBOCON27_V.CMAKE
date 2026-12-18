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

#include "bsp_dwt.h"
#include "chassis_solution.hpp"
#include "main.h"
#include "control_task.h"
#include "armskyandball_task.hpp"
#include "pid_controller.hpp"
#include "chassis_task.h"
#include "rm_pocket.hpp"
#include "stm32h723xx.h"
#include "tool.hpp"
#include "topic_pool.h"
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
#include "robot_devices.hpp"
#include <algorithm>

osThreadId_t ControlTaskHandle;

// ===== 发布者 =====
TypedTopicSubscriber<pub_RM_Data> control_rm_sub("rm", 8);
static TypedTopicPublisher<pub_arm_skyandball> control_pub(kArmControlTopic);
pub_RM_Data control_rm_cmd{};
pub_RM_Data control_rm_cmd_last{};
//debug begin
float_t debug_dt;
uint32_t debug_DWT_CNT;
float watch[10];
//debug end

void controlInit() {
    if (!control_rm_sub.IsValid()) {
        return;
    }

}
 
void controlTask(void *argument) {
    TickType_t currentTime = xTaskGetTickCount();
    TickType_t rmUpdateTime = currentTime;
    constexpr TickType_t kRemoteInputTimeout = pdMS_TO_TICKS(500);

    control_rm_cmd.joyLHori = kJoyCenter;
    control_rm_cmd.joyLVert = kJoyCenter;
    control_rm_cmd.joyRHori = kJoyCenter;
    control_rm_cmd.joyRVert = kJoyCenter;
    
    controlInit();
    pub_arm_skyandball lastPublished{};

    for (;;) {

        const TickType_t now = xTaskGetTickCount();
        if (control_rm_sub.TryGet(&control_rm_cmd)) {
            rmUpdateTime = now;
        } else if (now - rmUpdateTime > kRemoteInputTimeout) {
            control_rm_cmd.joyLHori = kJoyCenter;
            control_rm_cmd.joyLVert = kJoyCenter;
            control_rm_cmd.joyRHori = kJoyCenter;
            control_rm_cmd.joyRVert = kJoyCenter;
            control_rm_cmd.swB = RM_3_POS_SW_State_t::UP;
            control_rm_cmd.swD = RM_2_POS_SW_State_t::UP;
        }
        control_rm_cmd_last = control_rm_cmd;

        {   
            /////////////////debug begin///////////////////////
            
            /////////////////debug end///////////////////////
        }
        {
            using Action = Arm_SkyandBall::ActionSign;
            pub_arm_skyandball cmd{};
            switch (control_rm_cmd.swB) {
                case RM_3_POS_SW_State_t::MIDDLE: cmd.actionsign = Action::GRAB_BALL; break;
                case RM_3_POS_SW_State_t::DOWN:   cmd.actionsign = Action::GRAB_SKYBLOCK; break;
                case RM_3_POS_SW_State_t::UP:
                default:                         cmd.actionsign = Action::NONE; break;
            }
            cmd.permited = control_rm_cmd.swD == RM_2_POS_SW_State_t::DOWN;
            if ((cmd.actionsign != lastPublished.actionsign || cmd.permited != lastPublished.permited)
                && control_pub.Publish(cmd))
                lastPublished = cmd;
        }

        // bspCanBusOffService();
        vTaskDelayUntil(&currentTime, 1);
    }
}
