#pragma once

#include "FreeRTOS.h"
#include "cmsis_os.h"

#include "task.h"
#include "topics.hpp"
#include "topic_pool.h"
#include "ArmSkyandBall_solution.hpp"

typedef struct {
    Arm_SkyandBall::ActionSign actionsign = Arm_SkyandBall::ActionSign::NONE;
    bool permited = false;
} pub_arm_skyandball;

inline constexpr char kArmControlTopic[] = "control_arm_skyandball";

void VPTask(void *argument);
