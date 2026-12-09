#pragma once

#include "FreeRTOS.h"
#include "cmsis_os.h"

#include "task.h"
#include "topics.hpp"
#include "topic_pool.h"
#include "ArmSkyandBall_solution.hpp"

// Select an action from the task/debugger; vision test takes priority.
extern volatile Arm_SkyandBall::ActionSign VPRequestedAction;
extern volatile bool VPStartVisionTest;

void VPTask(void *argument);
