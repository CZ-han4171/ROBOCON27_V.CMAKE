#pragma once

#include "FreeRTOS.h"
#include "cmsis_os.h"

#include "task.h"
#include "topics.hpp"
#include "topic_pool.h"
#include "ArmSkyandBall_solution.hpp"

void VPTask(void *argument);
