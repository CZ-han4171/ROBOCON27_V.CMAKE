#include "upper_task.hpp"
#include "Axis.hpp"
#include "Encoder.hpp"
#include "Motor.hpp"
#include "chassis_solution.hpp"
#include "chassis_lift_solution.hpp"
#include "com_config.hpp"
#include "robot_devices.hpp"
#include "pid_controller.hpp"
#include "topic_pool.hpp"
#include "topics.hpp"
#include <array>


osThreadId_t UpperTaskHandle;

void UpperTask(void *argument) {
    TickType_t currentTime = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&currentTime, 1);
    }
}
