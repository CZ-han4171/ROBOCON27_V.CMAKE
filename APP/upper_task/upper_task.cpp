#include "upper_task.hpp"

osThreadId_t UpperTaskHandle;

void UpperTask(void *argument) {
    TickType_t currentTime = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&currentTime, 1);
    }
}
