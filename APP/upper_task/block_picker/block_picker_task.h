/**
 * @file block_picker_task.h
 * @author ErenH
 * @brief
 * @version 1.0
 * @date 2026-11-15 
 *
 * @copyright
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#pragma once
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "BlockPicker_solution.hpp"
namespace BlockPickerCmd
{
    void Start(BlockPicker::Action a, float angle_rad, float ext1_m, float ext2_m);
    bool Done();
    bool Fault();
    uint8_t Step();
    void Stop();
    void Manual(uint8_t id, uint8_t cmd);
}
void blockPickerTask(void *argument);
