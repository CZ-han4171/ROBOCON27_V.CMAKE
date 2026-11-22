/**
 * @file block_picker_task.cpp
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
#include "block_picker_task.h"
#include "robot_devices.hpp"
#include "BlockPicker_solution.hpp"

osThreadId_t BlockPickerTaskHandle;
static BlockPicker picker(blockpicker_meter_axis, blockpicker_rad_axis);

volatile float  g_blockpicker_ref[5] = {0,0,0,0,0};//[0] lift[1] extend1 [2] extend2 [3] align1 [4] align2
                                                   //[0][1][2]  m/s，[3][4] rad/s

volatile uint8_t g_blockpicker_enable = 0;

void blockPickerTask(void *argument) {
   TickType_t currentTime = xTaskGetTickCount();
    for (;;) {

        if(g_blockpicker_enable == 0) {
            g_blockpicker_ref[0] = 0;
            g_blockpicker_ref[1] = 0;
            g_blockpicker_ref[2] = 0;
            g_blockpicker_ref[3] = 0;
            g_blockpicker_ref[4] = 0;
        }
       picker.setLiftSpeed(g_blockpicker_ref[0]);
       picker.setExtendSpeed(BlockPicker::Cup::First, g_blockpicker_ref[1]);
       picker.setExtendSpeed(BlockPicker::Cup::Second, g_blockpicker_ref[2]);
       picker.setAlignSpeed(BlockPicker::Cup::First, g_blockpicker_ref[3]);
       picker.setAlignSpeed(BlockPicker::Cup::Second, g_blockpicker_ref[4]);

        vTaskDelayUntil(&currentTime, 1);
    }
    
}