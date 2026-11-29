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
#include <math.h>

volatile float g_align1_spd = 0.0f;
volatile float g_align2_spd = 0.0f;
volatile float g_extend1_spd = 0.0f;
volatile float g_extend2_spd = 0.0f;
volatile float g_extend1_pos = 0.0f;
volatile float g_extend2_pos = 0.0f;
volatile float g_align1_pos = 0.0f;
volatile float g_align2_pos = 0.0f;

osThreadId_t BlockPickerTaskHandle;
static BlockPicker picker(blockpicker_meter_axis, blockpicker_rad_axis);

volatile uint8_t g_pick_done  = 0;
volatile uint8_t g_pick_fault = 0;
volatile uint8_t g_pick_step  = 0;
volatile uint8_t g_pick_cmd = 0; 
volatile uint8_t g_pick_stop = 0;
volatile float g_pick_angle_rad = 1.56f;  
volatile uint8_t g_init_step = 0;
volatile uint8_t g_fin_lin = 0;
volatile uint8_t g_fin_rot = 0;

static void PumpOut(BlockPicker::Cup cup, bool on)
{
    const uint16_t pin = (cup == BlockPicker::Cup::First) ? GPIO_PIN_3 : GPIO_PIN_4;
    HAL_GPIO_WritePin(GPIOG, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void BlockPickerCmd::Start(BlockPicker::Action a, float angle_rad)
{
    g_pick_done  = 0;
    g_pick_fault = 0;
    g_pick_cmd   = static_cast<uint8_t>(a) + 1;   // 0 = 无命令，1~4 = Action + 1
    g_pick_angle_rad = angle_rad;  
 }

bool BlockPickerCmd::Done()
{
    return g_pick_done;
}

bool BlockPickerCmd::Fault()
{
    return g_pick_fault;
}

uint8_t BlockPickerCmd::Step()
{
    return g_pick_step;
}

void BlockPickerCmd::Stop() { g_pick_stop = 1; } 

void blockPickerTask(void *argument) {
    TickType_t currentTime = xTaskGetTickCount();
    
    picker.ConfigPump(PumpOut); 

    for (;;)
    {
        static uint8_t  init_step = 0;
        static uint16_t init_ms   = 0;

        //初始化
        if (init_step < 3)
        {
            ++init_ms;

            if (init_step == 0)                   
            {
                const bool ready =
                    !blockpicker_extend_motor1.isOffline() &&
                    !blockpicker_extend_motor2.isOffline() &&
                    !blockpicker_align_motor1.isOffline() &&
                    !blockpicker_align_motor2.isOffline();
                if (ready) { init_step = 1; init_ms = 0; }
            }
            else if (init_step == 1)             
            {
               
                blockpicker_meter_axis.setAxisSpeed({0.0f, 0.0f, 0.0f});

                blockpicker_rad_axis.setAxisPos({1.3535f, 1.4255f});

                const auto p = blockpicker_rad_axis.getAxisPos();
                const bool arrived =
                    fabsf(p[0] - 1.3535f) < 0.06f &&
                    fabsf(p[1] - 1.4255f) < 0.06f;

                if (arrived || init_ms > 20000) { init_step = 2; init_ms = 0; }
            }
            else
            {
                if (init_ms == 1) // 只执行一次
                {
                    blockpicker_align_motor1.ResetMotorPos(0.0f);
                    blockpicker_align_motor2.ResetMotorPos(0.0f);
                }
                if (init_ms >= 20)
                {
                    blockpicker_rad_axis.UpdateAxisData();
                    init_step = 3;
                    init_ms = 0;
                }
            }
        g_init_step = init_step;
            vTaskDelayUntil(&currentTime, 1);
            continue;
        }

        { auto vr = blockpicker_rad_axis.getAxisSpeed();
          g_align1_spd = vr[0]; g_align2_spd = vr[1]; }
        { auto vm = blockpicker_meter_axis.getAxisSpeed();
          auto pm = blockpicker_meter_axis.getAxisPos();
          auto pr = blockpicker_rad_axis.getAxisPos();
          g_extend1_spd = vm[1]; g_extend2_spd = vm[2];
          g_extend1_pos = pm[1]; g_extend2_pos = pm[2];
          g_align1_pos  = pr[0]; g_align2_pos  = pr[1]; }
        g_fin_lin = blockpicker_meter_axis.getAxisfinish() ? 1 : 0;
        g_fin_rot = blockpicker_rad_axis.getAxisfinish() ? 1 : 0;

        if (g_pick_stop) { picker.abort(); g_pick_stop = 0; g_pick_cmd = 0; }

        if (g_pick_cmd != 0)
        {
            picker.start(static_cast<BlockPicker::Action>(g_pick_cmd - 1), {g_pick_angle_rad});
            g_pick_cmd = 0;
        }

        picker.update();

        g_pick_done  = picker.isDone()  ? 1 : 0;
        g_pick_fault = picker.isFault() ? 1 : 0;
        g_pick_step  = picker.stepIndex();

        vTaskDelayUntil(&currentTime, 1);
    }
}