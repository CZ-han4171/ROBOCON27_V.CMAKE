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
#include "uart_statemachine.hpp"
#include <math.h>

extern UartStateMachine Board_Communication;

volatile float g_align1_spd = 0.0f;
volatile float g_align2_spd = 0.0f;
volatile float g_extend1_spd = 0.0f;
volatile float g_extend2_spd = 0.0f;
volatile float g_extend1_pos = 0.0f;
volatile float g_extend2_pos = 0.0f;
volatile float g_align1_pos = 0.0f;
volatile float g_align2_pos = 0.0f;

osThreadId_t BlockPickerTaskHandle;
static BlockPicker picker(blockpicker_lift_axis, blockpicker_extend_axis, blockpicker_rad_axis);

volatile uint8_t g_pick_done  = 0;
volatile uint8_t g_pick_fault = 0;
volatile uint8_t g_pick_step  = 0;
volatile uint8_t g_pick_cmd = 0; 
volatile uint8_t g_pick_stop = 0;
volatile float g_pick_angle_rad = 1.56f;  
volatile uint8_t g_init_step = 0;
volatile uint8_t g_fin_lin = 0;
volatile uint8_t g_fin_rot = 0;
volatile float g_extend1_m = 0.0f;
volatile float g_extend2_m = 0.0f;
volatile uint16_t g_manual_pack = 0xFFFF;


volatile float g_lift_spd = 0.0f;
volatile float g_lift_pos = 0.0f;
static void PumpOut(BlockPicker::Cup cup, bool on)
{
    const uint16_t pin = (cup == BlockPicker::Cup::First) ? GPIO_PIN_3 : GPIO_PIN_4;
    HAL_GPIO_WritePin(GPIOG, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void BlockPickerCmd::Start(BlockPicker::Action a, float angle_rad, float ext1_m, float ext2_m)
{
    g_pick_done  = 0;
    g_pick_fault = 0;
    g_pick_cmd   = static_cast<uint8_t>(a) + 1;   // 0 = 无命令，1~4 = Action + 1
    g_pick_angle_rad = angle_rad;  
    g_extend1_m = ext1_m;
    g_extend2_m = ext2_m;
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

void BlockPickerCmd::Manual(uint8_t id, uint8_t cmd)
{
    g_manual_pack = (uint16_t(id) << 8) | cmd;
}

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
                    !blockpicker_lift_motor.isOffline() &&
                    !blockpicker_extend_motor1.isOffline() &&
                    !blockpicker_extend_motor2.isOffline() &&
                    !blockpicker_align_motor1.isOffline() &&
                    !blockpicker_align_motor2.isOffline();
                if (ready) { init_step = 1; init_ms = 0; }
            }
            else if (init_step == 1)             
            {
               
                blockpicker_lift_axis.setAxisSpeed({0.0f});
                blockpicker_extend_axis.setAxisSpeed({0.0f, 0.0f});
                blockpicker_rad_axis.setAxisPos({1.0600f, 1.0251f});

                const auto p = blockpicker_rad_axis.getAxisPos();
                const bool arrived =
                    fabsf(p[0] - 1.0600f) < 0.06f &&
                    fabsf(p[1] - 1.0251f) < 0.06f;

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

        {
            auto vl = blockpicker_lift_axis.getAxisSpeed();
            auto pl = blockpicker_lift_axis.getAxisPos();
            g_lift_spd = vl[0];
            g_lift_pos = pl[0];
        }
        {
            auto ve = blockpicker_extend_axis.getAxisSpeed();
            auto pe = blockpicker_extend_axis.getAxisPos();
            g_extend1_spd = ve[0];
            g_extend2_spd = ve[1];
            g_extend1_pos = pe[0];
            g_extend2_pos = pe[1];
        }
        {
            auto vr = blockpicker_rad_axis.getAxisSpeed();
            auto pr = blockpicker_rad_axis.getAxisPos();
            g_align1_spd = vr[0];
            g_align2_spd = vr[1];
            g_align1_pos = pr[0];
            g_align2_pos = pr[1];
        }
        g_fin_lin = (blockpicker_lift_axis.getAxisfinish() &&
                     blockpicker_extend_axis.getAxisfinish())? 1 : 0;
        g_fin_rot = blockpicker_rad_axis.getAxisfinish() ? 1 : 0;

        if (g_pick_stop)
        {
            picker.abort();
            g_pick_stop = 0;
            g_pick_cmd = 0;
        }

        if (g_pick_cmd != 0)
        {
            picker.start(static_cast<BlockPicker::Action>(g_pick_cmd - 1), {g_pick_angle_rad, g_extend1_m, g_extend2_m});
            g_pick_cmd = 0;
        }

        const uint16_t pack = g_manual_pack;
        if (pack != 0xFFFF)
        {
            picker.setManualTarget((pack >> 8) & 0xFF, pack & 0xFF);
            if (g_manual_pack == pack) g_manual_pack = 0xFFFF; 
        }
        picker.update();

        g_pick_done  = picker.isDone()  ? 1 : 0;
        g_pick_fault = picker.isFault() ? 1 : 0;
        g_pick_step  = picker.stepIndex();
        static uint8_t last_done = 0;   
        static uint8_t resend    = 0;   
        if (!last_done && g_pick_done)  
            resend = 1;                 
        last_done = g_pick_done;

        if (resend > 0)
        {
            const uint8_t done = 1;
            Board_Communication.sendStruct(done,0x05);
            --resend;
        }
        vTaskDelayUntil(&currentTime, 1);
    }
}