/**
 * @file robot_devices.cpp
 * @author CZhan
 * @brief
 * @version 1.0
 * @date 2026-10-26
 *
 * @copyright
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "main.h"
#include "tool.hpp"
#include "topic_pool.h"
#include "topics.hpp"
#include <cmath>
#include <cstdint>
#include <math.h>
#include <sys/types.h>
#include "Motor.hpp"
#include "MotorControl.hpp"
#include "Axis.hpp"
#include "Encoder.hpp"
#include "com_config.hpp"

// ============================================================================
// Reference samples (GeneralAxis usage). DISABLED on this board.
//   GeneralAxis<4,4> Omni_Chassis : 1 control -> 1 motor
//   GeneralAxis<2,4> chassis_Lift : 1 control -> 2 motors (sync, feedback averaged)
// Restore from git history (commit fd93d76) when another mechanism needs them.
// ============================================================================

C620Motor blockpicker_lift_motor(&fdcan2_bus, 0x202, 0, 0x200, 0);
C610Motor blockpicker_extend_motor1(&fdcan2_bus, 0x205, 0, 0x1FF, 0);
C610Motor blockpicker_extend_motor2(&fdcan2_bus, 0x206, 0, 0x1FF, 0);
C610Motor blockpicker_align_motor1(&fdcan2_bus, 0x207, 0, 0x1FF, 0);
C610Motor blockpicker_align_motor2(&fdcan2_bus, 0x208, 0, 0x1FF, 0);
DJIMotorController blockpicker_lift_controller(blockpicker_lift_motor);
DJIMotorController blockpicker_extend_controller1(blockpicker_extend_motor1);
DJIMotorController blockpicker_extend_controller2(blockpicker_extend_motor2);
DJIMotorController blockpicker_align_controller1(blockpicker_align_motor1);
DJIMotorController blockpicker_align_controller2(blockpicker_align_motor2);
GeneralAxis<1, 1> blockpicker_lift_axis({{{&blockpicker_lift_controller}}},
                                        {-2.0f * M_PI / (0.1546f)});

GeneralAxis<2, 2> blockpicker_extend_axis({{{&blockpicker_extend_controller1},
                                            {&blockpicker_extend_controller2}}},
                                          {2.0f * M_PI / (0.1120f),
                                           2.0f * M_PI / (0.1120f)});
GeneralAxis<2, 2> blockpicker_rad_axis({{{&blockpicker_align_controller1}, {&blockpicker_align_controller2}}}, {-1.0f, -1.0f});