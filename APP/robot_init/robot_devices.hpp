/**
 * @file robot_devices.hpp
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
#include "Motor.hpp"
#include "MotorControl.hpp"
#include "Axis.hpp"
#include "Encoder.hpp"

// Reference samples (disabled on this board); see robot_devices.cpp note.

extern C620Motor blockpicker_lift_motor;
extern C610Motor blockpicker_extend_motor1;
extern C610Motor blockpicker_extend_motor2;
extern C610Motor blockpicker_align_motor1;
extern C610Motor blockpicker_align_motor2;
extern DJIMotorController blockpicker_lift_controller;
extern DJIMotorController blockpicker_extend_controller1;
extern DJIMotorController blockpicker_extend_controller2;
extern DJIMotorController blockpicker_align_controller1;
extern DJIMotorController blockpicker_align_controller2;
extern GeneralAxis<1, 1> blockpicker_lift_axis;
extern GeneralAxis<2, 2> blockpicker_extend_axis;
extern GeneralAxis<2, 2> blockpicker_rad_axis;