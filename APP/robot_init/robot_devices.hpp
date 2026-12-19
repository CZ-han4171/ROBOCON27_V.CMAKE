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
#include "DDPanTilt_solution.hpp"
#include "ArmSkyandBall_solution.hpp"
#include "main.h"
#include "Motor.hpp"
#include "MotorControl.hpp"
#include "Axis.hpp"
#include "Encoder.hpp"

//差速云台
extern C610Motor VP_L_motor;
extern C610Motor VP_R_motor;
extern DJIMotorController VP_L_motor_controller;
extern DJIMotorController VP_R_motor_controller;
extern DD_PanTilt DD_pantilt;

//前伸
extern C610Motor EVP_motor;
extern C610Motor EClaw_motor;
extern DJIMotorController EVP_motor_controller;
extern DJIMotorController EClaw_motor_controller;
extern GeneralAxis<1,1> EVP;
extern GeneralAxis<1,1> EClaw;

//二级抬升
extern C620Motor DL_L_motor;
extern C620Motor DL_R_motor;
extern DJIMotorController DL_L_motor_controller;
extern DJIMotorController DL_R_motor_controller;
extern GeneralAxis<1,2> DL;

//微动抬升
extern C610Motor ML_L_motor;
extern C610Motor ML_R_motor;
extern DJIMotorController ML_L_motor_controller;
extern DJIMotorController ML_R_motor_controller;
extern GeneralAxis<1,2> ML;

//顶部夹爪
extern C610Motor Claw_motor;
extern DJIMotorController Claw_motor_controller;
extern GeneralAxis<1,1> Claw;

extern GeneralAxis<3,4> arm_skyandballs_axes;
extern Arm_SkyandBall arm_skyandball;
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
