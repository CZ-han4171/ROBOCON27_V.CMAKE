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
#include "ArmSkyandBall_solution.hpp"
#include "DDPanTilt_solution.hpp"
#include "Encoder.hpp"
#include "com_config.hpp"
#include "robot_devices.hpp"

//差速云台
C610Motor VP_L_motor(&fdcan1_bus, 0x201, false, 0x200, false);
C610Motor VP_R_motor(&fdcan1_bus, 0x202, false, 0x200, false);
DJIMotorController VP_L_motor_controller(VP_L_motor);
DJIMotorController VP_R_motor_controller(VP_R_motor);
DD_PanTilt DD_pantilt({&VP_L_motor_controller, &VP_R_motor_controller},{1.0f,-1.0f}, 2.0f);

//前伸
C610Motor EVP_motor(&fdcan1_bus, 0x203, false, 0x200, false);
C610Motor EClaw_motor(&fdcan1_bus, 0x204, false, 0x200, false);
DJIMotorController EVP_motor_controller(EVP_motor);
DJIMotorController EClaw_motor_controller(EClaw_motor);
// GeneralAxis<1,1> EVP({{{&EVP_motor_controller}}},{2.0f / 0.036f});
// GeneralAxis<1,1> EClaw({{{&EClaw_motor_controller}}},{2.0f / 0.036f});

//二级抬升
C620Motor DL_L_motor(&fdcan3_bus, 0x201, false, 0x200, false);
C620Motor DL_R_motor(&fdcan3_bus, 0x202, false, 0x200, false);
DJIMotorController DL_L_motor_controller(DL_L_motor);
DJIMotorController DL_R_motor_controller(DL_R_motor);


//微动抬升
C610Motor ML_L_motor(&fdcan3_bus, 0x203, false, 0x200, false);
C610Motor ML_R_motor(&fdcan3_bus, 0x204, false, 0x200, false);
DJIMotorController ML_L_motor_controller(ML_L_motor);
DJIMotorController ML_R_motor_controller(ML_R_motor);
// GeneralAxis<1,2> ML({{{&ML_L_motor_controller, &ML_R_motor_controller}}},{(2 * M_PI / 0.09f), (-2 * M_PI / 0.09f)});

//顶部夹爪齿轮
C610Motor Claw_motor(&fdcan1_bus, 0x205, false, 0x1FF,false);
DJIMotorController Claw_motor_controller(Claw_motor);
// GeneralAxis<1,1> Claw({{{&Claw_motor_controller}}},{2.0f / 0.04375f});

GeneralAxis<1,2> DL({{{&DL_L_motor_controller, &DL_R_motor_controller}}},{(-2 * M_PI / 0.1f), (2 * M_PI / 0.1f)});
GeneralAxis<4,5> arm_skyandballs_axes({{{&EVP_motor_controller},{&EClaw_motor_controller}, 
                                            {&ML_L_motor_controller, &ML_R_motor_controller}, {&Claw_motor_controller}}},
                                            {2.0f / 0.036f, -2.0f / 0.036f,  
                                             2 * M_PI / 0.09f, -2 * M_PI / 0.09f, 2.0f / 0.04375f});
Arm_SkyandBall arm_skyandball(DD_pantilt, DL, arm_skyandballs_axes);
