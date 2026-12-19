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
GeneralAxis<1,1> EClaw({{{&EClaw_motor_controller}}},{-2.0f / 0.036f});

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

GeneralAxis<1,2> DL({{{&DL_L_motor_controller, &DL_R_motor_controller}}},{(-M_PI / 0.1f), (M_PI / 0.1f)});
GeneralAxis<3,4> arm_skyandballs_axes({{{&EVP_motor_controller}, 
                                            {&ML_L_motor_controller, &ML_R_motor_controller}, {&Claw_motor_controller}}},
                                            {2.0f / 0.036f,  
                                             2 * M_PI / 0.09f, -2 * M_PI / 0.09f, -2.0f / 0.04375f});
Arm_SkyandBall arm_skyandball(DD_pantilt, DL, EClaw, arm_skyandballs_axes, arm_camera);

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
