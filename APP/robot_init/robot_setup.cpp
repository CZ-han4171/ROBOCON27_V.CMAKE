/**
 * @file robot_setup.cpp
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
#include "ControlOptimize.hpp"
#include "MotorControl.hpp"
#include "chassis_task.h"
#include "Axis.hpp"
#include "Motor.hpp"
#include "chassis_solution.hpp"
#include "com_config.hpp"
#include "pid_controller.hpp"
#include "tool.hpp"
#include "topic_pool.h"
#include "topics.hpp"
#include "robot_devices.hpp"
#include "debug_printer.hpp"
#include <array>
#include <math.h>
#include <sys/types.h>

PidParam M2006_P38_SpeedPid(1600.0f, 8600.0f, 0.0f, 8000.0f, 0.0f, IMCREATEMENT_OF_OUT);
float g_dbg_test[5] = {1.11f, 2.22f, 3.33f, 4.44f, 5.55f};
// PidParam M2006_P38_SpeedPid(3000.0f, 16600.0f, 0.0f, 10000.0f, 0.0f, IMCREATEMENT_OF_OUT);
PidParam M2006_P38_PosPid(3.0f,0.4f,0.01f,5*M_PI,0.5f*kDegToRad,NONE);
PlanParam M2006_P38_PlanParam(M_PI,M_PI,10*M_PI);

PidParam M3508_P19_SpeedPid(1600.0f, 6600.0f, 0.0f, 15000.0f, 0.0f, IMCREATEMENT_OF_OUT);
PidParam M3508_P19_PosPid(3.0f,0.4f,0.01f,2*M_PI,0.5f*kDegToRad,NONE);
PlanParam M3508_P19_PlanParam(4.0f*M_PI,4.0f*M_PI,10*M_PI);

PidParam U8Lite_SpeedPid(100.0f,200.0f,0.0f,30000.0f,0.0f,IMCREATEMENT_OF_OUT);
PidParam U8Lite_PosPid(3.0f,0.4f,0.01f,2*M_PI,0.5f*kDegToRad,NONE);
PlanParam U8Lite_PlanParam(4.0f*M_PI,4.0f*M_PI,10*M_PI);

PidParam SwerveSteer_M2006_SpeedPid(3000.0f, 16600.0f, 0.0f, 10000.0f, 0.0f, IMCREATEMENT_OF_OUT);
PidParam SwerveSteer_M2006_PosPid(3.0f,0.8f,0.0f,25.0f*M_PI,0.05f*kDegToRad,NONE);
PlanParam SwerveSteer_M2006_PlanParam(100.0f*M_PI,100.0f*M_PI, 10.0f*M_PI);

MitParam AutoHomeParam_meter(-0.25f,0.0f,0.0f,0.0f,100.0f);
MitParam AutoHomeParam_rad(-M_PI,0.0f,0.0f,0.0f,1.0f);

PidParam Claw_SpeedPid(3200.0f, 3000.0f, 0.0f, 5500.0f, 0.0f,IMCREATEMENT_OF_OUT);

PidParam ArmLinear_PosPid(3.0f, 0.4f, 0.01f, 5*M_PI, 0.0008f, NONE);
PidParam DDPT_PosPid(6.0f,0.8f,0.02f,5*M_PI,0.5f*kDegToRad,NONE);

const GeneralAxis<1, 2>::AutoHomeParam DL_home{{-0.15f,0.0f,0.0f,0.0f,150.0f}, 0.0f};
const GeneralAxis<1, 1>::AutoHomeParam EClaw_home{AutoHomeParam_meter, 0.0f};
const GeneralAxis<1, 1>::AutoHomeParam Claw_home{AutoHomeParam_meter, 0.0f};
const GeneralAxis<2, 3>::AutoHomeParam arm_skyandballs_axes_home{AutoHomeParam_meter, 0.0f};
const DD_PanTilt::AutoHomeParam DDPT_pitch_home{{M_PI,0.0f,0.0f,0.0f,0.3f}, M_PI}; 

PlanParam BlockPicker_Lift_PlanParam(2.0f, 0.8f, 0.25f);
PidParam  BlockPicker_Lift_PosPid(3.0f, 0.4f, 0.0f, 0.05f, 0.0f, NONE);
PlanParam BlockPicker_Lin_PlanParam(2.0f, 0.8f, 0.62f);                    
PidParam  BlockPicker_Lin_PosPid(3.0f, 0.4f, 0.0f, 0.05f, 0.0005f, NONE); 
PlanParam BlockPicker_Rot_PlanParam(2.0f, 2.0f, 4.93f);
PidParam  BlockPicker_Rot_PosPid(3.0f, 0.4f, 0.0f, 1.50f, 0.02f, NONE);

MitParam BlockPicker_Lift_HomeMit(+0.18f, 0.0f, 0.0f, 0.0f, 700.0f);
MitParam BlockPicker_Lin_HomeMit(-0.1f, 0.0f, 0.0f, 0.0f, 150.0f);
MitParam BlockPicker_Rot_HomeMit(-1.2f, 0.0f, 0.0f, 0.0f, 0.15f);
// 吸取机构速度环
PidParam BlockPicker_Extend_SpeedPid(3000.0f, 16600.0f, 0.0f, 10000.0f, 0.0f, IMCREATEMENT_OF_OUT);
PidParam BlockPicker_Align_SpeedPid (1500.0f, 2500.0f, 0.0f, 10000.0f, 0.0f, IMCREATEMENT_OF_OUT);
void RobotDevices_Init() {
    // can 总线初始化
    fdcan1_bus.init();
    fdcan2_bus.init();
    fdcan3_bus.init();

    VP_L_motor.init();
    VP_R_motor.init();
    VP_L_motor_controller.init(M2006_P38_SpeedPid, DDPT_PosPid);
    VP_R_motor_controller.init(M2006_P38_SpeedPid, DDPT_PosPid);
    DD_pantilt.init(Control_Improvement::COSPLAN, M2006_P38_PlanParam, DDPT_PosPid, DDPT_PosPid);

    EVP_motor.init();
    EClaw_motor.init();
    EVP_motor_controller.init(M2006_P38_SpeedPid, M2006_P38_PosPid);
    EClaw_motor_controller.init({1600.0f, 8600.0f, 0.0f, 8000.0f, 0.0f, IMCREATEMENT_OF_OUT}, M2006_P38_PosPid);
    // EVP.init(Control_Improvement::COSPLAN, M2006_P38_PlanParam, M2006_P38_PosPid);
    EClaw.init(Control_Improvement::COSPLAN, M2006_P38_PlanParam, M2006_P38_PosPid, M2006_P38_PosPid);

    DL_L_motor.init();
    DL_R_motor.init();
    DL_L_motor_controller.init(M3508_P19_SpeedPid, M3508_P19_PosPid);
    DL_R_motor_controller.init(M3508_P19_SpeedPid, M3508_P19_PosPid);
    const PidParam dlPosPid{3.5f, 0.8f, 0.0f, 1.0f, 0.001f, NONE};
    DL.init(Control_Improvement::COSPLAN, {0.35f, 0.35f, 0.6f}, dlPosPid, dlPosPid);

    ML_L_motor.init();
    ML_R_motor.init();
    ML_L_motor_controller.init(M2006_P38_SpeedPid, M2006_P38_PosPid);
    ML_R_motor_controller.init(M2006_P38_SpeedPid, M2006_P38_PosPid);
    // ML.init(Control_Improvement::COSPLAN, M2006_P38_PlanParam, M2006_P38_PosPid);

    Claw_motor.init();
    Claw_motor_controller.init(Claw_SpeedPid, M2006_P38_PosPid);
    PidParam clawPathPid = M2006_P38_PosPid;
    clawPathPid.deadband = 0.001f;  // 1 mm, below the 5 mm finish tolerance
    Claw.init(Control_Improvement::COSPLAN, M2006_P38_PlanParam, clawPathPid, dlPosPid);

    DD_pantilt.ConfigOptions({1}, {{.isEnableWrapped = true}});
    DD_pantilt.ConfigLimit({0, 1}, {{-12.0f * kDegToRad, 180.0f * kDegToRad}, {-180.0f * kDegToRad, 180.0f * kDegToRad}});
    DL.ConfigLimit({0}, {{0.0f, 0.730f}});
    EClaw.ConfigLimit({0}, {{0.0f, 0.4125f}});
    arm_skyandballs_axes.init(Control_Improvement::COSPLAN, M2006_P38_PlanParam, ArmLinear_PosPid, ArmLinear_PosPid);
    arm_skyandballs_axes.ConfigLimit({0, 1}, {{0.0f, 0.37625f}, {0.0f, 0.05f}});
    Claw.ConfigLimit({0}, {{0.0f, 0.045f}});
    
    DD_pantilt.ConfigAutoHome({0}, {DDPT_pitch_home});
    DL.ConfigAutoHome({0}, {DL_home});
    EClaw.ConfigAutoHome({0}, {EClaw_home});
    Claw.ConfigAutoHome({0}, {Claw_home});
    arm_skyandballs_axes.ConfigAutoHome({0, 1}, {arm_skyandballs_axes_home, arm_skyandballs_axes_home});
    
    DD_pantilt.ConfigFinishParam(0.015f, 0.08f);
    DL.ConfigFinishParam(0.005f, 0.05f);
    EClaw.ConfigFinishParam(0.01f, 0.005f);
    Claw.ConfigFinishParam(0.005f, 0.05f);
    arm_skyandballs_axes.ConfigFinishParam(0.005f, 0.05f);
    
    // Reference sample mechanism init (disabled on this board).

    blockpicker_lift_motor.init();
    blockpicker_extend_motor1.init();
    blockpicker_extend_motor2.init();
    blockpicker_align_motor1.init();
    blockpicker_align_motor2.init();
    blockpicker_lift_motor.setMotorTurqueConstant(0.3f * 20.0f / 16384.0f);
    blockpicker_extend_motor1.setMotorTurqueConstant(0.18f * 10.0f / 10000.0f);
    blockpicker_extend_motor2.setMotorTurqueConstant(0.18f * 10.0f / 10000.0f);
    blockpicker_align_motor1.setMotorTurqueConstant(0.18f * 10.0f / 10000.0f);
    blockpicker_align_motor2.setMotorTurqueConstant(0.18f * 10.0f / 10000.0f);
    blockpicker_lift_controller.init(M3508_P19_SpeedPid, BlockPicker_Lift_PosPid);
    blockpicker_extend_controller1.init(BlockPicker_Extend_SpeedPid, M2006_P38_PosPid);
    blockpicker_extend_controller2.init(BlockPicker_Extend_SpeedPid, M2006_P38_PosPid);
    blockpicker_align_controller1.init(BlockPicker_Align_SpeedPid, M2006_P38_PosPid);
    blockpicker_align_controller2.init(BlockPicker_Align_SpeedPid, M2006_P38_PosPid);
    blockpicker_lift_axis.init(Control_Improvement::COSPLAN,
                           BlockPicker_Lift_PlanParam,
                           BlockPicker_Lift_PosPid,
                           BlockPicker_Lift_PosPid);  
    blockpicker_extend_axis.init(Control_Improvement::COSPLAN,
                             BlockPicker_Lin_PlanParam,
                             BlockPicker_Lin_PosPid,
                             BlockPicker_Lin_PosPid);
    blockpicker_rad_axis.init(Control_Improvement::COSPLAN,
                          BlockPicker_Rot_PlanParam,
                          BlockPicker_Rot_PosPid,
                          BlockPicker_Rot_PosPid);
    blockpicker_lift_axis.ConfigLimit({0}, {{-0.095f, 0.0f}});
    blockpicker_lift_axis.ConfigFinishParam(0.02f, 0.05f);
    blockpicker_lift_axis.ConfigAutoHome({0}, {{BlockPicker_Lift_HomeMit, 0.0f}});
    
    blockpicker_extend_axis.ConfigLimit({0, 1}, {{0.002f, 0.199f}, {0.002f, 0.199f}});
    blockpicker_extend_axis.ConfigFinishParam(0.004f, 0.05f);
    blockpicker_extend_axis.ConfigAutoHome({0, 1},
                                           {{BlockPicker_Lin_HomeMit, 0.0f}, {BlockPicker_Lin_HomeMit, 0.0f}});

    blockpicker_rad_axis.ConfigFinishParam(0.03f, 0.20f); // 0.02rad / 0.2rad/s
    blockpicker_rad_axis.ConfigLimit({0, 1},
                                     {{-1.58f, 1.58f},
                                      {-1.58f, 1.58f}});
    blockpicker_rad_axis.ConfigAutoHome({0, 1},
                                        {{BlockPicker_Rot_HomeMit, 0.0f},
                                         {BlockPicker_Rot_HomeMit, 0.0f}});

    g_debug_printer.Register(0, &blockpicker_lift_motor);
    g_debug_printer.Register(1, &blockpicker_extend_motor1);
    g_debug_printer.Register(2, &blockpicker_extend_motor2);
    g_debug_printer.Register(3, &blockpicker_align_motor1);
    g_debug_printer.Register(4, &blockpicker_align_motor2);
    g_debug_printer.Register(0, &blockpicker_lift_axis.Axis_actual_pos_[0]);   
    g_debug_printer.Register(1, &blockpicker_extend_axis.Axis_actual_pos_[0]);   
    g_debug_printer.Register(2, &blockpicker_extend_axis.Axis_actual_pos_[1]);   
    g_debug_printer.Register(3, &blockpicker_rad_axis.Axis_actual_pos_[0]);   
    g_debug_printer.Register(4, &blockpicker_rad_axis.Axis_actual_pos_[1]);   
}
