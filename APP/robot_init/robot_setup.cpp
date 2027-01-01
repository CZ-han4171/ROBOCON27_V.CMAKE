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
#include "topic_pool.hpp"
#include "topics.hpp"
#include "robot_devices.hpp"
#include "robot_params.hpp"
#include "debug_printer.hpp"
#include <array>
#include <math.h>
#include <sys/types.h>

PidParam M2006_P38_SpeedPid(3000.0f, 8000.0f, 0.0f, 10000.0f, 0.0f, IMCREATEMENT_OF_OUT);
PidParam M2006_P38_PosPid(3.0f,0.4f,0.01f,5*M_PI,0.5f*kDegToRad,NONE);
PlanParam M2006_P38_PlanParam(M_PI,M_PI,10*M_PI);

PidParam M3508_P19_SpeedPid(2300.0f, 5600.0f, 0.0f, 18000.0f, 0.1f, IMCREATEMENT_OF_OUT);
PidParam M3508_P19_PosPid(3.0f,0.4f,0.01f,2*M_PI,0.5f*kDegToRad,NONE);
PlanParam M3508_P19_PlanParam(4.0f*M_PI,4.0f*M_PI,10*M_PI);

PidParam U8Lite_SpeedPid(100.0f,200.0f,0.0f,30000.0f,0.0f,IMCREATEMENT_OF_OUT);
PidParam U8Lite_PosPid(3.0f,0.4f,0.01f,2*M_PI,0.5f*kDegToRad,NONE);
PlanParam U8Lite_PlanParam(4.0f*M_PI,4.0f*M_PI,10*M_PI);

PidParam SwerveSteer_M2006_SpeedPid(3000.0f, 16600.0f, 0.0f, 10000.0f, 0.0f, IMCREATEMENT_OF_OUT);
PidParam SwerveSteer_M2006_PosPid(3.0f,0.8f,0.0f,25.0f*M_PI,0.05f*kDegToRad,NONE);
PlanParam SwerveSteer_M2006_PlanParam(100.0f*M_PI,100.0f*M_PI, 10.0f*M_PI);

PidParam Lift_M3508_SpeedPid(2300.0f, 5600.0f, 0.0f, 18000.0f, 0.0f, IMCREATEMENT_OF_OUT);

MitParam AutoHomeParam_meter(-0.3f,0.0f,0.0f,0.0f,200.0f);
MitParam AutoHomeParam_rad(-M_PI,0.0f,0.0f,0.0f,1.0f);

extern DebugPrinter g_debug_printer;
extern Chassis_data chassis_data_pub_cmd;

void RobotDevices_Init() {
    // can 总线初始化
    fdcan1_bus.init();
    fdcan2_bus.init();
    fdcan3_bus.init();

    chassis_motor1.init();
    chassis_motor2.init();
    chassis_motor3.init();
    chassis_motor4.init();
    chassis_controller1.init(M3508_P19_SpeedPid,M3508_P19_PosPid);
    chassis_controller2.init(M3508_P19_SpeedPid,M3508_P19_PosPid);
    chassis_controller3.init(M3508_P19_SpeedPid,M3508_P19_PosPid);
    chassis_controller4.init(M3508_P19_SpeedPid,M3508_P19_PosPid);
    Omni_Chassis.init(Control_Improvement::NONE,{}, {}, {});

    chassis_lift_motor1.init();
    chassis_lift_motor2.init();
    chassis_lift_motor3.init();
    chassis_lift_motor4.init();
    chassis_lift_controller1.init({2300.0f, 5600.0f, 0.0f, 18000.0f, 0.0f, IMCREATEMENT_OF_OUT},M3508_P19_PosPid);
    chassis_lift_controller2.init({2300.0f, 5600.0f, 0.0f, 18000.0f, 0.0f, IMCREATEMENT_OF_OUT},M3508_P19_PosPid);
    chassis_lift_controller3.init({2300.0f, 5600.0f, 0.0f, 18000.0f, 0.0f, IMCREATEMENT_OF_OUT},M3508_P19_PosPid);
    chassis_lift_controller4.init({2300.0f, 5600.0f, 0.0f, 18000.0f, 0.0f, IMCREATEMENT_OF_OUT},M3508_P19_PosPid);
    chassis_Lift.init(Control_Improvement::COSPLAN,
                    {12.0f,15.0f,1.1f},
                    {3.0f,0.6f,0.01f,2*M_PI,0.0f,NONE},
                    {3.0f,0.6f,0.01f,2*M_PI,0.0f,NONE});
    chassis_Lift.ConfigAutoHome({0,1},
                                {{AutoHomeParam_meter,-chassis_lift_max_front_height},{AutoHomeParam_meter,-chassis_lift_max_hind_height}});
    chassis_Lift.ConfigLimit({0,1},
                             {{chassis_lift_limit_min,chassis_lift_limit_max},{chassis_lift_limit_min,chassis_lift_limit_max}});
    chassis_Lift.ConfigFinishParam(0.05f, 0.05f);

    lift_Drive_motor1.init();
    lift_Drive_motor2.init();
    lift_Drive_controller1.init(M2006_P38_SpeedPid,M2006_P38_PosPid);
    lift_Drive_controller2.init(M2006_P38_SpeedPid,M2006_P38_PosPid);
    LiftDrive.init(Control_Improvement::NONE,{}, {}, {});

    g_debug_printer.Register(0, &chassis_data_pub_cmd.x);
    g_debug_printer.Register(1, &chassis_data_pub_cmd.y);
    g_debug_printer.Register(2, &chassis_data_pub_cmd.yaw);
    // g_debug_printer.Register(3, &chassis_Lift.Axis_actual_pos_optimizer_in_[0]);
    // g_debug_printer.Register(4, &chassis_Lift.Axis_traget_pos_optimizer_in_[1]);
    // g_debug_printer.Register(5, &chassis_Lift.Axis_actual_pos_optimizer_in_[1]);
    // g_debug_printer.Register(6, &chassis_Lift.Axis_traget_pos_optimizer_in_[2]);
    // g_debug_printer.Register(7, &chassis_Lift.Axis_actual_pos_optimizer_in_[2]);
    // g_debug_printer.Register(8, &chassis_Lift.Axis_traget_pos_optimizer_in_[3]);
    // g_debug_printer.Register(9, &chassis_Lift.Axis_actual_pos_optimizer_in_[3]);
 }
