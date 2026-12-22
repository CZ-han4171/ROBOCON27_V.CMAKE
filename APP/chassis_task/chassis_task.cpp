/**
 * @file chassis_task.cpp
 * @author 大帅将军
 * @brief 底盘任务实现
 * @version 0.1
 * @date 2026-04-21
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */

#include "chassis_task.h"
#include "Axis.hpp"
#include "ControlOptimize.hpp"
#include "Encoder.hpp"
#include "Motor.hpp"
#include "chassis_solution.hpp"
#include "chassis_lift_solution.hpp"
#include "chassis_types.hpp"
#include "com_config.hpp"
#include "robot_devices.hpp"
#include "pid_controller.hpp"
#include "TrajectTrack.hpp"
#include "TrajectParam.hpp"
#include "topic_pool.hpp"
#include "topics.hpp"
#include "tool.hpp"
#include "host_msgs.hpp"
#include <array>

// 任务句柄
osThreadId_t ChassisTaskHandle;
// osThreadId_t ChassisDataTaskHandle;

// 底盘控制命令订阅
static TypedTopicSubscriber<pub_chassis_cmd> chassis_cmd_sub("chassis_cmd", 8);
pub_chassis_cmd chassis_sub_cmd{};

static TypedTopicSubscriber<pub_chassis_lift_cmd> chassis_lift_cmd_sub("chassis_lift_cmd", 8);
pub_chassis_lift_cmd chassis_lift_sub_cmd{};

TypedTopicSubscriber<pub_imu_data> chassis_imu_data_sub("imu_data",8);
pub_imu_data chassis_imu_sub_msg{};

TypedTopicSubscriber<pub_RM_Data> chassis_rm_sub("rm", 8);
pub_RM_Data chassis_rm_cmd{};
pub_RM_Data chassis_rm_last_cmd{};

// TypedTopicPublisher<Chassis_data> position_data_pub("position_data");
Chassis_data position_data_pub_cmd{};

TypedTopicPublisher<Chassis_data> chassis_data_pub("chassis_data");
Chassis_data chassis_data_pub_cmd;


std::array<OmniChassis<4>::Geometry, 4> OmniChassisParam{
    {{0.129f,0.241955f,0.241955f, M_PI*3.0f/4.0f},
    {0.129f, 0.241955f, -0.241955f, M_PI/4.0f},
    {0.129f,-0.241955f, 0.241955f,-M_PI*3.0f/4.0f},
    {0.129f,-0.241955f,-0.241955f,-M_PI/4.0f}}
};

bool imu_init = false;
float chassis_yaw_rad{0};
float imu_zero{0};

OmniChassis OmniChassis_solve(Omni_Chassis,chassis_data_pub_cmd,OmniChassisParam);
OmniChassisAxis OmniChassisAxis_solve(OmniChassis_solve);
ChassisLift ChassisLift_solve(chassis_Lift,LiftDrive,chassis_data_pub_cmd);

TrajectTrack TrajectTrack_solve( {Control_Improvement::NONE},
                                 {},
                                 {3.3f,0.5f,0.05f,10.0f,0.01f,NONE},
                                 {3.3f,0.5f,0.05f,10.0f,0.01f,NONE});

ControlOptimizer<1> chassis_omega_optimizer;
PidParam track_omega{5.30f,0.3f,0.55f,MAX_VELOCITY_ANGULAR*0.75,0.01f,Integral_Limit};

static inline void chassisInit() {

    OmniChassis_solve.InitMatrix();

    chassis_omega_optimizer.init(Control_Improvement::SPEEDPLAN, 
                                 {M_PI,M_PI,M_PI},
                                 track_omega,track_omega); // 初始已到位时也需要 PID 保持航向
    OmniChassisAxis_solve.init(Control_Improvement::SPEEDPLAN,
                                {1.0f,1.0f,1.5f},
                                {3.0f,0.6f,0.01f,1.5f,0.0f,NONE},
                                {3.0f,0.6f,0.01f,1.5f,0.0f,NONE});

    TrajectTrack_solve.sendChassisdata(chassis_data_pub_cmd);
    TrajectTrack_solve.registerTraject(0, rc27_route_379892c6::trajectory);
}
void Position_Data_solution();
void ChassisDataProcess();

void chassisTask(void *argument) {
    TickType_t currentTime = xTaskGetTickCount();

    chassisInit();

    for (;;) {

        const bool was_locked = chassis_sub_cmd.mode == ChassisMode::LockAngle;
        const float last_target = chassis_sub_cmd.yaw;
        if (chassis_cmd_sub.TryGet(&chassis_sub_cmd)) {}
        if (chassis_lift_cmd_sub.TryGet(&chassis_lift_sub_cmd)) {}

        Position_Data_solution();
        ChassisDataProcess();
        
        switch (chassis_sub_cmd.mode){
            case ChassisMode::LockAngle : {
                // 换向时选最短路径，转动中按规划角展开反馈，避免跨 ±180° 跳变。
                if(!was_locked) chassis_omega_optimizer.Reset_is_init();
                const float target = chassis_sub_cmd.yaw;
                const float ref = was_locked && target == last_target ? chassis_omega_optimizer.GetPosRef()[0] : target;
                const float yaw = ref + Warp_ToRange(chassis_data_pub_cmd.yaw - ref, -M_PI, M_PI);
                chassis_omega_optimizer.Run({target}, {yaw});
                chassis_sub_cmd.w = chassis_omega_optimizer.GetSpeedOutput()[0];
                OmniChassisAxis_solve.setAxisSpeed({chassis_sub_cmd.vx,chassis_sub_cmd.vy,chassis_sub_cmd.w});
                break;
            }
            case ChassisMode::SpeedCtrl : {
                OmniChassisAxis_solve.setAxisSpeed({chassis_sub_cmd.vx,chassis_sub_cmd.vy,chassis_sub_cmd.w});
                break;
            }
            case ChassisMode::PosCtrl : {
                OmniChassisAxis_solve.setAxisPos({chassis_sub_cmd.x,chassis_sub_cmd.y,chassis_sub_cmd.yaw});
                break;
            }
            case ChassisMode::TrajectCtrl : {
                TrajectTrack_solve.setTraject(0);
                TrajectTrack_solve.update();
                OmniChassisAxis_solve.setAxisSpeed(TrajectTrack_solve.getChassis_velocity());
                break;
            }
            default: 
                break;
        }

        // 无论有没有新命令，都持续执行解算
        // OmniChassis_solve.run(chassis_sub_cmd);
        ChassisLift_solve.run(chassis_lift_sub_cmd);
        vTaskDelayUntil(&currentTime, 1);
    }
}

void Position_Data_solution(){

    static LiftState Lift_state_traget{};
    static LiftState Lift_state{};
    static LiftState lift_state_last{};

    if(Lift_state != LiftState::Running)lift_state_last = Lift_state;
    Lift_state = ChassisLift_solve.getLiftState();
    Lift_state_traget = ChassisLift_solve.getAimLiftState();

    if(Lift_state == LiftState::Collapse || Lift_state == LiftState::Crouh){
        position_data_pub_cmd = OmniChassis_solve.getPositionData();
    }else if(Lift_state == LiftState::FrontHold || Lift_state == LiftState::HindHold || Lift_state == LiftState::HoldUp){
        position_data_pub_cmd = ChassisLift_solve.getPositionData();
    }else if(Lift_state == LiftState::Running){
        if(lift_state_last == LiftState::Crouh){
            if(Lift_state_traget == LiftState::HoldUp){
                position_data_pub_cmd = ChassisLift_solve.getPositionData();
            }else {
                position_data_pub_cmd = OmniChassis_solve.getPositionData();
            }
        }else if(lift_state_last == LiftState::FrontHold || lift_state_last == LiftState::HindHold){
            if(Lift_state_traget == LiftState::Crouh || Lift_state_traget == LiftState::Collapse){
                position_data_pub_cmd = OmniChassis_solve.getPositionData();
            }else if(Lift_state_traget == LiftState::HoldUp){
                position_data_pub_cmd = ChassisLift_solve.getPositionData();
            }
        }else if(lift_state_last == LiftState::HoldUp){
            position_data_pub_cmd = ChassisLift_solve.getPositionData();
        }else if(lift_state_last == LiftState::Collapse){
            position_data_pub_cmd = OmniChassis_solve.getPositionData();
        }
    }

    // position_data_pub.Publish(position_data_pub_cmd);
}


extern USB_LidarPose usb_lidar_pose;
static TypedTopicSubscriber<LidarPose> LidarPose_sub("lidar_pose", 8);
static LidarPose LidarPose_sub_cmd{};
// static TypedTopicSubscriber<Chassis_data> position_data_sub("position_data",8);
// static Chassis_data position_data_sub_cmd;
// void ChassisDataTask(void *argument) {
//     TickType_t currentTime = xTaskGetTickCount();

//     for(;;){
//         if(chassis_imu_data_sub.TryGet(&chassis_imu_sub_msg)){
//             if(!imu_init){
//                 imu_zero = chassis_imu_sub_msg.yaw_rad;
//                 imu_init = true;
//             }
//             chassis_yaw_rad = chassis_imu_sub_msg.yaw_rad - imu_zero;
//         }
//         // if(position_data_sub.TryGet(&position_data_sub_cmd));
//         if(LidarPose_sub.TryGet(&LidarPose_sub_cmd)){
//             chassis_data_pub_cmd.x = LidarPose_sub_cmd.x;
//             chassis_data_pub_cmd.y = LidarPose_sub_cmd.y;
//         }else {
//             chassis_data_pub_cmd = position_data_pub_cmd;
//         }
//         chassis_data_pub_cmd = position_data_pub_cmd;
//         chassis_data_pub_cmd.yaw = chassis_yaw_rad;
//         chassis_data_pub.Publish(chassis_data_pub_cmd);
//         vTaskDelayUntil(&currentTime, 1);
//     }
// }

void ChassisDataProcess(){

    if(chassis_imu_data_sub.TryGet(&chassis_imu_sub_msg)){
        if(!imu_init){
            imu_zero = chassis_imu_sub_msg.yaw_rad;
            imu_init = true;
        }
        chassis_yaw_rad = chassis_imu_sub_msg.yaw_rad - imu_zero;
    }
    // if(position_data_sub.TryGet(&position_data_sub_cmd));
    chassis_data_pub_cmd = position_data_pub_cmd;
    if(LidarPose_sub.TryGet(&LidarPose_sub_cmd)){
        chassis_data_pub_cmd.x = LidarPose_sub_cmd.x;
        chassis_data_pub_cmd.y = LidarPose_sub_cmd.y;
    }
    chassis_data_pub_cmd.yaw = chassis_yaw_rad;
    chassis_data_pub.Publish(chassis_data_pub_cmd);
}
