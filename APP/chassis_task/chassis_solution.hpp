/**
 * @file chassis_solution.hpp
 * @author CZhan
 * @brief 底盘解算方案，X型全向轮运动学解算
 * @version 1.0
 * @date 2026-11-19
 *
 * @copyright Copyright (c) 2026
 *
 * @attention : 底盘解算
 * @note :
 * @versioninfo :
 */
#pragma once

#include "Axis.hpp"
#include "Eigen/Core"
#include "Encoder.hpp"
#include "Motor.hpp"
#include "bsp_dwt.h"
#include "pid_controller.hpp"
#include "topic_pool.hpp"
#include "topics.hpp"
#include "tool.hpp"

#include "chassis_types.hpp"

#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <math.h>

template <std::size_t WheelCount>
class OmniChassis {
public:

    struct Geometry {
        float wheel_diameter_m;
        float x_m;
        float y_m;
        float rolling_angle_rad;
        

        Geometry(float wheel_diameter = 0.129f,
                 float x = 0.0f,float y = 0.0f,
                 float rolling_angle = 0.0f)
            : wheel_diameter_m(wheel_diameter),
              x_m(x),y_m(y),
              rolling_angle_rad(rolling_angle) {}
    };

    // 轮序固定为 [左上, 右上, 左下, 右下]
    OmniChassis(GeneralAxis<4,4> &OmniWheels,
                Chassis_data &chassis_data_in,
                const std::array<Geometry,WheelCount> geometries)
        : OmniWheels_{OmniWheels},
          chassis_data_in_(chassis_data_in),
          geometries_(geometries) {
    }

    void InitMatrix(){
        is_init = false;

        KinematicsMatrix kinematics_matrix_tmp;
        for( std::size_t i = 0 ; i < WheelCount ; ++i){
            if(!std::isfinite(geometries_[i].wheel_diameter_m) || 
               !std::isfinite(geometries_[i].x_m) || !std::isfinite(geometries_[i].y_m) || 
               !std::isfinite(geometries_[i].rolling_angle_rad) || 
               geometries_[i].wheel_diameter_m <= 0.0f){
                return;
            }

            const float Cos = cosf(geometries_[i].rolling_angle_rad);
            const float Sin = sinf(geometries_[i].rolling_angle_rad);

            kinematics_matrix_tmp(i,0) = Cos;
            kinematics_matrix_tmp(i,1) = Sin;
            kinematics_matrix_tmp(i,2) = geometries_[i].x_m*Sin - geometries_[i].y_m*Cos;
        }

        Eigen::ColPivHouseholderQR<KinematicsMatrix> qr(kinematics_matrix_tmp);
        if (qr.rank() != 3)return;

        kinematics_matrix_ = kinematics_matrix_tmp;
        forward_matrix_ = qr.solve(Eigen::Matrix<float, WheelCount, WheelCount>::Identity());

        is_init = true;
    }

    // 运动学正解
    Chassis_data forwardKinematics(Chassis_data chassis_data_in) const {
        Chassis_data chassis_data_tmp{};

        WheelSpeed Wheel_actual_speed_meter;

        for( std::size_t i = 0 ; i < WheelCount ; ++i ){
            float volatile_linear = Wheel_actual_speed_rad[i]*geometries_[i].wheel_diameter_m*0.5f;
            Wheel_actual_speed_meter(i) = volatile_linear;
        }

        const BodyVector actual = forward_matrix_*Wheel_actual_speed_meter;

        const float kCosYaw = cosf(chassis_data_in.yaw);
        const float kSinYaw = sinf(chassis_data_in.yaw);

        chassis_data_tmp.vx =  actual(0)*kCosYaw - actual(1)*kSinYaw;
        chassis_data_tmp.vy =  actual(0)*kSinYaw + actual(1)*kCosYaw;
        chassis_data_tmp.w  =  actual(2);

        chassis_data_tmp.x  = chassis_data_in.x + chassis_data_tmp.vx*dt;
        chassis_data_tmp.y  = chassis_data_in.y + chassis_data_tmp.vy*dt;
        chassis_data_tmp.yaw= chassis_data_in.yaw;

        return chassis_data_tmp;
    }

    // 运动学逆解：输入底盘速度命令，输出每个轮子的目标角速度(rad/s)
    std::array<float, 4> inverseKinematics(Chassis_data chassis_data_in,
                                           const Velocity_data &cmd) const {
        BodyVector body_vector_tmp;

        float rm_angle_rad = atan2(cmd.vy, cmd.vx);
        float v_aim = sqrt(cmd.vx * cmd.vx + cmd.vy * cmd.vy);

        const float kCos = cosf(rm_angle_rad - chassis_data_in.yaw);
        const float kSin = sinf(rm_angle_rad - chassis_data_in.yaw);

        body_vector_tmp(0) = v_aim * kCos;
        body_vector_tmp(1) = v_aim * kSin;
        body_vector_tmp(2) = cmd.w;
        WheelSpeed wheel_volatiles = kinematics_matrix_*body_vector_tmp;

        std::array<float,WheelCount> volatiles;
        for( std::size_t i = 0 ; i < WheelCount ; ++i){
            volatiles[i] = wheel_volatiles(i) / (0.5f * geometries_[i].wheel_diameter_m);
        }
        return volatiles;
    }

    // 输入底盘速度命令，完成 解算→Axis速度设置
    void run(const Velocity_data &cmd) {
        if(!is_init) return ;

        dt = DWT_GetDeltaT(&DWT_CNT);
        Wheel_traget_speed_rad = inverseKinematics(chassis_data_in_,cmd);
        OmniWheels_.setAxisSpeed(Wheel_traget_speed_rad);
        Wheel_actual_speed_rad = OmniWheels_.getAxisSpeed();

        chassis_date_out_ = forwardKinematics(chassis_data_in_);
    }

    Chassis_data getPositionData(){ return chassis_date_out_; }
    Chassis_data getChassisData(){ return chassis_data_in_; }

private:
    using KinematicsMatrix = Eigen::Matrix<float, WheelCount, 3>;
    using ForwardMatrix    = Eigen::Matrix<float, 3, WheelCount>;
    using WheelSpeed       = Eigen::Matrix<float, WheelCount, 1>;
    using BodyVector       = Eigen::Matrix<float, 3, 1>;

    GeneralAxis<4,4>& OmniWheels_;
    Chassis_data& chassis_data_in_;
    std::array<Geometry, WheelCount> geometries_{};

    bool is_init = false;

    KinematicsMatrix kinematics_matrix_;
    ForwardMatrix forward_matrix_;

    std::array<float, WheelCount> Wheel_traget_speed_rad;
    std::array<float, WheelCount> Wheel_actual_speed_rad;

    WheelSpeed Wheel_traget_speed_rad_matrix_;
    WheelSpeed Wheel_actual_speed_rad_matrix_;

    
    Chassis_data chassis_date_out_{};

    float dt;
    uint32_t DWT_CNT;
    
};

template <std::size_t WheelCount>
class OmniChassisAxis : public AxisBase<3,3>{
public:
    explicit OmniChassisAxis(OmniChassis<WheelCount>& OmniChassis_solve) : OmniChassis_solve_(OmniChassis_solve) {
        this->ConfigOptions({2}, {{true}});
    }

    void setAxisPos(ControlFloatArray target,
                    std::optional<float> T = std::nullopt) override {
        UpdateAxisData();
        Special_solve(target);  // 限位、航向最短角度处理
        Axis_traget_pos_ = target;
        optimizer_.Run(target, Axis_actual_pos_, T);
        dispatchCommand(ControlMode::PosCtrl);
    }

    void UpdateAxisData() override {
        this->dt = DWT_GetDeltaT(&this->DWT_CNT);
        chassis_data = OmniChassis_solve_.getChassisData();
        this->Axis_actual_pos_ = {chassis_data.x,chassis_data.y,chassis_data.yaw};
        this->Axis_actual_speed_ = {chassis_data.vx,chassis_data.vy,chassis_data.w};

        this->Axis_actual_pos_optimizer_in_ = this->Axis_actual_pos_;
        this->Axis_actual_speed_optimizer_in_ = this->Axis_actual_speed_;
    }

    void dispatchCommand(ControlMode ctrl_mode) override {
        switch (ctrl_mode) {
            case ControlMode::PosCtrl:{
                OmniChassis_solve_.run({this->optimizer_.GetSpeedOutput()[0],this->optimizer_.GetSpeedOutput()[1],this->optimizer_.GetSpeedOutput()[2]});
                break;
            }
            case ControlMode::SpeedCtrl:{
                OmniChassis_solve_.run({this->Axis_traget_speed_[0],this->Axis_traget_speed_[1],this->Axis_traget_speed_[2]});
                break;
            }
            case ControlMode::MitCtrl:{

                break;
            }
            default: 
                break;
        }
    };

private:
    Chassis_data chassis_data;
    OmniChassis<WheelCount>& OmniChassis_solve_;
};


// class SwerveChassis4 {
// public:
//     enum WheelIndex : size_t {
//         kOne = 0,
//         kTwo = 1,
//         kThree = 2,
//         kFour = 3,
//         kWheelCount = 4,
//     };

//     enum SwerveDirection : int8_t {
//         kPositive = 1,
//         kNegative = -1,
//     };

//     struct Geometry {
//         float_t wheel_diameter_m; // 轮径
//         Vec2_t wheel_position_m;   // 舵轮定位

//         Geometry(float wheel_diameter = 0.8f,
//                  Vec2_t wheel_position = {.x = 0.1915f,.y = 0.208f})
//             : wheel_diameter_m(wheel_diameter),
//               wheel_position_m(wheel_position) {}
//     };

//     // 轮序固定为 [左上, 右上, 左下, 右下]
//     SwerveChassis4(RotaryAxis<1,1> &DriveMotor_1, RotaryAxis<1,1> &DriveMotor_2, RotaryAxis<1,1> &DriveMotor_3, RotaryAxis<1,1> &DriveMotor_4,
//                    RotaryAxis<1,1> &SteerMotor_1, RotaryAxis<1,1> &SteerMotor_2, RotaryAxis<1,1> &SteerMotor_3, RotaryAxis<1,1> &SteerMotor_4,
//                    BRT38B     &Encoder_1,    BRT38B     &Encoder_2,    BRT38B     &Encoder_3,    BRT38B     &Encoder_4)
//         : DriveMotors_{&DriveMotor_1, &DriveMotor_2, &DriveMotor_3, &DriveMotor_4},
//           SteerMotors_{&SteerMotor_1, &SteerMotor_2, &SteerMotor_3, &SteerMotor_4},
//           Encoders_{&Encoder_1, &Encoder_2, &Encoder_3, &Encoder_4}
//         {
//         setWheelDirectionSign({SwerveDirection::kPositive, SwerveDirection::kPositive, SwerveDirection::kPositive, SwerveDirection::kPositive});
//     }

//     void configureGeometries(const std::array<Geometry, kWheelCount> &Geometries) {
//         for (size_t i = 0; i < Geometries_.size(); ++i) {
//             Geometries_[i] = Geometries[i];
//         }
//     }

//     void setWheelDirectionSign(const std::array<SwerveDirection, 4> &direction_sign) {
//         direction_sign_ = direction_sign;
//     }

//     // 运动学逆解：输入底盘速度命令，输出每个轮子的目标角速度(rad/s)和航向电机角度(rad)
//     void solveWheelRadPerSec(const pub_chassis_cmd &cmd){
//         const float vx = cmd.linear_x_;
//         const float vy = cmd.linear_y_;
//         const float wz = cmd.omega_;

//         for (size_t i = 0; i < kWheelCount; ++i){
//             Vec2_t Swerve_speed{0,0};
//             Swerve_speed.x = vx - wz*Geometries_[i].wheel_position_m.y;
//             Swerve_speed.y = vy + wz*Geometries_[i].wheel_position_m.x;

//             const float mps_to_rad_s =  2.0f / Geometries_[i].wheel_diameter_m;
//             target_speed_rad_s_[i]  = sqrtf(Swerve_speed.x*Swerve_speed.x + Swerve_speed.y*Swerve_speed.y)*mps_to_rad_s;
//             target_raw_steer_rad[i] = atan2f(Swerve_speed.y, Swerve_speed.x);

//             // SteerMotors_[i]->UpdateAxisPos(Encoders_[i]->getSumPos_rad());
//             SteerMotors_[i]->UpdateAxisData();
//             const float angle_offset = (direction_sign_[i] == SwerveDirection::kNegative)?M_PI:0.0f;
//             actual_steer_motor_rad[i] = Warp_ToRange(SteerMotors_[i]->getAxisSinglePos_rad()[0] + angle_offset, -M_PI, M_PI);
//             if( Swerve_speed.x == 0.0f && Swerve_speed.y == 0.0f){
//                 target_raw_steer_rad[i] = target_raw_steer_rad_last[i];
//             }else{
//                 if(abs(Warp_ToRange(target_raw_steer_rad[i] - actual_steer_motor_rad[i], -M_PI, M_PI)) > M_PI_2){
//                     direction_sign_[i] = (direction_sign_[i] == SwerveDirection::kNegative) ? SwerveDirection::kPositive : SwerveDirection::kNegative;
//                 }
//                 const float angle_offset = (direction_sign_[i] == SwerveDirection::kNegative)?M_PI:0.0f;
//                 target_steer_motor_rad[i] = Warp_ToRange(target_raw_steer_rad[i] + angle_offset, -M_PI, M_PI);
//             }
//             float steer_error = Warp_ToRange(target_steer_motor_rad[i] - SteerMotors_[i]->getAxisSinglePos_rad()[0], -M_PI, M_PI);
//             watch[i] = steer_error;
//             float scale = fmaxf(0.0f, cosf(steer_error));
//             target_speed_rad_s_[i] *= direction_sign_[i]*scale;

//             target_raw_steer_rad_last[i] = target_raw_steer_rad[i];
//         }
//     }

//     // 输入底盘速度命令，完成 解算→PID→setMotorCmd
//     void run(const pub_chassis_cmd &cmd) {
//         solveWheelRadPerSec(cmd);
//         for (size_t i = 0; i < kWheelCount; ++i) {
//             float DriveSpeed_In = target_speed_rad_s_[i] + SteerMotors_[i]->getAxisSpeed_rad()[0]/DriveMotors_[i]->getMotorPerOutput()[0];
//             DriveMotors_[i]->setAxisSpeed_rad_s({DriveSpeed_In});
//             SteerMotors_[i]->setAxisSinglePos_rad({target_steer_motor_rad[i]});
//             // SteerMotors_[i]->setAxisPos_rad(target_steer_motor_rad[i],Encoders_[i]->getSumPos_rad());
//         }
//     }

//     const std::array<float, 4> &targetRADPerSec() const { return target_speed_rad_s_; }

//     float watch[10];

// private:
//     static constexpr float kPi = 3.14159265358979323846f;

//     static void applyPidParam(PID_t &pid, const PidParam &param) {
//         pid = {};
//         pid.Kp = param.kp;
//         pid.Ki = param.ki;
//         pid.Kd = param.kd;
//         pid.MaxOut = param.max_out;
//         pid.DeadBand = param.deadband;
//         pid.Improve = param.improve;
//         PID_Init(&pid);
//     }

//     std::array<RotaryAxis<1,1> *, 4> DriveMotors_{};
//     std::array<RotaryAxis<1,1> *, 4> SteerMotors_{};
//     std::array<BRT38B *, 4> Encoders_{};
//     std::array<Geometry, kWheelCount> Geometries_{};
//     std::array<SwerveDirection, kWheelCount> direction_sign_{};
//     std::array<float, kWheelCount> target_speed_rad_s_{};
//     std::array<float, kWheelCount> target_raw_steer_rad{};
//     std::array<float, kWheelCount> target_raw_steer_rad_last{};
//     std::array<float, kWheelCount> target_steer_motor_rad{};
//     std::array<float, kWheelCount> actual_steer_motor_rad{};
// };