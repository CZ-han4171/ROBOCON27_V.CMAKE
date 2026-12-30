/**
 * @file chassis_lift_solution.hpp
 * @author CZhan
 * @brief 
 * @version 1.0
 * @date 2026-11-19
 *
 * @copyright Copyright (c) 2026
 *
 * @attention : 
 * @note :
 * @versioninfo :
 */
#pragma once

#include "Axis.hpp"
#include "bsp_dwt.h"
#include "chassis_solution.hpp"
#include "robot_params.hpp"
#include "ControlOptimize.hpp"
#include "Encoder.hpp"
#include "photogate.hpp"
#include "Motor.hpp"
#include "MotorControl.hpp"
#include "pid_controller.hpp"
#include "topic_pool.hpp"
#include "tool.hpp"

#include "chassis_types.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <math.h>

class ChassisLift {
public:
    struct Geometry {
        float wheel_diameter_m; // 轮径
        Geometry(float wheel_diameter = 0.04f)
            : wheel_diameter_m(wheel_diameter){}
    };

    enum ControlMode : size_t {
        PosCtrl,
        SpeedCtrl,
        MitCtrl
    };

    enum class AutoUpState : size_t {
        StepOne,
        StepTwo,
        StepThree,
        StepFour,
        StepFive,
    };

    enum class AutoDownState : size_t {
        StepOne,
        StepTwo,
        StepThree,
        StepFour,
        StepFive,
        StepSix,
    };

    ChassisLift( GeneralAxis<2,4> &Lift_legs , 
                 GeneralAxis<1,2> &Lift_Drive,
                 Chassis_data& chassis_data_in,
                 std::array<Photogate* ,4> photogates,
                 const Geometry &geometry = Geometry())
                :Lift_Legs_{Lift_legs},
                 Lift_Drive_{Lift_Drive},
                 chassis_data_in_{chassis_data_in},
                 photogates_{photogates},
                 geometry_{geometry}{
    }

    Chassis_data forwardKinematics(Chassis_data chassis_data_in) const {
        Chassis_data chassis_data_tmp{};

        const float kCosYaw = cosf(chassis_data_in.yaw);
        const float kSinYaw = sinf(chassis_data_in.yaw);

        // const float rad_s_to_mps = geometry_.wheel_diameter_m / 2.0f;
        // const float vx_body = drive_actual_rad_s*rad_s_to_mps;
        const float vx_body = drive_actual_speed_m_s;
        const float vy_body = 0.0f;
        const float w_body  = 0.0f;

        chassis_data_tmp.vx =  vx_body*kCosYaw - vy_body*kSinYaw;
        chassis_data_tmp.vy =  vx_body*kSinYaw + vy_body*kCosYaw;
        chassis_data_tmp.w  =  w_body;

        chassis_data_tmp.x  = chassis_data_in.x + chassis_data_tmp.vx*dt;
        chassis_data_tmp.y  = chassis_data_in.y + chassis_data_tmp.vy*dt;
        chassis_data_tmp.yaw= chassis_data_in.yaw;

        return chassis_data_tmp;
    }

    void run(pub_chassis_lift_cmd &cmd){
        dt = DWT_GetDeltaT(&DWT_CNT);

        for( std::size_t i = 0 ; i < 4 ; ++i ){
            photogates_[i]->Update();
        }
        switch (cmd.mode) {
            case LiftControl::AUTOUP:{
                AutoUpSolve(cmd);
                break;
            }
            case LiftControl::AUTODOWN:{
                AutoDownSolve(cmd);
                break;
            }
            case LiftControl::UPHILL:{
                UpHillSolve(cmd);
                break;
            }
            case LiftControl::MANUAL:{
                improvement_ = Control_Improvement::COSPLAN;
                lift_traget_state_ = cmd.Manual_param.traget;
                complete_time = 1.5f;
                drive_traget_speed_m_s = cmd.Manual_param.drive_speed;
                break;
            }
            case LiftControl::COLLAPSE:{
                improvement_ = Control_Improvement::COSPLAN;
                lift_traget_state_ = LiftState::Collapse;
                complete_time = 1.0f;
                drive_traget_speed_m_s = 0.0f;
                break;
            }
            default:
                break;
        }

        Lift_Legs_.optimizer_.ConfigImprovement(improvement_);
        Lift_Legs_.setAxisPos(Lift_state_to_height[lift_traget_state_],complete_time);
        // Lift_Legs_.setAxisSpeed({0.0f,0.0f});
        drive_traget_rad_s = 2.0f*drive_traget_speed_m_s/geometry_.wheel_diameter_m;
        Lift_Drive_.setAxisSpeed({drive_traget_rad_s});

        front_leg_actual_height_m = Lift_Legs_.getAxisPos()[0];
        hind_leg_actual_height_m = Lift_Legs_.getAxisPos()[1];
        if(Lift_Legs_.getAxisfinish()){
            lift_actual_state_ = lift_traget_state_;
        }else if(lift_actual_state_ != lift_traget_state_){
            lift_actual_state_ = LiftState::Running;
        }

        drive_actual_rad_s = Lift_Drive_.getAxisSpeed()[0];
        drive_actual_speed_m_s = drive_actual_rad_s*geometry_.wheel_diameter_m/2.0f;
        chassis_data_out_ = forwardKinematics(chassis_data_in_);

        feedback_.state = lift_actual_state_;
        feedback_.drive_speed = drive_actual_speed_m_s;

        cmd_last_ = cmd;
    }

    float getDriveSpeed(){ return drive_traget_speed_m_s; }

    LiftState getLiftState(){ return lift_actual_state_; }
    LiftState getAimLiftState(){ return lift_traget_state_; }

    Chassis_data getPositionData(){ return chassis_data_out_; }
    Chassis_data getChassisData(){ return chassis_data_in_; }

    pub_chassis_lift_feedback getfeedback(){ return feedback_;}

private:
    void AutoUpSolve(pub_chassis_lift_cmd &cmd){
        float traget_speed;

        if(cmd.mode != cmd_last_.mode){
            feedback_.is_auto_complete = false;
            lift_auto_up_state_ = AutoUpState::StepOne;
            improvement_ = Control_Improvement::COSPLAN;
            lift_traget_state_ = LiftState::Crouh;
            complete_time = 0.5f;
        }
        if(lift_auto_up_state_ == AutoUpState::StepOne){
            traget_speed = MAX_VELOCITY_STAIR_HIGHT;

            if(fabsf(drive_traget_speed_m_s - MAX_VELOCITY_STAIR_HIGHT) <= 0.01f){
                if(lift_actual_state_ == LiftState::Crouh){
                    improvement_ = Control_Improvement::COSPLAN;
                    lift_traget_state_ = LiftState::HoldUp;
                    complete_time = 0.7f;
                }
            }
            if(photogates_[0]->getRisingEdge()){
                if(lift_actual_state_ == LiftState::HoldUp){
                    improvement_ = Control_Improvement::SPEEDPLAN;
                    lift_traget_state_ = LiftState::HindHold;
                    lift_auto_up_state_ = AutoUpState::StepTwo;
                }
            }
        }else if(lift_auto_up_state_ == AutoUpState::StepTwo){
            traget_speed = MAX_VELOCITY_STAIR_LOW;
            if(lift_actual_state_ == LiftState::HindHold){
                lift_auto_up_state_ = AutoUpState::StepThree;
            }
        }else if(lift_auto_up_state_ == AutoUpState::StepThree){
            traget_speed = MAX_VELOCITY_STAIR_HIGHT;
            if(photogates_[1]->getRisingEdge()){
                improvement_ = Control_Improvement::SPEEDPLAN;
                lift_traget_state_ = LiftState::Crouh;
                lift_auto_up_state_ = AutoUpState::StepFour;
            }
        }else if(lift_auto_up_state_ == AutoUpState::StepFour){
            traget_speed = MAX_VELOCITY_STAIR_LOW;
            if(lift_actual_state_ == LiftState::Crouh){
                lift_auto_up_state_ = AutoUpState::StepFive;
            }
        }else if(lift_auto_up_state_ == AutoUpState::StepFive){
            traget_speed = 0.0f;
            if(fabsf(drive_traget_speed_m_s) <= 0.01f &&
               fabsf(drive_actual_speed_m_s) <= 0.01f ){
                feedback_.is_auto_complete = true;
            }
        }
        float delat = traget_speed - drive_traget_speed_m_s;
        if(fabsf(delat) > MAX_ACCELERATION_STAIR*dt)delat = sign(delat)*MAX_ACCELERATION_STAIR*dt;
        drive_traget_speed_m_s += delat;
    };

    void AutoDownSolve(pub_chassis_lift_cmd &cmd){
        float traget_speed;

        if(cmd.mode != cmd_last_.mode){
            feedback_.is_auto_complete = false;
            lift_auto_down_state_ = AutoDownState::StepOne;
            improvement_ = Control_Improvement::COSPLAN;
            lift_traget_state_ = LiftState::Crouh;
            complete_time = 0.5f;
        }
        if(lift_auto_down_state_ == AutoDownState::StepOne){
            traget_speed = -MAX_VELOCITY_STAIR_HIGHT;

            if(photogates_[3]->getRisingEdge()){
                if(lift_actual_state_ == LiftState::Crouh){
                    improvement_ = Control_Improvement::SPEEDPLAN;
                    lift_traget_state_ = LiftState::HindHold;
                    lift_auto_down_state_ = AutoDownState::StepTwo;
                }
            }
        }else if(lift_auto_down_state_ == AutoDownState::StepTwo){
            traget_speed = -MAX_VELOCITY_STAIR_LOW;
            if(lift_actual_state_ == LiftState::HindHold){
                lift_auto_down_state_ = AutoDownState::StepThree;
            }
        }else if(lift_auto_down_state_ == AutoDownState::StepThree){
            traget_speed = -MAX_VELOCITY_STAIR_HIGHT;
            if(photogates_[2]->getRisingEdge()){
                improvement_ = Control_Improvement::SPEEDPLAN;
                lift_traget_state_ = LiftState::HoldUp;
                lift_auto_down_state_ = AutoDownState::StepFour;
            }
        }else if(lift_auto_down_state_ == AutoDownState::StepFour){
            traget_speed = -MAX_VELOCITY_STAIR_LOW;
            if(lift_actual_state_ == LiftState::HoldUp){
                lift_auto_down_state_ = AutoDownState::StepFive;
            }
        }else if(lift_auto_down_state_ == AutoDownState::StepFive){
            traget_speed = -MAX_VELOCITY_STAIR_HIGHT;
            if(!photogates_[0]->getDetect()){
                improvement_ = Control_Improvement::COSPLAN;
                lift_traget_state_ = LiftState::Crouh;
                complete_time = 0.7f;
                lift_auto_down_state_ = AutoDownState::StepSix;
            }
        }else if(lift_auto_down_state_ == AutoDownState::StepSix){
            traget_speed = 0.0f;
            if(fabsf(drive_traget_speed_m_s) <= 0.01f &&
               fabsf(drive_actual_speed_m_s) <= 0.01f &&
               lift_actual_state_ == LiftState::Crouh){
                feedback_.is_auto_complete = true;
            }
        }
        float delat = traget_speed - drive_traget_speed_m_s;
        if(fabsf(delat) > MAX_ACCELERATION_STAIR*dt)delat = sign(delat)*MAX_ACCELERATION_STAIR*dt;
        drive_traget_speed_m_s += delat;
    };

    void UpHillSolve(pub_chassis_lift_cmd &cmd){
        static float traget_speed = 0.0f;
        static float run_time = 0.0f;
        static bool is_complete = false;
        if(cmd.mode != cmd_last_.mode){
            traget_speed = 1.5f;
            run_time = 0.0f;
            is_complete = false;
        }
        if(!is_complete){
            run_time += dt;
            if(run_time >= 2.0f){
                is_complete = true;
                run_time = 0.0f;
            }
        }else {
            improvement_ = Control_Improvement::COSPLAN;
            lift_traget_state_ = LiftState::Collapse;
            complete_time = 0.5f;
            traget_speed = 0.0f;
            // if(drive_actual_speed_m_s < 0.01f){
            //     cmd.mode = LiftControl::COLLAPSE;
            // }
        }
        float delat = traget_speed - drive_traget_speed_m_s;
        if(fabsf(delat) > MAX_ACCELERATION_STAIR*dt)delat = sign(delat)*MAX_ACCELERATION_STAIR*dt;
        drive_traget_speed_m_s += delat;
    }
    GeneralAxis<2,4>& Lift_Legs_;
    GeneralAxis<1,2>& Lift_Drive_;
    Chassis_data& chassis_data_in_;
    std::array<Photogate* ,4> photogates_;
    Geometry geometry_{};

    pub_chassis_lift_cmd cmd_last_;
    pub_chassis_lift_feedback feedback_;

    Control_Improvement improvement_;
    
    Chassis_data chassis_data_out_{};
    
    float front_leg_traget_height_m = 0.0f;
    float hind_leg_traget_height_m = 0.0f;
    float front_leg_actual_height_m = 0.0f;
    float hind_leg_actual_height_m = 0.0f;
    
    MitParam mit_front_leg_{};
    MitParam mit_hind_leg_{};
    float drive_traget_speed_m_s = 0.0f;
    float drive_actual_speed_m_s = 0.0f;
    float drive_traget_rad_s = 0.0f;
    float drive_actual_rad_s = 0.0f;

    std::optional<float> complete_time = std::nullopt;

    LiftState lift_traget_state_;
    LiftState lift_actual_state_;

    LiftState lift_traget_state_last_;
    LiftState lift_actual_state_last_;

    AutoUpState lift_auto_up_state_;
    AutoDownState lift_auto_down_state_;

    ControlMode LiftControlMode_ = PosCtrl;
    ControlMode DriveControlMode_ = SpeedCtrl;

    float dt;
    uint32_t DWT_CNT;

    const std::array<std::array<float,2>,5> Lift_state_to_height = {{
        {chassis_lift_front_UP,chassis_lift_hind_UP},
        {chassis_lift_MIDDLE,chassis_lift_MIDDLE},
        {chassis_lift_DOWN,chassis_lift_DOWN},
        {chassis_lift_DOWN,chassis_lift_MIDDLE},
        {chassis_lift_MIDDLE,chassis_lift_DOWN}
    }};

};
