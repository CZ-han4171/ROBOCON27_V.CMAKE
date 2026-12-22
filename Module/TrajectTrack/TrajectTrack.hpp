#pragma once

#include "bsp_dwt.h"
#include "chassis_types.hpp"
#include "main.h"
#include "control_task.h"
#include "pid_controller.hpp"
#include "ControlOptimize.hpp"
#include "chassis_task.h"
#include "topic_pool.hpp"
#include "topics.hpp"
#include "tool.hpp"
#include <cmath>
#include <cstdint>
#include <functional>
#include <math.h>

class Traject{
public:
    Traject(std::function<std::array<float ,3>(float)> getTrack_point,
            std::function<std::array<float ,3>(float)> getVelocity_ff,
            float duration_s){
        getChassis_track_point_ = getTrack_point;
        getChassis_velocity_ff_ = getVelocity_ff;
        duration_s_ = duration_s;
    };

    std::function<std::array<float ,3>(float)> getChassis_track_point_;
    std::function<std::array<float ,3>(float)> getChassis_velocity_ff_;
    float getDuration_s(){ return duration_s_; };

private:
    float_t duration_s_{0};
};

class TrajectTrack{
public:
    TrajectTrack(Control_Improvement improvement,PlanParam planparam,PidParam pathpidparam, PidParam lateralpidparam){
        optimizer_.init(improvement,planparam,pathpidparam,lateralpidparam);
    }
    void registerTraject(std::size_t TrajectObject,Traject& trajcet){
        if(TrajectObject > 20)return ;
        trajects_[TrajectObject] = &trajcet;
    };
    void sendChassisdata(Chassis_data& chassis_data){ chassis_data_ = &chassis_data ; };
    void setTraject(std::size_t TrajectObject){
        if(TrajectObject != TrajectObject_){
            TrajectObject_ = TrajectObject;
            is_chassis_ready = false;
            is_traject_finish = false;
            dt = 0.0f;
            Current_time = 0.0f;
        }
    }
    void update(){
        dt = DWT_GetDeltaT(&DWT_CNT);
        if(dt >= 0.05f)dt = 0.05f;
        Current_time += dt;
        if(Current_time >= trajects_[TrajectObject_]->getDuration_s())Current_time = trajects_[TrajectObject_]->getDuration_s();

        if(!is_chassis_ready){
            Current_time = 0.0f;
            Chassis_velocity_ff_ = {0.0f,0.0f,0.0f};
            std::array<float ,3> zero_point = trajects_[TrajectObject_]->getChassis_track_point_(0.0f);
            float delat = Warp_ToRange(zero_point[2] - chassis_data_->yaw, -M_PI, M_PI);
            optimizer_.Run(zero_point,{chassis_data_->x,chassis_data_->y,zero_point[2]-delat});
            if(optimizer_.Getfinish())is_chassis_ready = true;
        }else {
            std::array<float ,3> track_point = trajects_[TrajectObject_]->getChassis_track_point_(Current_time);
            float delat = Warp_ToRange(track_point[2] - chassis_data_->yaw, -M_PI, M_PI);
            optimizer_.Run(track_point,{chassis_data_->x,chassis_data_->y,track_point[2]-delat});

            Chassis_velocity_ff_ = trajects_[TrajectObject_]->getChassis_velocity_ff_(Current_time);

            if(optimizer_.Getfinish() && fabsf(Current_time - trajects_[TrajectObject_]->getDuration_s()) < 0.0001f)is_traject_finish = true;
        }

        Chassis_velocity_track_ = optimizer_.GetSpeedOutput();
        if(is_traject_finish == true)Chassis_velocity_ff_ = {0.0f,0.0f,0.0f};
        for(std::size_t i = 0 ; i < 3 ; ++i){
            Chassis_velocity_[i] = Chassis_velocity_ff_[i] + Chassis_velocity_track_[i] ;
        }

    }
    std::array<float ,3> getChassis_velocity(){
        return Chassis_velocity_;
    };
    bool getfinish(){ return is_traject_finish; };
    // bool is_traject(){ return is_Traject_mode; };

private:
    std::array<Traject*, 20> trajects_;
    std::array<float ,3> Chassis_velocity;
    ControlOptimizer<3> optimizer_{};

    bool is_chassis_ready{false};
    bool is_traject_finish{false};

    // bool is_Traject_mode{false};

    // std::size_t TrajectObject_last_;
    std::size_t TrajectObject_;

    std::array<float ,3> Chassis_velocity_;
    std::array<float ,3> Chassis_velocity_track_;
    std::array<float ,3> Chassis_velocity_ff_;

    float dt{0.0f};
    float Current_time{0.0f};
    uint32_t DWT_CNT{0};

    Chassis_data* chassis_data_{};
    
};

