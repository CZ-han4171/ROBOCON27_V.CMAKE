/**
 * @file DDPanTilt_solution.hpp
 * @author ShangZengDeShouWangZhe
 * @brief DDPT 解算方案，差速云台控制
 * @version 0.1
 * 
 */
#pragma once

#include "Axis.hpp"
#include "Encoder.hpp"
#include "Motor.hpp"
#include "pid_controller.hpp"
#include "topic_pool.h"
#include "tool.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <math.h>

class DD_PanTilt :public AxisBase<2,2>
{
    using Base = AxisBase<2,2>;
    
public:
    enum AxisIndex : size_t {kDDPT_Left = 0, kDDPT_Right = 1, kDDPTCount = 2};
    explicit DD_PanTilt(std::array<MotorControllerBase*, kDDPTCount> MotorControllers, 
                        std::array<float, kDDPTCount> ratios,float yaw_ratios)
                        : yaw_ratios_(yaw_ratios){
            this->MotorControllers_ = MotorControllers;
            this->motor_rad_per_output_ = ratios;
            this->ComtrollerMotorCounts_ = {kDDPTCount, 0};
    }

    void init(Control_Improvement improvement,
                      PlanParam planparam,
                      PidParam pidparam){
        optimizer_.init(improvement,planparam,pidparam);
    };

    void UpdateAxisData() override 
    {
        this->dt = DWT_GetDeltaT(&this->DWT_CNT);
        this->dt = this->dt > 0.005f ? 0.005f : this->dt;

        for(size_t i = 0; i < kDDPTCount; ++i)
        {
            Motor_current_pos_rad_[i] = this->MotorControllers_[i]->getMotorSumPos_rad() / this->motor_rad_per_output_[i];
            Motor_current_speed_rad_s_[i] = this->MotorControllers_[i]->getMotorSpeed_rad() / this->motor_rad_per_output_[i];
            this->Axis_actual_pos_optimizer_in_[i] = Motor_current_pos_rad_[i];
            this->Axis_actual_speed_optimizer_in_[i] = Motor_current_speed_rad_s_[i];
        }
         
        this->Axis_actual_pos_ = {
            (Motor_current_pos_rad_[kDDPT_Left] + Motor_current_pos_rad_[kDDPT_Right]) * 0.5f,
            (Motor_current_pos_rad_[kDDPT_Left] - Motor_current_pos_rad_[kDDPT_Right]) / (2.0f * yaw_ratios_)
        };

        this->Axis_actual_speed_ = {
            (Motor_current_speed_rad_s_[kDDPT_Left] + Motor_current_speed_rad_s_[kDDPT_Right]) * 0.5f,
            (Motor_current_speed_rad_s_[kDDPT_Left] - Motor_current_speed_rad_s_[kDDPT_Right]) / (2.0f * yaw_ratios_)
        };

        float left_t = this->MotorControllers_[kDDPT_Left]->getMotorTorque() * this->motor_rad_per_output_[kDDPT_Left];
        float right_t = this->MotorControllers_[kDDPT_Right]->getMotorTorque() * this->motor_rad_per_output_[kDDPT_Right];
        
        this->Axis_actual_torque_ = { left_t + right_t, (left_t - right_t) / (2.0f * yaw_ratios_) };
    }

    void dispatchCommand(ControlMode) override
    {
        switch (controlmode_) {
            case SPEEDPLAN:{
                MotorFloatArray optimizer_speed_output = optimizer_.GetSpeedOutput();
                Motor_output_speed_rad_s_ = {optimizer_speed_output[0] + yaw_ratios_ * optimizer_speed_output[1], optimizer_speed_output[0] - yaw_ratios_ * optimizer_speed_output[1]};
                for (size_t i = 0; i < kDDPTCount; ++i) {
                    float Motor_speed_rad = Motor_output_speed_rad_s_[i]*motor_rad_per_output_[i];
                    MotorControllers_[i]->MotorSpeedCtrl_rad_s(Motor_speed_rad);
                }
                break;
            }
            case INTERPOLATION:{
                MotorFloatArray optimizer_pos_ref = optimizer_.GetPosRef();
                Motor_output_pos_rad_ = {optimizer_pos_ref[0] + yaw_ratios_ * optimizer_pos_ref[1], optimizer_pos_ref[0] - yaw_ratios_ * optimizer_pos_ref[1]};
                for (size_t i = 0; i < kDDPTCount; ++i) {
                    float Motor_sum_pos = Motor_output_pos_rad_[i]*motor_rad_per_output_[i];
                    MotorControllers_[i]->MotorSumPosCtrl_rad(Motor_sum_pos);
                }
                break;
            }
            default :
                Motor_output_pos_rad_ = Motor_current_pos_rad_;
                for (size_t i = 0; i < kDDPTCount; ++i) {
                    float Motor_sum_pos = Motor_output_pos_rad_[i]*motor_rad_per_output_[i];
                    MotorControllers_[i]->MotorSumPosCtrl_rad(Motor_sum_pos);
                }
                break;
        }
        
    }

    void setAxisPos(ControlFloatArray Axis_pos,std::optional<float> T = std::nullopt) override
    {
        UpdateAxisData();
        this->AxisStall_update();
        if(this->AutoHome_solve()) return;
        Special_solve(Axis_pos);
        this->Axis_traget_pos_ = Axis_pos;

        this->optimizer_.Run(Axis_pos, this->Axis_actual_pos_, T);

        this->dispatchCommand(ControlMode::PosCtrl);
    }

    void setAxisSpeed(ControlFloatArray Axis_speed) override
    {
        UpdateAxisData();
        this->AxisStall_update();
        if(this->AutoHome_solve()) return;
        const MotorFloatArray motor_speed = {Axis_speed[0] + yaw_ratios_ * Axis_speed[1], Axis_speed[0] - yaw_ratios_ * Axis_speed[1]};
        for (std::size_t i = 0; i < kDDPTCount; ++i) {
            MotorControllers_[i]->MotorSpeedCtrl_rad_s(
                motor_speed[i] * motor_rad_per_output_[i]);
        }

    }

    bool isFinish()
    {   
        UpdateAxisData();
        return this->optimizer_.Getfinish();
    }
private:
    float yaw_ratios_;
    MotorFloatArray Motor_current_pos_rad_{};
    MotorFloatArray Motor_current_speed_rad_s_{};
    MotorFloatArray Motor_output_pos_rad_{};
    MotorFloatArray Motor_output_speed_rad_s_{};
    MotorFloatArray Optimizer_output_{};
};