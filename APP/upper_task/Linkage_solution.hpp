/**
 * @file Linkage_solution.hpp
 * @author CZhan
 * @brief 连杆机构控制
 * @version 1.0
 * @date 2026-12-1
 *
 * @copyright Copyright (c) 2026
 *
 * @attention : 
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
#include "tool.hpp"

#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <math.h>

// template <std::size_t ControlCount,std::size_t MotorCount>
// class LinkageAxis : public AxisBase<ControlCount,MotorCount>{
//     using Base = AxisBase<ControlCount,MotorCount>;

// public:
//     using ControlFloatArray = typename Base::ControlFloatArray;
//     using ControlMitParamArray = typename Base::ControlMitParamArray;
//     using MotorFloatArray   = typename Base::MotorFloatArray;
//     using ControlMode = typename  Base::ControlMode;
//     using PosOutputMode = typename  Base::PosOutputMode;
//     using TravelLimit       = typename Base::TravelLimit;
//     using PositionControlOptions = typename Base::PositionControlOptions;

//     explicit LinkageAxis(std::array<MotorControllerBase*, MotorCount> MotorControllers, 
//                         std::array<float, MotorCount> motor_rad_per_output){
//         std::size_t motor_count = 0; 
//         this->motor_rad_per_output_ = motor_rad_per_output;
//         this->MotorControllers_ = MotorControllers;
//     }

//     void UpdateAxisData() override {
        
//     }
// }