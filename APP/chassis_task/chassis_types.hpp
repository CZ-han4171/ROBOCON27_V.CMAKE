/**
 * @file topic_pool.h
 * @author CZhan
 * @brief
 * 用于存放底盘所需结构体和枚举，又和topic_pool做区分，这里的结构体不属于话题发送的结构体
 * @version 0.1
 * @date 2026-12-03
 *
 * @copyright 
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#pragma once
#include "optional"
#include <cstddef>
#include <stdbool.h>
#include <stdint.h>


struct Chassis_data{
    float x;
    float y;
    float yaw;
    float vx;
    float vy;
    float w;
};

struct Velocity_data{
  float vx;
  float vy;
  float w;
};

enum ChassisMode : size_t{
  SpeedCtrl = 0,
  PosCtrl = 1,
  LockAngle = 2,
  TrajectCtrl = 3
};

enum LiftState : size_t{
  Collapse = 0,
  Crouh = 1,
  HoldUp = 2,
  FrontHold = 3,
  HindHold = 4,
  Running = 5
};

enum LiftControl : size_t{
  COLLAPSE = 0,
  MANUAL = 1,
  UPHILL = 2,
  AUTOUP = 3,
  AUTODOWN = 4
};

struct LiftManualParam{
  LiftState traget;
  float drive_speed;
};

