/**
 * @file topic_pool.h
 * @author 大帅将军 ，Keten (2863861004@qq.com)
 * @brief
 * 模块所依赖的数据类型结构体，有些模块会依赖这些数据类型结构体进行数据传输，所以移植module层都
 *        必须携带这个包
 * @version 0.1
 * @date 2024-10-03
 *
 * @copyright Copyright (c) 2024
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#pragma once
#include "fdcan.h"
#include "rm_pocket.hpp"
#include "optional"
#include "chassis_types.hpp"
#include "ControlOptimize.hpp"
// #include "chassis_lift_solution.hpp"
#include "usart.h"
#include <cstddef>
#include <cstdint>
#include <stdbool.h>
#include <stdint.h>

#pragma pack(1)

typedef struct {
  UART_HandleTypeDef *huart; // 串口句柄
  uint16_t len;              // 数据长度
  void *data_addr; // 数据地址，使用时把地址赋值给这个指针，数值强转为uint8_t
} UART_TxMsg;

typedef enum {
    Left = -1,
    right = 1,
}FieldSide_t;

typedef struct {
  //摇杆，值域172-1810 建议映射值：min200 max1780 mid~=985 死区+-100
  uint16_t joyLHori;  //左小
  uint16_t joyLVert;  //下小
  uint16_t joyRHori;  //左小
  uint16_t joyRVert;  //下小

  RM_2_POS_SW_State_t swA;        //阴刻有SA的两端开关
  RM_2_POS_SW_State_t swA_last;
  RM_3_POS_SW_State_t swB;        //阴刻有SB的三段开关
  RM_3_POS_SW_State_t swB_last;
  RM_3_POS_SW_State_t swC;        //阴刻有SC的三段开关
  RM_3_POS_SW_State_t swC_last;
  RM_2_POS_SW_State_t swD;        //阴刻有SD的两段开关
  RM_2_POS_SW_State_t swD_last;
  RM_2_POS_SW_State_t swE;        //阴刻有SE的按钮
  RM_2_POS_SW_State_t swE_last;

  RM_Trim_State_t trimLeft;        //左微调按钮
  RM_Trim_State_t trimLeft_last;
  RM_Trim_State_t trimRight;       //右微调按钮
  RM_Trim_State_t trimRight_last;

  //电位器 往左推小，值域172-1810 实际可能取不到端点
  uint16_t pot;                   //阴刻有S1的拨盘

  //左微调按钮控制的光标，-9~+9
  int8_t x_cnt;
  int8_t y_cnt;

  //拨盘电位器控制的光标，最左0，中间1，最右2
  int8_t cursor;
} pub_RM_Data;

// imu_data：每收到有效的 0x53 航向帧发布一次。
typedef struct {
  float yaw_rad;          // 偏航角，范围 [-π, π)
  float pitch_rad;        // 保留兼容，HWT101CT 不提供，固定为 0
  float roll_rad;         // 保留兼容，HWT101CT 不提供，固定为 0
  float gyro_z_raw_rad_s; // 校准前 Z 轴角速度，rad/s
  float gyro_z_rad_s;     // 校准后 Z 轴角速度，rad/s
  uint16_t version;       // 角度帧携带的 16 位版本号
  bool gyro_updated;      // 本次发布前收到新 0x52 帧，否则角速度沿用上次值
} pub_imu_data;

typedef struct {
  float x;
  float y;
  float yaw;
  uint32_t timestamp_ms;
} pub_vision_pose;

typedef struct {
  bool chassis_motor1;
  bool chassis_motor2;
  bool chassis_motor3;
  bool chassis_motor4;
  bool arm2006_motor;
  bool arm3508_motor;
  bool arm4310_motor;
} pub_motor_status;

typedef struct {
  ChassisMode mode;
  float x;
  float y;
  float yaw;
  float vx;
  float vy;
  float w;
  uint8_t traject_object;
} pub_chassis_cmd;

// // 发布底盘运动指令
// typedef struct {
//   float linear_x_;
//   float linear_y_;
//   float omega_;
// } pub_chassis_cmd;


// typedef struct {
//   float speed_x_{0};
//   Control_Improvement improve;
//   LiftState state_;
//   std::optional<float> T = std::nullopt;
// } pub_chassis_lift_cmd;

typedef struct {
  LiftControl mode;
  LiftManualParam Manual_param;
} pub_chassis_lift_cmd;

typedef struct {
  float drive_speed;
  LiftState state;
  bool is_auto_complete;
} pub_chassis_lift_feedback;

//Position模块数据结构体
typedef struct {
  uint8_t frame_id;
  uint8_t payload_length;
  uint32_t frame_count;
  float x;
  float y;
  float yaw;
  float yaw_speed;

} pub_Position_Data;

typedef struct {
  float pitch;
  float yaw;
  float common_T_s = 1.0f;
} pub_VP_cmd;

// 激光测距数据
typedef struct {
  float distance_mm;
  bool valid;
} pub_laser_range;

#pragma pack()
