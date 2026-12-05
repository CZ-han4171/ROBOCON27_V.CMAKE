/**
 * @file com_config.cpp
 * @author Keten (2863861004@qq.com) lxlx
 * @brief 全局通信配置，包含can设备、串口设备、协议解析等
 * @version 0.2
 * @date 2026-04-21 2026-05-19(lxlx)
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "com_config.hpp"
#include "Encoder.hpp"
#include "FreeRTOS.h"
#include "MotorControl.hpp"
#include "cmsis_os2.h"
#include "pid_controller.hpp"
#include "portmacro.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_def.h"
#include "stm32h7xx_hal_uart.h"
#include "task.h"

#include "Canbus.hpp"
#include "Motor.hpp"
#include "Axis.hpp"
#include "Position.hpp"
#include "ROSCom.hpp"
#include "UartPort.hpp"
#include "UsbPort.hpp"
#include "rm_pocket.hpp"
#include "pm20s.hpp"
#include "tim.h"
#include "WitMotionImu.hpp"
#include "topics.hpp"
#include "topic_pool.h"
#include "usart.h"

#include "chassis_solution.hpp" //访问底盘控制器用于串口调参

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdint.h>
#include <stdio.h>

#include "robot_devices.hpp"
#include "spi_can_config.hpp"
#include "uart_statemachine.hpp"

osThreadId_t CAN1_Send_TaskHandle;
osThreadId_t CAN2_Send_TaskHandle;
osThreadId_t CAN3_Send_TaskHandle;
osThreadId_t CAN4_Send_TaskHandle;
osThreadId_t CAN4_Bus_TaskHandle;
osThreadId_t uart2ProcessTaskHandle;
osThreadId_t uart3ProcessTaskHandle;
osThreadId_t uart3SendTaskHandle;
osThreadId_t uart4ProcessTaskHandle;
osThreadId_t uart5ProcessTaskHandle;
osThreadId_t DebugSerialTaskHandle;
osThreadId_t usbcdcProcessTaskHandle;
osThreadId_t usbcdcSendTaskHandle;

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

CanBus fdcan1_bus(hfdcan1);
CanBus fdcan2_bus(hfdcan2);
CanBus fdcan3_bus(hfdcan3);



// can设备

// //舵轮底盘设备
// VESCMotor U8_motor1(&fdcan1_bus, 0x965, true, 101, true);
// VESCMotor U8_motor2(&fdcan1_bus, 0x966, true, 102, true);
// VESCMotor U8_motor3(&fdcan1_bus, 0x967, true, 103, true);
// VESCMotor U8_motor4(&fdcan1_bus, 0x968, true, 104, true);
// BRT38B Encoder_1(&fdcan2_bus, 0x01, false, 0x01, false);
// BRT38B Encoder_2(&fdcan2_bus, 0x02, false, 0x02, false);
// BRT38B Encoder_3(&fdcan2_bus, 0x03, false, 0x03, false);
// BRT38B Encoder_4(&fdcan2_bus, 0x04, false, 0x04, false);
// C610Motor DJI2006_motor1(&fdcan2_bus, 0x205, false, 0x1FF, false);
// C610Motor DJI2006_motor2(&fdcan2_bus, 0x206, false, 0x1FF, false);
// C610Motor DJI2006_motor3(&fdcan2_bus, 0x207, false, 0x1FF, false);
// C610Motor DJI2006_motor4(&fdcan2_bus, 0x208, false, 0x1FF, false);

// VESCMotorController U8_controller1(U8_motor1);
// VESCMotorController U8_controller2(U8_motor2);
// VESCMotorController U8_controller3(U8_motor3);
// VESCMotorController U8_controller4(U8_motor4);
// DJIMotorController DJI2006_controller1(DJI2006_motor1);
// DJIMotorController DJI2006_controller2(DJI2006_motor2);
// DJIMotorController DJI2006_controller3(DJI2006_motor3);
// DJIMotorController DJI2006_controller4(DJI2006_motor4);

// RotaryAxis SwerveDrive1(U8_controller1,4.0f);
// RotaryAxis SwerveDrive2(U8_controller2,4.0f);
// RotaryAxis SwerveDrive3(U8_controller3,4.0f);
// RotaryAxis SwerveDrive4(U8_controller4,4.0f);
// RotaryAxis SwerveSteer1(DJI2006_controller1,-112.0f/19.0f,4.0f);
// RotaryAxis SwerveSteer2(DJI2006_controller2,-112.0f/19.0f,4.0f);
// RotaryAxis SwerveSteer3(DJI2006_controller3,-112.0f/19.0f,4.0f);
// RotaryAxis SwerveSteer4(DJI2006_controller4,-112.0f/19.0f,4.0f);


// // 全向轮底盘设备
// C620Motor chassis_motor1(&fdcan3_bus, 0x201, 0, 0x200, 0);
// C620Motor chassis_motor2(&fdcan3_bus, 0x202, 0, 0x200, 0);
// C620Motor chassis_motor3(&fdcan3_bus, 0x203, 0, 0x200, 0);
// C620Motor chassis_motor4(&fdcan3_bus, 0x204, 0, 0x200, 0);

// //上层电机
// DM4310Motor arm4310_motor(&fdcan2_bus, 0x301, 0, 0x01, 0,DM4310Motor::PosWithSpeed);

// C620Motor arm3508_motor(&fdcan3_bus, 0x206, 0, 0x1FF, 0);
// DJIMotorController arm3508_controller(arm3508_motor);
// RotaryAxis arm3508_Axis(arm3508_controller, 1.0f);


// 串口外设（回调+信号量唤醒处理线程进行解包）
void onUsbRxCb(const uint8_t *data, size_t len, void *user);

//----------------------------
// -----rm pocket（USART3）---
//----------------------------
void onUart3RxCb(const uint8_t *data, size_t len, void *user);
extern UART_HandleTypeDef huart3;

DMA_BUFFER_ATTR static uint8_t uart3_rx_dma[128];
DMA_BUFFER_ATTR static uint8_t uart3_tx_dma[128];
UartPort uart3_port(&huart3, DMA_USE::DMA_on, uart3_rx_dma, sizeof(uart3_rx_dma), uart3_tx_dma,
                    sizeof(uart3_tx_dma), onUart3RxCb, nullptr);
osSemaphoreId_t uart3_rx_semphore = NULL;

// ---------------------------
// ---IMU姿态传感器（USART2）--
// ---------------------------
void onUart2RxCb(const uint8_t *data, size_t len, void *user);
extern UART_HandleTypeDef huart2;

DMA_BUFFER_ATTR static uint8_t uart2_rx_dma[128];
DMA_BUFFER_ATTR static uint8_t uart2_tx_dma[64];
UartPort uart2_port(&huart2, DMA_USE::DMA_on, uart2_rx_dma, sizeof(uart2_rx_dma), uart2_tx_dma,
                    sizeof(uart2_tx_dma), onUart2RxCb, nullptr);
osSemaphoreId_t uart2_rx_semphore = NULL;

// ---------------------------
// ------Position（USART4）---
// ---------------------------
void onUart4RxCb(const uint8_t *data, size_t len, void *user);
extern UART_HandleTypeDef huart4;

DMA_BUFFER_ATTR static uint8_t uart4_rx_dma[128];
DMA_BUFFER_ATTR static uint8_t uart4_tx_dma[64];
UartPort uart4_port(&huart4, DMA_USE::DMA_on, uart4_rx_dma, sizeof(uart4_rx_dma), uart4_tx_dma,
                    sizeof(uart4_tx_dma), onUart4RxCb, nullptr);
osSemaphoreId_t uart4_rx_semphore = NULL;

// ---------------------------
// ------debug串口(USART5)----
// ---------------------------
void onUart5RxCb(const uint8_t *data, size_t len, void *user); //仅用于实例化不报错
extern UART_HandleTypeDef huart5;

DMA_BUFFER_ATTR static uint8_t uart5_rx_dma[64];
DMA_BUFFER_ATTR static uint8_t uart5_tx_dma[512];
UartPort uart5_port(&huart5, DMA_USE::DMA_on, uart5_rx_dma, sizeof(uart5_rx_dma), uart5_tx_dma,
                    sizeof(uart5_tx_dma), onUart5RxCb, nullptr);
osSemaphoreId_t uart5_rx_semphore = NULL;


// IMU姿态传感器解析器 及 Topic发布者
WitMotionImu wit_imu;
TypedTopicPublisher<pub_imu_data> imu_data_pub("imu_data");
pub_imu_data imu_msg{};

// rm pocket控制器（基于uart3）
rmPocket rm_pocket;
TypedTopicPublisher<pub_RM_Data> rm_data_pub("rm");
pub_RM_Data rm_msg = {
  .swA_last = RM_2_POS_SW_State_t::UP,
  .swB_last = RM_3_POS_SW_State_t::UP,
  .swC_last = RM_3_POS_SW_State_t::UP,
  .swD_last = RM_2_POS_SW_State_t::UP,
  .swE_last = RM_2_POS_SW_State_t::UP,
  .trimLeft = RM_Trim_State_t::MIDDLE,
  .trimRight = RM_Trim_State_t::MIDDLE
};

// Position模块（基于uart4）
Position position;
TypedTopicPublisher<pub_Position_Data> Position_data_pub("position");
pub_Position_Data Position_msg{};

TypedTopicPublisher<pub_motor_status> motor_status_pub("motor_status");
pub_motor_status motor_status_data{};

// usb
osSemaphoreId_t usbcdc_rx_semphore = NULL;
ROSProtocol ros_protocol(nullptr, &UsbPort::Instance());

// namespace {
// constexpr uint8_t kExampleId = 0xA0;
// constexpr uint8_t kExamplePayloadLength = kUART_DataMaxLength;
// constexpr uint32_t kExampleTxDelayTicks = 2;
// UartStateMachine uart3Tx(uart3_port);
// UartStateMachine uart5Rx(uart5_port);

// // 在调试器中观察已发送、已接收和错误计数。
// volatile HAL_StatusTypeDef exampleTxStatus = HAL_OK;
// volatile uint8_t exampleRxSequence = 0;
// volatile uint32_t exampleTxOkCount = 0;
// volatile uint32_t exampleTxErrorCount = 0;
// volatile uint32_t exampleRxCount = 0;
// volatile uint32_t exampleRxGapCount = 0;
// volatile uint32_t exampleRxDuplicateCount = 0;
// volatile uint32_t exampleRxPayloadErrorCount = 0;
// volatile UartStateMachine::ErrorCounter exampleRxErrors{};

// uint8_t examplePayloadByte(uint8_t index) {
//   return (index == 1 || index == kExamplePayloadLength - 1) ? 0 : index;
// }

// void countExampleRxFrame(uint8_t id, const uint8_t* data, uint8_t length) {
//   if (id != kExampleId) {
//     return;
//   }
//   if (length != kExamplePayloadLength) {
//     exampleRxPayloadErrorCount = exampleRxPayloadErrorCount + 1;
//     return;
//   }
//   for (uint8_t i = 1; i < length; ++i) {
//     if (data[i] != examplePayloadByte(i)) {
//       exampleRxPayloadErrorCount = exampleRxPayloadErrorCount + 1;
//       return;
//     }
//   }

//   const uint8_t sequence = data[0];
//   if (exampleRxCount != 0) {
//     const uint8_t step = static_cast<uint8_t>(sequence - exampleRxSequence);
//     if (step == 0) {
//       exampleRxDuplicateCount = exampleRxDuplicateCount + 1;
//     } else {
//       exampleRxGapCount = exampleRxGapCount + step - 1;
//     }
//   }
//   exampleRxSequence = sequence;
//   exampleRxCount = exampleRxCount + 1;
// }
// }

uint8_t comServiceInit() {
  // can外设初始化
  canFilterInit(&hfdcan1, FDCAN_STANDARD_ID, FDCAN_FILTER_TO_RXFIFO0, 0, 0);
  canFilterInit(&hfdcan1, FDCAN_EXTENDED_ID, FDCAN_FILTER_TO_RXFIFO1, 0, 0);
  bspCanInit(&hfdcan1);
  canFilterInit(&hfdcan2, FDCAN_STANDARD_ID, FDCAN_FILTER_TO_RXFIFO0, 0, 0);
  canFilterInit(&hfdcan2, FDCAN_EXTENDED_ID, FDCAN_FILTER_TO_RXFIFO1, 0, 0);
  bspCanInit(&hfdcan2);
  canFilterInit(&hfdcan3, FDCAN_STANDARD_ID, FDCAN_FILTER_TO_RXFIFO0, 0, 0);
  canFilterInit(&hfdcan3, FDCAN_EXTENDED_ID, FDCAN_FILTER_TO_RXFIFO1, 0, 0);
  bspCanInit(&hfdcan3);

  
  fdcan1_bus.registerDevice(&VP_L_motor);
  fdcan1_bus.registerDevice(&VP_R_motor);
  fdcan1_bus.registerDevice(&EVP_motor);
  fdcan1_bus.registerDevice(&EClaw_motor);
  fdcan1_bus.registerDevice(&Claw_motor);

  fdcan3_bus.registerDevice(&DL_L_motor);
  fdcan3_bus.registerDevice(&DL_R_motor);
  fdcan3_bus.registerDevice(&ML_L_motor);
  fdcan3_bus.registerDevice(&ML_R_motor);

  
  // 串口外设
  uart2_rx_semphore = osSemaphoreNew(1, 0, NULL);
  if (uart2_rx_semphore == NULL || uart2_port.startRx() != HAL_OK) {
    return 1;
  }
  
  uart3_rx_semphore = osSemaphoreNew(1, 0, NULL);
  if (uart3_rx_semphore == NULL || uart3_port.startRx() != HAL_OK) {
    return 1;
  }

  uart4_rx_semphore = osSemaphoreNew(1, 0, NULL);
  if (uart4_rx_semphore == NULL || uart4_port.startRx() != HAL_OK) {
    return 1;
  }

  uart5_rx_semphore = osSemaphoreNew(1, 0, NULL);
  if (uart5_rx_semphore == NULL || uart5_port.startRx() != HAL_OK) {
    return 1;
  }

  // position模块初始化
  position.init();

  // usb 外设
  usbcdc_rx_semphore = osSemaphoreNew(1, 0, NULL);
  if (usbcdc_rx_semphore == NULL) {
    return 1;
  }
  ros_protocol.init();
  UsbPort::Instance().SetRxCallback(onUsbRxCb, NULL);
  return 0;
}

void onUart2RxCb(const uint8_t *data, size_t len, void *user) {
  (void)user;
  if (data != nullptr && len > 0 && uart2_rx_semphore != NULL) {
    (void)osSemaphoreRelease(uart2_rx_semphore);
  }
}

void onUart3RxCb(const uint8_t *data, size_t len, void *user) {
  (void)user;
  if (data != nullptr && len > 0 && uart3_rx_semphore != NULL) {
    (void)osSemaphoreRelease(uart3_rx_semphore);
  }
}

void onUart4RxCb(const uint8_t *data, size_t len, void *user) {
  (void)user;
  if (data != nullptr && len > 0 && uart4_rx_semphore != NULL) {
    (void)osSemaphoreRelease(uart4_rx_semphore);
  }
}

void onUart5RxCb(const uint8_t *data, size_t len, void *user) {
  (void)user;
  if (data != nullptr && len > 0 && uart5_rx_semphore != NULL) {
    (void)osSemaphoreRelease(uart5_rx_semphore);
  }
}

void onUsbRxCb(const uint8_t *data, size_t len, void *user) {
  (void)user;
  if (data != nullptr && len > 0 && usbcdc_rx_semphore != NULL) {
    (void)osSemaphoreRelease(usbcdc_rx_semphore);
  }
}

CanBus::ClassicPack watchcan1[10];
void can1SendTask(void *argument) {
  TickType_t currentTime = xTaskGetTickCount();

  CanBus::ClassicPack pack_group1;
  pack_group1.type = CanBus::Type::STANDARD;
  const uint32_t motor_group1_ids[4] = {0x201, 0x202, 0x203, 0x204};

  CanBus::ClassicPack pack_group2;
  pack_group2.type = CanBus::Type::STANDARD;
  const uint32_t motor_group2_ids[4] = {0x205, 0x206, 0x207, 0x208};
  uint8_t len = 8;

  for (;;) {

    pack_group1.id = 0x200; // DJI Group 1
    int16_t commands_group1[4] = {0};
    commands_group1[0] = static_cast<int16_t>(VP_L_motor.cmdTrans()); // 0x201
    commands_group1[1] = static_cast<int16_t>(VP_R_motor.cmdTrans()); // 0x202
    commands_group1[2] = static_cast<int16_t>(EVP_motor.cmdTrans()); // 0x203   
    commands_group1[3] = static_cast<int16_t>(EClaw_motor.cmdTrans()); // 0x204
    packDJIMotorCanMsg(pack_group1.id, motor_group1_ids, commands_group1, 4, pack_group1.data, len);
    fdcan1_bus.addCanMsg(pack_group1);

    // 一帧固定打包 2 个槽位：0x205~0x206
    pack_group2.id = 0x1FF; // DJI Group 2
    int16_t commands_group2[4] = {0};
    commands_group2[0] = static_cast<int16_t>(Claw_motor.cmdTrans()); // 0x205
    commands_group2[1] = static_cast<int16_t>(0); // 0x206
    commands_group2[2] = static_cast<int16_t>(0); // 0x207
    commands_group2[3] = static_cast<int16_t>(0); // 0x208
    packDJIMotorCanMsg(pack_group2.id, motor_group2_ids, commands_group2, 4, pack_group2.data, len);
    fdcan1_bus.addCanMsg(pack_group2);

    vTaskDelayUntil(&currentTime, 1); // 每1ms执行一次发送任务
  }
}

void can2SendTask(void *argument) {
  TickType_t currentTime = xTaskGetTickCount();

  CanBus::ClassicPack pack_group1;
  pack_group1.type = CanBus::Type::STANDARD;
  const uint32_t motor_group1_ids[4] = {0x201, 0x202, 0x203, 0x204};

  CanBus::ClassicPack pack_group2;
  pack_group2.type = CanBus::Type::STANDARD;
  const uint32_t motor_group2_ids[4] = {0x205, 0x206, 0x207, 0x208};
  uint8_t len = 8;
  for (;;) {
    pack_group1.id = 0x200; // DJI Group 1
    int16_t commands_group1[4] = {0};
    commands_group1[0] = static_cast<int16_t>(0); // 0x201
    commands_group1[1] = static_cast<int16_t>(0); // 0x202
    commands_group1[2] = static_cast<int16_t>(0); // 0x203   
    commands_group1[3] = static_cast<int16_t>(0); // 0x204
    packDJIMotorCanMsg(pack_group1.id, motor_group1_ids, commands_group1, 4, pack_group1.data, len);
    fdcan2_bus.addCanMsg(pack_group1);

    // 一帧固定打包 2 个槽位：0x205~0x206
    pack_group2.id = 0x1FF; // DJI Group 2
    int16_t commands_group2[4] = {0};
    commands_group2[0] = static_cast<int16_t>(0); // 0x205
    commands_group2[1] = static_cast<int16_t>(0); // 0x206
    commands_group2[2] = static_cast<int16_t>(0); // 0x207
    commands_group2[3] = static_cast<int16_t>(0); // 0x208
    packDJIMotorCanMsg(pack_group2.id, motor_group2_ids, commands_group2, 4, pack_group2.data, len);
    fdcan2_bus.addCanMsg(pack_group2);

    vTaskDelayUntil(&currentTime, 1); // 每1ms执行一次发送任务
  }
}

void can3SendTask(void *argument) {
  TickType_t currentTime = xTaskGetTickCount();

  CanBus::ClassicPack pack_group1;
  pack_group1.type = CanBus::Type::STANDARD;
  const uint32_t motor_group1_ids[4] = {0x201, 0x202, 0x203, 0x204};

  CanBus::ClassicPack pack_group2;
  pack_group2.type = CanBus::Type::STANDARD;
  const uint32_t motor_group2_ids[4] = {0x205, 0x206, 0x207, 0x208};
  uint8_t len = 8;

  for (;;) {

    pack_group1.id = 0x200; // DJI Group 1
    int16_t commands_group1[4] = {0};
    commands_group1[0] = static_cast<int16_t>(DL_L_motor.cmdTrans()); // 0x201
    commands_group1[1] = static_cast<int16_t>(DL_R_motor.cmdTrans()); // 0x202
    commands_group1[2] = static_cast<int16_t>(ML_L_motor.cmdTrans()); // 0x203   
    commands_group1[3] = static_cast<int16_t>(ML_R_motor.cmdTrans()); // 0x204
    packDJIMotorCanMsg(pack_group1.id, motor_group1_ids, commands_group1, 4, pack_group1.data, len);
    fdcan3_bus.addCanMsg(pack_group1);

    // 一帧固定打包 2 个槽位：0x205~0x206
    pack_group2.id = 0x1FF; // DJI Group 2
    int16_t commands_group2[4] = {0};
    commands_group2[0] = static_cast<int16_t>(0); // 0x205
    commands_group2[1] = static_cast<int16_t>(0); // 0x206
    commands_group2[2] = static_cast<int16_t>(0); // 0x207
    commands_group2[3] = static_cast<int16_t>(0); // 0x208
    packDJIMotorCanMsg(pack_group2.id, motor_group2_ids, commands_group2, 4, pack_group2.data, len);
    fdcan3_bus.addCanMsg(pack_group2);

    vTaskDelayUntil(&currentTime, 1); // 每1ms执行一次发送任务
  }
}

void uart3RxProcessTask(void *argument) {
  (void)argument;
  if(!rm_data_pub.IsValid()) return;

  for(;;) {
    (void)osSemaphoreAcquire(uart3_rx_semphore, osWaitForever);
    UartPort::Packet packet{};
    while(uart3_port.Read(packet)) {
      for(uint16_t i = 0; i < packet.len; ++i) {
        uint8_t frame_id = rm_pocket.processByte(packet.data[i]);
        if(frame_id != 0) {
          const auto &rm_data = rm_pocket.getRCState();
          
          rm_msg.swA_last = rm_msg.swA;
          rm_msg.swB_last = rm_msg.swB;
          rm_msg.swC_last = rm_msg.swC;
          rm_msg.swD_last = rm_msg.swD;
          rm_msg.swE_last = rm_msg.swE;

          rm_msg.trimLeft_last = rm_msg.trimLeft;
          rm_msg.trimRight_last = rm_msg.trimRight;
          
          rm_msg.joyLHori = rm_data.joyLHori;
          rm_msg.joyLVert = rm_data.joyLVert;
          rm_msg.joyRHori = rm_data.joyRHori;
          rm_msg.joyRVert = rm_data.joyRVert;
          rm_msg.swA = rm_data.swA;
          rm_msg.swB = rm_data.swB;
          rm_msg.swC = rm_data.swC;
          rm_msg.swD = rm_data.swD;
          rm_msg.swE = rm_data.swE;
          rm_msg.pot = rm_data.pot;
          rm_msg.x_cnt = rm_data.x_cnt;
          rm_msg.y_cnt = rm_data.y_cnt;
          rm_msg.cursor = rm_data.cursor;
          rm_msg.trimLeft = rm_data.trimLeft;
          rm_msg.trimRight = rm_data.trimRight;
          

          rm_data_pub.Publish(rm_msg);
        }
      }
    }
  }
}
//航模回传
void uart3SendTask(void *argument) {
  (void)argument;

  // UartStateMachine::UART_DataFrame frame{};
  // frame.id = kExampleId;
  // frame.length = kExamplePayloadLength;
  // for (uint8_t i = 1; i < frame.length; ++i) {
  //   frame.data[i] = examplePayloadByte(i);
  // }

  for(;;)
  {
    // const HAL_StatusTypeDef status = uart3Tx.processTxData(frame);
    // exampleTxStatus = status;
    // if (status == HAL_OK) {
    //   exampleTxOkCount = exampleTxOkCount + 1;
    // } else {
    //   exampleTxErrorCount = exampleTxErrorCount + 1;
    // }
    // ++frame.data[0];
    // osDelay(kExampleTxDelayTicks);
    osDelay(osWaitForever);
  }
}

//debug串口暂时先只做发送
void uart5RxProcessTask(void *argument) {
  (void)argument;
  for(;;)
  {
    // if (osSemaphoreAcquire(uart5_rx_semphore, osWaitForever) != osOK) {
    //   osDelay(1);
    //   continue;
    // }

    // uart5Rx.processRxData(countExampleRxFrame);
    // const auto errors = uart5Rx.getErrorCounters();
    // exampleRxErrors.headsign_error_count = errors.headsign_error_count;
    // exampleRxErrors.length_error_count = errors.length_error_count;
    // exampleRxErrors.crc_error_count = errors.crc_error_count;
    // exampleRxErrors.tailsign_error_count = errors.tailsign_error_count;
    osDelay(osWaitForever);
  }
}

void DebugSerialTask(void *argument) {
  (void)argument;
  static char debug_buffer[256];
  static char title[12];

  TickType_t currentTime = xTaskGetTickCount();

  for(;;)
  {
    //电机在线检测
    // title[0] =  chassis_motor1.isOffline() ? 'X' : 'O';

    // motor_status_data.chassis_motor1 = chassis_motor1.isOffline();

    motor_status_pub.Publish(motor_status_data);

    int len = snprintf(debug_buffer, sizeof(debug_buffer), "%splatform: %d.%02d\n",
                                            title,
                                            static_cast<int>(0), (static_cast<int>(abs(0 * 100)))%100
    );
    // int len = snprintf(debug_buffer, sizeof(debug_buffer), "platform: %d.%02d,%d.%02d,%d.%02d,%d.%02d\n",
    //                                           static_cast<int>(lift.platfrom_pos_pid_.Ref), (static_cast<int>(abs(lift.platfrom_pos_pid_.Ref * 100)))%100,
    //                                           static_cast<int>(lift.platfrom_pos_pid_.Measure), (static_cast<int>(abs(lift.platfrom_pos_pid_.Measure * 100)))%100,
    //                                           static_cast<int>(lift.left_v_pid_.Ref), (static_cast<int>(abs(lift.left_v_pid_.Ref * 100)))%100,
    //                                           static_cast<int>(lift.left_v_pid_.Measure), (static_cast<int>(abs(lift.left_v_pid_.Measure * 100)))%100,
    //                                           static_cast<int>(lift.right_v_pid_.Ref), (static_cast<int>(abs(lift.right_v_pid_.Ref * 100)))%100,
    //                                           static_cast<int>(lift.right_v_pid_.Measure), (static_cast<int>(abs(lift.right_v_pid_.Measure * 100)))%100
    // );
    // HAL_UART_Transmit_DMA(&huart5, (const uint8_t *)debug_buffer, sizeof(debug_buffer));
    uart5_port.writeDma(reinterpret_cast<const uint8_t*>(debug_buffer), len);
    vTaskDelayUntil(&currentTime, 10);//10ms发送一次
  }
}

void usbCdcProcessTask(void *argument) {

  (void)argument;

  for (;;) {
    // (void)osSemaphoreAcquire(usbcdc_rx_semphore, osWaitForever);

    // UsbPort::Packet packet{};
    // while (UsbPort::Instance().Read(packet)) {
    //   // 逐个字节解析
    //   for (uint16_t i = 0; i < packet.len; ++i) {
    //     uint8_t frame_id = ros_protocol.processData(packet.data[i]);
    //     if (frame_id != 0) {
    //       switch (frame_id) {
    //         case static_cast<uint8_t>(ROSProtocol::package_id::QR_CODE_BAG): {
    //           // 发布二维码类型
    //           const auto &qr_types = ros_protocol.getQRCodeBagData().QR_type;
    //           qr_code_data.QR_type = qr_types;
    //           qr_code_data_pub.Publish(qr_code_data);
    //           //重复应答
    //           // uint8_t rev[64] = {0};
    //           // memcpy(rev, &ros_protocol.getQRCodeBagData(), sizeof(ros_protocol.getQRCodeBagData()));
    //           // UsbPort::Instance().WriteAsync(rev, sizeof(ros_protocol.getQRCodeBagData()));
    //           break;
    //         }
    //         default:
    //           break;
    //       }

    //     }
    //   }
    // }
    //原用于二维码显示相关，现屏蔽
    osDelay(osWaitForever);
  }
}

void usbCdcSendTask(void *argument) {
  (void)argument;

  // TickType_t currentTime = xTaskGetTickCount();

  // if(!qr_code_cmd_sub.IsValid()) {
  //   return;
  // }

  // if(!qr_code_data_pub.IsValid()) {
  //   return;
  // }

  // for (;;) {
  //   if(qr_code_cmd_sub.TryGet(&qr_code_cmd)) {
  //     uint8_t tx[64] = {0};
  //     uint8_t frame_length = ros_protocol.packQRMsg(tx, qr_code_cmd.QR_type);
  //     UsbPort::Instance().WriteAsync(tx, frame_length);
  //   }
  //   vTaskDelayUntil(&currentTime, 10); // 每10ms发送一次
  // }
  //原用于二维码显示相关，现屏蔽
  for(;;)
  {
    osDelay(osWaitForever);
  }
}

void uart2RxProcessTask(void *argument) {
  (void)argument;

  for (;;) {
    (void)osSemaphoreAcquire(uart2_rx_semphore, osWaitForever);

    UartPort::Packet packet{};
    while (uart2_port.Read(packet)) {
      // 逐字节喂给IMU协议解析器
      for (uint16_t i = 0; i < packet.len; ++i) {
        uint8_t frame_type = wit_imu.processByte(packet.data[i]);
        if (frame_type == 0x53) {
          // 一帧角度数据解析完毕，发布到Topic总线
          const auto &data = wit_imu.getImuData();
          imu_msg.yaw_rad = data.yaw_rad;
          imu_msg.pitch_rad = data.pitch_rad;
          imu_msg.roll_rad = data.roll_rad;
          imu_data_pub.Publish(imu_msg);
        }
      }
    }

  }
}

void uart4RxProcessTask(void *argument) {
  (void)argument;
  if (!Position_data_pub.IsValid()) {
    return;
  }

  for (;;) {
    (void)osSemaphoreAcquire(uart4_rx_semphore, osWaitForever);

    UartPort::Packet packet{};
    while (uart4_port.Read(packet)) {
      for (uint16_t i = 0; i < packet.len; ++i) {
        uint8_t frame_id = position.processByte(packet.data[i]);
        if (frame_id != 0) {
          const auto &pos_data = position.getData();
          Position_msg.frame_id = pos_data.frame_id;
          Position_msg.payload_length = pos_data.payload_length;
          Position_msg.frame_count = pos_data.frame_count;
          Position_msg.x = pos_data.x;
          Position_msg.y = pos_data.y;
          Position_msg.yaw = pos_data.yaw;
          Position_msg.yaw_speed = pos_data.yaw_speed;
          Position_data_pub.Publish(Position_msg);
        }
      }
    }
  }
}
