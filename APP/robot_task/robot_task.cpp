/**
 * @file robot_task.h
 * @author 大帅将军 ，Keten (2863861004@qq.com)
 * @brief 任务管理和任务间通讯
 * @version 0.1
 * @date 2026-04-18
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
/* RTOS层及mcu main接口 */
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "cmsis_os2.h"
#include "main.h"
#include "task.h"

/* bsp 层接口头文件 */
#include "bsp_dwt.h"
#include "chassis_task.h"
#include "upper_task.hpp"
#include "com_config.hpp"
#include "control_task.h"
#include "debug_task.h"
#include "fsm_task.h"
#include "spi_can_config.hpp"

/* module层接口头文件 */

/* Definitions for TaskHand */
extern osThreadId_t CAN1_Send_TaskHandle;
extern osThreadId_t CAN2_Send_TaskHandle;
extern osThreadId_t CAN3_Send_TaskHandle;
extern osThreadId_t CAN4_Send_TaskHandle;
extern osThreadId_t CAN4_Bus_TaskHandle;
extern osThreadId_t uart3SendTaskHandle;
extern osThreadId_t uart2ProcessTaskHandle;
extern osThreadId_t uart3ProcessTaskHandle;
extern osThreadId_t uart4ProcessTaskHandle;
extern osThreadId_t uart5ProcessTaskHandle;
extern osThreadId_t uart6ProcessTaskHandle;
extern osThreadId_t Debug_TaskHandle;
extern osThreadId_t ChassisTaskHandle;
extern osThreadId_t ChassisDataTaskHandle;
extern osThreadId_t ControlTaskHandle;
extern osThreadId_t FsmTaskHandle;
extern osThreadId_t usbcdcProcessTaskHandle;
extern osThreadId_t usbcdcSendTaskHandle;
extern osThreadId_t DebugSerialTaskHandle;
extern osThreadId_t UpperTaskHandle;

void osTaskInit(void) {
  const osThreadAttr_t CAN1_SendTaskHandle_attributes = {
      .name = "CAN1_Send_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  CAN1_Send_TaskHandle =
      osThreadNew(can1SendTask, NULL, &CAN1_SendTaskHandle_attributes);

  const osThreadAttr_t CAN2_SendTaskHandle_attributes = {
      .name = "CAN2_Send_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  CAN2_Send_TaskHandle =
      osThreadNew(can2SendTask, NULL, &CAN2_SendTaskHandle_attributes);

  const osThreadAttr_t CAN3_SendTaskHandle_attributes = {
      .name = "CAN3_Send_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  CAN3_Send_TaskHandle =
      osThreadNew(can3SendTask, NULL, &CAN3_SendTaskHandle_attributes);

  // 第 4 路 CAN FD（SPI 转 MCP2518FD）：链路任务，5ms 周期 + INT 唤醒
  const osThreadAttr_t CAN4_BusTaskHandle_attributes = {
      .name = "CAN4_Bus_TaskHandle",
      .stack_size = 384 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  CAN4_Bus_TaskHandle = osThreadNew(can4BusTask, NULL, &CAN4_BusTaskHandle_attributes);

  // 第 4 路 CAN FD：组帧发送任务（和 can3SendTask 同角色，100 Hz）
  const osThreadAttr_t CAN4_SendTaskHandle_attributes = {
      .name = "CAN4_Send_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  CAN4_Send_TaskHandle = osThreadNew(can4SendTask, NULL, &CAN4_SendTaskHandle_attributes);

  const osThreadAttr_t DebugTaskHandle_attributes = {
      .name = "Debug_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  Debug_TaskHandle = osThreadNew(debugTask, NULL, &DebugTaskHandle_attributes);

  const osThreadAttr_t ChassisTaskHandle_attributes = {
      .name = "Chassis_TaskHandle",
      .stack_size = 1024 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  ChassisTaskHandle =
      osThreadNew(chassisTask, NULL, &ChassisTaskHandle_attributes);

//   const osThreadAttr_t ChassisDataTaskHandle_attributes = {
//       .name = "ChassisData_TaskHandle",
//       .stack_size = 128 * 4,
//       .priority = (osPriority_t)osPriorityNormal,
//   };
//   ChassisDataTaskHandle =
//       osThreadNew(ChassisDataTask, NULL, &ChassisDataTaskHandle_attributes);

  const osThreadAttr_t ControlTaskHandle_attributes = {
      .name = "Control_TaskHandle",
      .stack_size = 512 * 4,
      .priority = (osPriority_t)osPriorityBelowNormal7,
  };
  ControlTaskHandle =
      osThreadNew(controlTask, NULL, &ControlTaskHandle_attributes);
      
  const osThreadAttr_t FsmTaskHandle_attributes = {
      .name = "Fsm_TaskHandle",
      .stack_size = 512 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  FsmTaskHandle = osThreadNew(fsmTask, NULL, &FsmTaskHandle_attributes);

      //uart2用于同IMU串口通信
  const osThreadAttr_t Uart2ProcessTaskHandle_attributes = {
      .name = "Uart2Process_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  uart2ProcessTaskHandle =
      osThreadNew(uart2RxProcessTask, NULL, &Uart2ProcessTaskHandle_attributes);

      //uart3用于同rm_pocket串口通信
  const osThreadAttr_t Uart3ProcessTaskHandle_attributes = {
      .name = "Uart3Process_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  uart3ProcessTaskHandle =
      osThreadNew(uart3RxProcessTask, NULL, &Uart3ProcessTaskHandle_attributes);

      //uart4用于同Position串口通信
  const osThreadAttr_t Uart4ProcessTaskHandle_attributes = {
      .name = "Uart4Process_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal1,
  };
  uart4ProcessTaskHandle =
      osThreadNew(uart4RxProcessTask, NULL, &Uart4ProcessTaskHandle_attributes);

        //uart5用于同上位机串口通信
  const osThreadAttr_t Uart5ProcessTaskHandle_attributes = {
      .name = "Uart5Process_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal1,
  };
  uart5ProcessTaskHandle =
      osThreadNew(uart5RxProcessTask, NULL, &Uart5ProcessTaskHandle_attributes);

        //uart6用于同激光测距串口通信
  const osThreadAttr_t Uart6ProcessTaskHandle_attributes = {
      .name = "Uart6Process_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  uart6ProcessTaskHandle =
      osThreadNew(uart6RxProcessTask, NULL, &Uart6ProcessTaskHandle_attributes);

  const osThreadAttr_t UsbcdcProcessTaskHandle_attributes = {
      .name = "UsbcdcProcess_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal1,
  };
  usbcdcProcessTaskHandle =
      osThreadNew(usbCdcProcessTask, NULL, &UsbcdcProcessTaskHandle_attributes);

  const osThreadAttr_t UsbcdcSendTaskHandle_attributes = {
      .name = "UsbcdcSend_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal1,
  };
  usbcdcSendTaskHandle =
      osThreadNew(usbCdcSendTask, NULL, &UsbcdcSendTaskHandle_attributes);

  const osThreadAttr_t DebugSerialTaskHandle_attributes = {
      .name = "DebugSerial_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityLow,
  };
  DebugSerialTaskHandle =
      osThreadNew(DebugSerialTask, NULL, &DebugSerialTaskHandle_attributes);

  const osThreadAttr_t Uart3SendTaskHandle_attributes = {
      .name = "Uart3Send_TaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal1,
  };
  uart3SendTaskHandle =
      osThreadNew(uart3SendTask, NULL, &Uart3SendTaskHandle_attributes);

  const osThreadAttr_t UpperTaskHandle_attributes = {
      .name = "UpperTaskHandle",
      .stack_size = 256 * 4,
      .priority = (osPriority_t)osPriorityNormal1,
  };
  UpperTaskHandle =   
      osThreadNew(UpperTask, NULL, &UpperTaskHandle_attributes);
}
