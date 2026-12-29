/**
 * @file com_config.h
 * @author Keten (2863861004@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-04-21
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#pragma once
#include "Canbus.hpp"
#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "bsp_dwt.h"
#include "cmsis_os.h"

/*------------------------------------extern------------------------------------*/

/*-----------------------------------macro------------------------------------*/

/*----------------------------------function----------------------------------*/

uint8_t comServiceInit();

void can1SendTask(void *argument);
void can2SendTask(void *argument);
void can3SendTask(void *argument);
void uart2RxProcessTask(void *argument);
void uart3RxProcessTask(void *argument);
void uart3SendTask(void *argument);
void uart4RxProcessTask(void *argument);
void uart5RxProcessTask(void *argument);
void uart1RxProcessTask(void *argument);
void uart6RxProcessTask(void *argument);
void uart8RxProcessTask(void *argument);
void uart9RxProcessTask(void *argument);
void uart10RxProcessTask(void *argument);
void usbCdcProcessTask(void *argument);
void usbCdcSendTask(void *argument);
void posCtrlTask(void *argument);
void DebugSerialTask(void *argument);
void omniIrSendTask(void *argument);
void whisperIrSendTask(void *argument);
void laserStart();
void laserStop();
void laserSetResolution(uint8_t resolution); //分辨率 1 = 1mm, 2 = 0.1mm
void laserSetFreq(uint8_t hz);//频率 0 = 最低(3Hz), 5, 10, 20
void laserSetRange(uint8_t meters);// 量程5, 10, 30, 50, 80 米

extern CanBus fdcan1_bus;
extern CanBus fdcan2_bus;
extern CanBus fdcan3_bus;

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

#endif
