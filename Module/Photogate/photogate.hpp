/**
 * @file photogate.hpp
 * @author CZhan
 * @brief
 * @version 1.0
 * @date 2026-11-26
 *
 * @copyright
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#pragma once

#include "FreeRTOS.h"
#include "bsp_dwt.h"
#include "cmsis_os.h"
#include "task.h"
#include "topics.hpp"
#include "topic_pool.hpp"
#include <cstdint>

class Photogate {
public:
    Photogate(const GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin,
              float confirm_pass_time, float detect_direction)
            :GPIOx_(GPIOx),GPIO_Pin_(GPIO_Pin),confirm_pass_time_(confirm_pass_time),detect_direction_(detect_direction){
            }

    void Update() {
        rising_edge_ = false;
        falling_edge_ = false;

        dt = DWT_GetDeltaT(&DWT_CNT);
        raw_detected_last_ = raw_detected_;
        detected_last_ = detected_;
        raw_detected_ = HAL_GPIO_ReadPin(GPIOx_, GPIO_Pin_) ==
                    (detect_direction_ ? GPIO_PIN_RESET : GPIO_PIN_SET);

        // 检测和释放共用消抖时间。电平变化或采样中断时重新计时，保留已确认的状态。
        if (raw_detected_ == detected_ || raw_detected_ != raw_detected_last_ ||
            dt >= confirm_pass_time_) {
            confirm_time_ = 0.0f;
            return;
        }

        confirm_time_ += dt;
        if (confirm_time_ >= confirm_pass_time_) {
            detected_ = raw_detected_;
            confirm_time_ = 0.0f;
        }

        if( detected_ != detected_last_ ){
            if( detected_ == true ) rising_edge_ = true;
            else if( detected_ == false ) falling_edge_ = true;
        }
    }
    
    bool getDetect(){ return detected_; }
    bool getRisingEdge(){ return rising_edge_; }
    bool getFallingEdge(){ return falling_edge_; }

private:
    const GPIO_TypeDef* GPIOx_;
    uint16_t GPIO_Pin_;
    float confirm_pass_time_;
    bool detect_direction_;

    bool raw_detected_{false};
    bool raw_detected_last_{false};
    bool detected_{false};
    bool detected_last_{false};

    bool rising_edge_{false};
    bool falling_edge_{false};

    float confirm_time_{0};
    float dt{0};
    uint32_t DWT_CNT{0};
};
