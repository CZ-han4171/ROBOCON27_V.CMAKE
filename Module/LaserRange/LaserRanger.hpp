#pragma once
#include <cstdint>

// 高精度激光测距模块（9600 8N1，默认地址 0x80）
class LaserRanger {
public:
  struct LaserData {
    float distance_mm{0.0f};
    bool valid{false};
  };
  
  static constexpr uint8_t kAddr = 0x80;//默认地址
  static constexpr uint8_t kResolution = 1; //分辨率  1=1mm, 2=0.1mm
  static constexpr uint8_t kDataLen = (kResolution == 1 ? 7 : 8);
  static constexpr float kDistScale = (kResolution == 1) ? 1.0f : 0.1f;
  void init();

  uint8_t processByte(uint8_t byte);

  const LaserData &getData() const { return data_; }

  static uint8_t buildConfigCmd(uint8_t func, uint8_t param, uint8_t *out);
  static uint8_t buildResolutionCmd(uint8_t *out, uint8_t resolution); 
  static uint8_t buildFreqCmd(uint8_t *out, uint8_t hz);               
  static uint8_t buildRangeCmd(uint8_t *out, uint8_t meters);          
  static uint8_t buildStartCmd(uint8_t *out);
  static uint8_t buildStopCmd(uint8_t *out);
  static uint8_t calcCs(const uint8_t *frame, uint8_t len);
  void setResolution(uint8_t resolution);
private:
  enum class RxState : uint8_t {
    WAIT_ADDR,
    WAIT_CMD, 
    WAIT_FUNC, 
    WAIT_DATA,
    WAIT_ERR,  
    WAIT_CS,  
  };

  void resetState();

  RxState state_{RxState::WAIT_ADDR};
  uint8_t rx_buf_[16]{};
  uint8_t rx_idx_{0};
  LaserData data_{};

  uint8_t data_len_{kDataLen};   // 当前分辨率的数据区长度
  float dist_scale_{kDistScale}; // 当前分辨率的换算系数
};