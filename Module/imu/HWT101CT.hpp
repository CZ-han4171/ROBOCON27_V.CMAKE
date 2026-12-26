#pragma once

#include <cstdint>

class HWT101CT {
public:
  static constexpr uint8_t kFrameHeader0 = 0x55;
  static constexpr uint8_t kFrameIdGyro = 0x52;
  static constexpr uint8_t kFrameIdAngle = 0x53;
  static constexpr uint8_t kFrameLength = 11;

  struct Data {
    int16_t rwz_raw{0};
    int16_t wz_raw{0};
    float gyro_z_raw_rad_s{0.0f}; // RWz，校准前
    float gyro_z_rad_s{0.0f};     // Wz，校准后

    int16_t yaw_raw{0};
    float yaw_rad{0.0f};
    uint16_t version{0}; // 0x53 帧中的 VL、VH

    uint8_t last_frame_id{0};
    uint32_t frame_count{0};
  };

  uint8_t init();

  // Feed one UART byte. Returns the decoded frame id, or 0 when no frame is ready.
  uint8_t processByte(uint8_t byte);

  const Data &getData() const { return data_; }
  bool frameReady() const { return frame_ready_; }
  void clearFrameReady() { frame_ready_ = false; }
  void resetState();

private:
  enum class RxState {
    WaitingHeader0,
    WaitingHeader1,
    ReceivingFrame,
  };

  static bool checkSum(const uint8_t *frame);
  static bool isSupportedFrameId(uint8_t frame_id);
  static uint16_t readUint16LE(uint8_t low, uint8_t high);

  void parseFrame();

  RxState rx_state_{RxState::WaitingHeader0};
  uint8_t frame_[kFrameLength]{};
  uint8_t frame_index_{0};
  Data data_{};
  bool frame_ready_{false};
};
