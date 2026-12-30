#include "HWT101CT.hpp"

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kYawRadPerCount = kPi / 32768.0f;
// RWz 和 Wz 的量程均为 ±2000 °/s。
constexpr float kGyroRadPerSecPerCount = (2000.0f / 32768.0f) * (kPi / 180.0f);
} // namespace

uint8_t HWT101CT::init() {
  resetState();
  data_ = Data{};
  frame_ready_ = false;
  return 1;
}

void HWT101CT::resetState() {
  rx_state_ = RxState::WaitingHeader0;
  frame_index_ = 0;
}

uint8_t HWT101CT::processByte(uint8_t byte) {
  switch (rx_state_) {
  case RxState::WaitingHeader0:
    if (byte == kFrameHeader0) {
      frame_[0] = byte;
      frame_index_ = 1;
      rx_state_ = RxState::WaitingHeader1;
    }
    break;

  case RxState::WaitingHeader1:
    if (isSupportedFrameId(byte)) {
      frame_[1] = byte;
      frame_index_ = 2;
      rx_state_ = RxState::ReceivingFrame;
    } else if (byte == kFrameHeader0) {
      frame_[0] = byte;
      frame_index_ = 1;
    } else {
      resetState();
    }
    break;

  case RxState::ReceivingFrame:
    frame_[frame_index_++] = byte;
    if (frame_index_ >= kFrameLength) {
      if (checkSum(frame_)) {
        parseFrame();
        uint8_t frame_id = frame_[1];
        resetState();
        frame_ready_ = true;
        return frame_id;
      }

      if (byte == kFrameHeader0) {
        frame_[0] = byte;
        frame_index_ = 1;
        rx_state_ = RxState::WaitingHeader1;
      } else {
        resetState();
      }
    }
    break;

  default:
    resetState();
    break;
  }

  return 0;
}

bool HWT101CT::checkSum(const uint8_t *frame) {
  if (frame == nullptr) {
    return false;
  }

  uint8_t sum = 0;
  for (uint8_t i = 0; i < kFrameLength - 1; ++i) {
    sum = static_cast<uint8_t>(sum + frame[i]);
  }

  return sum == frame[kFrameLength - 1];
}

bool HWT101CT::isSupportedFrameId(uint8_t frame_id) {
  return frame_id == kFrameIdGyro || frame_id == kFrameIdAngle;
}

uint16_t HWT101CT::readUint16LE(uint8_t low, uint8_t high) {
  return static_cast<uint16_t>((static_cast<uint16_t>(high) << 8) | low);
}

void HWT101CT::parseFrame() {
  data_.last_frame_id = frame_[1];
  ++data_.frame_count;

  if (frame_[1] == kFrameIdGyro) {
    data_.rwz_raw = static_cast<int16_t>(readUint16LE(frame_[4], frame_[5]));
    data_.wz_raw = static_cast<int16_t>(readUint16LE(frame_[6], frame_[7]));
    data_.gyro_z_raw_rad_s = data_.rwz_raw * kGyroRadPerSecPerCount;
    data_.gyro_z_rad_s = data_.wz_raw * kGyroRadPerSecPerCount;
  } else if (frame_[1] == kFrameIdAngle) {
    // HWT101CT 的 0x53 帧中，字节 2~5 是保留位。
    data_.yaw_raw = static_cast<int16_t>(readUint16LE(frame_[6], frame_[7]));
    data_.yaw_rad = data_.yaw_raw * kYawRadPerCount;
    data_.version = readUint16LE(frame_[8], frame_[9]);
  }
}
