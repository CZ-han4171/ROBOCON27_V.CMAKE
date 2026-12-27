#include "LaserRanger.hpp"

void LaserRanger::init() {
  resetState();
  data_.valid = false;
}

void LaserRanger::resetState() {
  state_ = RxState::WAIT_ADDR;
  rx_idx_ = 0;
}

uint8_t LaserRanger::processByte(uint8_t byte) {
switch (state_) {
case RxState::WAIT_ADDR:
    if (byte == kAddr)
    {
        rx_buf_[0] = byte;
        rx_idx_ = 1;
        state_ = RxState::WAIT_CMD;
    }
    break;

case RxState::WAIT_CMD:
    if (byte == 0x06)
    {
        rx_buf_[1] = byte;
        rx_idx_ = 2;
        state_ = RxState::WAIT_FUNC;
    }
    else
    {
        resetState();
    }
    break;

case RxState::WAIT_FUNC:
    if (byte == 0x83)
    {
        rx_buf_[2] = byte;
        rx_idx_ = 3;
        state_ = RxState::WAIT_DATA;
    }
    else
    {
        resetState();
    }
    break;

case RxState::WAIT_DATA:
    rx_buf_[rx_idx_++] = byte;
    if (rx_idx_ == 4 && byte == 'E')
    {
        state_ = RxState::WAIT_ERR;
    }
    else if (rx_idx_ == data_len_ + 3)
    {
        state_ = RxState::WAIT_CS;
    }
    break;

case RxState::WAIT_ERR:
    rx_buf_[rx_idx_++] = byte;
    if (rx_idx_ == 9)
    {
        state_ = RxState::WAIT_CS;
    }
    break;

case RxState::WAIT_CS:
{
    rx_buf_[rx_idx_++] = byte;
    const bool ok = (calcCs(rx_buf_, rx_idx_ - 1) == byte);
    const bool errFrame = (rx_idx_ == 10);
    resetState();

    if (!ok)
        return 0;
    if (errFrame)
    {
        data_.valid = false;
        return 2;
    }

    uint32_t v = 0;
    for (uint8_t i = 3; i < 3 + data_len_; ++i)
    {
        if (rx_buf_[i] >= '0' && rx_buf_[i] <= '9')
        {
            v = v * 10 + static_cast<uint32_t>(rx_buf_[i] - '0');
        }
    }
    data_.distance_mm = static_cast<float>(v) * dist_scale_;
    data_.valid = true;
    return 1;
}
}
return 0;
}

uint8_t LaserRanger::calcCs(const uint8_t *frame, uint8_t len) {
  uint16_t sum = 0;
  for (uint8_t i = 0; i < len; ++i) {
    sum += frame[i];
  }
  return static_cast<uint8_t>(~sum + 1);
}

uint8_t LaserRanger::buildConfigCmd(uint8_t func, uint8_t param, uint8_t *out) {
  out[0] = 0xFA; out[1] = 0x04; out[2] = func; out[3] = param;
  out[4] = calcCs(out, 4);
  return 5;
}
uint8_t LaserRanger::buildResolutionCmd(uint8_t *out, uint8_t resolution) { return buildConfigCmd(0x0C, resolution, out); }
uint8_t LaserRanger::buildFreqCmd(uint8_t *out, uint8_t hz)             { return buildConfigCmd(0x0A, hz, out); }
uint8_t LaserRanger::buildRangeCmd(uint8_t *out, uint8_t meters)        { return buildConfigCmd(0x09, meters, out); }

uint8_t LaserRanger::buildStartCmd(uint8_t *out) {
  out[0] = kAddr;
  out[1] = 0x06;
  out[2] = 0x03;
  out[3] = calcCs(out, 3);
  return 4;
}

uint8_t LaserRanger::buildStopCmd(uint8_t *out) {
  out[0] = kAddr;
  out[1] = 0x06;
  out[2] = 0x05;
  out[3] = 0x00;             
  out[4] = calcCs(out, 4);
  return 5;
}

void LaserRanger::setResolution(uint8_t resolution) {
  data_len_   = (resolution == 1) ? 7 : 8;
  dist_scale_ = (resolution == 1) ? 1.0f : 0.1f;
  resetState();   
}