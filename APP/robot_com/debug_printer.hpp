#pragma once
#include <array>
#include <cstdint>
#include "Motor.hpp"

class DebugPrinter {
public:
  static constexpr uint8_t kTitleCount = 12;  
  static constexpr uint8_t kValueCount = 24;

  bool Register(uint8_t id, MotorBase *motor);
  bool Register(uint8_t id, const float *value, uint8_t decimals = 2);
  uint16_t Build(char *out, uint16_t cap);

private:
  std::array<MotorBase *, kTitleCount> m_titles{};   
  std::array<const float *, kValueCount> m_values{}; 
  std::array<uint8_t, kValueCount> m_decimals{};
  uint8_t m_title_count = 0;
  uint8_t m_value_count = 0;
};

extern DebugPrinter g_debug_printer;