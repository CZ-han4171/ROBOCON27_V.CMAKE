#include "debug_printer.hpp"
#include <stdio.h>
#include <cmath>
bool DebugPrinter::Register(uint8_t id, MotorBase *motor) {
  if (motor == nullptr) return false;          
  if (id >= kTitleCount) return false;
  if (m_titles[id] != nullptr) return false;
  m_titles[id] = motor;                       
  ++m_title_count;
  return true;
}

bool DebugPrinter::Register(uint8_t id, const float *value) {
  if (value == nullptr) return false;
  if (id >= kValueCount) return false;
  if (m_values[id] != nullptr) return false;
  m_values[id] = value;
  ++m_value_count;                            
  return true;
}

uint16_t DebugPrinter::Build(char *out, uint16_t cap) {
  static constexpr char kLabel[] = "platform: ";
  uint16_t idx = 0;

  for (uint8_t i = 0; i < m_title_count && idx + 1 < cap; ++i) {
    out[idx++] = m_titles[i] ? (m_titles[i]->isOffline() ? 'X' : 'O') : '?';
  }

  for (uint8_t i = 0; i < sizeof(kLabel) - 1 && idx + 1 < cap; ++i) {
    out[idx++] = kLabel[i];
  }
  
  for (uint8_t id = 0; id < m_value_count && idx + 1 < cap; ++id) {
    if (id > 0) out[idx++] = ',';                   
    float v = m_values[id] ? *m_values[id] : 0.0f;
    float av = fabsf(v);
    int total = (int)(av * 100.0f + 0.5f);
    int ip = total / 100;
    int frac = total % 100;
    int n = snprintf(&out[idx], cap - idx, "%s%d.%02d",
                     (v < 0.0f) ? "-" : "", ip, frac);
    if (n < 0) break;
    if (n >= (int)(cap - idx))
    {
        idx = cap - 1;
        break;
    }
    idx += n;
  }

  if (idx + 1 < cap) out[idx++] = '\n';
  return idx;
}