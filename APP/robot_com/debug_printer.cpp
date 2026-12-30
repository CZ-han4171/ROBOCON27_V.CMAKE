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

bool DebugPrinter::Register(uint8_t id, const float *value, uint8_t decimals) {
  if (value == nullptr) return false;
  if (id >= kValueCount) return false;
  if (m_values[id] != nullptr) return false;
  if (decimals > 4) return false;   
  m_values[id] = value;
  m_decimals[id] = decimals;
  ++m_value_count;                            
  return true;
}

uint16_t DebugPrinter::Build(char *out, uint16_t cap) {
  static constexpr char kLabel[] = "platform: ";
  static constexpr int kScale[] = {1, 10, 100, 1000, 10000};
  uint16_t idx = 0;

  for (uint8_t i = 0; i < m_title_count && idx + 1 < cap; ++i) {
    out[idx++] = m_titles[i] ? (m_titles[i]->isOffline() ? 'X' : 'O') : '?';
  }

  for (uint8_t i = 0; i < sizeof(kLabel) - 1 && idx + 1 < cap; ++i) {
    out[idx++] = kLabel[i];
  }
  
  for (uint8_t id = 0; id < m_value_count && idx + 1 < cap; ++id) {
    if (id > 0) out[idx++] = ',';  
    uint8_t d = m_decimals[id];
    int scale = kScale[d];
    float v = m_values[id] ? *m_values[id] : 0.0f;
    float av = fabsf(v);
    int total = (int)(av * scale + 0.5f);
    int ip = total / scale;
    int frac = total % scale;
    const char *sign = (v < 0.0f) ? "-" : "";
    int n;
    if (d == 0)
    {n = snprintf(&out[idx], cap - idx, "%s%d", sign, ip);}
    else{n = snprintf(&out[idx], cap - idx, "%s%d.%0*d", sign, ip, d, frac);}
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