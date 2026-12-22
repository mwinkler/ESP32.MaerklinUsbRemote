#pragma once

#include <stdint.h>

struct LocoSelection {
  static constexpr uint32_t MfxUidBase = 0x4000;

  bool selected = false;
  uint32_t uid = 0;
};
