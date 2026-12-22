#pragma once

#include <stddef.h>
#include <stdint.h>

namespace QuadrantSwitchLayout {

constexpr uint8_t ReportId = 1;
constexpr uint16_t MissingBit = UINT16_MAX;

struct SwitchBits {
  uint16_t eng1 = MissingBit;
  uint16_t eng2 = MissingBit;
  bool valid() const { return eng1 != MissingBit && eng2 != MissingBit && eng1 != eng2; }
};

// Locate one-bit variable inputs for Button usages 3 and 4 in report 1.
inline SwitchBits find(const uint8_t *descriptor, size_t length) {
  struct Globals {
    uint32_t page = 0;
    uint32_t size = 0;
    uint32_t count = 0;
    uint32_t report = 0;
  } globals, stack[4];
  unsigned depth = 0;
  uint32_t bit = 8;  // Include the report ID byte.
  uint32_t usageCount = 0;
  uint32_t usageMin = UINT32_MAX;
  uint32_t eng1 = UINT32_MAX;
  uint32_t eng2 = UINT32_MAX;
  SwitchBits switches;

  for (size_t i = 0; i < length;) {
    const uint8_t item = descriptor[i++];
    const unsigned bytes = (item & 3) == 3 ? 4 : item & 3;
    if (item == 0xFE || bytes > length - i) {
      return {};
    }
    uint32_t value = 0;
    for (unsigned j = 0; j < bytes; ++j) {
      value |= static_cast<uint32_t>(descriptor[i++]) << (8 * j);
    }
    switch (item & 0xFC) {
      case 0x04: globals.page = value; break;
      case 0x74: globals.size = value; break;
      case 0x84: globals.report = value; break;
      case 0x94: globals.count = value; break;
      case 0xA4:
        if (depth == sizeof(stack) / sizeof(stack[0])) return {};
        stack[depth++] = globals;
        break;
      case 0xB4:
        if (depth == 0) return {};
        globals = stack[--depth];
        break;
      case 0x08:  // Usage
        if (globals.page == 9 && value == 3) eng1 = usageCount;
        if (globals.page == 9 && value == 4) eng2 = usageCount;
        ++usageCount;
        break;
      case 0x18: usageMin = value; break;
      case 0x28:  // Usage Maximum
        if (value >= usageMin && value <= UINT16_MAX) {
          if (globals.page == 9 && usageMin <= 3 && value >= 3) eng1 = usageCount + 3 - usageMin;
          if (globals.page == 9 && usageMin <= 4 && value >= 4) eng2 = usageCount + 4 - usageMin;
          usageCount += value - usageMin + 1;
        }
        break;
      case 0x80:  // Input
        if (globals.report == ReportId) {
          if (globals.count && globals.size > (MissingBit - bit) / globals.count) return {};
          if ((value & 7) == 2 && globals.size == 1) {
            if (eng1 < globals.count) switches.eng1 = static_cast<uint16_t>(bit + eng1);
            if (eng2 < globals.count) switches.eng2 = static_cast<uint16_t>(bit + eng2);
          }
          bit += globals.size * globals.count;
        }
        break;
    }
    if ((item & 0x0C) == 0) {  // Local usages only apply to the next main item.
      usageCount = 0;
      usageMin = UINT32_MAX;
      eng1 = eng2 = UINT32_MAX;
    }
  }
  return switches;
}

inline bool engineOn(const uint8_t *report, uint16_t bit) {
  return (report[bit / 8] >> (bit % 8)) & 1;
}

}  // namespace QuadrantSwitchLayout
