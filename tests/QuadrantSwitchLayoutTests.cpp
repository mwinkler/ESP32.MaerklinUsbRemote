#include "../src/QuadrantSwitchLayout.h"

#include <assert.h>
#include <stdio.h>

static void readsEngineSwitchesIndependently() {
  const uint8_t descriptor[] = {
      0x85, 0x01, 0x05, 0x09, 0x19, 0x01, 0x29, 0x10,
      0x75, 0x01, 0x95, 0x10, 0x81, 0x02,
  };
  const auto bits = QuadrantSwitchLayout::find(descriptor, sizeof(descriptor));
  assert(bits.valid() && bits.eng1 == 10 && bits.eng2 == 11);
  const uint8_t onlyEng1On[] = {0x01, 0x04, 0x00};
  const uint8_t onlyEng2On[] = {0x01, 0x08, 0x00};
  assert(QuadrantSwitchLayout::engineOn(onlyEng1On, bits.eng1));
  assert(!QuadrantSwitchLayout::engineOn(onlyEng1On, bits.eng2));
  assert(!QuadrantSwitchLayout::engineOn(onlyEng2On, bits.eng1));
  assert(QuadrantSwitchLayout::engineOn(onlyEng2On, bits.eng2));
}

static void countsOnlyInputsInTargetReport() {
  const uint8_t descriptor[] = {
      0x85, 0x02, 0x75, 0x08, 0x95, 0x02, 0x81, 0x01,
      0x85, 0x01, 0x75, 0x01, 0x95, 0x05, 0x81, 0x01,
      0x91, 0x02, 0x05, 0x09, 0x09, 0x04, 0x09, 0x03, 0x95, 0x02, 0x81, 0x02,
  };
  const auto bits = QuadrantSwitchLayout::find(descriptor, sizeof(descriptor));
  assert(bits.valid() && bits.eng1 == 14 && bits.eng2 == 13);
}

static void rejectsMissingOrTruncatedSwitchLayout() {
  const uint8_t descriptor[] = {
      0x85, 0x01, 0x05, 0x09, 0x75, 0x01, 0x95, 0x01,
      0x09, 0x03, 0x81, 0x02, 0x09, 0x04, 0x81, 0x02,
  };
  assert(!QuadrantSwitchLayout::find(descriptor, sizeof(descriptor) - 4).valid());
  assert(!QuadrantSwitchLayout::find(descriptor, sizeof(descriptor) - 1).valid());
  assert(QuadrantSwitchLayout::find(descriptor, sizeof(descriptor)).valid());
}

int main() {
  readsEngineSwitchesIndependently();
  countsOnlyInputsInTargetReport();
  rejectsMissingOrTruncatedSwitchLayout();
  puts("3 switch-layout tests passed");
}
