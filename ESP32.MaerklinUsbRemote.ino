#include "src/CanController.h"
#include "src/LocoSelection.h"
#include "src/MfxManager.h"
#include "src/SerialConsole.h"

CanController can;
LocoSelection locoSelection;
MfxManager mfxManager(can, locoSelection);
QuadrantController quadrant(can);
SerialConsole serialConsole(can, mfxManager, locoSelection, quadrant);

void handleCanFrame(const twai_message_t &frame, void *context) {
  static_cast<MfxManager *>(context)->handleFrame(frame);
}

void setup() {
  serialConsole.begin();
  mfxManager.begin();
  can.start(false);
}

void loop() {
  can.poll(handleCanFrame, &mfxManager);
  mfxManager.checkDiscovery();
  serialConsole.poll();
  quadrant.poll();
}
