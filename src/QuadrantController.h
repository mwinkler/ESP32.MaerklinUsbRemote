#pragma once

#include <EspUsbHost.h>
#include "CanController.h"
#include "LocoSelection.h"

class QuadrantController {
 public:
  explicit QuadrantController(CanController &can) : can(can) {}

  void enable() {
    if (!hostStarted) {
      host.onHIDInput([this](const EspUsbHostHIDInput &input) { readReport(input); });
      host.onDeviceDisconnected([this](const EspUsbHostDeviceInfo &device) {
        portENTER_CRITICAL(&inputLock);
        if (input.address == device.address) {
          input.address = 0;
          ++input.session;
        }
        portEXIT_CRITICAL(&inputLock);
      });
      if (!host.begin()) {
        Serial.printf("ERR USB host: %s\n", host.lastErrorName());
        return;
      }
      hostStarted = true;
    }
    enabled = true;
    Serial.println("Quadrant enabled; move each throttle to idle to arm mfx 1 and 2");
  }

  void disable() {
    if (enabled) {
      enabled = false;
      disarm();
      Serial.println("Quadrant disabled; requesting zero speed for armed locos");
    }
  }

  void printStatus() {
    const Input current = snapshot();
    Serial.printf("Quadrant %s; %s\n", enabled ? "enabled" : "disabled",
                  current.address ? "receiving throttle reports" : "no valid throttle report");
    if (current.address) {
      for (unsigned i = 0; i < AxisCount; ++i) {
        Serial.printf("  THR %u -> mfx %u: %u%% (%s)\n", i + 1, i + 1,
                      throttlePercent(current.throttle[i]),
                      axes[i].stopPending ? "stop pending" : axes[i].armed ? "armed" : "not armed");
      }
    }
  }

  void poll() {
    const Input current = snapshot();
    const uint32_t failures = can.transmissionFailures();
    if (sendingStop && can.readyForControl() && failures == lastFailures) {
      axes[sendingStop - 1].stopPending = false;
      sendingStop = 0;
    }
    if (failures != lastFailures) {
      lastFailures = failures;
      sendingStop = 0;
      disable();
    }
    if (current.session != lastSession) {
      lastSession = current.session;
      positionsLogged = false;
      disarm();
      if (enabled) {
        Serial.println("Quadrant disconnected; requesting zero speed, re-arm at idle after reconnect");
      }
    }
    logThrottleChanges(current);
    const unsigned long now = millis();
    if (!can.readyForControl() || now - lastSend < UpdateIntervalMs) {
      return;
    }
    // Drain stops before accepting throttle positions; keep a stop pending until CAN ACK.
    for (unsigned i = 0; i < AxisCount; ++i) {
      if (axes[i].stopPending && sendSpeed(i, 0, now)) {
        sendingStop = i + 1;
        return;
      }
    }
    if (!enabled || !current.address) {
      return;
    }
    for (unsigned offset = 0; offset < AxisCount; ++offset) {
      const unsigned i = (nextAxis + offset) % AxisCount;
      Axis &axis = axes[i];
      const uint16_t throttle = current.throttle[i];
      if (!axis.armed && throttle > IdleMax) {
        continue;
      }
      const uint16_t speed = speedFor(throttle);
      if ((!axis.armed || speed != axis.speed) && sendSpeed(i, speed, now)) {
        if (!axis.armed) {
          Serial.printf("Quadrant THR %u armed at idle (mfx %u)\n", i + 1, i + 1);
        }
        axis.armed = true;
        axis.speed = speed;
        nextAxis = (i + 1) % AxisCount;
        return;
      }
    }
  }

 private:
  CanController &can;

  static constexpr uint16_t VendorId = 0x044F;
  static constexpr uint16_t ProductId = 0x0407;
  static constexpr unsigned AxisCount = 2;
  static constexpr uint32_t MaxAxis = 65535;
  static constexpr uint32_t IdleMax = MaxAxis * 30 / 100;
  static constexpr unsigned long UpdateIntervalMs = 100;

  struct Input {
    uint16_t throttle[AxisCount] = {};
    uint8_t address = 0;
    uint32_t session = 0;
  };

  struct Axis {
    uint16_t speed = 0;
    bool armed = false;
    bool stopPending = false;
  };

  EspUsbHost host;
  portMUX_TYPE inputLock = portMUX_INITIALIZER_UNLOCKED;
  Input input;
  Axis axes[AxisCount];
  bool hostStarted = false;
  bool enabled = false;
  bool positionsLogged = false;
  unsigned lastLoggedPercent[AxisCount] = {};
  uint32_t lastSession = 0;
  uint32_t lastFailures = 0;
  unsigned nextAxis = 0;
  unsigned sendingStop = 0;
  unsigned long lastSend = 0;

  void readReport(const EspUsbHostHIDInput &report) {
    if (report.vid != VendorId || report.pid != ProductId ||
        !report.data || report.length < 7 || report.data[0] != 1) {
      return;
    }
    // These two little-endian axes decrease as the levers move forward.
    const uint16_t throttle1 = MaxAxis - (report.data[3] | (report.data[4] << 8));
    const uint16_t throttle2 = MaxAxis - (report.data[5] | (report.data[6] << 8));
    portENTER_CRITICAL(&inputLock);
    if (!input.address || input.address == report.address) {
      input.address = report.address;
      input.throttle[0] = throttle1;
      input.throttle[1] = throttle2;
    }
    portEXIT_CRITICAL(&inputLock);
  }

  Input snapshot() {
    portENTER_CRITICAL(&inputLock);
    const Input current = input;
    portEXIT_CRITICAL(&inputLock);
    return current;
  }

  static unsigned throttlePercent(uint16_t throttle) {
    return (throttle * 100UL + MaxAxis / 2) / MaxAxis;
  }

  void logThrottleChanges(const Input &current) {
    if (!current.address) {
      return;
    }
    bool changed = !positionsLogged;
    for (unsigned i = 0; i < AxisCount; ++i) {
      const unsigned percent = throttlePercent(current.throttle[i]);
      changed |= percent != lastLoggedPercent[i];
      lastLoggedPercent[i] = percent;
    }
    if (changed) {
      Serial.printf("TCA Quadrant | THR 1: %u%% | THR 2: %u%%\n",
                    lastLoggedPercent[0], lastLoggedPercent[1]);
      positionsLogged = true;
    }
  }

  void disarm() {
    for (Axis &axis : axes) {
      axis.stopPending |= axis.armed;
      axis.armed = false;
    }
  }

  static uint16_t speedFor(uint16_t throttle) {
    if (throttle <= IdleMax) {
      return 0;
    }
    return ((throttle - IdleMax) * 100 / (MaxAxis - IdleMax)) * 10;
  }

  bool sendSpeed(unsigned axis, uint16_t speed, unsigned long now) {
    if (!can.queueSpeed(LocoSelection::MfxUidBase + axis + 1, speed)) {
      return false;
    }
    lastSend = now;
    return true;
  }
};
