#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include "CanController.h"
#include "LocoSelection.h"

struct MfxLoco {
  uint32_t uid;
  uint16_t sid;
};

enum class Discovery { Idle, Single, Scan };

class MfxManager {
 public:
  MfxManager(CanController &can, LocoSelection &selection)
      : can(can), selection(selection) {}

  void begin() {
    storage.begin("maerklin", false);
    loadRoster();
    if (rosterCount > 0) {
      Serial.printf("%u saved mfx loco(s); enter locos\n",
                    static_cast<unsigned>(rosterCount));
    }
  }

  void cancelDiscovery() { discovery = Discovery::Idle; }

  void checkDiscovery() {
    if (discovery == Discovery::Idle || static_cast<long>(millis() - discoveryDeadline) < 0) {
      return;
    }
    if (discoveryRequestPending) {
      discoveryRequestPending = false;
      if (!can.queueMaerklin(0x01, nullptr, 0)) {
        discovery = Discovery::Idle;
        return;
      }
      discoveryDeadline = millis() + DiscoveryTimeoutMs;
      return;
    }
    finishDiscovery();
  }

  void handleFrame(const twai_message_t &frame) {
    if (!frame.extd || frame.rtr || frame.data_length_code != 5 ||
        ((frame.identifier >> 16) & 0x1FF) != ((0x01 << 1) | 1)) {
      return;
    }
    const uint32_t uid = (static_cast<uint32_t>(frame.data[0]) << 24) |
                         (static_cast<uint32_t>(frame.data[1]) << 16) |
                         (static_cast<uint32_t>(frame.data[2]) << 8) | frame.data[3];
    Serial.printf("mfx loco found: UID %08lX\n", static_cast<unsigned long>(uid));
    if (discovery == Discovery::Idle || discoveryRequestPending) {
      return;
    }
    if (discovery == Discovery::Scan && uid == lastFoundUid) {
      Serial.println("WARN loco answered again after binding; stopping scan");
      finishDiscovery();
      return;
    }
    lastFoundUid = uid;

    const MfxLoco *known = findLoco(uid);
    uint16_t sid = requestedSid;
    if (sid == 0) {
      sid = known ? known->sid : nextFreeSid();
    }
    if (!bindLoco(uid, sid)) {
      discovery = Discovery::Idle;
      return;
    }
    if (discovery == Discovery::Single) {
      selection.uid = MfxUidBase + sid;
      selection.selected = true;
      Serial.printf("Selected mfx %u; use drive\n", sid);
      discovery = Discovery::Idle;
    } else {
      startDiscovery(Discovery::Scan, 0);
    }
  }

  bool startSingle(uint16_t sid) {
    if (!can.installed() || !can.active()) {
      Serial.println("ERR TX disabled; enter active first");
      return false;
    }
    requestedSid = sid;
    lastFoundUid = 0;
    startDiscovery(Discovery::Single, 0);
    Serial.println("mfx discovery started");
    return true;
  }

  bool scan() {
    if (!can.installed() || !can.active()) {
      Serial.println("ERR TX disabled; enter active first");
      return false;
    }
    requestedSid = 0;
    lastFoundUid = 0;
    for (size_t i = 0; i < rosterCount; ++i) {
      const MfxLoco loco = roster[i];
      bindLoco(loco.uid, loco.sid);
    }
    startDiscovery(Discovery::Scan, 0);
    Serial.println("mfx scan started; searching for new locos (about 10 s)");
    return true;
  }

  bool bindByUid(uint32_t uid, uint16_t sid) {
    if (sid == 0) {
      const MfxLoco *known = findLoco(uid);
      sid = known ? known->sid : nextFreeSid();
    }
    if (!bindLoco(uid, sid)) {
      return false;
    }
    selection.uid = MfxUidBase + sid;
    selection.selected = true;
    Serial.printf("Selected mfx %u\n", sid);
    return true;
  }

  void forget() {
    rosterCount = 0;
    saveRoster();
    Serial.println("Saved mfx loco list cleared");
  }

  bool reset() {
    if (!can.installed() || !can.active()) {
      Serial.println("ERR TX disabled; enter active first");
      return false;
    }
    uint16_t counter = storage.getUShort("counter", 0) + 1;
    if (counter == 0) {
      counter = 1;
    }
    const uint8_t reRegister[] = {0x00, 0x00, 0x00, 0x00, 0x09,
                                  static_cast<uint8_t>(counter >> 8), static_cast<uint8_t>(counter)};
    if (!can.queueMaerklin(0x00, reRegister, sizeof(reRegister))) {
      return false;
    }
    storage.putUShort("counter", counter);
    rosterCount = 0;
    saveRoster();
    selection.selected = false;
    requestedSid = 0;
    lastFoundUid = 0;
    discovery = Discovery::Scan;
    discoveryRequestPending = false;
    discoveryDeadline = millis() + DiscoveryTimeoutMs;
    Serial.printf("mfx re-registration %u started; all locos register again (about 5 s each)\n",
                  counter);
    return true;
  }

  void printRoster() const {
    if (rosterCount == 0) {
      Serial.println("No mfx locos saved; use scan or bind");
      return;
    }
    Serial.printf("%u mfx loco(s):\n", static_cast<unsigned>(rosterCount));
    for (size_t i = 0; i < rosterCount; ++i) {
      const bool selected = selection.selected && selection.uid == MfxUidBase + roster[i].sid;
      Serial.printf("  mfx %u  UID %08lX%s\n", roster[i].sid,
                    static_cast<unsigned long>(roster[i].uid), selected ? "  (selected)" : "");
    }
  }

  const MfxLoco *findLoco(uint32_t uid) const {
    for (size_t i = 0; i < rosterCount; ++i) {
      if (roster[i].uid == uid) {
        return &roster[i];
      }
    }
    return nullptr;
  }

  uint16_t nextFreeSid() const {
    uint16_t sid = 0;
    for (size_t i = 0; i < rosterCount; ++i) {
      if (roster[i].sid > sid) {
        sid = roster[i].sid;
      }
    }
    return sid + 1;
  }

 private:
  static constexpr size_t MaxRoster = 16;
  static constexpr uint32_t MfxUidBase = LocoSelection::MfxUidBase;
  static constexpr unsigned long DiscoveryTimeoutMs = 10000;

  CanController &can;
  LocoSelection &selection;
  MfxLoco roster[MaxRoster];
  size_t rosterCount = 0;
  Discovery discovery = Discovery::Idle;
  bool discoveryRequestPending = false;
  uint16_t requestedSid = 0;
  uint32_t lastFoundUid = 0;
  unsigned long discoveryDeadline = 0;
  Preferences storage;

  void saveRoster() {
    storage.putBytes("roster", roster, rosterCount * sizeof(MfxLoco));
  }

  void loadRoster() {
    const size_t bytes = storage.getBytesLength("roster");
    if (bytes % sizeof(MfxLoco) != 0 || bytes > sizeof(roster)) {
      return;
    }
    rosterCount = storage.getBytes("roster", roster, bytes) / sizeof(MfxLoco);
  }

  bool bindLoco(uint32_t uid, uint16_t sid) {
    MfxLoco *loco = nullptr;
    for (size_t i = 0; i < rosterCount; ++i) {
      if (roster[i].uid == uid) {
        loco = &roster[i];
        break;
      }
    }
    if (!loco) {
      if (rosterCount == MaxRoster) {
        Serial.println("ERR loco list full; use forget");
        return false;
      }
      loco = &roster[rosterCount++];
      loco->uid = uid;
    }
    loco->sid = sid;
    for (size_t i = 0; i < rosterCount; ++i) {
      if (roster[i].uid != uid && roster[i].sid == sid) {
        roster[i] = roster[--rosterCount];
        break;
      }
    }
    saveRoster();

    const uint8_t sidBytes[] = {static_cast<uint8_t>(sid >> 8), static_cast<uint8_t>(sid)};
    if (!can.queueLocoCommand(0x02, uid, sidBytes, sizeof(sidBytes)) ||
        !can.queueLocoCommand(0x03, uid, sidBytes, sizeof(sidBytes))) {
      return false;
    }
    Serial.printf("mfx loco UID %08lX bound to SID %u\n", static_cast<unsigned long>(uid), sid);
    return true;
  }

  void startDiscovery(Discovery mode, unsigned long delayMs) {
    discovery = mode;
    discoveryRequestPending = true;
    discoveryDeadline = millis() + delayMs;
  }

  void finishDiscovery() {
    if (discovery == Discovery::Single) {
      Serial.println("No unregistered mfx loco answered; locos registered before do not answer"
                     " (see locos, or use bind <uid>)");
    } else if (discovery == Discovery::Scan) {
      Serial.println("Scan complete");
      if (!selection.selected && rosterCount > 0) {
        selection.uid = MfxUidBase + roster[0].sid;
        selection.selected = true;
      }
      printRoster();
    }
    discovery = Discovery::Idle;
  }
};
