#include <Arduino.h>
#include <Preferences.h>
#include <driver/twai.h>
#include <string.h>

constexpr gpio_num_t CanTx = GPIO_NUM_17;
constexpr gpio_num_t CanRx = GPIO_NUM_18;
constexpr unsigned long SerialBaud = 115200;
constexpr uint16_t RequestHash = 0x0300;
constexpr uint32_t MaxExtendedId = 0x1FFFFFFF;
constexpr char Delimiters[] = " \t";

constexpr size_t TxQueueSize = 40;
constexpr unsigned MaxTxRetries = 3;
constexpr unsigned long MfxCommandGapMs = 400;
constexpr uint32_t MfxUidBase = 0x4000;
constexpr uint32_t DccUidBase = 0xC000;

bool driverInstalled = false;
bool activeMode = false;
bool txPending = false;
twai_message_t lastTxFrame = {};
unsigned txRetries = 0;
unsigned long txHoldUntil = 0;
twai_message_t txQueue[TxQueueSize];
size_t txHead = 0;
size_t txCount = 0;

bool locoSelected = false;
uint32_t locoUid = 0;

constexpr size_t MaxRoster = 16;
constexpr unsigned long DiscoveryTimeoutMs = 10000;

struct MfxLoco {
  uint32_t uid;
  uint16_t sid;
};

enum class Discovery { Idle, Single, Scan };

MfxLoco roster[MaxRoster];
size_t rosterCount = 0;
Discovery discovery = Discovery::Idle;
bool discoveryRequestPending = false;
uint16_t requestedSid = 0;
uint32_t lastFoundUid = 0;
unsigned long discoveryDeadline = 0;
Preferences storage;

void clearTxQueue(const char *reason) {
  if (txCount > 0) {
    Serial.printf("WARN %u queued frame(s) dropped: %s\n", static_cast<unsigned>(txCount), reason);
  }
  txHead = 0;
  txCount = 0;
}

bool checkCan(const char *operation, esp_err_t result) {
  if (result == ESP_OK) {
    return true;
  }
  Serial.printf("ERR %s: %s\n", operation, esp_err_to_name(result));
  return false;
}

void startCan(bool active) {
  if (driverInstalled) {
    twai_status_info_t status;
    if (!checkCan("CAN status", twai_get_status_info(&status))) {
      return;
    }
    if (status.state == TWAI_STATE_RUNNING &&
        !checkCan("CAN stop", twai_stop())) {
      return;
    }
    if (txPending) {
      Serial.println("ERR TX interrupted by CAN restart");
      txPending = false;
    }
    clearTxQueue("CAN restart");
    discovery = Discovery::Idle;
    if (!checkCan("CAN uninstall", twai_driver_uninstall())) {
      return;
    }
    driverInstalled = false;
  }

  twai_general_config_t config = TWAI_GENERAL_CONFIG_DEFAULT(
      CanTx, CanRx, active ? TWAI_MODE_NORMAL : TWAI_MODE_LISTEN_ONLY);
  config.rx_queue_len = 128;
  config.tx_queue_len = 0;
  config.alerts_enabled = TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED |
                          TWAI_ALERT_BUS_OFF | TWAI_ALERT_ERR_PASS |
                          TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_RX_FIFO_OVERRUN;
  const twai_timing_config_t timing = TWAI_TIMING_CONFIG_250KBITS();
  const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (!checkCan("CAN install", twai_driver_install(&config, &timing, &filter))) {
    return;
  }
  driverInstalled = true;
  activeMode = active;
  if (checkCan("CAN start", twai_start())) {
    Serial.printf("CAN 250 kbit/s: %s\n", active ? "active" : "listen-only");
  }
}

const char *commandName(unsigned command) {
  switch (command) {
    case 0x00: return "system";
    case 0x01: return "mfx-discovery";
    case 0x02: return "mfx-bind";
    case 0x03: return "mfx-verify";
    case 0x04: return "speed";
    case 0x05: return "direction";
    case 0x06: return "function";
    case 0x0B: return "accessory";
    case 0x18: return "ping";
    case 0x1B: return "bootloader";
    default: return "unknown";
  }
}

void logFrame(const char *source, const twai_message_t &frame) {
  char data[3 * sizeof(frame.data) + 1] = {};
  const uint32_t id = frame.identifier;
  const unsigned dlc = frame.data_length_code;
  if (!frame.rtr) {
    constexpr char Hex[] = "0123456789ABCDEF";
    for (unsigned i = 0; i < dlc && i < sizeof(frame.data); ++i) {
      data[3 * i] = ' ';
      data[3 * i + 1] = Hex[frame.data[i] >> 4];
      data[3 * i + 2] = Hex[frame.data[i] & 0xF];
    }
  }
  const char *kind = frame.rtr ? "RTR" : "DATA";
  const unsigned long now = millis();
  if (frame.extd && !frame.rtr) {
    const unsigned command = (id >> 17) & 0xFF;
    Serial.printf("%lu %s EXT %08lX DLC=%u %s%s | P=%u CMD=%02X %s R=%u HASH=%04X\n",
                  now, source, static_cast<unsigned long>(id), dlc, kind, data,
                  static_cast<unsigned>(id >> 25), command, commandName(command),
                  static_cast<unsigned>((id >> 16) & 1), static_cast<unsigned>(id & 0xFFFF));
  } else {
    Serial.printf("%lu %s %s %08lX DLC=%u %s%s\n", now, source,
                  frame.extd ? "EXT" : "STD", static_cast<unsigned long>(id), dlc, kind, data);
  }
}

bool queueFrame(twai_message_t frame) {
  if (!driverInstalled || !activeMode) {
    Serial.println("ERR TX disabled; enter active first");
    return false;
  }
  if (txCount == TxQueueSize) {
    Serial.println("ERR TX queue full; wait for TX results");
    return false;
  }
  frame.extd = 1;
  frame.ss = 1;
  txQueue[(txHead + txCount) % TxQueueSize] = frame;
  ++txCount;
  return true;
}

void pumpTx() {
  if (!driverInstalled || !activeMode || txPending || txCount == 0 ||
      static_cast<long>(millis() - txHoldUntil) < 0) {
    return;
  }
  twai_message_t frame = txQueue[txHead];
  txHead = (txHead + 1) % TxQueueSize;
  --txCount;
  if (checkCan("CAN transmit", twai_transmit(&frame, 0))) {
    txPending = true;
    lastTxFrame = frame;
    txRetries = 0;
    // The box needs about 200 ms to send an mfx bind/verify to the track; frames sent meanwhile get lost.
    const unsigned command = (frame.identifier >> 17) & 0xFF;
    txHoldUntil = millis() + (command == 0x02 || command == 0x03 ? MfxCommandGapMs : 0);
    logFrame("TX SUBMITTED", frame);
  }
}

bool queueMaerklin(uint8_t command, const uint8_t *data, uint8_t length) {
  twai_message_t frame = {};
  frame.identifier = (static_cast<uint32_t>(command) << 17) | RequestHash;
  frame.data_length_code = length;
  if (length > 0) {
    memcpy(frame.data, data, length);
  }
  return queueFrame(frame);
}

// Loco commands start with the 32-bit loco UID (big-endian), followed by the arguments.
bool queueLocoCommand(uint8_t command, uint32_t uid, const uint8_t *args, uint8_t argLength) {
  uint8_t data[8] = {static_cast<uint8_t>(uid >> 24), static_cast<uint8_t>(uid >> 16),
                     static_cast<uint8_t>(uid >> 8), static_cast<uint8_t>(uid)};
  memcpy(data + 4, args, argLength);
  return queueMaerklin(command, data, 4 + argLength);
}

MfxLoco *findLoco(uint32_t uid) {
  for (size_t i = 0; i < rosterCount; ++i) {
    if (roster[i].uid == uid) {
      return &roster[i];
    }
  }
  return nullptr;
}

uint16_t nextFreeSid() {
  uint16_t sid = 0;
  for (size_t i = 0; i < rosterCount; ++i) {
    if (roster[i].sid > sid) {
      sid = roster[i].sid;
    }
  }
  return sid + 1;
}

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

// Stores uid/sid in the saved list (replacing any other loco with the same SID) and queues
// mfx bind + verify. Binding again with the same values is harmless.
bool bindLoco(uint32_t uid, uint16_t sid) {
  MfxLoco *loco = findLoco(uid);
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
  if (!queueLocoCommand(0x02, uid, sidBytes, sizeof(sidBytes)) ||
      !queueLocoCommand(0x03, uid, sidBytes, sizeof(sidBytes))) {
    return false;
  }
  Serial.printf("mfx loco UID %08lX bound to SID %u\n", static_cast<unsigned long>(uid), sid);
  return true;
}

void printRoster() {
  if (rosterCount == 0) {
    Serial.println("No mfx locos saved; use scan or bind");
    return;
  }
  Serial.printf("%u mfx loco(s):\n", static_cast<unsigned>(rosterCount));
  for (size_t i = 0; i < rosterCount; ++i) {
    const bool selected = locoSelected && locoUid == MfxUidBase + roster[i].sid;
    Serial.printf("  mfx %u  UID %08lX%s\n", roster[i].sid,
                  static_cast<unsigned long>(roster[i].uid), selected ? "  (selected)" : "");
  }
}

// Discovery is sent from checkDiscovery() after delayMs; it ends after a fixed timeout because
// the box keeps reporting search steps even when no unregistered loco is present.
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
    if (!locoSelected && rosterCount > 0) {
      locoUid = MfxUidBase + roster[0].sid;
      locoSelected = true;
    }
    printRoster();
  }
  discovery = Discovery::Idle;
}

void checkDiscovery() {
  if (discovery == Discovery::Idle || static_cast<long>(millis() - discoveryDeadline) < 0) {
    return;
  }
  if (discoveryRequestPending) {
    discoveryRequestPending = false;
    if (!queueMaerklin(0x01, nullptr, 0)) {
      discovery = Discovery::Idle;
      return;
    }
    discoveryDeadline = millis() + DiscoveryTimeoutMs;
    return;
  }
  finishDiscovery();
}

// The final discovery reply has DLC 5: mfx UID plus the bit count of the completed search.
// A bound decoder no longer answers discovery, so a scan repeats until nobody answers.
void handleMfxDiscovery(const twai_message_t &frame) {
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
    locoUid = MfxUidBase + sid;
    locoSelected = true;
    Serial.printf("Selected mfx %u; use drive\n", sid);
    discovery = Discovery::Idle;
  } else {
    startDiscovery(Discovery::Scan, 0);
  }
}

void pollCan() {
  if (!driverInstalled) {
    return;
  }
  uint32_t alerts = 0;
  const esp_err_t result = twai_read_alerts(&alerts, 0);
  if (result != ESP_ERR_TIMEOUT && checkCan("CAN alerts", result)) {
    if (alerts & TWAI_ALERT_TX_SUCCESS) {
      txPending = false;
      Serial.println("TX OK (CAN acknowledged)");
    }
    if (alerts & TWAI_ALERT_TX_FAILED) {
      txPending = false;
      if (txRetries < MaxTxRetries &&
          twai_transmit(&lastTxFrame, 0) == ESP_OK) {
        ++txRetries;
        txPending = true;
        Serial.printf("WARN TX failed; retry %u\n", txRetries);
      } else {
        Serial.println("ERR TX failed");
        clearTxQueue("previous TX failed");
      }
    }
    if (alerts & TWAI_ALERT_BUS_OFF) {
      txPending = false;
      Serial.println("ERR CAN bus-off; check wiring, then enter listen or active");
      clearTxQueue("CAN bus-off");
    }
    if (alerts & TWAI_ALERT_ERR_PASS) {
      Serial.println("WARN CAN error-passive");
    }
    if (alerts & (TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_RX_FIFO_OVERRUN)) {
      Serial.println("WARN CAN RX overrun: frames lost");
    }
  }

  for (unsigned i = 0; i < 16; ++i) {
    twai_message_t frame;
    const esp_err_t received = twai_receive(&frame, 0);
    if (received == ESP_ERR_TIMEOUT || !checkCan("CAN receive", received)) {
      break;
    }
    logFrame("RX", frame);
    handleMfxDiscovery(frame);
  }
  pumpTx();
}

bool parseHex(const char *token, unsigned maxDigits, uint32_t limit, uint32_t &value) {
  if (!token) {
    return false;
  }
  if (token[0] == '0' && (token[1] == 'x' || token[1] == 'X')) {
    token += 2;
  }
  value = 0;
  unsigned digits = 0;
  for (; *token; ++token) {
    const char c = *token;
    unsigned digit;
    if (c >= '0' && c <= '9') {
      digit = c - '0';
    } else if (c >= 'A' && c <= 'F') {
      digit = c - 'A' + 10;
    } else if (c >= 'a' && c <= 'f') {
      digit = c - 'a' + 10;
    } else {
      return false;
    }
    if (++digits > maxDigits) {
      return false;
    }
    value = (value << 4) | digit;
  }
  return digits > 0 && value <= limit;
}

bool parseDecimal(const char *token, uint32_t min, uint32_t max, uint32_t &value) {
  if (!token || !*token) {
    return false;
  }
  value = 0;
  for (; *token; ++token) {
    if (*token < '0' || *token > '9') {
      return false;
    }
    value = value * 10 + (*token - '0');
    if (value > max) {
      return false;
    }
  }
  return value >= min;
}

void printHelp() {
  Serial.println("Commands:");
  Serial.println("  help | listen | active | ping | stop | go | wake");
  Serial.println("  scan                           re-bind saved mfx locos, register new ones, list all");
  Serial.println("  locos                          list saved mfx locos");
  Serial.println("  mfx [sid 1-16383]              register the next new mfx loco and select it");
  Serial.println("  bind <hex-uid> [sid]           register an mfx loco by its UID and select it");
  Serial.println("  forget                         clear the saved mfx loco list");
  Serial.println("  reset                          make all mfx locos forget their registration, then register all again");
  Serial.println("  loco [mm|dcc|mfx <address>]    select a loco (mfx address = SID) or show the selection");
  Serial.println("  drive [loco] <0-1000> [fwd|rev] set speed, optionally after changing direction");
  Serial.println("  fwd [loco] | rev [loco]        change direction (the box stops the loco)");
  Serial.println("  fn [loco] <0-31> on|off        switch a loco function, e.g. fn 0 on = lights");
  Serial.println("  [loco] = mm:<addr> | dcc:<addr> | mfx:<sid>, e.g. drive mfx:1 300 fwd; also selects it");
  Serial.println("  send <hex-id> [hex-byte ...]   send a raw extended CAN frame");
}

bool selectLoco(const char *protocol, const char *address) {
  uint32_t value;
  if (strcmp(protocol, "mm") == 0 && parseDecimal(address, 1, 255, value)) {
    locoUid = value;
  } else if (strcmp(protocol, "dcc") == 0 && parseDecimal(address, 1, 10239, value)) {
    locoUid = DccUidBase + value;
  } else if (strcmp(protocol, "mfx") == 0 && parseDecimal(address, 1, 16383, value)) {
    locoUid = MfxUidBase + value;
  } else {
    return false;
  }
  locoSelected = true;
  return true;
}

void printLoco() {
  if (!locoSelected) {
    Serial.println("No loco selected; use loco or mfx");
  } else if (locoUid >= DccUidBase) {
    Serial.printf("Loco: dcc %lu\n", static_cast<unsigned long>(locoUid - DccUidBase));
  } else if (locoUid >= MfxUidBase) {
    Serial.printf("Loco: mfx %lu\n", static_cast<unsigned long>(locoUid - MfxUidBase));
  } else {
    Serial.printf("Loco: mm %lu\n", static_cast<unsigned long>(locoUid));
  }
}

bool parseDirection(const char *token, uint8_t &direction) {
  if (strcmp(token, "fwd") == 0) {
    direction = 1;
  } else if (strcmp(token, "rev") == 0) {
    direction = 2;
  } else {
    return false;
  }
  return true;
}

bool requireLoco() {
  if (!locoSelected) {
    Serial.println("ERR no loco selected; use loco or mfx");
  }
  return locoSelected;
}

void handleSend(char *&rest) {
  twai_message_t frame = {};
  if (!parseHex(strtok_r(nullptr, Delimiters, &rest), 8, MaxExtendedId, frame.identifier)) {
    Serial.println("ERR expected a 29-bit hex CAN ID; see help");
    return;
  }
  for (const char *byte = strtok_r(nullptr, Delimiters, &rest); byte;
       byte = strtok_r(nullptr, Delimiters, &rest)) {
    uint32_t value;
    if (frame.data_length_code == sizeof(frame.data) || !parseHex(byte, 2, 0xFF, value)) {
      Serial.println("ERR expected at most eight hex data bytes; see help");
      return;
    }
    frame.data[frame.data_length_code++] = static_cast<uint8_t>(value);
  }
  queueFrame(frame);
}

void handleCommand(char *line) {
  char *rest = nullptr;
  const char *command = strtok_r(line, Delimiters, &rest);
  if (!command) {
    return;
  }
  if (strcmp(command, "send") == 0) {
    handleSend(rest);
    return;
  }
  char *args[3] = {};
  unsigned argCount = 0;
  for (char *token = strtok_r(nullptr, Delimiters, &rest); token;
       token = strtok_r(nullptr, Delimiters, &rest)) {
    if (argCount == 3) {
      Serial.println("ERR too many arguments; see help");
      return;
    }
    args[argCount++] = token;
  }

  // Loco commands accept an optional leading <protocol>:<address> that selects the loco first.
  const bool locoCommand = strcmp(command, "drive") == 0 || strcmp(command, "fn") == 0 ||
                           strcmp(command, "fwd") == 0 || strcmp(command, "rev") == 0;
  if (locoCommand && argCount > 0) {
    char *separator = strchr(args[0], ':');
    if (separator) {
      *separator = '\0';
      if (!selectLoco(args[0], separator + 1)) {
        Serial.println("ERR expected mm:<1-255>, dcc:<1-10239> or mfx:<1-16383>");
        return;
      }
      for (unsigned i = 1; i < argCount; ++i) {
        args[i - 1] = args[i];
      }
      --argCount;
    }
  }

  uint32_t value;
  uint8_t direction = 0;
  if (strcmp(command, "drive") == 0 && (argCount == 1 || argCount == 2)) {
    if (!parseDecimal(args[0], 0, 1000, value) ||
        (argCount == 2 && !parseDirection(args[1], direction))) {
      Serial.println("ERR usage: drive [loco] <speed 0-1000> [fwd|rev]");
    } else if (requireLoco()) {
      const uint8_t speed[] = {static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
      if (argCount == 1 || queueLocoCommand(0x05, locoUid, &direction, 1)) {
        queueLocoCommand(0x04, locoUid, speed, sizeof(speed));
      }
    }
  } else if ((strcmp(command, "fwd") == 0 || strcmp(command, "rev") == 0) && argCount == 0) {
    if (requireLoco() && parseDirection(command, direction)) {
      queueLocoCommand(0x05, locoUid, &direction, 1);
    }
  } else if (strcmp(command, "fn") == 0 && argCount == 2) {
    const bool on = strcmp(args[1], "on") == 0;
    if (!parseDecimal(args[0], 0, 31, value) || (!on && strcmp(args[1], "off") != 0)) {
      Serial.println("ERR usage: fn [loco] <0-31> on|off");
    } else if (requireLoco()) {
      const uint8_t function[] = {static_cast<uint8_t>(value), static_cast<uint8_t>(on ? 1 : 0)};
      queueLocoCommand(0x06, locoUid, function, sizeof(function));
    }
  } else if (strcmp(command, "loco") == 0 && (argCount == 0 || argCount == 2)) {
    if (argCount == 2 && !selectLoco(args[0], args[1])) {
      Serial.println("ERR usage: loco mm <1-255> | dcc <1-10239> | mfx <1-16383>");
      return;
    }
    printLoco();
  } else if (strcmp(command, "mfx") == 0 && argCount <= 1) {
    if (argCount == 1 && !parseDecimal(args[0], 1, 16383, value)) {
      Serial.println("ERR usage: mfx [sid 1-16383]");
    } else {
      requestedSid = argCount == 1 ? static_cast<uint16_t>(value) : 0;
      lastFoundUid = 0;
      if (driverInstalled && activeMode) {
        startDiscovery(Discovery::Single, 0);
        Serial.println("mfx discovery started");
      } else {
        Serial.println("ERR TX disabled; enter active first");
      }
    }
  } else if (strcmp(command, "scan") == 0 && argCount == 0) {
    if (!driverInstalled || !activeMode) {
      Serial.println("ERR TX disabled; enter active first");
      return;
    }
    requestedSid = 0;
    lastFoundUid = 0;
    // Saved locos keep their registration and do not answer discovery; bind them again so
    // the box knows them, then search for new ones.
    for (size_t i = 0; i < rosterCount; ++i) {
      const MfxLoco loco = roster[i];
      bindLoco(loco.uid, loco.sid);
    }
    startDiscovery(Discovery::Scan, 0);
    Serial.println("mfx scan started; searching for new locos (about 10 s)");
  } else if (strcmp(command, "bind") == 0 && argCount >= 1 && argCount <= 2) {
    uint32_t uid;
    value = 0;
    if (!parseHex(args[0], 8, 0xFFFFFFFF, uid) ||
        (argCount == 2 && !parseDecimal(args[1], 1, 16383, value))) {
      Serial.println("ERR usage: bind <hex-uid> [sid 1-16383]");
      return;
    }
    if (value == 0) {
      const MfxLoco *known = findLoco(uid);
      value = known ? known->sid : nextFreeSid();
    }
    if (bindLoco(uid, static_cast<uint16_t>(value))) {
      locoUid = MfxUidBase + value;
      locoSelected = true;
      Serial.printf("Selected mfx %lu\n", static_cast<unsigned long>(value));
    }
  } else if (strcmp(command, "forget") == 0 && argCount == 0) {
    rosterCount = 0;
    saveRoster();
    Serial.println("Saved mfx loco list cleared");
  } else if (strcmp(command, "reset") == 0 && argCount == 0) {
    if (!driverInstalled || !activeMode) {
      Serial.println("ERR TX disabled; enter active first");
      return;
    }
    // System sub-command 09 sets the mfx re-registration counter. A changed value makes every
    // mfx decoder drop its registration; the box then searches by itself and reports each loco.
    uint16_t counter = storage.getUShort("counter", 0) + 1;
    if (counter == 0) {
      counter = 1;
    }
    const uint8_t reRegister[] = {0x00, 0x00, 0x00, 0x00, 0x09,
                                  static_cast<uint8_t>(counter >> 8), static_cast<uint8_t>(counter)};
    if (queueMaerklin(0x00, reRegister, sizeof(reRegister))) {
      storage.putUShort("counter", counter);
      rosterCount = 0;
      saveRoster();
      locoSelected = false;
      requestedSid = 0;
      lastFoundUid = 0;
      discovery = Discovery::Scan;
      discoveryRequestPending = false;
      discoveryDeadline = millis() + DiscoveryTimeoutMs;
      Serial.printf("mfx re-registration %u started; all locos register again (about 5 s each)\n",
                    counter);
    }
  } else if (strcmp(command, "locos") == 0 && argCount == 0) {
    printRoster();
  } else if (argCount != 0) {
    Serial.println("ERR unexpected or missing argument; see help");
  } else if (strcmp(command, "help") == 0) {
    printHelp();
  } else if (strcmp(command, "listen") == 0 || strcmp(command, "active") == 0) {
    startCan(strcmp(command, "active") == 0);
    if (activeMode) {
      // After power-up the box stays in its bootloader until it receives this start command.
      const uint8_t start[] = {0x00, 0x00, 0x00, 0x00, 0x11};
      queueMaerklin(0x1B, start, sizeof(start));
    }
  } else if (strcmp(command, "ping") == 0) {
    queueMaerklin(0x18, nullptr, 0);
  } else if (strcmp(command, "wake") == 0) {
    const uint8_t start[] = {0x00, 0x00, 0x00, 0x00, 0x11};
    queueMaerklin(0x1B, start, sizeof(start));
  } else if (strcmp(command, "stop") == 0 || strcmp(command, "go") == 0) {
    const uint8_t power[] = {0x00, 0x00, 0x00, 0x00,
                             static_cast<uint8_t>(strcmp(command, "go") == 0 ? 1 : 0)};
    queueMaerklin(0x00, power, sizeof(power));
  } else {
    Serial.println("ERR unknown command; see help");
  }
}

void pollSerial() {
  static char line[96];
  static size_t length = 0;
  static bool discard = false;
  for (unsigned i = 0; i < sizeof(line) && Serial.available() > 0; ++i) {
    const int c = Serial.read();
    if (c < 0) {
      return;
    }
    if (c == '\n' || c == '\r') {
      if (discard) {
        Serial.println("ERR invalid or overlong command line");
      } else if (length > 0) {
        line[length] = '\0';
        handleCommand(line);
      }
      length = 0;
      discard = false;
      return;
    }
    if (!discard) {
      if (length == sizeof(line) - 1 || ((c < ' ' || c > '~') && c != '\t')) {
        discard = true;
      } else {
        line[length++] = static_cast<char>(c);
      }
    }
  }
}

void setup() {
  Serial.begin(SerialBaud);
  Serial.println("Maerklin CAN console; enter help");
  storage.begin("maerklin", false);
  loadRoster();
  if (rosterCount > 0) {
    Serial.printf("%u saved mfx loco(s); enter locos\n", static_cast<unsigned>(rosterCount));
  }
  startCan(false);
}

void loop() {
  pollCan();
  checkDiscovery();
  pollSerial();
}
