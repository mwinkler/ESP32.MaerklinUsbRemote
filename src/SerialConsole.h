#pragma once

#include <Arduino.h>
#include <string.h>
#include "CanController.h"
#include "LocoSelection.h"
#include "MfxManager.h"
#include "QuadrantController.h"

class SerialConsole {
 public:
  SerialConsole(CanController &can, MfxManager &mfx, LocoSelection &selection,
                QuadrantController &quadrant)
      : can(can), mfx(mfx), selection(selection), quadrant(quadrant) {}

  void begin() {
    Serial.begin(SerialBaud);
    Serial.println("Maerklin CAN console; enter help");
  }

  void poll() {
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

 private:
  static constexpr unsigned long SerialBaud = 115200;
  static constexpr char Delimiters[] = " \t";
  static constexpr uint32_t MaxExtendedId = 0x1FFFFFFF;
  static constexpr uint32_t MfxUidBase = LocoSelection::MfxUidBase;
  static constexpr uint32_t DccUidBase = 0xC000;

  CanController &can;
  MfxManager &mfx;
  LocoSelection &selection;
  QuadrantController &quadrant;

  static bool parseHex(const char *token, unsigned maxDigits, uint32_t limit,
                       uint32_t &value) {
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

  static bool parseDecimal(const char *token, uint32_t min, uint32_t max,
                           uint32_t &value) {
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

  void printHelp() const {
    Serial.println("Commands:");
    Serial.println("  help | listen | active | ping | stop | go | wake");
    Serial.println("  quadrant [on|off]              show status or control mfx 1 and 2 via USB");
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
      selection.uid = value;
    } else if (strcmp(protocol, "dcc") == 0 && parseDecimal(address, 1, 10239, value)) {
      selection.uid = DccUidBase + value;
    } else if (strcmp(protocol, "mfx") == 0 && parseDecimal(address, 1, 16383, value)) {
      selection.uid = MfxUidBase + value;
    } else {
      return false;
    }
    selection.selected = true;
    return true;
  }

  void printLoco() const {
    if (!selection.selected) {
      Serial.println("No loco selected; use loco or mfx");
    } else if (selection.uid >= DccUidBase) {
      Serial.printf("Loco: dcc %lu\n", static_cast<unsigned long>(selection.uid - DccUidBase));
    } else if (selection.uid >= MfxUidBase) {
      Serial.printf("Loco: mfx %lu\n", static_cast<unsigned long>(selection.uid - MfxUidBase));
    } else {
      Serial.printf("Loco: mm %lu\n", static_cast<unsigned long>(selection.uid));
    }
  }

  static bool parseDirection(const char *token, uint8_t &direction) {
    if (strcmp(token, "fwd") == 0) {
      direction = 1;
    } else if (strcmp(token, "rev") == 0) {
      direction = 2;
    } else {
      return false;
    }
    return true;
  }

  bool requireLoco() const {
    if (!selection.selected) {
      Serial.println("ERR no loco selected; use loco or mfx");
    }
    return selection.selected;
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
    can.queueFrame(frame);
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
        if (argCount == 1 || can.queueLocoCommand(0x05, selection.uid, &direction, 1)) {
          can.queueSpeed(selection.uid, value);
        }
      }
    } else if ((strcmp(command, "fwd") == 0 || strcmp(command, "rev") == 0) && argCount == 0) {
      if (requireLoco() && parseDirection(command, direction)) {
        can.queueLocoCommand(0x05, selection.uid, &direction, 1);
      }
    } else if (strcmp(command, "fn") == 0 && argCount == 2) {
      const bool on = strcmp(args[1], "on") == 0;
      if (!parseDecimal(args[0], 0, 31, value) || (!on && strcmp(args[1], "off") != 0)) {
        Serial.println("ERR usage: fn [loco] <0-31> on|off");
      } else if (requireLoco()) {
        const uint8_t function[] = {static_cast<uint8_t>(value), static_cast<uint8_t>(on ? 1 : 0)};
        can.queueLocoCommand(0x06, selection.uid, function, sizeof(function));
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
        mfx.startSingle(argCount == 1 ? static_cast<uint16_t>(value) : 0);
      }
    } else if (strcmp(command, "scan") == 0 && argCount == 0) {
      mfx.scan();
    } else if (strcmp(command, "bind") == 0 && argCount >= 1 && argCount <= 2) {
      uint32_t uid;
      value = 0;
      if (!parseHex(args[0], 8, 0xFFFFFFFF, uid) ||
          (argCount == 2 && !parseDecimal(args[1], 1, 16383, value))) {
        Serial.println("ERR usage: bind <hex-uid> [sid 1-16383]");
        return;
      }
      mfx.bindByUid(uid, static_cast<uint16_t>(value));
    } else if (strcmp(command, "forget") == 0 && argCount == 0) {
      mfx.forget();
    } else if (strcmp(command, "reset") == 0 && argCount == 0) {
      quadrant.disable();
      mfx.reset();
    } else if (strcmp(command, "locos") == 0 && argCount == 0) {
      mfx.printRoster();
    } else if (strcmp(command, "quadrant") == 0) {
      if (argCount == 0) {
        quadrant.printStatus();
      } else if (argCount == 1 && strcmp(args[0], "on") == 0) {
        quadrant.enable();
      } else if (argCount == 1 && strcmp(args[0], "off") == 0) {
        quadrant.disable();
      } else {
        Serial.println("ERR usage: quadrant [on|off]");
      }
    } else if (argCount != 0) {
      Serial.println("ERR unexpected or missing argument; see help");
    } else if (strcmp(command, "help") == 0) {
      printHelp();
    } else if (strcmp(command, "listen") == 0 || strcmp(command, "active") == 0) {
      quadrant.disable();
      can.start(strcmp(command, "active") == 0);
      mfx.cancelDiscovery();
      if (can.active()) {
        const uint8_t start[] = {0x00, 0x00, 0x00, 0x00, 0x11};
        can.queueMaerklin(0x1B, start, sizeof(start));
      }
    } else if (strcmp(command, "ping") == 0) {
      can.queueMaerklin(0x18, nullptr, 0);
    } else if (strcmp(command, "wake") == 0) {
      const uint8_t start[] = {0x00, 0x00, 0x00, 0x00, 0x11};
      can.queueMaerklin(0x1B, start, sizeof(start));
    } else if (strcmp(command, "stop") == 0 || strcmp(command, "go") == 0) {
      const uint8_t power[] = {0x00, 0x00, 0x00, 0x00,
                               static_cast<uint8_t>(strcmp(command, "go") == 0 ? 1 : 0)};
      can.queueMaerklin(0x00, power, sizeof(power));
      if (power[4] == 0) {
        quadrant.disable();
      }
    } else {
      Serial.println("ERR unknown command; see help");
    }
  }
};
