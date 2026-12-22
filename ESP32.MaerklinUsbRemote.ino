#include <Arduino.h>
#include <driver/twai.h>
#include <string.h>

constexpr gpio_num_t CanTx = GPIO_NUM_17;
constexpr gpio_num_t CanRx = GPIO_NUM_18;
constexpr unsigned long SerialBaud = 115200;
constexpr uint16_t RequestHash = 0x0300;
constexpr uint32_t MaxExtendedId = 0x1FFFFFFF;
constexpr char Delimiters[] = " \t";

bool driverInstalled = false;
bool activeMode = false;
bool txPending = false;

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
    case 0x04: return "speed";
    case 0x05: return "direction";
    case 0x06: return "function";
    case 0x0B: return "accessory";
    case 0x18: return "ping";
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
      Serial.println("ERR TX failed (single attempt)");
    }
    if (alerts & TWAI_ALERT_BUS_OFF) {
      txPending = false;
      Serial.println("ERR CAN bus-off; check wiring, then enter listen or active");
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
  }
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

void sendFrame(twai_message_t &frame) {
  if (!driverInstalled || !activeMode) {
    Serial.println("ERR TX disabled; enter active first");
    return;
  }
  if (txPending) {
    Serial.println("ERR TX busy; wait for TX result");
    return;
  }
  frame.extd = 1;
  frame.ss = 1;
  if (checkCan("CAN transmit", twai_transmit(&frame, 0))) {
    txPending = true;
    logFrame("TX SUBMITTED", frame);
  }
}

void handleCommand(char *line) {
  char *rest = nullptr;
  const char *command = strtok_r(line, Delimiters, &rest);
  if (!command) {
    return;
  }
  const char *argument = strtok_r(nullptr, Delimiters, &rest);
  twai_message_t frame = {};
  if (strcmp(command, "send") == 0) {
    if (!parseHex(argument, 8, MaxExtendedId, frame.identifier)) {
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
    sendFrame(frame);
    return;
  }
  if (argument) {
    Serial.println("ERR unexpected argument; see help");
    return;
  }
  if (strcmp(command, "help") == 0) {
    Serial.println("Commands: help | listen | active | ping | stop | go | send <hex-id> [hex-byte ...]");
  } else if (strcmp(command, "listen") == 0 || strcmp(command, "active") == 0) {
    startCan(strcmp(command, "active") == 0);
  } else if (strcmp(command, "ping") == 0) {
    frame.identifier = (0x18UL << 17) | RequestHash;
    sendFrame(frame);
  } else if (strcmp(command, "stop") == 0 || strcmp(command, "go") == 0) {
    frame.identifier = RequestHash;
    frame.data_length_code = 5;
    frame.data[4] = strcmp(command, "go") == 0 ? 1 : 0;
    sendFrame(frame);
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
  startCan(false);
}

void loop() {
  pollCan();
  pollSerial();
}
