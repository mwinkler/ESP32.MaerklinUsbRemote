#pragma once

#include <Arduino.h>
#include <driver/twai.h>
#include <string.h>

class CanController {
 public:
  using FrameHandler = void (*)(const twai_message_t &, void *);

  bool installed() const { return driverInstalled; }
  bool active() const { return activeMode; }
  bool readyForControl() const { return running && activeMode && !txPending && txCount == 0; }
  uint32_t transmissionFailures() const { return txFailures; }

  void start(bool active) {
    if (driverInstalled) {
      twai_status_info_t status;
      if (!checkCan("CAN status", twai_get_status_info(&status))) {
        return;
      }
      if (status.state == TWAI_STATE_RUNNING &&
          !checkCan("CAN stop", twai_stop())) {
        return;
      }
      running = false;
      if (txPending || txCount > 0) {
        ++txFailures;
      }
      if (txPending) {
        Serial.println("ERR TX interrupted by CAN restart");
        txPending = false;
      }
      clearTxQueue("CAN restart");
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
    running = checkCan("CAN start", twai_start());
    if (running) {
      Serial.printf("CAN 250 kbit/s: %s\n", active ? "active" : "listen-only");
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

  bool queueMaerklin(uint8_t command, const uint8_t *data, uint8_t length) {
    twai_message_t frame = {};
    frame.identifier = (static_cast<uint32_t>(command) << 17) | RequestHash;
    frame.data_length_code = length;
    if (length > 0) {
      memcpy(frame.data, data, length);
    }
    return queueFrame(frame);
  }

  bool queueLocoCommand(uint8_t command, uint32_t uid, const uint8_t *args,
                        uint8_t argLength) {
    uint8_t data[8] = {static_cast<uint8_t>(uid >> 24), static_cast<uint8_t>(uid >> 16),
                       static_cast<uint8_t>(uid >> 8), static_cast<uint8_t>(uid)};
    memcpy(data + 4, args, argLength);
    return queueMaerklin(command, data, 4 + argLength);
  }

  bool queueSpeed(uint32_t uid, uint16_t speed) {
    const uint8_t data[] = {static_cast<uint8_t>(speed >> 8), static_cast<uint8_t>(speed)};
    return queueLocoCommand(0x04, uid, data, sizeof(data));
  }

  void poll(FrameHandler handler, void *context) {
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
          ++txFailures;
          Serial.println("ERR TX failed");
          clearTxQueue("previous TX failed");
        }
      }
      if (alerts & TWAI_ALERT_BUS_OFF) {
        running = false;
        ++txFailures;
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
      if (handler) {
        handler(frame, context);
      }
    }
    pumpTx();
  }

 private:
  static constexpr gpio_num_t CanTx = GPIO_NUM_17;
  static constexpr gpio_num_t CanRx = GPIO_NUM_18;
  static constexpr uint16_t RequestHash = 0x0300;
  static constexpr size_t TxQueueSize = 40;
  static constexpr unsigned MaxTxRetries = 3;
  static constexpr unsigned long MfxCommandGapMs = 400;

  bool driverInstalled = false;
  bool activeMode = false;
  bool running = false;
  bool txPending = false;
  uint32_t txFailures = 0;
  twai_message_t lastTxFrame = {};
  unsigned txRetries = 0;
  unsigned long txHoldUntil = 0;
  twai_message_t txQueue[TxQueueSize];
  size_t txHead = 0;
  size_t txCount = 0;

  void clearTxQueue(const char *reason) {
    if (txCount > 0) {
      Serial.printf("WARN %u queued frame(s) dropped: %s\n",
                    static_cast<unsigned>(txCount), reason);
    }
    txHead = 0;
    txCount = 0;
  }

  static bool checkCan(const char *operation, esp_err_t result) {
    if (result == ESP_OK) {
      return true;
    }
    Serial.printf("ERR %s: %s\n", operation, esp_err_to_name(result));
    return false;
  }

  static const char *commandName(unsigned command) {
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

  static void logFrame(const char *source, const twai_message_t &frame) {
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
      const unsigned command = (frame.identifier >> 17) & 0xFF;
      txHoldUntil = millis() + (command == 0x02 || command == 0x03 ? MfxCommandGapMs : 0);
      logFrame("TX SUBMITTED", frame);
    } else {
      ++txFailures;
    }
  }
};
