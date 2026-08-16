#include "touch_cst9217.h"

namespace {
constexpr uint8_t kAddress = 0x5A;
constexpr uint8_t kAck = 0xAB;
}

Cst9217Touch *Cst9217Touch::instance_ = nullptr;

void IRAM_ATTR Cst9217Touch::interruptHandler() {
  if (instance_) instance_->pending_ = true;
}

bool Cst9217Touch::begin(TwoWire &wire, SemaphoreHandle_t busMutex,
                        int resetPin, int interruptPin,
                        int width, int height) {
  wire_ = &wire;
  busMutex_ = busMutex;
  interruptPin_ = interruptPin;
  width_ = width;
  height_ = height;

  // Touch and display share reset GPIO 2. Waveshare's CST9217 sequence enters
  // command mode and validates the chip before returning it to normal mode.
  // A simple address probe leaves this controller able to wedge the shared bus.
  pinMode(resetPin, OUTPUT);
  for (int attempt = 0; attempt < 3 && !online_; ++attempt) {
    digitalWrite(resetPin, LOW);
    delay(30);
    digitalWrite(resetPin, HIGH);
    delay(30);

    if (xSemaphoreTake(busMutex_, pdMS_TO_TICKS(100)) != pdTRUE) continue;
    const uint8_t commandMode[2] = {0xD1, 0x01};
    bool okay = write(commandMode, sizeof(commandMode));
    delay(10);

    auto readCommand = [this](uint8_t high, uint8_t low,
                              uint8_t *output, size_t length) {
      const uint8_t command[2] = {high, low};
      if (!write(command, sizeof(command))) return false;
      const size_t received = wire_->requestFrom(kAddress, uint8_t(length));
      return received == length && wire_->readBytes(output, length) == length;
    };

    uint8_t checkBytes[4] = {};
    uint8_t chipBytes[4] = {};
    okay = okay && readCommand(0xD1, 0xFC, checkBytes, sizeof(checkBytes));
    okay = okay && readCommand(0xD2, 0x04, chipBytes, sizeof(chipBytes));
    const uint32_t checkCode = uint32_t(checkBytes[0]) |
                               (uint32_t(checkBytes[1]) << 8) |
                               (uint32_t(checkBytes[2]) << 16) |
                               (uint32_t(checkBytes[3]) << 24);
    const uint16_t chipType = uint16_t(chipBytes[2]) |
                              (uint16_t(chipBytes[3]) << 8);
    online_ = okay && (checkCode & 0xFFFF0000UL) == 0xCACA0000UL &&
              (chipType == 0x9217 || chipType == 0x9220);

    if (online_) {
      // Match Waveshare/SensorLib's transition out of the attribute command
      // session. CST9217 can keep interfering with other devices on the bus if
      // it is reset directly from that session instead of sleeping first.
      uint8_t modeStatus[4] = {};
      bool commandReady = false;
      for (int modeAttempt = 0; modeAttempt < 3; ++modeAttempt) {
        const uint8_t enterMode[2] = {0xD1, 0x1E};
        if (!write(enterMode, sizeof(enterMode)) ||
            !write(enterMode, sizeof(enterMode)) ||
            !readCommand(0x00, 0x02, modeStatus, sizeof(modeStatus))) {
          delay(20);
          continue;
        }
        if (modeStatus[1] == 0x1E) {
          commandReady = true;
          break;
        }
      }
      if (commandReady) {
        const uint8_t debugMode[2] = {0xD1, 0x01};
        write(debugMode, sizeof(debugMode));
        delay(10);
      }
      const uint8_t sleepCommand[2] = {0xD1, 0x05};
      write(sleepCommand, sizeof(sleepCommand));
      delay(10);
    }
    xSemaphoreGive(busMutex_);
  }

  // Hardware reset exits command mode. The display driver may pulse this same
  // pin once more during its own startup, which also leaves touch in normal mode.
  digitalWrite(resetPin, LOW);
  delay(10);
  digitalWrite(resetPin, HIGH);
  delay(50);

  pinMode(interruptPin_, INPUT);
  instance_ = this;
  return online_;
}

void Cst9217Touch::enableInterrupt() {
  if (!online_ || interruptEnabled_) return;
  pending_ = false;
  attachInterrupt(digitalPinToInterrupt(interruptPin_), interruptHandler,
                  FALLING);
  interruptEnabled_ = true;
}

bool Cst9217Touch::write(const uint8_t *data, size_t length) {
  wire_->beginTransmission(kAddress);
  wire_->write(data, length);
  return wire_->endTransmission() == 0;
}

bool Cst9217Touch::read(TouchPoint &point) {
  if (!online_ || !pending_) return false;
  pending_ = false;

  if (xSemaphoreTake(busMutex_, pdMS_TO_TICKS(12)) != pdTRUE) {
    pending_ = true;
    return false;
  }

  uint8_t report[15] = {};
  const uint8_t readCommand[2] = {0xD0, 0x00};
  bool ok = write(readCommand, sizeof(readCommand));
  size_t bytesRead = 0;
  if (ok) {
    wire_->requestFrom(kAddress, uint8_t(sizeof(report)));
    while (wire_->available() && bytesRead < sizeof(report)) {
      report[bytesRead++] = wire_->read();
    }
    ok = bytesRead == sizeof(report);
  }
  // Always acknowledge the interrupt, including short/empty reset reports.
  // Otherwise CST9217 can prevent the other device on this bus from replying.
  const uint8_t acknowledgement[3] = {0xD0, 0x00, kAck};
  const bool acknowledged = write(acknowledgement, sizeof(acknowledgement));
  ok = ok && acknowledged;
  xSemaphoreGive(busMutex_);

  const uint8_t pointCount = report[5] & 0x7F;
  const uint8_t event = report[0] & 0x0F;
  if (!ok || report[6] != kAck || pointCount == 0 || pointCount > 2 ||
      event != 0x06) {
    return false;
  }

  const int rawX = (int(report[1]) << 4) | (report[3] >> 4);
  const int rawY = (int(report[2]) << 4) | (report[3] & 0x0F);
  // Waveshare's exact-board example mirrors both axes.
  point.x = constrain(width_ - rawX, 0, width_ - 1);
  point.y = constrain(height_ - rawY, 0, height_ - 1);
  return true;
}
