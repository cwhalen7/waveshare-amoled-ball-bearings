#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "app_framework.h"

class Cst9217Touch {
 public:
  bool begin(TwoWire &wire, SemaphoreHandle_t busMutex,
             int resetPin, int interruptPin, int width, int height);
  void enableInterrupt();
  bool read(TouchPoint &point);
  bool online() const { return online_; }
  bool hasPending() const { return pending_; }
  void discardPending() { pending_ = false; }

 private:
  static void IRAM_ATTR interruptHandler();
  bool write(const uint8_t *data, size_t length);

  static Cst9217Touch *instance_;
  TwoWire *wire_ = nullptr;
  SemaphoreHandle_t busMutex_ = nullptr;
  volatile bool pending_ = false;
  bool online_ = false;
  int interruptPin_ = -1;
  int width_ = 0;
  int height_ = 0;
  bool interruptEnabled_ = false;
};
