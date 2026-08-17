#pragma once

#include <Arduino.h>

struct AppContext {
  uint16_t *frame;
  int width;
  int height;
  float tiltX;
  float tiltY;
  float tiltZ;
  float angularVelocityX;
  float angularVelocityY;
  float angularVelocityZ;
  float angularAccelerationX;
  float angularAccelerationY;
  float angularAccelerationZ;
  float fps;
  uint32_t calibrationVersion;
};

struct TouchPoint {
  int16_t x;
  int16_t y;
};

class App {
 public:
  virtual ~App() = default;
  virtual const char *name() const = 0;
  virtual const char *subtitle() const = 0;
  virtual void begin(AppContext &context) = 0;
  virtual void update(AppContext &context, float elapsedSeconds) = 0;
  virtual void render(AppContext &context) = 0;
  virtual void onTouch(AppContext &context, const TouchPoint &point) = 0;
  virtual void end(AppContext &context) {}
};
