#pragma once

#include "app_framework.h"

class StarterApp : public App {
 public:
  const char *name() const override { return "MOTION LAB"; }
  const char *subtitle() const override { return "NEW APP"; }
  void begin(AppContext &context) override;
  void update(AppContext &context, float elapsedSeconds) override;
  void render(AppContext &context) override;
  void onTouch(AppContext &context, const TouchPoint &point) override;

 private:
  TouchPoint marker_ = {233, 320};
  float pulse_ = 0;
};
