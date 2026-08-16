#pragma once

#include "app_framework.h"

class BallBearingsApp : public App {
 public:
  const char *name() const override { return "BALLS"; }
  const char *subtitle() const override { return "TILT PHYSICS"; }
  void begin(AppContext &context) override;
  void update(AppContext &context, float elapsedSeconds) override;
  void render(AppContext &context) override;
  void onTouch(AppContext &, const TouchPoint &) override {}

 private:
  static constexpr int kBallCount = 70;
  static constexpr int kInnerRingCount = 20;

  struct Ball {
    float x;
    float y;
    float vx;
    float vy;
    float radius;
    uint16_t baseColor;
    uint16_t *sprite;
    uint16_t spriteSize;
  };

  Ball balls_[kBallCount] = {};
  bool spritesReady_ = false;
  float accumulator_ = 0;
  uint32_t calibrationVersion_ = 0;

  void resetBalls(const AppContext &context);
  void buildSphereSprite(Ball &ball);
  void solvePhysics(const AppContext &context, float elapsedSeconds);
  void drawBall(const AppContext &context, const Ball &ball);
};
