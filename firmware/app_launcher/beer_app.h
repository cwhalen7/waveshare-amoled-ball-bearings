#pragma once

#include "app_framework.h"

// An original sensor-driven pocket pint inspired by the classic early-phone
// virtual drink gag. All rendering is procedural; no third-party assets or
// branding are used.
class BeerApp : public App {
 public:
  const char *name() const override { return "PINT"; }
  const char *subtitle() const override { return "TILT TO SIP"; }
  void begin(AppContext &context) override;
  void update(AppContext &context, float elapsedSeconds) override;
  void render(AppContext &context) override;
  void onTouch(AppContext &context, const TouchPoint &point) override;

 private:
  static constexpr int kBubbleCount = 58;
  static constexpr int kPaletteSize = 64;
  static constexpr int kGlassRadius = 228;

  struct Bubble {
    float x;
    float y;
    float speed;
    float phase;
    float wobble;
    uint8_t radius;
  };

  Bubble bubbles_[kBubbleCount] = {};
  uint16_t beerPalette_[kPaletteSize] = {};
  uint16_t glassPalette_[kPaletteSize] = {};
  uint16_t foamPalette_[16] = {};

  float fill_ = 0.92f;
  float foamEnergy_ = 0.18f;
  float gravityX_ = 0;
  float gravityY_ = 1;
  float uprightTime_ = 0;
  float drinkTime_ = 0;
  float hintTime_ = 0;
  float animationTime_ = 0;
  bool drinkArmed_ = false;
  bool empty_ = false;
  bool palettesReady_ = false;
  uint32_t randomState_ = 0xB33F1234u;

  void reset(const AppContext &context);
  void buildPalettes();
  void respawnBubble(Bubble &bubble, bool spreadAge);
  float randomUnit();
  float surfaceOffset() const;
  float foamDepth() const;
};
