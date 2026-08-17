#include "beer_app.h"

#include <math.h>

#include "framebuffer_graphics.h"

using namespace FramebufferGraphics;

namespace {
constexpr float kPi = 3.14159265358979323846f;

uint8_t blendChannel(uint8_t from, uint8_t to, float amount) {
  return uint8_t(from + (to - from) * amount + 0.5f);
}

uint32_t textureHash(int x, int y, uint32_t seed) {
  uint32_t value = uint32_t(x) * 0x1f123bb5u;
  value ^= uint32_t(y) * 0x5f356495u;
  value ^= seed * 0x9e3779b9u;
  value ^= value >> 15;
  value *= 0x85ebca6bu;
  return value ^ (value >> 13);
}
}  // namespace

void BeerApp::begin(AppContext &context) {
  if (!palettesReady_) buildPalettes();
  reset(context);
  Serial.println("PINT: ready; hold upright, then tilt to drink");
}

void BeerApp::reset(const AppContext &context) {
  fill_ = 0.92f;
  foamEnergy_ = 0.18f;
  uprightTime_ = 0;
  drinkTime_ = 0;
  hintTime_ = 4.5f;
  animationTime_ = 0;
  drinkArmed_ = false;
  empty_ = false;

  const float magnitude =
      sqrtf(context.tiltX * context.tiltX + context.tiltY * context.tiltY);
  if (magnitude > 0.18f) {
    gravityX_ = context.tiltX / magnitude;
    gravityY_ = context.tiltY / magnitude;
  } else {
    gravityX_ = 0;
    gravityY_ = 1;
  }

  for (Bubble &bubble : bubbles_) respawnBubble(bubble, true);
}

void BeerApp::buildPalettes() {
  for (int index = 0; index < kPaletteSize; ++index) {
    const float amount = index / float(kPaletteSize - 1);
    beerPalette_[index] = rgb565(
        blendChannel(72, 244, amount),
        blendChannel(27, 145, amount),
        blendChannel(1, 13, amount));
    glassPalette_[index] = rgb565(
        blendChannel(2, 24, amount),
        blendChannel(5, 25, amount),
        blendChannel(8, 28, amount));
  }
  for (int index = 0; index < 16; ++index) {
    const float amount = index / 15.0f;
    foamPalette_[index] = rgb565(
        blendChannel(185, 255, amount),
        blendChannel(151, 241, amount),
        blendChannel(78, 194, amount));
  }
  palettesReady_ = true;
}

float BeerApp::randomUnit() {
  randomState_ ^= randomState_ << 13;
  randomState_ ^= randomState_ >> 17;
  randomState_ ^= randomState_ << 5;
  return (randomState_ & 0x00FFFFFFu) / float(0x01000000u);
}

float BeerApp::surfaceOffset() const {
  return kGlassRadius * (1.0f - 2.0f * fill_);
}

float BeerApp::foamDepth() const {
  return 23.0f + foamEnergy_ * 58.0f;
}

void BeerApp::respawnBubble(Bubble &bubble, bool spreadAge) {
  const float offset = surfaceOffset();
  const float inset = 13.0f;
  const float maximumP = kGlassRadius - inset;
  const float minimumP = min(maximumP - 2.0f, offset + foamDepth() + 7.0f);
  const float p = minimumP + (maximumP - minimumP) * randomUnit();
  const float halfChord =
      sqrtf(max(1.0f, (kGlassRadius - inset) * (kGlassRadius - inset) - p * p));
  const float q = (randomUnit() * 2.0f - 1.0f) * halfChord * 0.94f;
  const float perpendicularX = -gravityY_;
  const float perpendicularY = gravityX_;
  bubble.x = gravityX_ * p + perpendicularX * q;
  bubble.y = gravityY_ * p + perpendicularY * q;
  bubble.speed = 16.0f + randomUnit() * 34.0f;
  bubble.phase = randomUnit() * 2.0f * kPi;
  bubble.wobble = 2.0f + randomUnit() * 6.0f;
  bubble.radius = uint8_t(1 + int(randomUnit() * 4.0f));

  if (spreadAge) {
    const float age = randomUnit() * 3.0f;
    bubble.x -= gravityX_ * bubble.speed * age;
    bubble.y -= gravityY_ * bubble.speed * age;
  }
}

void BeerApp::update(AppContext &context, float elapsedSeconds) {
  const float dt = constrain(elapsedSeconds, 0.001f, 0.05f);
  animationTime_ += dt;
  hintTime_ = max(0.0f, hintTime_ - dt);

  const float projectedGravity =
      sqrtf(context.tiltX * context.tiltX + context.tiltY * context.tiltY);
  if (projectedGravity > 0.14f) {
    const float measuredX = context.tiltX / projectedGravity;
    const float measuredY = context.tiltY / projectedGravity;
    const float response = 1.0f - expf(-dt / 0.055f);
    gravityX_ += (measuredX - gravityX_) * response;
    gravityY_ += (measuredY - gravityY_) * response;
    const float length = sqrtf(gravityX_ * gravityX_ + gravityY_ * gravityY_);
    if (length > 0.001f) {
      gravityX_ /= length;
      gravityY_ /= length;
    }
  }

  const bool upright = projectedGravity > 0.66f && context.tiltZ < 0.72f;
  uprightTime_ = upright ? uprightTime_ + dt : max(0.0f, uprightTime_ - dt * 2.0f);
  if (uprightTime_ > 0.28f) drinkArmed_ = true;

  const float omega = sqrtf(
      context.angularVelocityX * context.angularVelocityX +
      context.angularVelocityY * context.angularVelocityY +
      context.angularVelocityZ * context.angularVelocityZ);
  const float alpha = sqrtf(
      context.angularAccelerationX * context.angularAccelerationX +
      context.angularAccelerationY * context.angularAccelerationY +
      context.angularAccelerationZ * context.angularAccelerationZ);
  const float shake = max(0.0f, omega - 2.0f) * 0.24f +
                      max(0.0f, alpha - 18.0f) * 0.012f;
  foamEnergy_ *= expf(-dt / 3.2f);
  if (!empty_ && shake > 0.15f) {
    foamEnergy_ = min(1.0f, foamEnergy_ + shake * dt);
    hintTime_ = min(hintTime_, 0.8f);
  }

  const bool drinking = drinkArmed_ && !empty_ && context.tiltZ > 0.48f;
  if (drinking) {
    drinkTime_ += dt;
    const float tip = constrain((context.tiltZ - 0.48f) / 0.42f, 0.0f, 1.0f);
    const float rate = 0.10f + 0.13f * tip + 0.025f * min(drinkTime_, 2.0f);
    fill_ = max(0.0f, fill_ - rate * dt);
    foamEnergy_ = max(0.05f, foamEnergy_ - dt * 0.14f);
    hintTime_ = 0;
    if (fill_ <= 0.008f) {
      fill_ = 0;
      empty_ = true;
      drinkArmed_ = false;
      drinkTime_ = 0;
    }
  } else {
    drinkTime_ = max(0.0f, drinkTime_ - dt * 3.0f);
  }

  if (empty_) return;
  const float perpendicularX = -gravityY_;
  const float perpendicularY = gravityX_;
  const float offset = surfaceOffset();
  const float foamLimit = offset + foamDepth() * 0.65f;
  const float radiusLimit = (kGlassRadius - 8.0f) * (kGlassRadius - 8.0f);
  for (Bubble &bubble : bubbles_) {
    const float wobble =
        sinf(animationTime_ * (1.7f + bubble.wobble * 0.08f) + bubble.phase) *
        bubble.wobble;
    bubble.x += (-gravityX_ * bubble.speed + perpendicularX * wobble) * dt;
    bubble.y += (-gravityY_ * bubble.speed + perpendicularY * wobble) * dt;
    const float projection = bubble.x * gravityX_ + bubble.y * gravityY_;
    if (projection <= foamLimit || bubble.x * bubble.x + bubble.y * bubble.y > radiusLimit) {
      respawnBubble(bubble, false);
    }
  }
}

void BeerApp::render(AppContext &context) {
  clear(context.frame, context.width, context.height, rgb565(0, 0, 0));
  const int centerX = context.width / 2;
  const int centerY = context.height / 2;
  const int radiusSquared = kGlassRadius * kGlassRadius;
  const int normalX = int(gravityX_ * 256.0f);
  const int normalY = int(gravityY_ * 256.0f);
  const int offset = int(surfaceOffset());
  const int frothDepth = int(foamDepth());
  const uint32_t textureFrame = uint32_t(animationTime_ * 3.0f);

  int8_t surfaceWave[kGlassRadius * 2 + 1];
  for (int index = 0; index <= kGlassRadius * 2; ++index) {
    const float q = index - kGlassRadius;
    surfaceWave[index] = int8_t(
        2.4f * sinf(q * 0.055f + animationTime_ * 2.2f) +
        1.5f * sinf(q * 0.121f - animationTime_ * 1.4f));
  }

  for (int y = -kGlassRadius; y <= kGlassRadius; ++y) {
    const int span = int(sqrtf(float(radiusSquared - y * y)));
    const int screenY = centerY + y;
    for (int x = -span; x <= span; ++x) {
      const int screenX = centerX + x;
      const int projection = (x * normalX + y * normalY) >> 8;
      const int q = (-x * normalY + y * normalX) >> 8;
      const int waveIndex = constrain(q + kGlassRadius, 0, kGlassRadius * 2);
      const int localOffset = offset + surfaceWave[waveIndex];
      const int edgeDistance = min(x + span, span - x);
      uint16_t color;

      if (!empty_ && projection >= localOffset) {
        const int depth = projection - localOffset;
        if (depth < frothDepth) {
          const uint32_t hash = textureHash(x, y, textureFrame / 2);
          int foamShade = 7 + int((hash >> 27) & 7);
          if (depth < 4) foamShade += 2;
          if ((hash & 0x7Fu) < 5u && depth > 4) foamShade -= 5;
          color = foamPalette_[constrain(foamShade, 0, 15)];
        } else {
          const int highlight = max(0, 24 - abs(x + 55) / 5);
          const int surfaceGlow = max(0, 16 - (depth - frothDepth) / 3);
          const int depthGlow = min(8, depth / 24);
          const int shade = constrain(20 + highlight + surfaceGlow + depthGlow,
                                      0, kPaletteSize - 1);
          color = beerPalette_[shade];
        }
      } else {
        const int glassHighlight = max(0, 22 - abs(x + 72) / 5);
        const int shade = constrain(5 + glassHighlight, 0, kPaletteSize - 1);
        color = glassPalette_[shade];
      }

      if (edgeDistance < 3) {
        color = rgb565(151, 132, 88);
      } else if (edgeDistance < 7 && ((y + kGlassRadius) & 3) == 0) {
        color = rgb565(77, 72, 58);
      }
      context.frame[screenY * context.width + screenX] = color;
    }
  }

  if (!empty_) {
    const float currentOffset = surfaceOffset();
    const float currentFoamDepth = foamDepth();
    for (const Bubble &bubble : bubbles_) {
      const float projection = bubble.x * gravityX_ + bubble.y * gravityY_;
      if (projection < currentOffset + currentFoamDepth * 0.70f) continue;
      const int x = centerX + int(bubble.x);
      const int y = centerY + int(bubble.y);
      circle(context.frame, context.width, context.height,
             x, y, bubble.radius, rgb565(255, 197, 77));
      if (bubble.radius >= 3) {
        pixel(context.frame, context.width, context.height,
              x - 1, y - 1, rgb565(255, 246, 183));
      }
    }

    const float perpendicularX = -gravityY_;
    const float perpendicularY = gravityX_;
    for (int index = 0; index < 34; ++index) {
      const uint32_t hash = textureHash(index, 17, 0xB33Fu);
      const float q = -205.0f + index * (410.0f / 33.0f) +
                      float(int((hash >> 8) & 7) - 3);
      const float p = currentOffset + 6.0f +
                      (hash & 0xFFu) / 255.0f * max(4.0f, currentFoamDepth - 10.0f);
      const float localX = gravityX_ * p + perpendicularX * q;
      const float localY = gravityY_ * p + perpendicularY * q;
      if (localX * localX + localY * localY >
          (kGlassRadius - 7) * (kGlassRadius - 7)) continue;
      const int radius = 2 + int((hash >> 24) & 3);
      circle(context.frame, context.width, context.height,
             centerX + int(localX), centerY + int(localY), radius,
             rgb565(255, 238, 181));
    }
  }

  circle(context.frame, context.width, context.height,
         centerX, centerY, kGlassRadius - 1, rgb565(204, 190, 151));
  circle(context.frame, context.width, context.height,
         centerX, centerY, kGlassRadius - 5, rgb565(67, 61, 48));

  if (empty_) {
    centeredText(context.frame, context.width, context.height,
                 centerX, 198, "EMPTY", 4, rgb565(243, 221, 166));
    centeredText(context.frame, context.width, context.height,
                 centerX, 245, "TAP TO REFILL", 2, rgb565(161, 142, 105));
  } else if (hintTime_ > 0) {
    const char *topLine = drinkArmed_ ? "TILT TOWARD YOU" : "HOLD UPRIGHT";
    const char *bottomLine = drinkArmed_ ? "TO DRINK" : "THEN TILT TO DRINK";
    fillRect(context.frame, context.width, context.height,
             centerX - 128, 357, 256, 53, rgb565(17, 12, 5));
    centeredText(context.frame, context.width, context.height,
                 centerX, 365, topLine, 2, rgb565(255, 233, 176));
    centeredText(context.frame, context.width, context.height,
                 centerX, 391, bottomLine, 1, rgb565(196, 159, 83));
  }
}

void BeerApp::onTouch(AppContext &context, const TouchPoint &) {
  reset(context);
}
