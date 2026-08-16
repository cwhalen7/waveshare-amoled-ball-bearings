#include "ball_bearings_app.h"

#include <algorithm>
#include <math.h>

#include "framebuffer_graphics.h"

using namespace FramebufferGraphics;

namespace {
constexpr float kInnerRingRadius = 90.0f;
constexpr float kOuterRingRadius = 180.0f;
constexpr float kFixedStep = 1.0f / 120.0f;
constexpr float kAccelerationPerG = 165000.0f;
constexpr float kRollingDrag = 1.2f;
constexpr float kMaxSpeed = 3000.0f;
constexpr float kWallRestitution = 0.68f;
constexpr float kBallRestitution = 0.82f;

void unpack(uint16_t color, int &red, int &green, int &blue) {
  color = __builtin_bswap16(color);
  red = ((color >> 11) & 31) * 255 / 31;
  green = ((color >> 5) & 63) * 255 / 63;
  blue = (color & 31) * 255 / 31;
}
}  // namespace

void BallBearingsApp::begin(AppContext &context) {
  accumulator_ = 0;
  calibrationVersion_ = context.calibrationVersion;
  resetBalls(context);
  if (!spritesReady_) {
    for (Ball &ball : balls_) buildSphereSprite(ball);
    spritesReady_ = true;
  }
}

void BallBearingsApp::resetBalls(const AppContext &context) {
  const uint16_t palette[] = {
      rgb565(188, 194, 204), rgb565(202, 206, 212),
      rgb565(174, 182, 192), rgb565(194, 200, 208),
      rgb565(181, 188, 198), rgb565(207, 210, 214),
      rgb565(168, 178, 190), rgb565(196, 202, 210)};
  for (int index = 0; index < kBallCount; ++index) {
    Ball &ball = balls_[index];
    ball.radius = 10.8f;
    const bool innerRing = index < kInnerRingCount;
    const int ringIndex = innerRing ? index : index - kInnerRingCount;
    const int ringCount = innerRing ? kInnerRingCount
                                    : kBallCount - kInnerRingCount;
    const float ringRadius = innerRing ? kInnerRingRadius : kOuterRingRadius;
    const float angle = -PI * 0.5f + ringIndex * (2.0f * PI / ringCount);
    ball.x = context.width * 0.5f + cosf(angle) * ringRadius;
    ball.y = context.height * 0.5f + sinf(angle) * ringRadius;
    ball.vx = 0;
    ball.vy = 0;
    ball.baseColor = palette[index % 8];
  }
}

void BallBearingsApp::buildSphereSprite(Ball &ball) {
  const int radius = int(ceilf(ball.radius));
  const int size = radius * 2 + 1;
  ball.spriteSize = size;
  ball.sprite = static_cast<uint16_t *>(
      ps_malloc(size * size * sizeof(uint16_t)));
  if (!ball.sprite) return;

  int baseRed;
  int baseGreen;
  int baseBlue;
  unpack(ball.baseColor, baseRed, baseGreen, baseBlue);
  const float radiusSquared = ball.radius * ball.radius;
  for (int spriteY = 0; spriteY < size; ++spriteY) {
    for (int spriteX = 0; spriteX < size; ++spriteX) {
      const float dx = spriteX - radius;
      const float dy = spriteY - radius;
      const float distanceSquared = dx * dx + dy * dy;
      uint16_t &output = ball.sprite[spriteY * size + spriteX];
      if (distanceSquared > radiusSquared) {
        output = 0;
        continue;
      }
      const float z = sqrtf(max(0.0f, 1.0f - distanceSquared / radiusSquared));
      const float normalX = dx / ball.radius;
      const float normalY = dy / ball.radius;
      const float keyLight = max(
          0.0f, -0.42f * normalX - 0.52f * normalY + 0.74f * z);
      const float horizon =
          expf(-powf((normalY + 0.15f) * 9.0f, 2.0f)) * z;
      const float darkReflection =
          expf(-powf((normalY - 0.12f) * 7.0f, 2.0f)) * z;
      const float lowerReflection = powf(max(0.0f, normalY), 2.0f) * z;
      const float rim = powf(z, 0.40f);
      const float highlight =
          expf(-((normalX + 0.42f) * (normalX + 0.42f) +
                 (normalY + 0.45f) * (normalY + 0.45f)) *
               48.0f) *
          z;
      const float secondaryHighlight =
          expf(-((normalX - 0.36f) * (normalX - 0.36f) +
                 (normalY - 0.28f) * (normalY - 0.28f)) *
               90.0f) *
          z;
      float reflection =
          (0.10f + 0.50f * keyLight + 0.52f * horizon -
           0.27f * darkReflection + 0.22f * lowerReflection) *
          rim;
      reflection = constrain(reflection, 0.025f, 1.0f);
      const int white = int(255.0f * highlight +
                            145.0f * secondaryHighlight);
      const int skyTint = int(18.0f * horizon +
                              8.0f * max(0.0f, -normalY));
      const int warmTint = int(7.0f * lowerReflection);
      output = rgb565(
          constrain(int(baseRed * reflection) + white + warmTint, 0, 255),
          constrain(int(baseGreen * reflection) + white + 2, 0, 255),
          constrain(int(baseBlue * reflection) + white + skyTint, 0, 255));
      if (output == 0) output = 1;
    }
  }
}

void BallBearingsApp::update(AppContext &context, float elapsedSeconds) {
  if (context.calibrationVersion != calibrationVersion_) {
    calibrationVersion_ = context.calibrationVersion;
    resetBalls(context);
    accumulator_ = 0;
  }
  accumulator_ += min(elapsedSeconds, 0.05f);
  while (accumulator_ >= kFixedStep) {
    solvePhysics(context, kFixedStep);
    accumulator_ -= kFixedStep;
  }
}

void BallBearingsApp::solvePhysics(const AppContext &context,
                                   float elapsedSeconds) {
  const float accelerationX = context.tiltX * kAccelerationPerG;
  const float accelerationY = context.tiltY * kAccelerationPerG;
  const float drag = expf(-kRollingDrag * elapsedSeconds);
  for (Ball &ball : balls_) {
    ball.vx = (ball.vx + accelerationX * elapsedSeconds) * drag;
    ball.vy = (ball.vy + accelerationY * elapsedSeconds) * drag;
    const float speedSquared = ball.vx * ball.vx + ball.vy * ball.vy;
    if (speedSquared > kMaxSpeed * kMaxSpeed) {
      const float scale = kMaxSpeed / sqrtf(speedSquared);
      ball.vx *= scale;
      ball.vy *= scale;
    }
    ball.x += ball.vx * elapsedSeconds;
    ball.y += ball.vy * elapsedSeconds;

    const float dx = ball.x - context.width * 0.5f;
    const float dy = ball.y - context.height * 0.5f;
    const float limit =
        min(context.width, context.height) * 0.5f - ball.radius - 5.0f;
    const float distanceSquared = dx * dx + dy * dy;
    if (distanceSquared > limit * limit) {
      const float distance = sqrtf(distanceSquared);
      const float normalX = dx / distance;
      const float normalY = dy / distance;
      ball.x = context.width * 0.5f + normalX * limit;
      ball.y = context.height * 0.5f + normalY * limit;
      const float outwardSpeed = ball.vx * normalX + ball.vy * normalY;
      if (outwardSpeed > 0) {
        ball.vx -= (1.0f + kWallRestitution) * outwardSpeed * normalX;
        ball.vy -= (1.0f + kWallRestitution) * outwardSpeed * normalY;
      }
    }
  }

  for (int pass = 0; pass < 2; ++pass) {
    for (int first = 0; first < kBallCount; ++first) {
      for (int second = first + 1; second < kBallCount; ++second) {
        Ball &a = balls_[first];
        Ball &b = balls_[second];
        const float dx = b.x - a.x;
        const float dy = b.y - a.y;
        const float minimumDistance = a.radius + b.radius;
        const float distanceSquared = dx * dx + dy * dy;
        if (distanceSquared >= minimumDistance * minimumDistance) continue;

        float distance = 0;
        float normalX = 1;
        float normalY = 0;
        if (distanceSquared > 0.0001f) {
          distance = sqrtf(distanceSquared);
          normalX = dx / distance;
          normalY = dy / distance;
        }
        const float correction = (minimumDistance - distance) * 0.5f;
        a.x -= normalX * correction;
        a.y -= normalY * correction;
        b.x += normalX * correction;
        b.y += normalY * correction;

        const float relativeNormalSpeed =
            (b.vx - a.vx) * normalX + (b.vy - a.vy) * normalY;
        if (relativeNormalSpeed < 0) {
          const float impulse =
              -(1.0f + kBallRestitution) * relativeNormalSpeed * 0.5f;
          a.vx -= impulse * normalX;
          a.vy -= impulse * normalY;
          b.vx += impulse * normalX;
          b.vy += impulse * normalY;
        }
      }
    }

    for (Ball &ball : balls_) {
      const float dx = ball.x - context.width * 0.5f;
      const float dy = ball.y - context.height * 0.5f;
      const float limit =
          min(context.width, context.height) * 0.5f - ball.radius - 5.0f;
      const float distanceSquared = dx * dx + dy * dy;
      if (distanceSquared <= limit * limit) continue;
      const float distance = sqrtf(distanceSquared);
      const float normalX = dx / distance;
      const float normalY = dy / distance;
      ball.x = context.width * 0.5f + normalX * limit;
      ball.y = context.height * 0.5f + normalY * limit;
      const float outwardSpeed = ball.vx * normalX + ball.vy * normalY;
      if (outwardSpeed > 0) {
        ball.vx -= (1.0f + kWallRestitution) * outwardSpeed * normalX;
        ball.vy -= (1.0f + kWallRestitution) * outwardSpeed * normalY;
      }
    }
  }
}

void BallBearingsApp::drawBall(const AppContext &context, const Ball &ball) {
  if (!ball.sprite) return;
  const int radius = ball.spriteSize / 2;
  const int left = int(ball.x) - radius;
  const int top = int(ball.y) - radius;
  for (int spriteY = 0; spriteY < ball.spriteSize; ++spriteY) {
    const int y = top + spriteY;
    if (y < 0 || y >= context.height) continue;
    for (int spriteX = 0; spriteX < ball.spriteSize; ++spriteX) {
      const int x = left + spriteX;
      if (x < 0 || x >= context.width) continue;
      const uint16_t color = ball.sprite[spriteY * ball.spriteSize + spriteX];
      if (color) context.frame[y * context.width + x] = color;
    }
  }
}

void BallBearingsApp::render(AppContext &context) {
  clear(context.frame, context.width, context.height, rgb565(6, 8, 16));
  for (const Ball &ball : balls_) drawBall(context, ball);
}
