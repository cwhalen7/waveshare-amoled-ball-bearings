#include "fluidbox_app.h"

#include <algorithm>
#include <math.h>
#include <numeric>
#include <string.h>

#include "esp_heap_caps.h"
#include "framebuffer_graphics.h"

using namespace FramebufferGraphics;

namespace {
constexpr float kBoxWidth = 466.0f;
constexpr float kBoxHeight = 466.0f;
constexpr float kBoxDepth = 75.0f;
constexpr float kBoxRadius = 228.0f;
constexpr float kWallMargin = 5.0f;
constexpr float kBackFillet = 25.0f;
constexpr float kFrontFillet = 6.25f;
constexpr float kWallJitter = 0.35f;

constexpr float kTimeScale = 0.100f;
constexpr float kMaximumStep = 0.0022f;
constexpr float kGravityPixelsPerSecond2 = 2.2f * 9.81f * 12677.0f;
constexpr float kRotationGain = 1.0f;

constexpr float kRestSpacing = 17.0f;
constexpr float kSmoothRadius = 28.0f;
constexpr float kPressureStiffness = 400000.0f;
constexpr float kNearPressureStiffness = 800000.0f;
constexpr float kMaximumDisplacement = 4.0f;
constexpr float kViscositySigma = 45.0f;
constexpr float kViscosityBeta = 0.03f;
constexpr float kWallRestitution = 0.25f;
constexpr float kWallFriction = 0.96f;

constexpr float kProjectionFocalLength = 220.0f;
constexpr float kParticleRadius = 6.5f;
constexpr float kSpeedColorMaximum = 5000.0f;
constexpr float kSpeedColorGamma = 0.55f;
constexpr float kDepthMinimumBrightness = 0.60f;
constexpr float kHighlightLift = 0.55f;

void *allocateFast(size_t bytes) {
  void *memory = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  return memory ? memory : ps_malloc(bytes);
}

float clampFloat(float value, float minimum, float maximum) {
  return value < minimum ? minimum : (value > maximum ? maximum : value);
}

void speedColor(float position, int &red, int &green, int &blue) {
  static const float stopPositions[4] = {0.00f, 0.45f, 0.78f, 1.00f};
  static const int stopColors[4][3] = {
      {10, 45, 165}, {40, 125, 235}, {150, 205, 250}, {255, 255, 255}};
  position = clampFloat(position, 0, 1);
  for (int stop = 0; stop < 3; ++stop) {
    if (position > stopPositions[stop + 1]) continue;
    const float amount =
        (position - stopPositions[stop]) /
        (stopPositions[stop + 1] - stopPositions[stop]);
    red = int(stopColors[stop][0] +
              amount * (stopColors[stop + 1][0] - stopColors[stop][0]));
    green = int(stopColors[stop][1] +
                amount * (stopColors[stop + 1][1] - stopColors[stop][1]));
    blue = int(stopColors[stop][2] +
               amount * (stopColors[stop + 1][2] - stopColors[stop][2]));
    return;
  }
  red = green = blue = 255;
}
}  // namespace

bool FluidBoxApp::allocateState() {
  particles_ = static_cast<Particle *>(
      allocateFast(sizeof(Particle) * kParticleCount));
  viscosityDelta_ = static_cast<Vector3 *>(
      allocateFast(sizeof(Vector3) * kParticleCount));
  gridHeads_ = static_cast<int16_t *>(allocateFast(sizeof(int16_t) * kGridCells));
  gridNext_ = static_cast<int16_t *>(allocateFast(sizeof(int16_t) * kParticleCount));
  pairs_ = static_cast<Pair *>(allocateFast(sizeof(Pair) * kPairCapacity));
  viewA_ = static_cast<ParticleView *>(ps_malloc(sizeof(ParticleView) * kParticleCount));
  viewB_ = static_cast<ParticleView *>(ps_malloc(sizeof(ParticleView) * kParticleCount));
  renderSnapshot_ = static_cast<ParticleView *>(
      ps_malloc(sizeof(ParticleView) * kParticleCount));
  drawOrder_ = static_cast<uint16_t *>(ps_malloc(sizeof(uint16_t) * kParticleCount));
  viewMutex_ = xSemaphoreCreateMutex();
  return particles_ && viscosityDelta_ && gridHeads_ && gridNext_ && pairs_ &&
         viewA_ && viewB_ && renderSnapshot_ && drawOrder_ && viewMutex_;
}

float FluidBoxApp::randomUnit() {
  randomState_ ^= randomState_ << 13;
  randomState_ ^= randomState_ >> 17;
  randomState_ ^= randomState_ << 5;
  return float(randomState_ & 0xFFFFFF) * (1.0f / 16777215.0f);
}

void FluidBoxApp::initializeSimulation() {
  restDensity_ = 0;
  const int reach = int(ceilf(kSmoothRadius / kRestSpacing));
  for (int x = -reach; x <= reach; ++x) {
    for (int y = -reach; y <= reach; ++y) {
      for (int z = -reach; z <= reach; ++z) {
        if (x == 0 && y == 0 && z == 0) continue;
        const float distance =
            kRestSpacing * sqrtf(float(x * x + y * y + z * z));
        if (distance >= kSmoothRadius) continue;
        const float q = 1.0f - distance / kSmoothRadius;
        restDensity_ += q * q;
      }
    }
  }
  resetSimulation();
}

void FluidBoxApp::resetSimulation() {
  const float centerX = kBoxWidth * 0.5f;
  const float centerY = kBoxHeight * 0.5f;
  const float innerRadius = kBoxRadius - kWallMargin - kRestSpacing * 0.5f;
  int particle = 0;

  for (int layer = 0; particle < kParticleCount; ++layer) {
    const float y = centerY + innerRadius - layer * kRestSpacing;
    const float offsetY = y - centerY;
    if (fabsf(offsetY) > innerRadius) break;
    const float halfWidth = sqrtf(max(0.0f,
        innerRadius * innerRadius - offsetY * offsetY));
    const int columns = max(1, int((halfWidth * 2.0f) / kRestSpacing));
    const float x0 = centerX - (columns - 1) * kRestSpacing * 0.5f;

    for (float z = kWallMargin + kRestSpacing * 0.5f;
         z <= kBoxDepth - kWallMargin - kRestSpacing * 0.5f &&
         particle < kParticleCount;
         z += kRestSpacing) {
      for (int column = 0; column < columns && particle < kParticleCount;
           ++column) {
        Particle &entry = particles_[particle++];
        entry.position.x = x0 + column * kRestSpacing +
                           (randomUnit() - 0.5f) * kRestSpacing * 0.18f;
        entry.position.y = y +
                           (randomUnit() - 0.5f) * kRestSpacing * 0.18f;
        entry.position.z = z +
                           (randomUnit() - 0.5f) * kRestSpacing * 0.18f;
        entry.velocity = {0, 0, 0};
        entry.oldPosition = entry.position;
        entry.density = 0;
        entry.nearDensity = 0;
      }
    }
  }

  while (particle < kParticleCount) {
    Particle &entry = particles_[particle++];
    entry.position = {kBoxWidth * 0.5f, kBoxHeight * 0.75f,
                      kBoxDepth * 0.5f};
    entry.velocity = {0, 0, 0};
    entry.oldPosition = entry.position;
  }
  publishView();
}

void FluidBoxApp::buildRendererTables() {
  for (int depth = 0; depth < kDepthLevels; ++depth) {
    const float depthPosition = float(depth) / (kDepthLevels - 1);
    const float dim = kDepthMinimumBrightness +
                      (1.0f - kDepthMinimumBrightness) *
                          (1.0f - depthPosition);
    for (int speed = 0; speed < kSpeedLevels; ++speed) {
      const float linear = float(speed) / (kSpeedLevels - 1);
      const float curved = powf(linear, kSpeedColorGamma);
      int red;
      int green;
      int blue;
      speedColor(curved, red, green, blue);
      const int tableIndex = depth * kSpeedLevels + speed;
      colorTable_[tableIndex] = rgb565(
          int(red * dim), int(green * dim), int(blue * dim));
      highlightTable_[tableIndex] = rgb565(
          int((red + (255 - red) * kHighlightLift) * dim),
          int((green + (255 - green) * kHighlightLift) * dim),
          int((blue + (255 - blue) * kHighlightLift) * dim));
    }
  }

  for (int radius = 0; radius <= kMaximumDiscRadius; ++radius) {
    for (int row = -radius; row <= radius; ++row) {
      discSpans_[radius][row + radius] =
          uint8_t(sqrtf(float(radius * radius - row * row)) + 0.5f);
    }
  }
}

void FluidBoxApp::begin(AppContext &) {
  if (!initialized_ && !allocationFailed_) {
    if (!allocateState()) {
      allocationFailed_ = true;
      return;
    }
    publishedView_ = viewA_;
    workingView_ = viewB_;
    buildRendererTables();
    initializeSimulation();
    initialized_ = true;
    const BaseType_t created = xTaskCreatePinnedToCore(
        simulationTaskEntry, "fluid", 4096, this, 1, &simulationTask_, 0);
    if (created != pdPASS) {
      initialized_ = false;
      allocationFailed_ = true;
      return;
    }
    Serial.printf("FLUIDBOX: ready with %d particles; internal SRAM free=%u\n",
                  kParticleCount,
                  unsigned(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
  }
  if (initialized_) {
    resetRequested_ = true;
    active_ = true;
  }
}

void FluidBoxApp::end(AppContext &) {
  active_ = false;
}

void FluidBoxApp::onTouch(AppContext &, const TouchPoint &) {
  resetRequested_ = true;
}

void FluidBoxApp::update(AppContext &context, float) {
  if (!initialized_) return;
  Forces next = {};
  next.gravity = {context.tiltX * kGravityPixelsPerSecond2,
                  context.tiltY * kGravityPixelsPerSecond2,
                  context.tiltZ * kGravityPixelsPerSecond2};
  next.omega = {context.angularVelocityX,
                context.angularVelocityY,
                context.angularVelocityZ};
  next.alpha = {context.angularAccelerationX,
                context.angularAccelerationY,
                context.angularAccelerationZ};
  portENTER_CRITICAL(&forcesMux_);
  forces_ = next;
  portEXIT_CRITICAL(&forcesMux_);
}

void FluidBoxApp::simulationTaskEntry(void *argument) {
  static_cast<FluidBoxApp *>(argument)->simulationLoop();
}

void FluidBoxApp::simulationLoop() {
  uint32_t previous = micros();
  for (;;) {
    if (!active_) {
      previous = micros();
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    if (resetRequested_) {
      resetRequested_ = false;
      resetSimulation();
      previous = micros();
    }
    const uint32_t now = micros();
    const float elapsedSeconds =
        clampFloat((now - previous) / 1000000.0f, 0.0001f, 0.05f);
    previous = now;
    Forces current;
    portENTER_CRITICAL(&forcesMux_);
    current = forces_;
    portEXIT_CRITICAL(&forcesMux_);
    stepSimulation(elapsedSeconds, current);
    vTaskDelay(1);
  }
}

int FluidBoxApp::gridCell(const Vector3 &position) const {
  int x = int(position.x * (float(kGridX) / kBoxWidth));
  int y = int(position.y * (float(kGridY) / kBoxHeight));
  int z = int(position.z * (float(kGridZ) / kBoxDepth));
  x = constrain(x, 0, kGridX - 1);
  y = constrain(y, 0, kGridY - 1);
  z = constrain(z, 0, kGridZ - 1);
  return (z * kGridY + y) * kGridX + x;
}

void FluidBoxApp::rebuildGrid() {
  std::fill_n(gridHeads_, kGridCells, int16_t(-1));
  for (int particle = 0; particle < kParticleCount; ++particle) {
    const int cell = gridCell(particles_[particle].position);
    gridNext_[particle] = gridHeads_[cell];
    gridHeads_[cell] = int16_t(particle);
  }
}

void FluidBoxApp::computeDensitiesAndViscosity(float elapsedSeconds) {
  const float radiusSquared = kSmoothRadius * kSmoothRadius;
  const float inverseRadius = 1.0f / kSmoothRadius;
  pairCount_ = 0;
  for (int particle = 0; particle < kParticleCount; ++particle) {
    particles_[particle].density = 0;
    particles_[particle].nearDensity = 0;
    viscosityDelta_[particle] = {0, 0, 0};
  }

  for (int first = 0; first < kParticleCount; ++first) {
    Particle &a = particles_[first];
    const int cell = gridCell(a.position);
    const int cellX = cell % kGridX;
    const int cellY = (cell / kGridX) % kGridY;
    const int cellZ = cell / (kGridX * kGridY);
    for (int dz = -1; dz <= 1; ++dz) {
      const int neighborZ = cellZ + dz;
      if (neighborZ < 0 || neighborZ >= kGridZ) continue;
      for (int dy = -1; dy <= 1; ++dy) {
        const int neighborY = cellY + dy;
        if (neighborY < 0 || neighborY >= kGridY) continue;
        for (int dx = -1; dx <= 1; ++dx) {
          const int neighborX = cellX + dx;
          if (neighborX < 0 || neighborX >= kGridX) continue;
          const int neighborCell =
              (neighborZ * kGridY + neighborY) * kGridX + neighborX;
          for (int second = gridHeads_[neighborCell]; second >= 0;
               second = gridNext_[second]) {
            if (second <= first) continue;
            Particle &b = particles_[second];
            const float x = b.position.x - a.position.x;
            const float y = b.position.y - a.position.y;
            const float z = b.position.z - a.position.z;
            const float distanceSquared = x * x + y * y + z * z;
            if (distanceSquared >= radiusSquared || distanceSquared < 0.0001f)
              continue;
            if (pairCount_ < kPairCapacity) {
              pairs_[pairCount_++] = {uint16_t(first), uint16_t(second)};
            }
            const float distance = sqrtf(distanceSquared);
            const float inverseDistance = 1.0f / distance;
            const float q = 1.0f - distance * inverseRadius;
            const float q2 = q * q;
            a.density += q2;
            b.density += q2;
            a.nearDensity += q2 * q;
            b.nearDensity += q2 * q;

            const float unitX = x * inverseDistance;
            const float unitY = y * inverseDistance;
            const float unitZ = z * inverseDistance;
            const float closingSpeed =
                (a.velocity.x - b.velocity.x) * unitX +
                (a.velocity.y - b.velocity.y) * unitY +
                (a.velocity.z - b.velocity.z) * unitZ;
            if (closingSpeed <= 0) continue;
            float velocityChange =
                0.5f * elapsedSeconds * q *
                (kViscositySigma * closingSpeed +
                 kViscosityBeta * closingSpeed * closingSpeed);
            velocityChange = min(velocityChange, closingSpeed * 0.5f);
            const float movement = velocityChange * elapsedSeconds;
            viscosityDelta_[first].x -= movement * unitX;
            viscosityDelta_[first].y -= movement * unitY;
            viscosityDelta_[first].z -= movement * unitZ;
            viscosityDelta_[second].x += movement * unitX;
            viscosityDelta_[second].y += movement * unitY;
            viscosityDelta_[second].z += movement * unitZ;
          }
        }
      }
    }
  }

  for (int particle = 0; particle < kParticleCount; ++particle) {
    particles_[particle].position.x += viscosityDelta_[particle].x;
    particles_[particle].position.y += viscosityDelta_[particle].y;
    particles_[particle].position.z += viscosityDelta_[particle].z;
  }
}

void FluidBoxApp::relaxPositions(float elapsedSeconds) {
  const float radiusSquared = kSmoothRadius * kSmoothRadius;
  const float inverseRadius = 1.0f / kSmoothRadius;
  const float stepSquared = elapsedSeconds * elapsedSeconds;
  for (int particle = 0; particle < kParticleCount; ++particle) {
    Particle &entry = particles_[particle];
    entry.pressure = kPressureStiffness * (entry.density - restDensity_);
    entry.nearPressure = kNearPressureStiffness * entry.nearDensity;
  }

  for (int pairIndex = 0; pairIndex < pairCount_; ++pairIndex) {
    Particle &a = particles_[pairs_[pairIndex].first];
    Particle &b = particles_[pairs_[pairIndex].second];
    const float x = b.position.x - a.position.x;
    const float y = b.position.y - a.position.y;
    const float z = b.position.z - a.position.z;
    const float distanceSquared = x * x + y * y + z * z;
    if (distanceSquared >= radiusSquared || distanceSquared < 0.0001f) continue;
    const float distance = sqrtf(distanceSquared);
    const float q = 1.0f - distance * inverseRadius;
    float displacement =
        0.5f * stepSquared *
        ((a.pressure + b.pressure) * q +
         (a.nearPressure + b.nearPressure) * q * q);
    displacement = clampFloat(displacement,
                              -kMaximumDisplacement, kMaximumDisplacement);
    const float scale = displacement / distance;
    const float moveX = x * scale;
    const float moveY = y * scale;
    const float moveZ = z * scale;
    a.position.x -= moveX;
    a.position.y -= moveY;
    a.position.z -= moveZ;
    b.position.x += moveX;
    b.position.y += moveY;
    b.position.z += moveZ;
  }
}

void FluidBoxApp::resolveWalls() {
  const float centerX = kBoxWidth * 0.5f;
  const float centerY = kBoxHeight * 0.5f;
  const float lowZ = kWallMargin;
  const float highZ = kBoxDepth - kWallMargin;
  const float sideRadius = kBoxRadius - kWallMargin;

  for (int particle = 0; particle < kParticleCount; ++particle) {
    Particle &entry = particles_[particle];
    const float offsetX = entry.position.x - centerX;
    const float offsetY = entry.position.y - centerY;
    float radius = sqrtf(offsetX * offsetX + offsetY * offsetY);
    float unitX = radius > 0.0001f ? offsetX / radius : 0;
    float unitY = radius > 0.0001f ? offsetY / radius : 0;

    float fillet;
    float centerZ;
    if (entry.position.z < lowZ + kFrontFillet) {
      fillet = kFrontFillet;
      centerZ = lowZ + kFrontFillet;
    } else if (entry.position.z > highZ - kBackFillet) {
      fillet = kBackFillet;
      centerZ = highZ - kBackFillet;
    } else {
      fillet = 0;
      centerZ = entry.position.z;
    }

    const float radialCenter = min(radius, sideRadius - fillet);
    const float radialDistance = radius - radialCenter;
    const float depthDistance = entry.position.z - centerZ;
    const float distanceSquared =
        radialDistance * radialDistance + depthDistance * depthDistance;
    if (distanceSquared <= fillet * fillet) continue;

    const float distance = sqrtf(distanceSquared);
    const float radialNormal = radialDistance / distance;
    const float depthNormal = depthDistance / distance;
    const float inset = fillet - kWallJitter * randomUnit();
    entry.position.x = centerX + unitX *
        (radialCenter + radialNormal * inset);
    entry.position.y = centerY + unitY *
        (radialCenter + radialNormal * inset);
    entry.position.z = centerZ + depthNormal * inset;

    const float normalX = unitX * radialNormal;
    const float normalY = unitY * radialNormal;
    const float outwardSpeed =
        entry.velocity.x * normalX + entry.velocity.y * normalY +
        entry.velocity.z * depthNormal;
    if (outwardSpeed > 0) {
      const float bounce = (1.0f + kWallRestitution) * outwardSpeed;
      entry.velocity.x -= bounce * normalX;
      entry.velocity.y -= bounce * normalY;
      entry.velocity.z -= bounce * depthNormal;
    }
    const float normalSpeed =
        entry.velocity.x * normalX + entry.velocity.y * normalY +
        entry.velocity.z * depthNormal;
    const float restore = normalSpeed * (1.0f - kWallFriction);
    entry.velocity.x = entry.velocity.x * kWallFriction + restore * normalX;
    entry.velocity.y = entry.velocity.y * kWallFriction + restore * normalY;
    entry.velocity.z = entry.velocity.z * kWallFriction + restore * depthNormal;
  }
}

void FluidBoxApp::stepSimulation(float elapsedSeconds, const Forces &input) {
  const float step = min(elapsedSeconds * kTimeScale, kMaximumStep);
  if (step <= 0) return;
  Forces forces = input;
  forces.omega.x *= kTimeScale;
  forces.omega.y *= kTimeScale;
  forces.omega.z *= kTimeScale;
  forces.alpha.x *= kTimeScale * kTimeScale;
  forces.alpha.y *= kTimeScale * kTimeScale;
  forces.alpha.z *= kTimeScale * kTimeScale;

  const float centerX = kBoxWidth * 0.5f;
  const float centerY = kBoxHeight * 0.5f;
  const float centerZ = kBoxDepth * 0.5f;
  const float omegaSquared =
      forces.omega.x * forces.omega.x +
      forces.omega.y * forces.omega.y +
      forces.omega.z * forces.omega.z;
  for (int particle = 0; particle < kParticleCount; ++particle) {
    Particle &entry = particles_[particle];
    Vector3 acceleration = forces.gravity;
    if (omegaSquared > 0.00000001f) {
      const float radiusX = entry.position.x - centerX;
      const float radiusY = entry.position.y - centerY;
      const float radiusZ = entry.position.z - centerZ;
      const float omegaDotRadius =
          forces.omega.x * radiusX + forces.omega.y * radiusY +
          forces.omega.z * radiusZ;
      acceleration.x += kRotationGain *
          (radiusX * omegaSquared - forces.omega.x * omegaDotRadius);
      acceleration.y += kRotationGain *
          (radiusY * omegaSquared - forces.omega.y * omegaDotRadius);
      acceleration.z += kRotationGain *
          (radiusZ * omegaSquared - forces.omega.z * omegaDotRadius);
      acceleration.x -= kRotationGain *
          (forces.alpha.y * radiusZ - forces.alpha.z * radiusY);
      acceleration.y -= kRotationGain *
          (forces.alpha.z * radiusX - forces.alpha.x * radiusZ);
      acceleration.z -= kRotationGain *
          (forces.alpha.x * radiusY - forces.alpha.y * radiusX);
      acceleration.x -= kRotationGain * 2.0f *
          (forces.omega.y * entry.velocity.z -
           forces.omega.z * entry.velocity.y);
      acceleration.y -= kRotationGain * 2.0f *
          (forces.omega.z * entry.velocity.x -
           forces.omega.x * entry.velocity.z);
      acceleration.z -= kRotationGain * 2.0f *
          (forces.omega.x * entry.velocity.y -
           forces.omega.y * entry.velocity.x);
    }
    entry.velocity.x += acceleration.x * step;
    entry.velocity.y += acceleration.y * step;
    entry.velocity.z += acceleration.z * step;
    entry.oldPosition = entry.position;
    entry.position.x += entry.velocity.x * step;
    entry.position.y += entry.velocity.y * step;
    entry.position.z += entry.velocity.z * step;
  }

  rebuildGrid();
  computeDensitiesAndViscosity(step);
  relaxPositions(step);
  const float inverseStep = 1.0f / step;
  for (int particle = 0; particle < kParticleCount; ++particle) {
    Particle &entry = particles_[particle];
    entry.velocity.x =
        (entry.position.x - entry.oldPosition.x) * inverseStep;
    entry.velocity.y =
        (entry.position.y - entry.oldPosition.y) * inverseStep;
    entry.velocity.z =
        (entry.position.z - entry.oldPosition.z) * inverseStep;
  }
  resolveWalls();
  publishView();
}

void FluidBoxApp::publishView() {
  if (!workingView_ || !viewMutex_) return;
  for (int particle = 0; particle < kParticleCount; ++particle) {
    const Particle &entry = particles_[particle];
    const float speed = sqrtf(
        entry.velocity.x * entry.velocity.x +
        entry.velocity.y * entry.velocity.y +
        entry.velocity.z * entry.velocity.z);
    workingView_[particle] = {
        entry.position.x, entry.position.y, entry.position.z, speed};
  }
  xSemaphoreTake(viewMutex_, portMAX_DELAY);
  ParticleView *swap = publishedView_;
  publishedView_ = workingView_;
  workingView_ = swap;
  xSemaphoreGive(viewMutex_);
}

void FluidBoxApp::drawDisc(const AppContext &context,
                           int centerX, int centerY,
                           int radius, uint16_t color) const {
  radius = constrain(radius, 1, kMaximumDiscRadius);
  const uint8_t *spans = discSpans_[radius];
  for (int row = -radius; row <= radius; ++row) {
    const int y = centerY + row;
    if (y < 0 || y >= context.height) continue;
    const int halfWidth = spans[row + radius];
    const int left = max(0, centerX - halfWidth);
    const int right = min(context.width - 1, centerX + halfWidth);
    if (left <= right) {
      std::fill(context.frame + y * context.width + left,
                context.frame + y * context.width + right + 1, color);
    }
  }
}

void FluidBoxApp::render(AppContext &context) {
  clear(context.frame, context.width, context.height, rgb565(2, 5, 13));
  if (!initialized_) {
    centeredText(context.frame, context.width, context.height,
                 context.width / 2, context.height / 2 - 14,
                 allocationFailed_ ? "FLUID MEMORY ERROR" : "LOADING FLUID",
                 2, allocationFailed_ ? rgb565(240, 95, 95)
                                      : rgb565(90, 160, 220));
    return;
  }

  xSemaphoreTake(viewMutex_, portMAX_DELAY);
  memcpy(renderSnapshot_, publishedView_,
         sizeof(ParticleView) * kParticleCount);
  xSemaphoreGive(viewMutex_);
  std::iota(drawOrder_, drawOrder_ + kParticleCount, uint16_t(0));
  std::sort(drawOrder_, drawOrder_ + kParticleCount,
            [this](uint16_t first, uint16_t second) {
              return renderSnapshot_[first].z > renderSnapshot_[second].z;
            });

  const float speedScale = (kSpeedLevels - 1) / kSpeedColorMaximum;
  const float depthScale = (kDepthLevels - 1) / kBoxDepth;
  const float centerX = context.width * 0.5f;
  const float centerY = context.height * 0.5f;
  for (int order = 0; order < kParticleCount; ++order) {
    const ParticleView &particle = renderSnapshot_[drawOrder_[order]];
    const float projection =
        kProjectionFocalLength / (kProjectionFocalLength + particle.z);
    const int screenX = int(centerX + (particle.x - centerX) * projection + 0.5f);
    const int screenY = int(centerY + (particle.y - centerY) * projection + 0.5f);
    const int radius = constrain(int(kParticleRadius * projection + 0.5f),
                                 1, kMaximumDiscRadius);
    const int speedLevel = constrain(int(particle.speed * speedScale),
                                     0, kSpeedLevels - 1);
    const int depthLevel = constrain(int(particle.z * depthScale + 0.5f),
                                     0, kDepthLevels - 1);
    const int tableIndex = depthLevel * kSpeedLevels + speedLevel;
    drawDisc(context, screenX, screenY, radius, colorTable_[tableIndex]);
    if (radius >= 3) {
      drawDisc(context, screenX - radius / 3, screenY - radius / 3,
               radius / 2, highlightTable_[tableIndex]);
    }
  }
  centeredText(context.frame, context.width, context.height,
               context.width / 2, 405, "TAP TO RESET FLUID", 1,
               rgb565(30, 55, 90));
}
