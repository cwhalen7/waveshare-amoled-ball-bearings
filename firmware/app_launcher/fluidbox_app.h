#pragma once

#include "app_framework.h"

// Adapted from V4C38/esp32-fluidbox (MIT), whose Clavet double-density
// relaxation solver and depth/speed renderer form the basis of this app.
// This port targets the 466x466 circular AMOLED and the launcher runtime.
class FluidBoxApp : public App {
 public:
  const char *name() const override { return "FLUIDBOX"; }
  const char *subtitle() const override { return "3D FLUID"; }
  void begin(AppContext &context) override;
  void update(AppContext &context, float elapsedSeconds) override;
  void render(AppContext &context) override;
  void onTouch(AppContext &context, const TouchPoint &point) override;
  void end(AppContext &context) override;

 private:
  static constexpr int kParticleCount = 700;
  static constexpr int kGridX = 15;
  static constexpr int kGridY = 15;
  static constexpr int kGridZ = 2;
  static constexpr int kGridCells = kGridX * kGridY * kGridZ;
  static constexpr int kPairCapacity = 18000;
  static constexpr int kDepthLevels = 16;
  static constexpr int kSpeedLevels = 64;
  static constexpr int kMaximumDiscRadius = 10;

  struct Vector3 {
    float x;
    float y;
    float z;
  };

  struct Particle {
    Vector3 position;
    Vector3 velocity;
    Vector3 oldPosition;
    float density;
    float nearDensity;
    float pressure;
    float nearPressure;
  };

  struct Pair {
    uint16_t first;
    uint16_t second;
  };

  struct ParticleView {
    float x;
    float y;
    float z;
    float speed;
  };

  struct Forces {
    Vector3 gravity;
    Vector3 omega;
    Vector3 alpha;
  };

  Particle *particles_ = nullptr;
  Vector3 *viscosityDelta_ = nullptr;
  int16_t *gridHeads_ = nullptr;
  int16_t *gridNext_ = nullptr;
  Pair *pairs_ = nullptr;
  ParticleView *viewA_ = nullptr;
  ParticleView *viewB_ = nullptr;
  ParticleView *publishedView_ = nullptr;
  ParticleView *workingView_ = nullptr;
  ParticleView *renderSnapshot_ = nullptr;
  uint16_t *drawOrder_ = nullptr;

  uint16_t colorTable_[kDepthLevels * kSpeedLevels] = {};
  uint16_t highlightTable_[kDepthLevels * kSpeedLevels] = {};
  uint8_t discSpans_[kMaximumDiscRadius + 1]
                    [2 * kMaximumDiscRadius + 1] = {};

  SemaphoreHandle_t viewMutex_ = nullptr;
  TaskHandle_t simulationTask_ = nullptr;
  portMUX_TYPE forcesMux_ = portMUX_INITIALIZER_UNLOCKED;
  Forces forces_ = {};
  volatile bool active_ = false;
  volatile bool resetRequested_ = false;
  bool initialized_ = false;
  bool allocationFailed_ = false;
  int pairCount_ = 0;
  float restDensity_ = 0;
  uint32_t randomState_ = 0x2545F491u;

  static void simulationTaskEntry(void *argument);
  void simulationLoop();
  bool allocateState();
  void initializeSimulation();
  void resetSimulation();
  void buildRendererTables();
  void stepSimulation(float elapsedSeconds, const Forces &forces);
  void rebuildGrid();
  void computeDensitiesAndViscosity(float elapsedSeconds);
  void relaxPositions(float elapsedSeconds);
  void resolveWalls();
  void publishView();
  float randomUnit();
  int gridCell(const Vector3 &position) const;
  void drawDisc(const AppContext &context, int centerX, int centerY,
                int radius, uint16_t color) const;
};
