#include <Arduino.h>
#include <algorithm>
#include <Wire.h>
#include "Arduino_GFX_Library.h"
#include "SensorQMI8658.hpp"
#include "pin_config.h"

namespace {
constexpr int W = LCD_WIDTH;
constexpr int H = LCD_HEIGHT;
constexpr int BALL_COUNT = 70;
constexpr int INNER_RING_COUNT = 20;
constexpr float INNER_RING_RADIUS = 90.0f;
constexpr float OUTER_RING_RADIUS = 180.0f;
constexpr float FIXED_DT = 1.0f / 120.0f;
constexpr float STANDARD_GRAVITY = 9.80665f;
constexpr float ACCELERATION_PER_G = 165000.0f;
constexpr float ROLLING_DRAG = 1.2f;
constexpr float MAX_SPEED = 3000.0f;
constexpr float WALL_RESTITUTION = 0.68f;
constexpr float BALL_RESTITUTION = 0.82f;
constexpr float DEADZONE_G = 0.0015f;
constexpr float FUSION_TIME_CONSTANT = 0.12f;
constexpr float LINEAR_ACCELERATION_GAIN = 0.90f;
constexpr int CALIBRATION_BUTTON = 0;
constexpr int CALIBRATION_SAMPLES = 200;
constexpr int CALIBRATION_RETRIES = 5;
constexpr float CALIBRATION_STABILITY_G = 0.1f / STANDARD_GRAVITY;
constexpr float CALIBRATION_STABILITY_DPS = 2.0f;

struct ImuBias {
  float ax, ay, az;
  float gx, gy, gz;
};

struct Ball {
  float x, y, vx, vy, r;
  uint16_t base;
  uint16_t *sprite;
  uint16_t spriteSize;
};
Ball balls[BALL_COUNT];
SensorQMI8658 imu;
IMUdata accel;
IMUdata gyro;
uint16_t *frame = nullptr;
float gx = 0, gy = 0;
float displayedFps = 0;
portMUX_TYPE gravityMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool calibrationRequested = true;
volatile bool calibrationComplete = false;
volatile bool recenterRequested = false;

Arduino_DataBus *bus = new Arduino_ESP32QSPI(
  LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);
Arduino_CO5300 *display = new Arduino_CO5300(
  bus, LCD_RESET, 0, W, H, 6, 0, 0, 0);

uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  const uint16_t native = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
  return __builtin_bswap16(native);
}

void unpack(uint16_t c, int &r, int &g, int &b) {
  c = __builtin_bswap16(c);
  r = ((c >> 11) & 31) * 255 / 31;
  g = ((c >> 5) & 63) * 255 / 63;
  b = (c & 31) * 255 / 31;
}

void resetBalls() {
  const uint16_t palette[] = {
    rgb565(188, 194, 204), rgb565(202, 206, 212),
    rgb565(174, 182, 192), rgb565(194, 200, 208),
    rgb565(181, 188, 198), rgb565(207, 210, 214),
    rgb565(168, 178, 190), rgb565(196, 202, 210)
  };
  for (int i = 0; i < BALL_COUNT; ++i) {
    Ball &b = balls[i];
    b.r = 10.8f;
    const bool innerRing = i < INNER_RING_COUNT;
    const int ringIndex = innerRing ? i : i - INNER_RING_COUNT;
    const int ringCount = innerRing ? INNER_RING_COUNT
                                    : BALL_COUNT - INNER_RING_COUNT;
    const float ringRadius = innerRing ? INNER_RING_RADIUS
                                       : OUTER_RING_RADIUS;
    const float angle = -PI * 0.5f + ringIndex * (2.0f * PI / ringCount);
    b.x = W * 0.5f + cosf(angle) * ringRadius;
    b.y = H * 0.5f + sinf(angle) * ringRadius;
    b.vx = 0;
    b.vy = 0;
    b.base = palette[i % 8];
    b.sprite = nullptr;
    b.spriteSize = 0;
  }
}

void recenterBalls() {
  for (int i = 0; i < BALL_COUNT; ++i) {
    Ball &b = balls[i];
    const bool innerRing = i < INNER_RING_COUNT;
    const int ringIndex = innerRing ? i : i - INNER_RING_COUNT;
    const int ringCount = innerRing ? INNER_RING_COUNT
                                    : BALL_COUNT - INNER_RING_COUNT;
    const float ringRadius = innerRing ? INNER_RING_RADIUS
                                       : OUTER_RING_RADIUS;
    const float angle = -PI * 0.5f + ringIndex * (2.0f * PI / ringCount);
    b.x = W * 0.5f + cosf(angle) * ringRadius;
    b.y = H * 0.5f + sinf(angle) * ringRadius;
    b.vx = 0;
    b.vy = 0;
  }
}

void buildSphereSprite(Ball &ball) {
  const int radius = int(ceilf(ball.r));
  const int size = radius * 2 + 1;
  ball.spriteSize = size;
  ball.sprite = static_cast<uint16_t *>(ps_malloc(size * size * sizeof(uint16_t)));
  if (!ball.sprite) return;

  int br, bg, bb; unpack(ball.base, br, bg, bb);
  const float rr = ball.r * ball.r;
  for (int sy = 0; sy < size; ++sy) for (int sx = 0; sx < size; ++sx) {
    float dx = sx - radius, dy = sy - radius, d2 = dx * dx + dy * dy;
    uint16_t &pixel = ball.sprite[sy * size + sx];
    if (d2 > rr) { pixel = 0; continue; }
    float z = sqrtf(max(0.0f, 1.0f - d2 / rr));
    float nx = dx / ball.r, ny = dy / ball.r;
    const float keyLight =
      max(0.0f, -0.42f * nx - 0.52f * ny + 0.74f * z);
    const float horizon =
      expf(-powf((ny + 0.15f) * 9.0f, 2.0f)) * z;
    const float darkReflection =
      expf(-powf((ny - 0.12f) * 7.0f, 2.0f)) * z;
    const float lowerReflection = powf(max(0.0f, ny), 2.0f) * z;
    const float rim = powf(z, 0.40f);

    // Two compact reflected lights create the hard highlights of polished
    // steel rather than the broad highlight of painted plastic.
    const float highlight =
      expf(-((nx + 0.42f) * (nx + 0.42f) +
             (ny + 0.45f) * (ny + 0.45f)) * 48.0f) * z;
    const float secondaryHighlight =
      expf(-((nx - 0.36f) * (nx - 0.36f) +
             (ny - 0.28f) * (ny - 0.28f)) * 90.0f) * z;

    float reflection =
      (0.10f + 0.50f * keyLight + 0.52f * horizon -
       0.27f * darkReflection + 0.22f * lowerReflection) * rim;
    reflection = constrain(reflection, 0.025f, 1.0f);
    const int white = int(255.0f * highlight +
                          145.0f * secondaryHighlight);
    const int skyTint = int(18.0f * horizon + 8.0f * max(0.0f, -ny));
    const int warmTint = int(7.0f * lowerReflection);
    pixel = rgb565(constrain(int(br * reflection) + white + warmTint, 0, 255),
                   constrain(int(bg * reflection) + white + 2, 0, 255),
                   constrain(int(bb * reflection) + white + skyTint, 0, 255));
    // Zero is the transparent marker, so preserve extremely dark edge pixels.
    if (pixel == 0) pixel = 1;
  }
}

void publishTilt(float nextX, float nextY) {
  portENTER_CRITICAL(&gravityMux);
  gx = nextX;
  gy = nextY;
  portEXIT_CRITICAL(&gravityMux);
}

void calibrateImu(ImuBias &bias) {
  Serial.println("CALIBRATING: keep the device level");
  calibrationComplete = false;
  publishTilt(0, 0);
  for (int attempt = 1; attempt <= CALIBRATION_RETRIES; ++attempt) {
    float sumAx = 0, sumAy = 0, sumAz = 0;
    float sumGx = 0, sumGy = 0, sumGz = 0;
    float minAx = 10, maxAx = -10, minAy = 10, maxAy = -10;
    float minGx = 10000, maxGx = -10000;
    float minGy = 10000, maxGy = -10000;
    float minGz = 10000, maxGz = -10000;
    int samples = 0;
    while (samples < CALIBRATION_SAMPLES) {
      if (imu.getAccelerometer(accel.x, accel.y, accel.z) &&
          imu.getGyroscope(gyro.x, gyro.y, gyro.z)) {
        sumAx += accel.x;
        sumAy += accel.y;
        sumAz += accel.z;
        sumGx += gyro.x;
        sumGy += gyro.y;
        sumGz += gyro.z;
        minAx = min(minAx, accel.x); maxAx = max(maxAx, accel.x);
        minAy = min(minAy, accel.y); maxAy = max(maxAy, accel.y);
        minGx = min(minGx, gyro.x); maxGx = max(maxGx, gyro.x);
        minGy = min(minGy, gyro.y); maxGy = max(maxGy, gyro.y);
        minGz = min(minGz, gyro.z); maxGz = max(maxGz, gyro.z);
        ++samples;
      }
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    const float accelRangeX = maxAx - minAx;
    const float accelRangeY = maxAy - minAy;
    const float gyroRange = max(maxGx - minGx,
                                max(maxGy - minGy, maxGz - minGz));
    if (accelRangeX <= CALIBRATION_STABILITY_G &&
        accelRangeY <= CALIBRATION_STABILITY_G &&
        gyroRange <= CALIBRATION_STABILITY_DPS) {
      bias.ax = sumAx / samples;
      bias.ay = sumAy / samples;
      // Level calibration defines the panel normal as +1 g.
      bias.az = sumAz / samples - 1.0f;
      bias.gx = sumGx / samples;
      bias.gy = sumGy / samples;
      bias.gz = sumGz / samples;
      calibrationRequested = false;
      calibrationComplete = true;
      recenterRequested = true;
      Serial.printf("CALIBRATED: accel=(%.4f,%.4f,%.4f) gyro=(%.3f,%.3f,%.3f)\n",
                    bias.ax, bias.ay, bias.az,
                    bias.gx, bias.gy, bias.gz);
      return;
    }
    Serial.printf("CALIBRATION RETRY %d/%d: accel range=(%.4f,%.4f)g gyro=%.2fdps\n",
                  attempt, CALIBRATION_RETRIES,
                  accelRangeX, accelRangeY, gyroRange);
  }
  calibrationRequested = false;
  calibrationComplete = false;
  Serial.println("CALIBRATION FAILED: press BOOT while flat and still");
}

void sensorTask(void *) {
  ImuBias bias = {};
  float gravityX = 0;
  float gravityY = 0;
  float gravityZ = 1;
  bool buttonWasDown = false;
  uint32_t previousUpdate = micros();
  for (;;) {
    const bool buttonDown = digitalRead(CALIBRATION_BUTTON) == LOW;
    if (buttonDown && !buttonWasDown) calibrationRequested = true;
    buttonWasDown = buttonDown;

    if (calibrationRequested) {
      calibrateImu(bias);
      gravityX = 0;
      gravityY = 0;
      gravityZ = 1;
      previousUpdate = micros();
    }

    if (imu.getAccelerometer(accel.x, accel.y, accel.z) &&
        imu.getGyroscope(gyro.x, gyro.y, gyro.z)) {
      const uint32_t now = micros();
      const float dt = constrain((now - previousUpdate) / 1000000.0f,
                                 0.001f, 0.03f);
      previousUpdate = now;

      const float ax = accel.x - bias.ax;
      const float ay = accel.y - bias.ay;
      const float az = accel.z - bias.az;
      const float wx = (gyro.x - bias.gx) * DEG_TO_RAD;
      const float wy = (gyro.y - bias.gy) * DEG_TO_RAD;
      const float wz = (gyro.z - bias.gz) * DEG_TO_RAD;

      // The gravity vector is fixed in world space. In device coordinates it
      // rotates by -omega cross gravity, including rotations around all axes.
      float predictedX = gravityX + (-wy * gravityZ + wz * gravityY) * dt;
      float predictedY = gravityY + (-wz * gravityX + wx * gravityZ) * dt;
      float predictedZ = gravityZ + (-wx * gravityY + wy * gravityX) * dt;
      const float predictedMagnitude =
        sqrtf(predictedX * predictedX + predictedY * predictedY +
              predictedZ * predictedZ);
      if (predictedMagnitude > 0.0001f) {
        predictedX /= predictedMagnitude;
        predictedY /= predictedMagnitude;
        predictedZ /= predictedMagnitude;
      }

      const float accelMagnitude = sqrtf(ax * ax + ay * ay + az * az);
      if (accelMagnitude > 0.25f) {
        const float measuredX = ax / accelMagnitude;
        const float measuredY = ay / accelMagnitude;
        const float measuredZ = az / accelMagnitude;
        const float reliability = constrain(
          1.0f - fabsf(accelMagnitude - 1.0f) / 0.30f, 0.0f, 1.0f);
        const float correction =
          (1.0f - expf(-dt / FUSION_TIME_CONSTANT)) * reliability;
        gravityX = predictedX + (measuredX - predictedX) * correction;
        gravityY = predictedY + (measuredY - predictedY) * correction;
        gravityZ = predictedZ + (measuredZ - predictedZ) * correction;
        const float gravityMagnitude =
          sqrtf(gravityX * gravityX + gravityY * gravityY +
                gravityZ * gravityZ);
        gravityX /= gravityMagnitude;
        gravityY /= gravityMagnitude;
        gravityZ /= gravityMagnitude;
      } else {
        gravityX = predictedX;
        gravityY = predictedY;
        gravityZ = predictedZ;
      }

      // Preserve short linear-acceleration impulses as well as fused tilt.
      float effectiveX = gravityX + (ax - gravityX) * LINEAR_ACCELERATION_GAIN;
      float effectiveY = gravityY + (ay - gravityY) * LINEAR_ACCELERATION_GAIN;
      if (fabsf(effectiveX) < DEADZONE_G) effectiveX = 0;
      if (fabsf(effectiveY) < DEADZONE_G) effectiveY = 0;

      // Exact-board mapping: screen X <- sensor Y, screen Y <- sensor X.
      publishTilt(effectiveY, effectiveX);
    }
    vTaskDelay(pdMS_TO_TICKS(4));
  }
}

void solvePhysics(float dt) {
  float tiltX, tiltY;
  portENTER_CRITICAL(&gravityMux);
  tiltX = gx;
  tiltY = gy;
  portEXIT_CRITICAL(&gravityMux);

  const float accelerationX = tiltX * ACCELERATION_PER_G;
  const float accelerationY = tiltY * ACCELERATION_PER_G;
  const float drag = expf(-ROLLING_DRAG * dt);
  for (Ball &b : balls) {
    b.vx = (b.vx + accelerationX * dt) * drag;
    b.vy = (b.vy + accelerationY * dt) * drag;
    const float speed2 = b.vx * b.vx + b.vy * b.vy;
    if (speed2 > MAX_SPEED * MAX_SPEED) {
      const float speedScale = MAX_SPEED / sqrtf(speed2);
      b.vx *= speedScale;
      b.vy *= speedScale;
    }
    b.x += b.vx * dt;
    b.y += b.vy * dt;

    const float dx = b.x - W * 0.5f, dy = b.y - H * 0.5f;
    const float limit = min(W, H) * 0.5f - b.r - 5.0f;
    const float distance2 = dx * dx + dy * dy;
    if (distance2 > limit * limit) {
      const float distance = sqrtf(distance2);
      const float nx = dx / distance, ny = dy / distance;
      b.x = W * 0.5f + nx * limit;
      b.y = H * 0.5f + ny * limit;
      const float outwardSpeed = b.vx * nx + b.vy * ny;
      if (outwardSpeed > 0) {
        b.vx -= (1.0f + WALL_RESTITUTION) * outwardSpeed * nx;
        b.vy -= (1.0f + WALL_RESTITUTION) * outwardSpeed * ny;
      }
    }
  }

  // A couple of inexpensive solver passes keep the equal-mass spheres
  // separated even when gravity presses them together against the rim.
  for (int pass = 0; pass < 2; ++pass) {
    for (int i = 0; i < BALL_COUNT; ++i) {
      for (int j = i + 1; j < BALL_COUNT; ++j) {
        Ball &a = balls[i];
        Ball &b = balls[j];
        float dx = b.x - a.x;
        float dy = b.y - a.y;
        const float minimumDistance = a.r + b.r;
        const float distance2 = dx * dx + dy * dy;
        if (distance2 >= minimumDistance * minimumDistance) continue;

        float nx;
        float ny;
        float distance;
        if (distance2 > 0.0001f) {
          distance = sqrtf(distance2);
          nx = dx / distance;
          ny = dy / distance;
        } else {
          // Deterministic fallback for coincident centers.
          distance = 0;
          nx = 1;
          ny = 0;
        }

        const float correction = (minimumDistance - distance) * 0.5f;
        a.x -= nx * correction;
        a.y -= ny * correction;
        b.x += nx * correction;
        b.y += ny * correction;

        const float relativeNormalSpeed =
          (b.vx - a.vx) * nx + (b.vy - a.vy) * ny;
        if (relativeNormalSpeed < 0) {
          const float impulse =
            -(1.0f + BALL_RESTITUTION) * relativeNormalSpeed * 0.5f;
          a.vx -= impulse * nx;
          a.vy -= impulse * ny;
          b.vx += impulse * nx;
          b.vy += impulse * ny;
        }
      }
    }

    // Collision correction can push a sphere just outside the round display.
    for (Ball &b : balls) {
      const float dx = b.x - W * 0.5f;
      const float dy = b.y - H * 0.5f;
      const float limit = min(W, H) * 0.5f - b.r - 5.0f;
      const float distance2 = dx * dx + dy * dy;
      if (distance2 <= limit * limit) continue;
      const float distance = sqrtf(distance2);
      const float nx = dx / distance;
      const float ny = dy / distance;
      b.x = W * 0.5f + nx * limit;
      b.y = H * 0.5f + ny * limit;
      const float outwardSpeed = b.vx * nx + b.vy * ny;
      if (outwardSpeed > 0) {
        b.vx -= (1.0f + WALL_RESTITUTION) * outwardSpeed * nx;
        b.vy -= (1.0f + WALL_RESTITUTION) * outwardSpeed * ny;
      }
    }
  }
}

void drawBall(const Ball &ball) {
  if (!ball.sprite) return;
  const int radius = ball.spriteSize / 2;
  const int left = int(ball.x) - radius, top = int(ball.y) - radius;
  for (int sy = 0; sy < ball.spriteSize; ++sy) {
    const int y = top + sy;
    if (y < 0 || y >= H) continue;
    for (int sx = 0; sx < ball.spriteSize; ++sx) {
      const int x = left + sx;
      if (x < 0 || x >= W) continue;
      const uint16_t pixel = ball.sprite[sy * ball.spriteSize + sx];
      if (pixel) frame[y * W + x] = pixel;
    }
  }
}

uint8_t tinyGlyphRow(char c, int row) {
  static const uint8_t digits[10][5] = {
    {0b111, 0b101, 0b101, 0b101, 0b111},
    {0b010, 0b110, 0b010, 0b010, 0b111},
    {0b111, 0b001, 0b111, 0b100, 0b111},
    {0b111, 0b001, 0b111, 0b001, 0b111},
    {0b101, 0b101, 0b111, 0b001, 0b001},
    {0b111, 0b100, 0b111, 0b001, 0b111},
    {0b111, 0b100, 0b111, 0b101, 0b111},
    {0b111, 0b001, 0b010, 0b010, 0b010},
    {0b111, 0b101, 0b111, 0b101, 0b111},
    {0b111, 0b101, 0b111, 0b001, 0b111}
  };
  if (c >= '0' && c <= '9') return digits[c - '0'][row];
  if (c == 'F') {
    static const uint8_t glyph[5] = {0b111, 0b100, 0b110, 0b100, 0b100};
    return glyph[row];
  }
  if (c == 'P') {
    static const uint8_t glyph[5] = {0b110, 0b101, 0b110, 0b100, 0b100};
    return glyph[row];
  }
  if (c == 'S') {
    static const uint8_t glyph[5] = {0b111, 0b100, 0b111, 0b001, 0b111};
    return glyph[row];
  }
  if (c == '.') return row == 4 ? 0b010 : 0;
  return 0;
}

void drawFpsOverlay() {
  const int roundedFps = constrain(int(displayedFps + 0.5f), 0, 999);
  char label[12];
  snprintf(label, sizeof(label), "FPS %03d", roundedFps);
  constexpr int scale = 3;
  constexpr int glyphAdvance = 4 * scale;
  const int length = strlen(label);
  const int width = length * glyphAdvance - scale;
  const int startX = (W - width) / 2;
  constexpr int startY = 10;
  const uint16_t color = rgb565(82, 90, 108);

  for (int index = 0; index < length; ++index) {
    for (int row = 0; row < 5; ++row) {
      const uint8_t bits = tinyGlyphRow(label[index], row);
      for (int column = 0; column < 3; ++column) {
        if ((bits & (1 << (2 - column))) == 0) continue;
        const int x = startX + index * glyphAdvance + column * scale;
        const int y = startY + row * scale;
        for (int py = 0; py < scale; ++py) {
          for (int px = 0; px < scale; ++px) {
            frame[(y + py) * W + x + px] = color;
          }
        }
      }
    }
  }
}

void render() {
  std::fill_n(frame, W * H, rgb565(6, 8, 16));
  // Painter's order gives natural-looking overlaps.
  for (const Ball &b : balls) drawBall(b);
  drawFpsOverlay();

  // Pixels and sprites are stored in the panel's byte order, allowing the
  // QSPI driver to send the PSRAM framebuffer as one direct bulk transfer.
  display->draw16bitBeRGBBitmap(0, 0, frame, W, H);
}
} // namespace

void setup() {
  Serial.begin(115200);
  delay(250);
  Serial.println("Ball Bearings demo starting");
  Wire.begin(IIC_SDA, IIC_SCL);
  pinMode(CALIBRATION_BUTTON, INPUT_PULLUP);
  display->begin(80000000);
  display->setBrightness(220);
  frame = static_cast<uint16_t *>(ps_malloc(W * H * sizeof(uint16_t)));
  if (!frame) {
    Serial.println("ERROR: framebuffer allocation failed"); while (true) delay(1000);
  }
  if (!imu.begin(Wire, QMI8658_L_SLAVE_ADDRESS, IIC_SDA, IIC_SCL)) {
    Serial.println("ERROR: QMI8658 not found"); while (true) delay(1000);
  }
  imu.configAccelerometer(SensorQMI8658::ACC_RANGE_4G,
                          SensorQMI8658::ACC_ODR_500Hz,
                          SensorQMI8658::LPF_MODE_0);
  imu.configGyroscope(SensorQMI8658::GYR_RANGE_512DPS,
                      SensorQMI8658::GYR_ODR_448_4Hz,
                      SensorQMI8658::LPF_MODE_0);
  imu.enableAccelerometer();
  imu.enableGyroscope();
  resetBalls();
  for (Ball &ball : balls) buildSphereSprite(ball);
  BaseType_t taskCreated = xTaskCreatePinnedToCore(
    sensorTask, "imu", 4096, nullptr, 3, nullptr, 0);
  if (taskCreated != pdPASS) {
    Serial.println("ERROR: IMU task creation failed"); while (true) delay(1000);
  }
  Serial.println("READY: tilt to move; press BOOT to recalibrate");
}

void loop() {
  if (recenterRequested) {
    recenterBalls();
    recenterRequested = false;
  }
  static uint32_t previous = micros();
  static float accumulator = 0;
  uint32_t now = micros();
  accumulator += min((now - previous) / 1000000.0f, 0.05f);
  previous = now;
  while (accumulator >= FIXED_DT) { solvePhysics(FIXED_DT); accumulator -= FIXED_DT; }
  render();

  static uint32_t frames = 0, fpsWindowStart = millis();
  ++frames;
  const uint32_t fpsNow = millis();
  if (fpsNow - fpsWindowStart >= 250) {
    displayedFps = frames * 1000.0f / (fpsNow - fpsWindowStart);
    frames = 0;
    fpsWindowStart = fpsNow;
  }
}
