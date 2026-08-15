#include <Arduino.h>
#include <algorithm>
#include <Wire.h>
#include "Arduino_GFX_Library.h"
#include "SensorQMI8658.hpp"
#include "pin_config.h"

namespace {
constexpr int W = LCD_WIDTH;
constexpr int H = LCD_HEIGHT;
constexpr int BALL_COUNT = 12;
constexpr float FIXED_DT = 1.0f / 60.0f;
constexpr float GRAVITY = 1180.0f;
constexpr float RESTITUTION = 0.76f;
constexpr float DRAG = 0.998f;
constexpr float MAX_SPEED = 1050.0f;
constexpr int CALIBRATION_BUTTON = 0;
constexpr int CALIBRATION_SAMPLES = 100;
constexpr float SENSOR_FILTER = 0.18f;

struct Ball {
  float x, y, vx, vy, r;
  uint16_t base;
  uint16_t *sprite;
  uint16_t spriteSize;
};
Ball balls[BALL_COUNT];
SensorQMI8658 imu;
IMUdata accel;
uint16_t *frame = nullptr;
uint16_t *transferBuffer = nullptr;
float gx = 0, gy = 0;
int previousX[BALL_COUNT], previousY[BALL_COUNT];
portMUX_TYPE gravityMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool calibrationRequested = true;
volatile bool calibrationComplete = false;

Arduino_DataBus *bus = new Arduino_ESP32QSPI(
  LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);
Arduino_CO5300 *display = new Arduino_CO5300(
  bus, LCD_RESET, 0, W, H, 6, 0, 0, 0);

uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

void unpack(uint16_t c, int &r, int &g, int &b) {
  r = ((c >> 11) & 31) * 255 / 31;
  g = ((c >> 5) & 63) * 255 / 63;
  b = (c & 31) * 255 / 31;
}

void resetBalls() {
  const uint16_t palette[] = {
    rgb565(255, 65, 95), rgb565(40, 205, 255), rgb565(255, 184, 38),
    rgb565(134, 82, 255), rgb565(61, 235, 146), rgb565(255, 84, 214)
  };
  for (int i = 0; i < BALL_COUNT; ++i) {
    Ball &b = balls[i];
    b.r = 24 + (i * 7 % 17);
    const int ringCount = i < 4 ? 4 : 8;
    const int ringIndex = i < 4 ? i : i - 4;
    const float angle = (2.0f * PI * ringIndex / ringCount) + (i < 4 ? 0.25f : 0.0f);
    const float ringRadius = i < 4 ? 62.0f : 142.0f;
    b.x = W * 0.5f + cosf(angle) * ringRadius;
    b.y = H * 0.5f + sinf(angle) * ringRadius;
    b.vx = (i % 2 ? 1 : -1) * (35 + i * 7);
    b.vy = ((i + 1) % 2 ? 1 : -1) * (25 + i * 5);
    b.base = palette[i % 6];
    b.sprite = nullptr;
    b.spriteSize = 0;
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
    float diffuse = max(0.0f, -0.42f * nx - 0.55f * ny + 0.72f * z);
    float hx = nx + 0.40f, hy = ny + 0.55f, hz = z - 0.72f;
    float spec = powf(max(0.0f, 1.0f - (hx*hx + hy*hy + hz*hz) * 1.8f), 5.0f);
    float light = (0.28f + 0.72f * z) * (0.42f + 0.58f * diffuse);
    pixel = rgb565(constrain(int(br * light + 255 * spec), 0, 255),
                   constrain(int(bg * light + 255 * spec), 0, 255),
                   constrain(int(bb * light + 255 * spec), 0, 255));
    // Zero is the transparent marker, so preserve extremely dark edge pixels.
    if (pixel == 0) pixel = 1;
  }
}

void publishGravity(float nextX, float nextY) {
  portENTER_CRITICAL(&gravityMux);
  gx = nextX;
  gy = nextY;
  portEXIT_CRITICAL(&gravityMux);
}

void calibrateImu(float &biasX, float &biasY) {
  Serial.println("CALIBRATING: keep the device level");
  calibrationComplete = false;
  publishGravity(0, 0);
  float sumX = 0, sumY = 0;
  int samples = 0;
  while (samples < CALIBRATION_SAMPLES) {
    if (imu.getDataReady() && imu.getAccelerometer(accel.x, accel.y, accel.z)) {
      sumX += accel.x;
      sumY += accel.y;
      ++samples;
    }
    vTaskDelay(pdMS_TO_TICKS(4));
  }
  biasX = sumX / samples;
  biasY = sumY / samples;
  calibrationRequested = false;
  calibrationComplete = true;
  Serial.printf("CALIBRATED: bias x=%.4f y=%.4f\n", biasX, biasY);
}

void sensorTask(void *) {
  float biasX = 0, biasY = 0, filteredX = 0, filteredY = 0;
  bool buttonWasDown = false;
  for (;;) {
    const bool buttonDown = digitalRead(CALIBRATION_BUTTON) == LOW;
    if (buttonDown && !buttonWasDown) calibrationRequested = true;
    buttonWasDown = buttonDown;

    if (calibrationRequested) calibrateImu(biasX, biasY);
    if (imu.getDataReady() && imu.getAccelerometer(accel.x, accel.y, accel.z)) {
      float ax = accel.x - biasX, ay = accel.y - biasY;
      if (fabsf(ax) < 0.018f) ax = 0;
      if (fabsf(ay) < 0.018f) ay = 0;
      const float targetX = constrain(ay, -1.25f, 1.25f) * GRAVITY;
      const float targetY = constrain(-ax, -1.25f, 1.25f) * GRAVITY;
      filteredX += (targetX - filteredX) * SENSOR_FILTER;
      filteredY += (targetY - filteredY) * SENSOR_FILTER;
      publishGravity(filteredX, filteredY);
    }
    vTaskDelay(pdMS_TO_TICKS(4));
  }
}

void solvePhysics(float dt) {
  float gravityX, gravityY;
  portENTER_CRITICAL(&gravityMux);
  gravityX = gx;
  gravityY = gy;
  portEXIT_CRITICAL(&gravityMux);

  for (Ball &b : balls) {
    b.vx = constrain((b.vx + gravityX * dt) * DRAG, -MAX_SPEED, MAX_SPEED);
    b.vy = constrain((b.vy + gravityY * dt) * DRAG, -MAX_SPEED, MAX_SPEED);
    b.x += b.vx * dt;
    b.y += b.vy * dt;
    const float dx = b.x - W * 0.5f, dy = b.y - H * 0.5f;
    const float limit = min(W, H) * 0.5f - b.r - 3.0f;
    const float d2 = dx * dx + dy * dy;
    if (d2 > limit * limit) {
      const float d = sqrtf(d2), nx = dx / d, ny = dy / d;
      b.x = W * 0.5f + nx * limit;
      b.y = H * 0.5f + ny * limit;
      const float outward = b.vx * nx + b.vy * ny;
      if (outward > 0) {
        b.vx -= (1.0f + RESTITUTION) * outward * nx;
        b.vy -= (1.0f + RESTITUTION) * outward * ny;
      }
    }
  }

  for (int i = 0; i < BALL_COUNT; ++i) for (int j = i + 1; j < BALL_COUNT; ++j) {
    Ball &a = balls[i], &b = balls[j];
    float dx = b.x - a.x, dy = b.y - a.y;
    float minD = a.r + b.r, d2 = dx * dx + dy * dy;
    if (d2 >= minD * minD || d2 < 0.001f) continue;
    float d = sqrtf(d2), nx = dx / d, ny = dy / d;
    float overlap = minD - d;
    a.x -= nx * overlap * 0.5f; a.y -= ny * overlap * 0.5f;
    b.x += nx * overlap * 0.5f; b.y += ny * overlap * 0.5f;
    float rel = (b.vx - a.vx) * nx + (b.vy - a.vy) * ny;
    if (rel < 0) {
      float impulse = -(1.0f + RESTITUTION) * rel * 0.5f;
      a.vx -= impulse * nx; a.vy -= impulse * ny;
      b.vx += impulse * nx; b.vy += impulse * ny;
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

void render() {
  std::fill_n(frame, W * H, rgb565(6, 8, 16));
  // Painter's order gives natural-looking overlaps.
  for (const Ball &b : balls) drawBall(b);

  static bool firstFrame = true;
  if (firstFrame) {
    display->draw16bitRGBBitmap(0, 0, frame, W, H);
    firstFrame = false;
  } else {
    // Send only each ball's swept rectangle. The framebuffer already contains
    // the final composited scene, so overlaps remain visually correct.
    for (int i = 0; i < BALL_COUNT; ++i) {
      const Ball &b = balls[i];
      const int radius = b.spriteSize / 2 + 2;
      const int currentX = int(b.x), currentY = int(b.y);
      const int x0 = max(0, min(previousX[i], currentX) - radius);
      const int y0 = max(0, min(previousY[i], currentY) - radius);
      const int x1 = min(W - 1, max(previousX[i], currentX) + radius);
      const int y1 = min(H - 1, max(previousY[i], currentY) + radius);
      const int width = x1 - x0 + 1, height = y1 - y0 + 1;
      for (int row = 0; row < height; ++row) {
        memcpy(transferBuffer + row * width, frame + (y0 + row) * W + x0,
               width * sizeof(uint16_t));
      }
      display->draw16bitRGBBitmap(x0, y0, transferBuffer, width, height);
    }
  }
  for (int i = 0; i < BALL_COUNT; ++i) {
    previousX[i] = int(balls[i].x);
    previousY[i] = int(balls[i].y);
  }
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
  transferBuffer = static_cast<uint16_t *>(ps_malloc(W * H * sizeof(uint16_t)));
  if (!frame || !transferBuffer) {
    Serial.println("ERROR: framebuffer allocation failed"); while (true) delay(1000);
  }
  if (!imu.begin(Wire, QMI8658_L_SLAVE_ADDRESS, IIC_SDA, IIC_SCL)) {
    Serial.println("ERROR: QMI8658 not found"); while (true) delay(1000);
  }
  imu.configAccelerometer(SensorQMI8658::ACC_RANGE_4G,
                          SensorQMI8658::ACC_ODR_500Hz,
                          SensorQMI8658::LPF_MODE_0);
  imu.enableAccelerometer();
  resetBalls();
  for (Ball &ball : balls) buildSphereSprite(ball);
  for (int i = 0; i < BALL_COUNT; ++i) {
    previousX[i] = int(balls[i].x);
    previousY[i] = int(balls[i].y);
  }
  BaseType_t taskCreated = xTaskCreatePinnedToCore(
    sensorTask, "imu", 4096, nullptr, 3, nullptr, 0);
  if (taskCreated != pdPASS) {
    Serial.println("ERROR: IMU task creation failed"); while (true) delay(1000);
  }
  Serial.println("READY: tilt to move; press BOOT to recalibrate");
}

void loop() {
  static uint32_t previous = micros();
  static float accumulator = 0;
  uint32_t now = micros();
  accumulator += min((now - previous) / 1000000.0f, 0.05f);
  previous = now;
  while (accumulator >= FIXED_DT) { solvePhysics(FIXED_DT); accumulator -= FIXED_DT; }
  render();

  static uint32_t frames = 0, reportAt = millis();
  ++frames;
  if (millis() - reportAt >= 2000) {
    Serial.printf("FPS: %.1f\n", frames * 1000.0f / (millis() - reportAt));
    frames = 0;
    reportAt = millis();
  }
}
