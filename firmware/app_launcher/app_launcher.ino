#include <Arduino.h>
#include <Wire.h>
#include <algorithm>

#include "Arduino_GFX_Library.h"
#include "SensorQMI8658.hpp"
#include "pin_config.h"

#include "app_framework.h"
#include "ball_bearings_app.h"
#include "beer_app.h"
#include "framebuffer_graphics.h"
#include "fluidbox_app.h"
#include "touch_cst9217.h"

using namespace FramebufferGraphics;

namespace {
constexpr int kWidth = LCD_WIDTH;
constexpr int kHeight = LCD_HEIGHT;
constexpr int kButtonPin = 0;
constexpr int kCalibrationSamples = 200;
constexpr int kCalibrationRetries = 5;
constexpr uint32_t kCalibrationAttemptTimeoutMs = 4000;
constexpr float kStandardGravity = 9.80665f;
constexpr float kCalibrationStabilityG = 0.1f / kStandardGravity;
constexpr float kCalibrationStabilityDps = 2.0f;
constexpr float kDeadzoneG = 0.0015f;
constexpr float kFusionTimeConstant = 0.12f;
constexpr float kLinearAccelerationGain = 0.90f;

struct ImuBias {
  float ax;
  float ay;
  float az;
  float gx;
  float gy;
  float gz;
};

Arduino_DataBus *displayBus = new Arduino_ESP32QSPI(
    LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);
Arduino_CO5300 *display = new Arduino_CO5300(
    displayBus, LCD_RESET, 0, kWidth, kHeight, 6, 0, 0, 0);

SensorQMI8658 imu;
IMUdata acceleration;
IMUdata rotationRate;
Cst9217Touch touch;
SemaphoreHandle_t i2cMutex = nullptr;
uint16_t *frame = nullptr;

BallBearingsApp ballBearingsApp;
FluidBoxApp fluidBoxApp;
BeerApp beerApp;
App *apps[] = {&ballBearingsApp, &fluidBoxApp, &beerApp};
constexpr int kAppCount = sizeof(apps) / sizeof(apps[0]);
constexpr int kHomeCardX[kAppCount] = {145, 321, 233};
constexpr int kHomeCardY[kAppCount] = {181, 181, 327};
constexpr int kHomeCardRadius = 67;
App *activeApp = nullptr;

portMUX_TYPE tiltMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE touchMux = portMUX_INITIALIZER_UNLOCKED;
float sharedTiltX = 0;
float sharedTiltY = 0;
float sharedTiltZ = 1;
float sharedAngularVelocityX = 0;
float sharedAngularVelocityY = 0;
float sharedAngularVelocityZ = 0;
float sharedAngularAccelerationX = 0;
float sharedAngularAccelerationY = 0;
float sharedAngularAccelerationZ = 0;
TouchPoint sharedTouchPoint = {};
volatile bool sharedTouchPending = false;
volatile bool calibrationRequested = true;
volatile bool calibrationRunning = false;
volatile bool calibrationOkay = false;
volatile uint32_t calibrationVersion = 0;

AppContext context = {
    nullptr, kWidth, kHeight,
    0, 0, 1,
    0, 0, 0,
    0, 0, 0,
    0, 0};
bool homeDirty = true;
uint32_t previousFrameMicros = 0;
uint32_t frameCount = 0;
uint32_t fpsWindowStart = 0;

void publishMotion(float x, float y, float z,
                   float angularVelocityX, float angularVelocityY,
                   float angularVelocityZ,
                   float angularAccelerationX, float angularAccelerationY,
                   float angularAccelerationZ) {
  portENTER_CRITICAL(&tiltMux);
  sharedTiltX = x;
  sharedTiltY = y;
  sharedTiltZ = z;
  sharedAngularVelocityX = angularVelocityX;
  sharedAngularVelocityY = angularVelocityY;
  sharedAngularVelocityZ = angularVelocityZ;
  sharedAngularAccelerationX = angularAccelerationX;
  sharedAngularAccelerationY = angularAccelerationY;
  sharedAngularAccelerationZ = angularAccelerationZ;
  portEXIT_CRITICAL(&tiltMux);
}

void updateContextSensors() {
  portENTER_CRITICAL(&tiltMux);
  context.tiltX = sharedTiltX;
  context.tiltY = sharedTiltY;
  context.tiltZ = sharedTiltZ;
  context.angularVelocityX = sharedAngularVelocityX;
  context.angularVelocityY = sharedAngularVelocityY;
  context.angularVelocityZ = sharedAngularVelocityZ;
  context.angularAccelerationX = sharedAngularAccelerationX;
  context.angularAccelerationY = sharedAngularAccelerationY;
  context.angularAccelerationZ = sharedAngularAccelerationZ;
  portEXIT_CRITICAL(&tiltMux);
  context.calibrationVersion = calibrationVersion;
}

void serviceTouch() {
  if (!touch.hasPending()) return;
  TouchPoint point;
  const bool valid = touch.read(point);
  if (!valid) return;
  portENTER_CRITICAL(&touchMux);
  sharedTouchPoint = point;
  sharedTouchPending = true;
  portEXIT_CRITICAL(&touchMux);
}

bool consumeTouch(TouchPoint &point) {
  bool available;
  portENTER_CRITICAL(&touchMux);
  available = sharedTouchPending;
  if (available) {
    point = sharedTouchPoint;
    sharedTouchPending = false;
  }
  portEXIT_CRITICAL(&touchMux);
  return available;
}

bool readImuPair() {
  constexpr uint8_t kQmiAddress = QMI8658_L_SLAVE_ADDRESS;
  constexpr uint8_t kAccelXLowRegister = 0x35;
  constexpr float kAccelScale = 4.0f / 32768.0f;
  constexpr float kGyroScale = 512.0f / 32768.0f;
  static int consecutiveFailures = 0;
  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(12)) != pdTRUE) return false;

  // Acceleration and gyroscope registers are contiguous on QMI8658. Reading
  // one 12-byte snapshot is both atomic and half the I2C traffic of the two
  // SensorLib calls. More importantly on this board, it avoids a second-start
  // transaction boundary where the CST9217 can hold the shared bus.
  uint8_t raw[12] = {};
  Wire.beginTransmission(kQmiAddress);
  Wire.write(kAccelXLowRegister);
  bool okay = Wire.endTransmission(false) == 0;
  if (okay) {
    const size_t received = Wire.requestFrom(kQmiAddress, uint8_t(sizeof(raw)));
    okay = received == sizeof(raw) &&
           Wire.readBytes(raw, sizeof(raw)) == sizeof(raw);
  }
  if (okay) {
    auto signedWord = [&raw](int offset) {
      return int16_t(uint16_t(raw[offset]) |
                     (uint16_t(raw[offset + 1]) << 8));
    };
    acceleration.x = signedWord(0) * kAccelScale;
    acceleration.y = signedWord(2) * kAccelScale;
    acceleration.z = signedWord(4) * kAccelScale;
    rotationRate.x = signedWord(6) * kGyroScale;
    rotationRate.y = signedWord(8) * kGyroScale;
    rotationRate.z = signedWord(10) * kGyroScale;
  }
  if (okay) {
    consecutiveFailures = 0;
  } else if (++consecutiveFailures >= 20) {
    // CST9217 and QMI8658 share this bus. A short touch report around the
    // shared display/touch reset can occasionally leave the ESP32 I2C
    // controller in a failed transaction. Reinitializing the controller keeps
    // calibration and runtime sensing self-healing without resetting either
    // device or the display.
    Wire.end();
    delay(2);
    Wire.begin(IIC_SDA, IIC_SCL);
    Wire.setTimeOut(25);
    consecutiveFailures = 0;
    Serial.println("I2C: recovered shared touch/IMU bus");
  }
  xSemaphoreGive(i2cMutex);
  return okay;
}

void calibrateImu(ImuBias &bias) {
  Serial.println("CALIBRATING: keep the device level and still");
  calibrationRunning = true;
  calibrationOkay = false;
  publishMotion(0, 0, 1, 0, 0, 0, 0, 0, 0);

  for (int attempt = 1; attempt <= kCalibrationRetries; ++attempt) {
    float sumAx = 0;
    float sumAy = 0;
    float sumAz = 0;
    float sumGx = 0;
    float sumGy = 0;
    float sumGz = 0;
    float minAx = 10;
    float maxAx = -10;
    float minAy = 10;
    float maxAy = -10;
    float minGx = 10000;
    float maxGx = -10000;
    float minGy = 10000;
    float maxGy = -10000;
    float minGz = 10000;
    float maxGz = -10000;
    int samples = 0;
    const uint32_t attemptStarted = millis();

    while (samples < kCalibrationSamples &&
           millis() - attemptStarted < kCalibrationAttemptTimeoutMs) {
      if (readImuPair()) {
        sumAx += acceleration.x;
        sumAy += acceleration.y;
        sumAz += acceleration.z;
        sumGx += rotationRate.x;
        sumGy += rotationRate.y;
        sumGz += rotationRate.z;
        minAx = min(minAx, acceleration.x);
        maxAx = max(maxAx, acceleration.x);
        minAy = min(minAy, acceleration.y);
        maxAy = max(maxAy, acceleration.y);
        minGx = min(minGx, rotationRate.x);
        maxGx = max(maxGx, rotationRate.x);
        minGy = min(minGy, rotationRate.y);
        maxGy = max(maxGy, rotationRate.y);
        minGz = min(minGz, rotationRate.z);
        maxGz = max(maxGz, rotationRate.z);
        ++samples;
      }
      vTaskDelay(pdMS_TO_TICKS(5));
    }

    if (samples < kCalibrationSamples) {
      Serial.printf("CALIBRATION RETRY %d/%d: I2C sample timeout (%d/%d)\n",
                    attempt, kCalibrationRetries,
                    samples, kCalibrationSamples);
      continue;
    }

    const float accelerationRangeX = maxAx - minAx;
    const float accelerationRangeY = maxAy - minAy;
    const float gyroRange = max(maxGx - minGx,
                                max(maxGy - minGy, maxGz - minGz));
    if (accelerationRangeX <= kCalibrationStabilityG &&
        accelerationRangeY <= kCalibrationStabilityG &&
        gyroRange <= kCalibrationStabilityDps) {
      bias.ax = sumAx / samples;
      bias.ay = sumAy / samples;
      bias.az = sumAz / samples - 1.0f;
      bias.gx = sumGx / samples;
      bias.gy = sumGy / samples;
      bias.gz = sumGz / samples;
      calibrationRequested = false;
      calibrationOkay = true;
      calibrationRunning = false;
      ++calibrationVersion;
      Serial.printf(
          "CALIBRATED: accel=(%.4f,%.4f,%.4f) gyro=(%.3f,%.3f,%.3f)\n",
          bias.ax, bias.ay, bias.az, bias.gx, bias.gy, bias.gz);
      return;
    }
    Serial.printf(
        "CALIBRATION RETRY %d/%d: accel range=(%.4f,%.4f)g gyro=%.2fdps\n",
        attempt, kCalibrationRetries,
        accelerationRangeX, accelerationRangeY, gyroRange);
  }

  calibrationRequested = false;
  calibrationRunning = false;
  calibrationOkay = false;
  Serial.println("CALIBRATION FAILED: hold BOOT while flat and still");
}

void sensorTask(void *) {
  ImuBias bias = {};
  float gravityX = 0;
  float gravityY = 0;
  float gravityZ = 1;
  float previousOmegaX = 0;
  float previousOmegaY = 0;
  float previousOmegaZ = 0;
  uint32_t previousUpdate = micros();

  for (;;) {
    if (calibrationRequested) {
      calibrateImu(bias);
      // CST9217 and QMI8658 share Wire. Do not service or enable touch until
      // the initial high-rate IMU calibration has released the bus; a reset
      // report from the touch controller can otherwise interrupt a retry.
      touch.discardPending();
      touch.enableInterrupt();
      gravityX = 0;
      gravityY = 0;
      gravityZ = 1;
      previousOmegaX = 0;
      previousOmegaY = 0;
      previousOmegaZ = 0;
      previousUpdate = micros();
    }

    if (readImuPair()) {
      const uint32_t now = micros();
      const float elapsedSeconds =
          constrain((now - previousUpdate) / 1000000.0f, 0.001f, 0.03f);
      previousUpdate = now;

      const float ax = acceleration.x - bias.ax;
      const float ay = acceleration.y - bias.ay;
      const float az = acceleration.z - bias.az;
      const float wx = (rotationRate.x - bias.gx) * DEG_TO_RAD;
      const float wy = (rotationRate.y - bias.gy) * DEG_TO_RAD;
      const float wz = (rotationRate.z - bias.gz) * DEG_TO_RAD;

      float predictedX =
          gravityX + (-wy * gravityZ + wz * gravityY) * elapsedSeconds;
      float predictedY =
          gravityY + (-wz * gravityX + wx * gravityZ) * elapsedSeconds;
      float predictedZ =
          gravityZ + (-wx * gravityY + wy * gravityX) * elapsedSeconds;
      const float predictedMagnitude =
          sqrtf(predictedX * predictedX + predictedY * predictedY +
                predictedZ * predictedZ);
      if (predictedMagnitude > 0.0001f) {
        predictedX /= predictedMagnitude;
        predictedY /= predictedMagnitude;
        predictedZ /= predictedMagnitude;
      }

      const float accelerationMagnitude = sqrtf(ax * ax + ay * ay + az * az);
      if (accelerationMagnitude > 0.25f) {
        const float measuredX = ax / accelerationMagnitude;
        const float measuredY = ay / accelerationMagnitude;
        const float measuredZ = az / accelerationMagnitude;
        const float reliability = constrain(
            1.0f - fabsf(accelerationMagnitude - 1.0f) / 0.30f,
            0.0f, 1.0f);
        const float correction =
            (1.0f - expf(-elapsedSeconds / kFusionTimeConstant)) * reliability;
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

      float effectiveX =
          gravityX + (ax - gravityX) * kLinearAccelerationGain;
      float effectiveY =
          gravityY + (ay - gravityY) * kLinearAccelerationGain;
      float effectiveZ =
          gravityZ + (az - gravityZ) * kLinearAccelerationGain;
      if (fabsf(effectiveX) < kDeadzoneG) effectiveX = 0;
      if (fabsf(effectiveY) < kDeadzoneG) effectiveY = 0;
      if (fabsf(effectiveZ) < kDeadzoneG) effectiveZ = 0;

      // Map sensor axes onto display x/y and enclosure depth. The same x/y
      // mapping drives the proven ball app; z points into the device.
      const float omegaX = wy;
      const float omegaY = wx;
      const float omegaZ = wz;
      const float inverseDt = 1.0f / elapsedSeconds;
      const float alphaX = (omegaX - previousOmegaX) * inverseDt;
      const float alphaY = (omegaY - previousOmegaY) * inverseDt;
      const float alphaZ = (omegaZ - previousOmegaZ) * inverseDt;
      previousOmegaX = omegaX;
      previousOmegaY = omegaY;
      previousOmegaZ = omegaZ;
      publishMotion(effectiveY, effectiveX, effectiveZ,
                    omegaX, omegaY, omegaZ, alphaX, alphaY, alphaZ);
    }
    serviceTouch();
    vTaskDelay(pdMS_TO_TICKS(4));
  }
}

void drawBearingIcon(int centerX, int centerY, int radius) {
  fillCircle(frame, kWidth, kHeight, centerX, centerY, radius,
             rgb565(40, 48, 62));
  fillCircle(frame, kWidth, kHeight, centerX - 3, centerY - 4, radius - 7,
             rgb565(107, 119, 135));
  fillCircle(frame, kWidth, kHeight, centerX - 7, centerY - 9, radius - 14,
             rgb565(186, 196, 207));
  fillCircle(frame, kWidth, kHeight, centerX - 12, centerY - 14, radius / 4,
             rgb565(250, 252, 255));
}

void drawPintIcon(int centerX, int centerY) {
  const uint16_t glass = rgb565(214, 220, 210);
  const uint16_t amber = rgb565(222, 126, 12);
  const uint16_t brightAmber = rgb565(255, 179, 28);
  const uint16_t foam = rgb565(255, 239, 190);
  circle(frame, kWidth, kHeight, centerX + 27, centerY + 4, 19, glass);
  circle(frame, kWidth, kHeight, centerX + 27, centerY + 4, 13,
         rgb565(45, 29, 18));
  fillRect(frame, kWidth, kHeight, centerX - 24, centerY - 28,
           48, 57, glass);
  fillRect(frame, kWidth, kHeight, centerX - 19, centerY - 23,
           38, 47, amber);
  fillRect(frame, kWidth, kHeight, centerX - 14, centerY - 16,
           7, 35, brightAmber);
  fillCircle(frame, kWidth, kHeight, centerX - 13, centerY - 21, 9, foam);
  fillCircle(frame, kWidth, kHeight, centerX, centerY - 22, 11, foam);
  fillCircle(frame, kWidth, kHeight, centerX + 13, centerY - 20, 9, foam);
}

void renderHome() {
  clear(frame, kWidth, kHeight, rgb565(5, 9, 18));
  centeredText(frame, kWidth, kHeight, kWidth / 2,
               39, "APP LAUNCHER", 3, rgb565(224, 238, 246));
  char installedLabel[24];
  snprintf(installedLabel, sizeof(installedLabel), "%d APPS INSTALLED", kAppCount);
  centeredText(frame, kWidth, kHeight, kWidth / 2,
               70, installedLabel, 1, rgb565(88, 126, 145));

  fillCircle(frame, kWidth, kHeight, kHomeCardX[0], kHomeCardY[0],
             kHomeCardRadius, rgb565(14, 30, 47));
  circle(frame, kWidth, kHeight, kHomeCardX[0], kHomeCardY[0],
         kHomeCardRadius, rgb565(52, 110, 142));
  drawBearingIcon(kHomeCardX[0], 163, 30);
  centeredText(frame, kWidth, kHeight, kHomeCardX[0],
               205, apps[0]->name(), 2, rgb565(226, 238, 244));
  centeredText(frame, kWidth, kHeight, kHomeCardX[0],
               226, apps[0]->subtitle(), 1, rgb565(101, 160, 182));

  fillCircle(frame, kWidth, kHeight, kHomeCardX[1], kHomeCardY[1],
             kHomeCardRadius, rgb565(24, 24, 53));
  circle(frame, kWidth, kHeight, kHomeCardX[1], kHomeCardY[1],
         kHomeCardRadius, rgb565(116, 86, 194));
  fillCircle(frame, kWidth, kHeight, 304, 164, 12, rgb565(22, 91, 205));
  fillCircle(frame, kWidth, kHeight, 326, 151, 11, rgb565(51, 145, 241));
  fillCircle(frame, kWidth, kHeight, 340, 171, 13, rgb565(101, 191, 250));
  fillCircle(frame, kWidth, kHeight, 317, 184, 12, rgb565(39, 125, 231));
  fillCircle(frame, kWidth, kHeight, 301, 158, 4, rgb565(205, 235, 255));
  fillCircle(frame, kWidth, kHeight, 337, 166, 4, rgb565(225, 244, 255));
  centeredText(frame, kWidth, kHeight, kHomeCardX[1],
               205, apps[1]->name(), 2, rgb565(226, 238, 244));
  centeredText(frame, kWidth, kHeight, kHomeCardX[1],
               226, apps[1]->subtitle(), 1, rgb565(156, 124, 232));

  fillCircle(frame, kWidth, kHeight, kHomeCardX[2], kHomeCardY[2],
             kHomeCardRadius, rgb565(49, 30, 13));
  circle(frame, kWidth, kHeight, kHomeCardX[2], kHomeCardY[2],
         kHomeCardRadius, rgb565(192, 119, 31));
  drawPintIcon(kHomeCardX[2], 309);
  centeredText(frame, kWidth, kHeight, kHomeCardX[2],
               351, apps[2]->name(), 2, rgb565(255, 236, 198));
  centeredText(frame, kWidth, kHeight, kHomeCardX[2],
               372, apps[2]->subtitle(), 1, rgb565(211, 155, 70));

  const char *status = calibrationRunning
                           ? "CALIBRATING - KEEP FLAT"
                           : (calibrationOkay ? "TOUCH AN APP"
                                             : "KEEP FLAT - CALIBRATING");
  centeredText(frame, kWidth, kHeight, kWidth / 2,
               408, status, 1,
               calibrationOkay ? rgb565(93, 183, 158)
                                : rgb565(214, 165, 78));
  centeredText(frame, kWidth, kHeight, kWidth / 2,
               431, "HOLD BOOT TO RECALIBRATE", 1, rgb565(63, 84, 98));
}

void drawAppOverlay() {
  fillRect(frame, kWidth, kHeight, 181, 8, 104, 30, rgb565(12, 18, 30));
  fillCircle(frame, kWidth, kHeight, 181, 23, 15, rgb565(12, 18, 30));
  fillCircle(frame, kWidth, kHeight, 285, 23, 15, rgb565(12, 18, 30));
  centeredText(frame, kWidth, kHeight, kWidth / 2,
               15, "< HOME", 1, rgb565(101, 120, 136));

  char fpsLabel[12];
  snprintf(fpsLabel, sizeof(fpsLabel), "FPS %03d",
           constrain(int(context.fps + 0.5f), 0, 999));
  centeredText(frame, kWidth, kHeight, kWidth / 2,
               46, fpsLabel, 1, rgb565(61, 76, 92));
  if (calibrationRunning) {
    centeredText(frame, kWidth, kHeight, kWidth / 2,
                 61, "CALIBRATING", 1, rgb565(214, 165, 78));
  }
}

void showHome() {
  if (activeApp) {
    activeApp->end(context);
    activeApp = nullptr;
  }
  homeDirty = true;
}

void launch(App *app) {
  if (!app) return;
  activeApp = app;
  updateContextSensors();
  activeApp->begin(context);
  previousFrameMicros = micros();
  frameCount = 0;
  fpsWindowStart = millis();
}

void handleTouch(const TouchPoint &point) {
  static uint32_t lastTouch = 0;
  const uint32_t now = millis();
  if (now - lastTouch < 180) return;
  lastTouch = now;

  if (activeApp) {
    if (point.y <= 58 && point.x >= 145 && point.x <= 321) {
      showHome();
    } else {
      activeApp->onTouch(context, point);
    }
    return;
  }

  for (int index = 0; index < kAppCount; ++index) {
    const int dx = point.x - kHomeCardX[index];
    const int dy = point.y - kHomeCardY[index];
    if (dx * dx + dy * dy <= (kHomeCardRadius + 10) *
                                  (kHomeCardRadius + 10)) {
      launch(apps[index]);
      return;
    }
  }
}

void handleBootButton() {
  static bool previousDown = false;
  static uint32_t pressedAt = 0;
  const bool down = digitalRead(kButtonPin) == LOW;
  if (down && !previousDown) pressedAt = millis();
  if (!down && previousDown) {
    const uint32_t heldFor = millis() - pressedAt;
    if (heldFor >= 900) {
      calibrationRequested = true;
      homeDirty = true;
    } else if (activeApp) {
      showHome();
    }
  }
  previousDown = down;
}

void updateFps() {
  ++frameCount;
  const uint32_t now = millis();
  if (now - fpsWindowStart >= 250) {
    context.fps = frameCount * 1000.0f / (now - fpsWindowStart);
    frameCount = 0;
    fpsWindowStart = now;
  }
}
}  // namespace

void setup() {
  Serial.begin(115200);
  delay(250);
  Serial.println("App launcher starting");
  pinMode(kButtonPin, INPUT_PULLUP);

  i2cMutex = xSemaphoreCreateMutex();
  if (!i2cMutex) {
    Serial.println("ERROR: I2C mutex allocation failed");
    while (true) delay(1000);
  }
  Wire.begin(IIC_SDA, IIC_SCL);
  Wire.setTimeOut(25);
  const bool touchOnline =
      touch.begin(Wire, i2cMutex, TP_RST, TP_INT, kWidth, kHeight);

  display->begin(80000000);
  display->setBrightness(220);
  // LCD and touch share reset GPIO 2. Wait until the display driver's reset
  // pulse and the touch controller's boot interrupt are both finished before
  // calibration. The sensor task attaches the CST9217 ISR after calibration,
  // so neither reset activity nor a boot report can contend with IMU samples.
  delay(250);
  touch.discardPending();
  frame = static_cast<uint16_t *>(
      ps_malloc(kWidth * kHeight * sizeof(uint16_t)));
  if (!frame) {
    Serial.println("ERROR: framebuffer allocation failed");
    while (true) delay(1000);
  }
  context.frame = frame;

  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) != pdTRUE ||
      !imu.begin(Wire, QMI8658_L_SLAVE_ADDRESS, IIC_SDA, IIC_SCL)) {
    Serial.println("ERROR: QMI8658 not found");
    while (true) delay(1000);
  }
  xSemaphoreGive(i2cMutex);
  imu.configAccelerometer(SensorQMI8658::ACC_RANGE_4G,
                          SensorQMI8658::ACC_ODR_500Hz,
                          SensorQMI8658::LPF_MODE_0);
  imu.configGyroscope(SensorQMI8658::GYR_RANGE_512DPS,
                      SensorQMI8658::GYR_ODR_448_4Hz,
                      SensorQMI8658::LPF_MODE_0);
  imu.enableAccelerometer();
  imu.enableGyroscope();

  renderHome();
  display->draw16bitBeRGBBitmap(0, 0, frame, kWidth, kHeight);
  homeDirty = false;
  previousFrameMicros = micros();
  fpsWindowStart = millis();

  const BaseType_t taskCreated = xTaskCreatePinnedToCore(
      sensorTask, "imu", 4096, nullptr, 3, nullptr, 0);
  if (taskCreated != pdPASS) {
    Serial.println("ERROR: IMU task creation failed");
    while (true) delay(1000);
  }
  Serial.printf("READY: touch=%s; tap an app; tap HOME or press BOOT to return\n",
                touchOnline ? "CST9217" : "offline");
}

void loop() {
  handleBootButton();
  TouchPoint point;
  if (consumeTouch(point)) handleTouch(point);
  updateContextSensors();

  if (!activeApp) {
    static bool previousCalibrationRunning = false;
    if (previousCalibrationRunning != calibrationRunning) homeDirty = true;
    previousCalibrationRunning = calibrationRunning;
    if (homeDirty) {
      renderHome();
      display->draw16bitBeRGBBitmap(0, 0, frame, kWidth, kHeight);
      homeDirty = false;
    }
    delay(2);
    return;
  }

  const uint32_t now = micros();
  const float elapsedSeconds =
      min((now - previousFrameMicros) / 1000000.0f, 0.05f);
  previousFrameMicros = now;
  activeApp->update(context, elapsedSeconds);
  activeApp->render(context);
  drawAppOverlay();
  display->draw16bitBeRGBBitmap(0, 0, frame, kWidth, kHeight);
  updateFps();
}
