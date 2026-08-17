# Waveshare AMOLED App Launcher

A lightweight touch launcher and app scaffold for the Waveshare
ESP32-S3-Touch-AMOLED-1.75C (SKU 33691). It keeps the original ball-bearing
demo available while providing a clean place to build additional apps.

The launcher currently contains:

- **Balls** — the 70-bearing tilt-physics demo.
- **FluidBox** — a 700-particle 3D fluid adapted from
  [v4c38/esp32-fluidbox](https://github.com/v4c38/esp32-fluidbox).
- **Pocket Pint** — a procedural amber drink with gravity-leveled foam,
  carbonation, shake response, and a tilt-to-drink illusion.

Tap an app card to open it. Tap the faint **< Home** control at the top of an
app, or short-press BOOT, to return to the launcher. Hold BOOT for at least one
second while the device is flat and still to recalibrate the IMU.

## Ball-bearing app

The QMI8658 accelerometer and gyroscope are fused into a responsive 3D gravity
vector. Seventy simulated steel ball bearings collide with one another and the
circular screen edge, rendered into a 466×466 RGB565 framebuffer with cached
diffuse, specular, and horizon-reflection shading. The current firmware runs at
about 25 FPS and includes a faint on-screen FPS readout for live diagnostics.

## Install from a browser

The latest `main` build is published as an ESP Web Tools installer at
<https://cwhalen7.github.io/waveshare-amoled-ball-bearings/>. Use desktop
Chrome or Edge and a USB-C data cable. The installer writes a verified merged
launcher image at offset `0x0` without requesting a full-chip erase.

On first boot, keep the board level for calibration. The IMU and CST9217 touch
controller share a single serialized I2C service on core 0 while app logic and
display rendering remain on core 1.

## Build the launcher

Requirements: Arduino CLI and the `esp32:esp32` core version 3.3.10.

```sh
arduino-cli compile \
  --fqbn 'esp32:esp32:esp32s3:FlashSize=32M,PartitionScheme=app5M_fat24M_32MB,PSRAM=opi,CDCOnBoot=cdc' \
  --libraries libraries --build-path build/launcher-cache \
  --output-dir build/launcher firmware/app_launcher
```

## Upload

```sh
arduino-cli upload \
  --fqbn 'esp32:esp32:esp32s3:FlashSize=32M,PartitionScheme=app5M_fat24M_32MB,PSRAM=opi,CDCOnBoot=cdc' \
  --port /dev/cu.usbmodem101 --input-dir build/launcher firmware/app_launcher
```

## Create the next app

`firmware/app_launcher/starter_app.h` and `starter_app.cpp` remain an
unregistered reusable app template. An app implements `begin`, `update`,
`render`, and `onTouch` from
`app_framework.h`; shared framebuffer, fused tilt, FPS, and calibration state
arrive through `AppContext`. The instances registered in the `apps` array in
`app_launcher.ino` appear on the launcher.

The FluidBox port preserves the upstream Clavet double-density solver, 3D
rotating-frame forces, perspective, depth dimming, speed-based colour, and
particle highlights. Its enclosure is cylindrical to match this device's round
466×466 display. See `firmware/app_launcher/FLUIDBOX_NOTICE.md` for attribution.

Pocket Pint uses the fused motion vector to keep the drink surface level in any
screen orientation. Hold the device upright to arm it, then tilt the top toward
you to drain the glass. Shake for extra foam; tap the empty glass to refill.

The original standalone build remains in `firmware/ball_bearings` as a recovery
target. Waveshare also publishes factory recovery images in its official board
repository.

## License

Application code is MIT licensed. The trimmed Arduino GFX and SensorLib sources
under `libraries/` retain their respective upstream licenses.
