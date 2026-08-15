# AMOLED Ball Bearings

A tilt-controlled shiny ball-bearing physics demo for the Waveshare
ESP32-S3-Touch-AMOLED-1.75C (SKU 33691).

The QMI8658 accelerometer supplies the gravity vector. Twelve simulated balls
collide elastically with one another and the screen edges, rendered into a
466×466 RGB565 framebuffer with per-pixel diffuse and specular lighting.
Cached sphere sprites and dirty-rectangle display updates deliver about 28 FPS
on the current firmware build.

## Install from a browser

The latest `main` build is published as an ESP Web Tools installer at
<https://cwhalen7.github.io/waveshare-amoled-ball-bearings/>. Use desktop
Chrome or Edge and a USB-C data cable. The installer writes a verified merged
image at offset `0x0` without requesting a full-chip erase.

On first boot, keep the board level for calibration. Press the BOOT button at
any time to recalibrate. The IMU is sampled on core 0 while physics and display
rendering remain on core 1.

## Build

Requirements: Arduino CLI and the `esp32:esp32` core version 3.3.10.

```sh
arduino-cli compile \
  --fqbn 'esp32:esp32:esp32s3:FlashSize=32M,PartitionScheme=app5M_fat24M_32MB,PSRAM=opi,CDCOnBoot=cdc' \
  --libraries libraries --build-path build/cache \
  --output-dir build firmware/ball_bearings
```

## Upload

```sh
arduino-cli upload \
  --fqbn 'esp32:esp32:esp32s3:FlashSize=32M,PartitionScheme=app5M_fat24M_32MB,PSRAM=opi,CDCOnBoot=cdc' \
  --port /dev/cu.usbmodem101 --input-dir build firmware/ball_bearings
```

Waveshare publishes factory recovery images in its official board repository.

## License

Application code is MIT licensed. The trimmed Arduino GFX and SensorLib sources
under `libraries/` retain their respective upstream licenses.
