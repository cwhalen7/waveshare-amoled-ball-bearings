# FluidBox attribution

`fluidbox_app.cpp` and `fluidbox_app.h` are an adaptation of
[v4c38/esp32-fluidbox](https://github.com/v4c38/esp32-fluidbox), revision
`21d7516d143da25bab9176257131d01a66a2573d`.

The port retains the upstream project's Clavet double-density relaxation,
uniform-grid neighbour search, rotating-frame forces, perspective projection,
depth dimming, speed colour ramp, and particle highlights. It replaces the
368×448 rounded-rectangle enclosure and ESP-IDF band-DMA display path with a
466×466 cylindrical enclosure and the launcher framebuffer used by the
Waveshare ESP32-S3-Touch-AMOLED-1.75C.

Upstream license:

> MIT License
>
> Copyright (c) 2026 V4C38
>
> Permission is hereby granted, free of charge, to any person obtaining a copy
> of this software and associated documentation files (the "Software"), to deal
> in the Software without restriction, including without limitation the rights
> to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
> copies of the Software, and to permit persons to whom the Software is
> furnished to do so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in
> all copies or substantial portions of the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
> IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
> FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
> AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
> LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
> OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
> SOFTWARE.
