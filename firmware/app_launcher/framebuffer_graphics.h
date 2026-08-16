#pragma once

#include <Arduino.h>
#include <algorithm>
#include <ctype.h>

namespace FramebufferGraphics {

inline uint16_t rgb565(uint8_t red, uint8_t green, uint8_t blue) {
  const uint16_t native =
      ((red & 0xF8) << 8) | ((green & 0xFC) << 3) | (blue >> 3);
  return __builtin_bswap16(native);
}

inline void clear(uint16_t *frame, int width, int height, uint16_t color) {
  std::fill_n(frame, width * height, color);
}

inline void pixel(uint16_t *frame, int width, int height,
                  int x, int y, uint16_t color) {
  if (x >= 0 && x < width && y >= 0 && y < height) {
    frame[y * width + x] = color;
  }
}

inline void fillRect(uint16_t *frame, int width, int height,
                     int x, int y, int rectangleWidth, int rectangleHeight,
                     uint16_t color) {
  const int left = max(0, x);
  const int right = min(width, x + rectangleWidth);
  const int top = max(0, y);
  const int bottom = min(height, y + rectangleHeight);
  for (int row = top; row < bottom; ++row) {
    std::fill(frame + row * width + left,
              frame + row * width + right, color);
  }
}

inline void line(uint16_t *frame, int width, int height,
                 int x0, int y0, int x1, int y1, uint16_t color) {
  const int deltaX = abs(x1 - x0);
  const int stepX = x0 < x1 ? 1 : -1;
  const int deltaY = -abs(y1 - y0);
  const int stepY = y0 < y1 ? 1 : -1;
  int error = deltaX + deltaY;
  while (true) {
    pixel(frame, width, height, x0, y0, color);
    if (x0 == x1 && y0 == y1) break;
    const int twiceError = error * 2;
    if (twiceError >= deltaY) {
      error += deltaY;
      x0 += stepX;
    }
    if (twiceError <= deltaX) {
      error += deltaX;
      y0 += stepY;
    }
  }
}

inline void fillCircle(uint16_t *frame, int width, int height,
                       int centerX, int centerY, int radius, uint16_t color) {
  const int radiusSquared = radius * radius;
  for (int y = -radius; y <= radius; ++y) {
    const int halfWidth = int(sqrtf(float(radiusSquared - y * y)));
    fillRect(frame, width, height, centerX - halfWidth, centerY + y,
             halfWidth * 2 + 1, 1, color);
  }
}

inline void circle(uint16_t *frame, int width, int height,
                   int centerX, int centerY, int radius, uint16_t color) {
  int x = radius;
  int y = 0;
  int error = 1 - radius;
  while (x >= y) {
    pixel(frame, width, height, centerX + x, centerY + y, color);
    pixel(frame, width, height, centerX + y, centerY + x, color);
    pixel(frame, width, height, centerX - y, centerY + x, color);
    pixel(frame, width, height, centerX - x, centerY + y, color);
    pixel(frame, width, height, centerX - x, centerY - y, color);
    pixel(frame, width, height, centerX - y, centerY - x, color);
    pixel(frame, width, height, centerX + y, centerY - x, color);
    pixel(frame, width, height, centerX + x, centerY - y, color);
    ++y;
    if (error < 0) {
      error += 2 * y + 1;
    } else {
      --x;
      error += 2 * (y - x) + 1;
    }
  }
}

inline uint8_t glyphRow(char character, int row) {
  static const uint8_t digits[10][7] = {
      {14, 17, 19, 21, 25, 17, 14}, {4, 12, 4, 4, 4, 4, 14},
      {14, 17, 1, 2, 4, 8, 31},     {30, 1, 1, 14, 1, 1, 30},
      {2, 6, 10, 18, 31, 2, 2},     {31, 16, 16, 30, 1, 1, 30},
      {6, 8, 16, 30, 17, 17, 14},   {31, 1, 2, 4, 8, 8, 8},
      {14, 17, 17, 14, 17, 17, 14}, {14, 17, 17, 15, 1, 2, 12}};
  static const uint8_t letters[26][7] = {
      {14,17,17,31,17,17,17}, {30,17,17,30,17,17,30},
      {14,17,16,16,16,17,14}, {30,17,17,17,17,17,30},
      {31,16,16,30,16,16,31}, {31,16,16,30,16,16,16},
      {14,17,16,23,17,17,15}, {17,17,17,31,17,17,17},
      {14,4,4,4,4,4,14},      {7,2,2,2,2,18,12},
      {17,18,20,24,20,18,17}, {16,16,16,16,16,16,31},
      {17,27,21,21,17,17,17}, {17,25,21,19,17,17,17},
      {14,17,17,17,17,17,14}, {30,17,17,30,16,16,16},
      {14,17,17,17,21,18,13}, {30,17,17,30,20,18,17},
      {15,16,16,14,1,1,30},   {31,4,4,4,4,4,4},
      {17,17,17,17,17,17,14}, {17,17,17,17,17,10,4},
      {17,17,17,21,21,21,10}, {17,17,10,4,10,17,17},
      {17,17,10,4,4,4,4},     {31,1,2,4,8,16,31}};
  if (character >= '0' && character <= '9') {
    return digits[character - '0'][row];
  }
  character = toupper(static_cast<unsigned char>(character));
  if (character >= 'A' && character <= 'Z') {
    return letters[character - 'A'][row];
  }
  if (character == '-') return row == 3 ? 14 : 0;
  if (character == '+') return row == 3 ? 14 : (row >= 1 && row <= 5 ? 4 : 0);
  if (character == '.') return row == 6 ? 4 : 0;
  if (character == ':') return (row == 2 || row == 5) ? 4 : 0;
  if (character == '<') return row == 3 ? 8 : ((row == 2 || row == 4) ? 4 :
                                               ((row == 1 || row == 5) ? 2 : 0));
  return 0;
}

inline int textWidth(const char *text, int scale) {
  return text && *text ? int(strlen(text)) * 6 * scale - scale : 0;
}

inline void text(uint16_t *frame, int width, int height,
                 int x, int y, const char *value, int scale, uint16_t color) {
  if (!value) return;
  for (int characterIndex = 0; value[characterIndex]; ++characterIndex) {
    for (int row = 0; row < 7; ++row) {
      const uint8_t bits = glyphRow(value[characterIndex], row);
      for (int column = 0; column < 5; ++column) {
        if ((bits & (1 << (4 - column))) == 0) continue;
        fillRect(frame, width, height,
                 x + characterIndex * 6 * scale + column * scale,
                 y + row * scale, scale, scale, color);
      }
    }
  }
}

inline void centeredText(uint16_t *frame, int width, int height,
                         int centerX, int y, const char *value,
                         int scale, uint16_t color) {
  text(frame, width, height, centerX - textWidth(value, scale) / 2,
       y, value, scale, color);
}

}  // namespace FramebufferGraphics
