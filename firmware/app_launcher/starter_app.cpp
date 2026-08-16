#include "starter_app.h"

#include <math.h>

#include "framebuffer_graphics.h"

using namespace FramebufferGraphics;

void StarterApp::begin(AppContext &context) {
  marker_ = {int16_t(context.width / 2), int16_t(context.height * 3 / 4)};
  pulse_ = 0;
}

void StarterApp::update(AppContext &, float elapsedSeconds) {
  pulse_ += elapsedSeconds;
}

void StarterApp::onTouch(AppContext &, const TouchPoint &point) {
  marker_ = point;
}

void StarterApp::render(AppContext &context) {
  clear(context.frame, context.width, context.height, rgb565(5, 12, 24));
  const int centerX = context.width / 2;
  const int centerY = context.height / 2 + 4;
  const uint16_t grid = rgb565(22, 55, 74);
  const uint16_t cyan = rgb565(65, 230, 216);
  const uint16_t violet = rgb565(153, 105, 255);
  const uint16_t textColor = rgb565(174, 204, 218);

  centeredText(context.frame, context.width, context.height,
               centerX, 75, "MOTION LAB", 3, rgb565(226, 244, 248));
  centeredText(context.frame, context.width, context.height,
               centerX, 108, "TOUCH + TILT", 2, textColor);

  circle(context.frame, context.width, context.height,
         centerX, centerY, 104, grid);
  circle(context.frame, context.width, context.height,
         centerX, centerY, 70, grid);
  line(context.frame, context.width, context.height,
       centerX - 110, centerY, centerX + 110, centerY, grid);
  line(context.frame, context.width, context.height,
       centerX, centerY - 110, centerX, centerY + 110, grid);

  const int tiltX = centerX + int(constrain(context.tiltX, -1.0f, 1.0f) * 92);
  const int tiltY = centerY + int(constrain(context.tiltY, -1.0f, 1.0f) * 92);
  fillCircle(context.frame, context.width, context.height,
             tiltX, tiltY, 15, violet);
  circle(context.frame, context.width, context.height,
         tiltX, tiltY, 19 + int((sinf(pulse_ * 4.0f) + 1.0f) * 2), violet);

  circle(context.frame, context.width, context.height,
         marker_.x, marker_.y, 10, cyan);
  line(context.frame, context.width, context.height,
       marker_.x - 15, marker_.y, marker_.x + 15, marker_.y, cyan);
  line(context.frame, context.width, context.height,
       marker_.x, marker_.y - 15, marker_.x, marker_.y + 15, cyan);

  char values[40];
  snprintf(values, sizeof(values), "X %+.2f  Y %+.2f",
           context.tiltX, context.tiltY);
  centeredText(context.frame, context.width, context.height,
               centerX, 357, values, 2, textColor);
  centeredText(context.frame, context.width, context.height,
               centerX, 386, "TAP TO MOVE MARKER", 1, rgb565(91, 142, 158));
}
