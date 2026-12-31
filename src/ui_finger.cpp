/*
 * Слой жестов: палец по отчётам CST816S, скорость, направление и владелец.
 *
 * Отчёты приходят из touchTask в UI-задачу; здесь из них собирается состояние
 * пальца: касание, перетаскивание с зафиксированным направлением, тап,
 * скорость по последним 60 мс и край экрана, откуда началось касание.
 * Владелец жеста нужен слоям интерфейса, чтобы один жест не обработали двое.
 */
#include "ui_finger.h"

#include <string.h>

#include "config.h"

namespace ui {

Finger finger;

namespace {

// История положений пальца для скорости. Отчёты идут примерно раз в 4 мс,
// поэтому 24 записи покрывают окно 60 мс с запасом.
constexpr int FINGER_HIST = 24;
struct HistSample {
  int16_t x, y;
  uint32_t t;
};
HistSample hist[FINGER_HIST];
int histCount = 0;

// Края экрана, с которых начинается жест: сверху и снизу полоса шире, чем
// слева и справа (как у шторок и боковых жестов на телефоне).
constexpr int EDGE_TOP_PX = 46;
constexpr int EDGE_SIDE_PX = 36;

int32_t abs32(int32_t v) { return v < 0 ? -v : v; }

uint8_t edgeAt(int32_t x, int32_t y) {
  if (y < EDGE_TOP_PX) return FINGER_EDGE_TOP;
  if (y > SCREEN_HEIGHT - EDGE_TOP_PX) return FINGER_EDGE_BOTTOM;
  if (x < EDGE_SIDE_PX) return FINGER_EDGE_LEFT;
  if (x > SCREEN_WIDTH - EDGE_SIDE_PX) return FINGER_EDGE_RIGHT;
  return FINGER_EDGE_NONE;
}

void pushHistory(int32_t x, int32_t y, uint32_t now) {
  if (histCount == FINGER_HIST) {
    memmove(hist, hist + 1, sizeof(hist[0]) * (FINGER_HIST - 1));
    histCount--;
  }
  hist[histCount].x = (int16_t)x;
  hist[histCount].y = (int16_t)y;
  hist[histCount].t = now;
  histCount++;
}

// Скорость по последним FINGER_VEL_MS: отчёты старше окна отбрасываются,
// остаётся разница между самым старым в окне и текущим положением.
void updateVelocity(int32_t x, int32_t y, uint32_t now) {
  int drop = 0;
  while (drop + 1 < histCount && now - hist[drop].t > FINGER_VEL_MS) drop++;
  if (drop > 0) {
    memmove(hist, hist + drop, sizeof(hist[0]) * (histCount - drop));
    histCount -= drop;
  }
  if (histCount < 2) {
    finger.vx = 0;
    finger.vy = 0;
    return;
  }
  const uint32_t dt = now - hist[0].t;
  if (dt == 0) {
    finger.vx = 0;
    finger.vy = 0;
    return;
  }
  const float span = (float)dt / 1000.0f;
  finger.vx = (float)(x - hist[0].x) / span;
  finger.vy = (float)(y - hist[0].y) / span;
}

}  // namespace

void finger_reset() {
  finger = Finger{};
  histCount = 0;
}

void finger_sample(bool down, int32_t x, int32_t y, uint32_t now) {
  Finger& f = finger;
  f.pressed = false;
  f.released = false;
  f.tap = false;
  f.dragStart = false;

  const bool was = f.down;
  if (down) {
    if (!was) {
      f.pressed = true;
      f.x = f.x0 = x;
      f.y = f.y0 = y;
      f.t0 = now;
      f.dragging = false;
      f.horiz = false;
      f.owner = nullptr;
      f.edge = edgeAt(x, y);
      f.vx = 0;
      f.vy = 0;
      histCount = 0;
    }
    f.x = x;
    f.y = y;
    pushHistory(x, y, now);
    updateVelocity(x, y, now);

    if (!f.dragging) {
      const int32_t dx = x - f.x0;
      const int32_t dy = y - f.y0;
      if (abs32(dx) > FINGER_DRAG_PX || abs32(dy) > FINGER_DRAG_PX) {
        f.dragging = true;
        f.dragStart = true;
        f.horiz = abs32(dx) > abs32(dy);
      }
    }
    f.down = true;
    return;
  }

  if (was) {
    f.down = false;
    f.released = true;
    const int32_t dx = f.x - f.x0;
    const int32_t dy = f.y - f.y0;
    f.tap = now - f.t0 < FINGER_TAP_MS &&
            abs32(dx) < FINGER_TAP_SHIFT && abs32(dy) < FINGER_TAP_SHIFT;
    // Скорость на отпускании не обнуляется: она остаётся от последнего отчёта
    // пальца и нужна следующему слою для броска.
  }
}

bool finger_claim(const void* who) {
  if (!finger.owner) finger.owner = who;
  return finger.owner == who;
}

}  // namespace ui
