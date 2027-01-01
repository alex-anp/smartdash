/*
 * Сглаживание краёв геометрии поверх буфера кадра (см. include/ui_aa.h).
 *
 * Буфер спрайта хранится в порядке swap565 (старший байт первым), поэтому
 * смешивание идёт в обычном RGB565, а пишется обратно с перестановкой байт.
 * Края считаются аналитически по расстоянию до границы фигуры: середина
 * заливается напрямую, полупрозрачны только граничные пиксели.
 */
#include "ui_aa.h"

#include <math.h>

#include "config.h"
#include "ui_compositor.h"

namespace ui {
namespace aa {
namespace {

constexpr float DEG_TO_RAD_F = 0.017453292519943295f;

inline uint16_t bswap16(uint16_t v) {
  return (uint16_t)((v >> 8) | (v << 8));
}

inline float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

inline int alpha32(float cov) {
  if (cov <= 0.0f) return 0;
  if (cov >= 1.0f) return 32;
  return (int)(cov * 32.0f + 0.5f);
}

inline void blendAt(uint16_t* buf, int x, int y, uint16_t rgb, int alpha) {
  if (alpha <= 0 || x < 0 || x >= SCREEN_WIDTH || y < 0 || y >= SCREEN_HEIGHT) return;
  uint16_t* p = buf + y * SCREEN_WIDTH + x;
  uint16_t dst = bswap16(*p);
  *p = bswap16(blend565(dst, rgb, alpha));
}



// Границы сектора кольца по целым пикселям (с запасом под мягкий край).
void sectorBounds(int cx, int cy, float rMax, float aFromDeg, float aToDeg,
                  int& x0, int& y0, int& x1, int& y1) {
  float minX = (float)cx, maxX = (float)cx;
  float minY = (float)cy, maxY = (float)cy;
  const float sweep = aToDeg - aFromDeg;
  const int steps = (int)ceilf(sweep);
  for (int i = 0; i <= steps; ++i) {
    const float a = (aFromDeg + sweep * (float)i / (float)steps) * DEG_TO_RAD_F;
    const float px = (float)cx + cosf(a) * rMax;
    const float py = (float)cy + sinf(a) * rMax;
    if (px < minX) minX = px;
    if (px > maxX) maxX = px;
    if (py < minY) minY = py;
    if (py > maxY) maxY = py;
  }
  x0 = (int)floorf(minX - 2.0f);
  y0 = (int)floorf(minY - 2.0f);
  x1 = (int)ceilf(maxX + 2.0f);
  y1 = (int)ceilf(maxY + 2.0f);
  if (x0 < 0) x0 = 0;
  if (y0 < 0) y0 = 0;
  if (x1 >= SCREEN_WIDTH) x1 = SCREEN_WIDTH - 1;
  if (y1 >= SCREEN_HEIGHT) y1 = SCREEN_HEIGHT - 1;
}

}  // namespace

void Sector::set(float aFromDeg, float aToDeg) {
  const float sweep = aToDeg - aFromDeg;
  if (sweep <= 0.0005f) {
    mode = 0;
    return;
  }
  if (sweep >= 359.999f) {
    mode = 1;
    return;
  }
  float a0 = aFromDeg;
  float a1 = aToDeg;
  mode = 2;
  if (sweep > 180.0f) {
    // Дополнение к сектору — выпуклый сектор от конца к началу.
    a0 = aToDeg;
    a1 = aFromDeg + 360.0f;
    mode = 3;
  }
  const float r0 = a0 * DEG_TO_RAD_F;
  const float r1 = a1 * DEG_TO_RAD_F;
  sx = cosf(r0);
  sy = sinf(r0);
  ex = cosf(r1);
  ey = sinf(r1);
}

bool ready() { return ui::target_buffer() != nullptr; }

void ringFull(int cx, int cy, float rIn, float rOut, uint16_t rgb) {
  uint16_t* buf = ui::target_buffer();
  if (!buf || rOut <= rIn) return;
  const int pad = (int)ceilf(rOut) + 1;
  int x0 = cx - pad, x1 = cx + pad, y0 = cy - pad, y1 = cy + pad;
  if (x0 < 0) x0 = 0;
  if (y0 < 0) y0 = 0;
  if (x1 >= SCREEN_WIDTH) x1 = SCREEN_WIDTH - 1;
  if (y1 >= SCREEN_HEIGHT) y1 = SCREEN_HEIGHT - 1;
  const float rIn2 = (rIn - 0.75f) * (rIn - 0.75f);
  const float rOut2 = (rOut + 0.75f) * (rOut + 0.75f);
  for (int y = y0; y <= y1; ++y) {
    const float dy = (float)(y - cy);
    for (int x = x0; x <= x1; ++x) {
      const float dx = (float)(x - cx);
      const float d2 = dx * dx + dy * dy;
      if (d2 < rIn2 || d2 > rOut2) continue;
      const float d = sqrtf(d2);
      const float cov = clamp01(d - rIn + 0.5f) * clamp01(rOut - d + 0.5f);
      blendAt(buf, x, y, rgb, alpha32(cov));
    }
  }
}

void ringSector(int cx, int cy, float rIn, float rOut, float aFromDeg, float aToDeg,
                uint16_t rgb) {
  uint16_t* buf = ui::target_buffer();
  if (!buf || rOut <= rIn || aToDeg <= aFromDeg) return;
  Sector w;
  w.set(aFromDeg, aToDeg);
  if (w.mode == 0) return;
  int x0, y0, x1, y1;
  sectorBounds(cx, cy, rOut, aFromDeg, aToDeg, x0, y0, x1, y1);
  const float rIn2 = (rIn - 0.75f) * (rIn - 0.75f);
  const float rOut2 = (rOut + 0.75f) * (rOut + 0.75f);
  for (int y = y0; y <= y1; ++y) {
    const float dy = (float)(y - cy);
    for (int x = x0; x <= x1; ++x) {
      const float dx = (float)(x - cx);
      const float d2 = dx * dx + dy * dy;
      if (d2 < rIn2 || d2 > rOut2) continue;
      const float d = sqrtf(d2);
      const float rad = clamp01(d - rIn + 0.5f) * clamp01(rOut - d + 0.5f);
      if (rad <= 0.0f) continue;
      const float cov = rad * w.coverage(dx, dy);
      blendAt(buf, x, y, rgb, alpha32(cov));
    }
  }
}

void line(float x0, float y0, float x1, float y1, float halfWidth, uint16_t rgb) {
  uint16_t* buf = ui::target_buffer();
  if (!buf) return;
  const float vx = x1 - x0, vy = y1 - y0;
  const float len2 = vx * vx + vy * vy;
  const int ix0 = (int)floorf(fminf(x0, x1) - halfWidth - 1.0f);
  const int ix1 = (int)ceilf(fmaxf(x0, x1) + halfWidth + 1.0f);
  const int iy0 = (int)floorf(fminf(y0, y1) - halfWidth - 1.0f);
  const int iy1 = (int)ceilf(fmaxf(y0, y1) + halfWidth + 1.0f);
  const int bx0 = ix0 < 0 ? 0 : ix0;
  const int by0 = iy0 < 0 ? 0 : iy0;
  const int bx1 = ix1 >= SCREEN_WIDTH ? SCREEN_WIDTH - 1 : ix1;
  const int by1 = iy1 >= SCREEN_HEIGHT ? SCREEN_HEIGHT - 1 : iy1;
  for (int py = by0; py <= by1; ++py) {
    const float fy = (float)py - y0;
    for (int px = bx0; px <= bx1; ++px) {
      const float fx = (float)px - x0;
      float t = len2 > 0.0f ? (fx * vx + fy * vy) / len2 : 0.0f;
      if (t < 0.0f) t = 0.0f;
      else if (t > 1.0f) t = 1.0f;
      const float ddx = fx - t * vx;
      const float ddy = fy - t * vy;
      const float d = sqrtf(ddx * ddx + ddy * ddy);
      const float cov = clamp01(halfWidth + 0.5f - d);
      blendAt(buf, px, py, rgb, alpha32(cov));
    }
  }
}

void roundRect(int x, int y, int w, int h, float radius, uint16_t rgb) {
  uint16_t* buf = ui::target_buffer();
  if (!buf || w <= 0 || h <= 0) return;
  const float hw = w * 0.5f;
  const float hh = h * 0.5f;
  const float r = fminf(radius, fminf(hw, hh));
  const float cx = x + hw;
  const float cy = y + hh;
  int x0 = x < 0 ? 0 : x;
  int y0 = y < 0 ? 0 : y;
  int x1 = x + w - 1;
  int y1 = y + h - 1;
  if (x1 >= SCREEN_WIDTH) x1 = SCREEN_WIDTH - 1;
  if (y1 >= SCREEN_HEIGHT) y1 = SCREEN_HEIGHT - 1;
  const float innerW = hw - r;
  const float innerH = hh - r;
  for (int py = y0; py <= y1; ++py) {
    const float qy = fabsf((float)py + 0.5f - cy) - innerH;
    for (int px = x0; px <= x1; ++px) {
      const float qx = fabsf((float)px + 0.5f - cx) - innerW;
      float sd;
      if (qx > 0.0f && qy > 0.0f) {
        sd = sqrtf(qx * qx + qy * qy) - r;
      } else {
        sd = (qx > qy ? qx : qy) - r;
      }
      const float cov = clamp01(0.5f - sd);
      if (cov <= 0.0f) continue;
      if (cov >= 1.0f) {
        buf[py * SCREEN_WIDTH + px] = bswap16(rgb);
      } else {
        blendAt(buf, px, py, rgb, alpha32(cov));
      }
    }
  }
}

}  // namespace aa
}  // namespace ui
