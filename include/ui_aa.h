#ifndef UI_AA_H
#define UI_AA_H

#include <stdint.h>

// Примитивы отрисовки со сглаживанием краёв (anti-aliasing) поверх буфера
// текущего кадра. Модуль внутренний: экраны рисуют в ui::target() и не должны
// обходить композитор. Примитивы пишут пиксели напрямую в ui::target_buffer()
// (формат swap565, как буферы спрайтов), а граничные пиксели смешивают с уже
// нарисованным фоном. Если буфера нет (аварийный путь без PSRAM), ready()
// возвращает false, а примитивы ничего не делают — вызывающий рисует обычным
// путём LovyanGFX.
//
// Углы — в градусах, как у LovyanGFX: 0° вправо, 90° вниз (ось Y экрана вниз),
// возрастание угла заливает сектор по часовой стрелке.
// Вызывать только из UI-задачи.

namespace ui {
namespace aa {

// Есть ли буфер, в который можно писать со сглаживанием.
bool ready();

// Смешивание двух цветов в RGB565: alpha 0..32 (0 — dst, 32 — src).
inline uint16_t blend565(uint16_t dst, uint16_t src, int alpha) {
  if (alpha <= 0) return dst;
  if (alpha >= 32) return src;
  uint32_t d = (dst | ((uint32_t)dst << 16)) & 0x07E0F81F;
  uint32_t s = (src | ((uint32_t)src << 16)) & 0x07E0F81F;
  d = ((d * (uint32_t)(32 - alpha) + s * (uint32_t)alpha) >> 5) & 0x07E0F81F;
  return (uint16_t)(d | (d >> 16));
}

// Подготовленный угловой сектор от aFrom до aTo (по возрастанию угла, длина
// 0..360°). Синусы и косинусы границ считаются один раз в set(), а coverage()
// вызывается на каждый пиксель: (dx, dy) — его смещение от центра в целых
// пикселях, результат 0..1 с мягким краем в 1 px по радиальным границам.
struct Sector {
  float sx, sy, ex, ey;
  uint8_t mode;  // 0 — пусто, 1 — полный круг, 2 — выпуклый (<=180°), 3 — дополнение

  void set(float aFromDeg, float aToDeg);
  inline float coverage(float dx, float dy) const {
    if (mode == 0) return 0.0f;
    if (mode == 1) return 1.0f;
    const float d0 = sx * dy - sy * dx;
    const float d1 = ey * dx - ex * dy;
    float c = (d0 < d1 ? d0 : d1) + 0.5f;
    if (c < 0.0f) c = 0.0f;
    else if (c > 1.0f) c = 1.0f;
    return mode == 3 ? 1.0f - c : c;
  }
};

// Сглаженная заливка кольца rIn..rOut (радиусы в пикселях, края — геометрические
// окружности) поверх содержимого буфера.
void ringFull(int cx, int cy, float rIn, float rOut, uint16_t rgb);

// Сглаженная заливка сектора кольца aFrom..aTo (градусы, по возрастанию) поверх
// содержимого буфера.
void ringSector(int cx, int cy, float rIn, float rOut, float aFromDeg, float aToDeg,
                uint16_t rgb);

// Сглаженный отрезок в виде капсулы: полуширина halfWidth, концы скруглены.
void line(float x0, float y0, float x1, float y1, float halfWidth, uint16_t rgb);

// Сглаженная заливка скруглённого прямоугольника (x..x+w, y..y+h в клетках
// пикселей, скругление radius) поверх содержимого буфера. Прямые стороны
// ложатся точно на сетку, сглаживаются только углы.
void roundRect(int x, int y, int w, int h, float radius, uint16_t rgb);

}  // namespace aa
}  // namespace ui

#endif  // UI_AA_H
