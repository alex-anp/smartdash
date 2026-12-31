#ifndef UI_FINGER_H
#define UI_FINGER_H

#include <stdint.h>

// Слой жестов: состояние пальца по отчётам CST816S, скорость, направление
// перетаскивания и владелец жеста. Модуль не знает ни про экраны, ни про
// карусель: он только превращает поток отсчётов тача в события пальца.
//
// finger_sample() вызывается на каждый отчёт тача в UI-задаче. Флаги
// pressed/released/tap/dragStart относятся к этому отчёту и сбрасываются
// следующим вызовом. Направление жеста (horiz) решается один раз в момент
// начала перетаскивания; владелец (owner) сбрасывается при новом касании, а
// finger_claim() закрепляет жест за первым, кто его обработал.

namespace ui {

enum : uint8_t {
  FINGER_EDGE_NONE = 0,
  FINGER_EDGE_TOP,
  FINGER_EDGE_BOTTOM,
  FINGER_EDGE_LEFT,
  FINGER_EDGE_RIGHT
};

// Порог начала перетаскивания: сдвиг больше 10 px по любой оси.
constexpr int FINGER_DRAG_PX = 10;
// Тап: отпустили быстрее 800 мс и со сдвигом меньше 24 px.
constexpr uint32_t FINGER_TAP_MS = 800;
constexpr int FINGER_TAP_SHIFT = 24;
// Окно, по которому считается скорость пальца.
constexpr uint32_t FINGER_VEL_MS = 60;

struct Finger {
  bool down = false;      // палец на экране
  bool pressed = false;   // коснулся в этом отчёте
  bool released = false;  // отпустил в этом отчёте
  bool tap = false;       // отпустил как тап
  bool dragging = false;  // сдвинулся дальше FINGER_DRAG_PX
  bool dragStart = false; // перетаскивание началось в этом отчёте
  bool horiz = false;     // направление перетаскивания: по горизонтали
  uint8_t edge = FINGER_EDGE_NONE;  // откуда началось касание
  int32_t x = 0, y = 0;   // текущее положение
  int32_t x0 = 0, y0 = 0; // где коснулся
  float vx = 0, vy = 0;   // скорость, px/с (по последним FINGER_VEL_MS)
  uint32_t t0 = 0;        // когда коснулся, мс
  const void* owner = nullptr;  // кто забрал жест
};

extern Finger finger;

// Сбросить состояние пальца (при инициализации UI).
void finger_reset();

// Разобрать один отсчёт тача. Время — метка отсчёта, а не текущий millis().
void finger_sample(bool down, int32_t x, int32_t y, uint32_t now);

// Забрать жест: первый вызов закрепляет владельца, повторный возвращает true,
// пока владелец прежний.
bool finger_claim(const void* who);

}  // namespace ui

#endif  // UI_FINGER_H
