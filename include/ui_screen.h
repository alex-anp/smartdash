#ifndef UI_SCREEN_H
#define UI_SCREEN_H

#include <stdint.h>

#include <LovyanGFX.hpp>

#include "vehicle_state.h"

// Контракт экрана: единственное место, где описано, как UI-задача общается с
// экраном. Зачем он нужен и как экраны переводятся на него — docs/UI_DEV.md.
//
// Коротко: экран строит «view» (то, что видно), сравнивает его с нарисованным и
// красит только разницу. Поэтому ключ перерисовки и код рисования — один и тот
// же объект, а анимация или мигание становятся обычными полями view, а не
// новыми условиями в ui_loop().
//
// Экраны регистрируются статической таблицей (ui::screen_for), без new и
// фабрик: их ровно столько, сколько значений в Id.

namespace ui {

// Порядок обязан совпадать с таблицей kScreens в src/ui.cpp: статическая
// проверка в ui.cpp не даст им разъехаться.
enum class Id : uint8_t {
  Dash,
  Trip,
  Drag,
  Diag,
  Nav,
  About,
  ElmConnect,
  PhoneConnect,
  Count
};

// Всё, что экран получает за такт. now — единое время такта: из него считаются
// все фазы анимаций и мигания, поэтому они не зависят от частоты кадров.
// Цели отрисовки здесь нет: экраны рисуют через g() — это ui::target()
// текущего кадра, поэтому им не нужно различать передний и задний спрайт.
struct Frame {
  const VehicleSample& sample; // последний снимок OBD
  bool haveSample;             // снимок новый с прошлого такта
  uint32_t now;                // millis() этого такта
};

class Screen {
 public:
  virtual ~Screen() = default;

  virtual Id id() const = 0;

  // Навигационные свойства экрана — вместо switch по id в ui.cpp.
  virtual bool inCarousel() const { return true; }
  // Вход на экран имеет побочные эффекты (drag_begin, режимы ELM): готовый
  // кадр нельзя держать в кэше заднего спрайта, повторный вход обязан их
  // выполнить заново.
  virtual bool entryEffects() const { return false; }
  // Разрешён частичный вывод кадра. false — экран перерисовывается целиком
  // (стартовая анимация, дешёвый экран, где differ не нужен).
  virtual bool allowsPartial() const { return true; }

  // Побочные эффекты перехода: ровно один раз и в известном порядке
  // (leave старого -> enter нового -> подготовка кадра).
  virtual void enter(Id from) {}
  virtual void leave(Id to) {}

  // Каждый такт UI, даже если кадр не нужен: подача данных в автоматы
  // (drag_feed, запись CSV) и синхронизация режимов ELM. Рисовать нельзя.
  virtual void tick(const Frame&) {}

  // Единственный вход в рисование, вызывается каждый такт. Собрать view,
  // сравнить с нарисованным и покрасить разницу. «Ничего не изменилось» —
  // обычный ранний выход здесь же: отдельного due() больше нет, потому что
  // решение «нужен ли кадр» и есть diff. Вывод кадра на панель — не забота
  // экрана: это делает композитор.
  virtual void frame(const Frame&) = 0;

  // Следующий frame() рисует с нуля: вход на экран, смена настроек, другой
  // спрайт, возврат с модального окна.
  virtual void invalidate() = 0;

  // Ввод. true — событие обработано экраном.
  virtual bool tap(int32_t x, int32_t y) { return false; }
  virtual bool hold(uint32_t heldMs) { return false; }
  virtual bool doubleTap(int32_t x) { return false; }
};

// Экран по идентификатору. Таблица статическая, объекты живут всё время работы.
Screen& screen_for(Id id);

}  // namespace ui

#endif  // UI_SCREEN_H
