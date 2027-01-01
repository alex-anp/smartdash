/*
 * Оркестратор UI-задачи: такт loop(), ввод, переходы и таблица экранов.
 *
 * Здесь только общая логика: снимок OBD, распознавание жестов, переходы между
 * экранами и анимация перетаскивания. Каждый экран целиком (view, differ, paint,
 * класс) живёт в своём файле src/ui_<экран>.cpp, общие примитивы отрисовки —
 * в src/ui_common.cpp, спрайты и вывод кадра — в src/ui_compositor.cpp.
 * Внутренний контракт этих файлов — include/ui_internal.h; архитектура описана
 * в docs/UI_DEV.md.
 */
#include "ui.h"

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>
#include <string.h>

#include "config.h"
#include "display.h"
#include "dragrace.h"
#include "elm327.h"
#include "link_cmds.h"
#include "nav.h"
#include "nav_bg.h"
#include "nav_map.h"
#include "ota.h"
#include "perf.h"
#include "settings.h"
#include "sim.h"
#include "storage.h"
#include "trip.h"
#include "ui_compositor.h"
#include "ui_finger.h"
#include "ui_internal.h"
#include "ui_screen.h"

namespace ui {
namespace internal {

// Снимок OBD живёт здесь: его видит любой экран через include/ui_internal.h,
// а пишет только такт UI. Палец и жест ведёт ui_finger.cpp.
VehicleSample cur;

// Текущий экран и точки возврата модальных окон. Менять только через
// switchScreen(), читать — через screen(): случайное присваивание «на месте»
// разъехалось бы с отрисовкой и сбросом кэшей. screen() объявлен снаружи
// анонимного namespace: его читают все экраны (include/ui_internal.h).
struct ScreenState {
  ui::Id cur = SMARTDASH_FEATURE_DASH ? ui::Id::Dash : ui::Id::Nav;
  ui::Id elmReturn = SMARTDASH_FEATURE_DASH ? ui::Id::Dash : ui::Id::Nav;
  ui::Id phoneReturn = SMARTDASH_FEATURE_NAV ? ui::Id::Nav : ui::Id::Dash;
  ui::Id aboutReturn = SMARTDASH_FEATURE_DASH ? ui::Id::Dash : ui::Id::Nav;
};
static ScreenState screenState;

ui::Id screen() { return screenState.cur; }

namespace {

// Состояние навигации по жестам: защита от повторного срабатывания и серия
// двойных тапов. Сам палец и его жест живут в ui_finger.cpp.
struct NavInput {
  bool swipeHandled = false;
  uint32_t lastClick = 0;   // защита от повторного свайпа/тапа/кнопки
  uint32_t lastTapAt = 0;   // для двойного тапа: сброс замера на Drag
};
NavInput navInput;

// Владелец жеста для finger_claim(): слой перехода экранов.
const int slideGestureOwner = 0;

// Какой экран доступен в текущем варианте сборки. Выключенные экраны остаются
// в таблице и в прошивке, но на них нельзя перейти ни свайпом, ни BOOT-ом, ни
// отладочной командой.
bool screenAvailable(ui::Id id) {
  switch (id) {
    case ui::Id::Dash: return SMARTDASH_FEATURE_DASH;
    case ui::Id::Trip:
    case ui::Id::Drag:
    case ui::Id::Diag: return SMARTDASH_FEATURE_SPORT;
    case ui::Id::Nav:
    case ui::Id::PhoneConnect: return SMARTDASH_FEATURE_NAV;
    case ui::Id::About: return SMARTDASH_FEATURE_ABOUT;
    case ui::Id::ElmConnect: return SMARTDASH_FEATURE_ELM;
    default: return false;
  }
}

// Стартовый экран и точка возврата: в навигаторе без Dash это Nav.
ui::Id homeScreen() {
  return SMARTDASH_FEATURE_DASH ? ui::Id::Dash : ui::Id::Nav;
}

bool radioHeldByPhone() {
#if SMARTDASH_FEATURE_ELM && SMARTDASH_FEATURE_NAV
  return elm_is_paused() && !sim_is_active();
#else
  return false;
#endif
}

// Навигация разделена по осям и по текущему экрану (ELM/About/Phone — модальные):
//   с Dash: вверх — ELM Monitor, вниз — About;
//   с Nav: вверх — Phone Monitor, вниз — About;
//   горизонтальная карусель идёт по доступным экранам в порядке
//   Dash → Trip → Drag → Diag → Nav; свайп влево — вперёд, вправо — назад;
//     BOOT всегда крутит вперёд, с модального экрана уходит на домашний экран;
//   с ELM Monitor и Phone Monitor: вниз — вернуться туда, откуда пришли;
//   с About: вверх — вернуться на экран, с которого открыли About;
//   на Trip/Drag/Diag/Nav вертикальные свайпы, кроме описанных выше, игнорируются.
// Пока радио у телефона (индикатор «ELM OFF»), карусель сжимается до Dash ↔ Nav:
// Trip, Drag и Diag без OBD показывать нечего.
ui::Id carouselMainScreen(ui::Id s, bool forward) {
  ui::Id list[5];
  size_t count = 0;
  if (SMARTDASH_FEATURE_DASH) list[count++] = ui::Id::Dash;
  if (SMARTDASH_FEATURE_SPORT) {
    list[count++] = ui::Id::Trip;
    list[count++] = ui::Id::Drag;
    list[count++] = ui::Id::Diag;
  }
  if (SMARTDASH_FEATURE_NAV) list[count++] = ui::Id::Nav;
  if (count == 0) return homeScreen();

  if (radioHeldByPhone() && SMARTDASH_FEATURE_DASH && SMARTDASH_FEATURE_NAV) {
    // Из Dash в любую сторону — Nav, из Nav назад — Dash. Со «лишнего» экрана
    // (Trip/Drag/Diag) уводим на Dash: он не должен оставаться доступным.
    if (s == ui::Id::Dash) return ui::Id::Nav;
    return ui::Id::Dash;
  }

  size_t idx = count;
  for (size_t i = 0; i < count; i++) {
    if (list[i] == s) {
      idx = i;
      break;
    }
  }
  if (idx == count) return homeScreen();
  if (count == 1) return list[0];
  if (forward) return list[(idx + 1) % count];
  return list[(idx + count - 1) % count];
}

// Кнопка BOOT: один шаг вперёд по той же карусели.
ui::Id otherMainScreen(ui::Id s) {
  return carouselMainScreen(s, true);
}

// Куда ведёт вертикальный жест с экрана. dirY < 0 — палец вверх (экран едет
// вверх, сосед приезжает снизу), dirY > 0 — вниз. Когда перехода нет,
// возвращается исходный экран.
ui::Id verticalScreen(ui::Id s, int dirY) {
  switch (s) {
    case ui::Id::Dash:
      if (dirY < 0 && SMARTDASH_FEATURE_ELM) return ui::Id::ElmConnect;
      if (dirY > 0 && SMARTDASH_FEATURE_ABOUT) return ui::Id::About;
      break;
    case ui::Id::Nav:
      if (dirY < 0 && SMARTDASH_FEATURE_NAV) return ui::Id::PhoneConnect;
      if (dirY > 0 && SMARTDASH_FEATURE_ABOUT) return ui::Id::About;
      break;
    case ui::Id::About:
      if (dirY < 0 && screenAvailable(screenState.aboutReturn))
        return screenState.aboutReturn;
      break;
    case ui::Id::ElmConnect:
      if (dirY > 0 && screenAvailable(screenState.elmReturn))
        return screenState.elmReturn;
      break;
    case ui::Id::PhoneConnect:
      if (dirY > 0 && screenAvailable(screenState.phoneReturn))
        return screenState.phoneReturn;
      break;
    default:
      break;
  }
  return s;
}

void switchScreen(ui::Id next);  // определено ниже, после анимации перехода

// Переход с перетаскиванием: определён ниже, но нужен process_touch_sample()
// и loopUi(), которые стоят раньше.
bool carouselStartDrag(int dir);
bool modalStartDrag(ui::Id to, int dir);
void slideReleaseDrag(uint32_t now);
void slideUpdate(uint32_t now);
void slideDraw();
void slidePrepare(ui::Id to);
void applyScreenState(ui::Id next, bool resetCaches);
void drawScreenFrame(ui::Id s, bool preview = false);
void resetDrawCaches();

// phoneHoldsRadio помнит, что Dash уже переведён в «нет данных», пока радио
// держит телефон: снимок обнуляется один раз на переходе, а не каждый такт.
bool phoneHoldsRadio = false; // elm_is_paused() в прошлом такте
// Состояние линка в прошлом такте: нужно, чтобы заметить именно переход
// «был → пропал». Снимок данных этого перехода больше не несёт (connected из
// него убран), а накопителю поездки нужно знать, что интервал разорван.
bool linkWasConnected = false;

// Пружина карусели: точный шаг 1/60 с матрицей 2×2 (по образцу Halo). Пока
// палец ведёт кадр, offset задан пальцем напрямую; после отпускания
// пружина доводит кадр до целевого смещения (0 — отмена, ±SCREEN_WIDTH —
// переход) с сохранением скорости броска.
struct Spring {
  float x = 0;       // текущее значение
  float target = 0;  // цель
  float v = 0;       // скорость, единицы/с
};
struct SpringK {
  float m00, m01, m10, m11;
};

SpringK makeSpringK(float response, float damping) {
  const float pi = 3.14159265f;
  const float dt = 1.0f / 60.0f;
  const float w = 2.0f * pi / response;
  const float zw = damping * w;
  const float e = expf(-zw * dt);
  SpringK k;
  if (damping < 0.999f) {
    const float wd = w * sqrtf(1.0f - damping * damping);
    const float c = cosf(wd * dt);
    const float s = sinf(wd * dt);
    k = {e * (c + zw / wd * s), e * s / wd, -e * w * w / wd * s,
         e * (c - zw / wd * s)};
  } else {
    k = {e * (1.0f + w * dt), e * dt, -e * w * w * dt, e * (1.0f - w * dt)};
  }
  return k;
}

void springStep(Spring& s, const SpringK& k) {
  const float d = s.x - s.target;
  const float nx = s.target + k.m00 * d + k.m01 * s.v;
  s.v = k.m10 * d + k.m11 * s.v;
  s.x = nx;
}

// Переход экранов с перетаскиванием: горизонтальный жест ведёт карусель,
// вертикальный — модальные экраны (About, ELM Monitor, Phone). Кадр едет за
// пальцем, а на отпускании пружина доводит смещение до перехода или возврата.
// Пока кадр смещён, на панель уходят полосы полной ширины, собранные в
// композиторе из frontSprite (уезжающий кадр) и backSprite (приезжающий).
// Как только смещение добито до полного размера оси, буферы меняются местами,
// и обычный путь (один спрайт) снова работает без накладных расходов.
//
// Состояния:
//   Idle      — анимации нет, панель показывает frontSprite;
//   Dragging  — палец ведёт кадр, смещение = сдвигу пальца от касания;
//   Settling  — пружина идёт к target (0 или ±размер оси).
struct SlideAnim {
  enum class Phase { Idle, Dragging, Settling };
  Phase phase = Phase::Idle;
  bool vertical = false;        // ось перехода: false — горизонталь, true — вертикаль
  ui::Id from = ui::Id::Dash;   // экран в frontSprite
  ui::Id to = ui::Id::Dash;     // экран в backSprite
  // +1 — передний кадр едет влево/вверх (к следующему экрану), -1 — вправо/вниз.
  int dir = 1;
  int32_t offset = 0;           // смещение переднего кадра, px
  int32_t lastDrawn = 0;        // смещение, уже выведенное на панель
  Spring spring;                // смещение и скорость во время Dragging/Settling
  uint32_t stepAt = 0;          // время последнего шага пружины
  float accum = 0;              // накопленное время для шагов по 1/60 с
  // Какой экран сейчас лежит в заднем спрайте. После обмена спрайтами там
  // остаётся кадр, с которого уехали, поэтому обратный свайп не требует
  // перерисовки: Dash в спрайт рисуется 41 мс, а Trip — 12.7 мс, и платить
  // это на старте анимации незачем.
  bool backValid = false;
  bool backDrawn = false;      // кэши описывают задний экран (см. slidePrepare)
  ui::Id backScreen = ui::Id::Dash;
  uint32_t backAt = 0;          // когда задний кадр снят
};
SlideAnim slideAnim;

// Кадр в заднем спрайте перестал описывать текущее состояние экрана (сменились
// настройки, тема карты, состояние кнопки): кэш перехода больше не годится.
void slideInvalidateCache() { slideAnim.backValid = false; }

// Пружина доводки: response — за сколько секунд почти доходит до цели,
// damping 1 — без перелёта. Бросок решает переход по скорости от 0.6 размера
// оси в секунду или по уходу дальше трети оси.
constexpr float SLIDE_RESPONSE = 0.20f;
constexpr float SLIDE_DAMPING = 1.0f;
constexpr float SLIDE_FLICK_AXIS = 0.6f;   // скорость, длин оси/с
constexpr float SLIDE_SWIPE_FRAC = 0.33f;  // доля оси для перехода
constexpr float SLIDE_SNAP_PX = 0.5f;
constexpr float SLIDE_SNAP_V = 7.0f;

// Сколько задний кадр считается свежим. Пока он актуален, обратный свайп
// обходится без подготовки: у Dash это 41 мс, и на старте анимации они видны
// как «кадр замер, потом поехал». Дольше держать нельзя: на приезжающем экране
// видны значения с момента съёмки, а они успевают устареть.
constexpr uint32_t SLIDE_CACHE_MS = 1500;

// Экран About показывает данные устройства, состояние карты и кнопки WEB и
// прошивки; настройки правятся в веб-форме. web_loop() выставляет флаг,
// ui_loop() инвалидирует экраны и перерисовывает кадр.
bool settingsRedrawPending = false;
int appliedRotation = -1;  // уже применённый к панели поворот, градусы
int appliedBrightness = -1;  // уже применённая к подсветке яркость, проценты

// Поворот меняет MADCTL панели и адресацию спрайта, поэтому применяется только
// здесь — в UI-задаче — и всегда сопровождается полной перерисовкой кадра.
void apply_rotation() {
  if (appliedRotation == gSettings.rotation) return;
  appliedRotation = gSettings.rotation;
  display_set_rotation(appliedRotation);
  slideInvalidateCache();
  ui::request_full_frame();
}

// Яркость меняется только уровнем PWM подсветки; перерисовка кадра не нужна.
void apply_brightness() {
  if (appliedBrightness == gSettings.brightness) return;
  appliedBrightness = gSettings.brightness;
  display_set_brightness(appliedBrightness);
}

// Тап-зоны: на ELM — Scan/список, на Phone — Connect/Disconnect, на About —
// кнопки WEB и прошивки. Дашборд, Nav, Drag и Diag тапы игнорируют: навигация
// свайпом, а случайное касание не должно меняться радио. Листания уведомлений
// на Nav больше нет: экран показывает одну подсказку навигатора.
//
// Разбор тапа принадлежит экрану: он один знает свою геометрию и свои
// побочные эффекты. Здесь только порядок — модальные экраны первыми, потому что
// их кнопки могут перекрываться с чужими по координатам.
void handle_tap(int32_t x, int32_t y) {
  // Пока кадр едет или доводится пружиной, экран ещё прежний, а переход уже
  // решён: тап не должен запускать действие уезжающего экрана (на About это
  // могло бы включить прошивку под зафиксированный уход с экрана).
  if (slideAnim.phase != SlideAnim::Phase::Idle) return;
  switch (screen()) {
    case ui::Id::About:
      if (SMARTDASH_FEATURE_ABOUT) about_tap(x, y);
      return;
    case ui::Id::PhoneConnect:
      if (SMARTDASH_FEATURE_NAV) phone_tap(x, y);
      return;
    case ui::Id::ElmConnect:
      if (SMARTDASH_FEATURE_ELM) elm_tap(x, y);
      return;
    default: return;
  }
}

// Сырые отсчёты CST816S читает отдельная задача с приоритетом выше UI: так
// короткий тап или свайп попадает в очередь, даже когда UI-задача занята
// полным кадром карты. poll_touch() разбирает очередь в UI-задаче.
struct TouchSample {
  int16_t x, y;
  uint32_t ms;
  bool down;
};
constexpr int TOUCH_QUEUE_LEN = 48;
QueueHandle_t touchQueue = nullptr;

void touchTask(void*) {
  for (;;) {
    int32_t x = 0, y = 0;
    const uint_fast8_t count = display_get().getTouch(&x, &y);
    TouchSample s;
    s.x = (int16_t)x;
    s.y = (int16_t)y;
    s.ms = millis();
    s.down = count > 0;
    xQueueSend(touchQueue, &s, 0);
    vTaskDelay(pdMS_TO_TICKS(4));
  }
}

// Разобрать один отсчёт тача. Время берётся из отсчёта, а не из текущего
// millis(): при задержке UI длительность тапа и пауза двойного тапа остаются
// реальными. Состояние пальца и жест ведёт ui_finger.cpp, здесь — навигация
// по экранам и разбор тапа, двойного тапа и удержания.
void process_touch_sample(bool down, int32_t x, int32_t y, uint32_t now) {
  ui::finger_sample(down, x, y, now);
  const ui::Finger& f = ui::finger;

  if (f.pressed) navInput.swipeHandled = false;

  // Горизонтальный жест на экране карусели и вертикальный на экранах с
  // модальным соседом забирают слой перехода: кадр едет за пальцем, а на
  // отпускании пружина доводит переход или возврат. Порог перетаскивания
  // проверяется на каждом отчёте, пока жест никем не забран: на Trip сдвиг в
  // пределах допуска удержания — ещё кандидат на сброс поездки, а не свайп.
  if (f.owner == nullptr && (f.dragStart || f.dragging) &&
      slideAnim.phase == SlideAnim::Phase::Idle &&
      now - f.t0 < 1000 && now - navInput.lastClick > 150) {
    const int32_t dx = f.x - f.x0;
    const int32_t dy = f.y - f.y0;
    bool started = false;
    if (f.horiz) {
      bool holdZone = false;
#if SMARTDASH_FEATURE_SPORT
      const int32_t adx = dx < 0 ? -dx : dx;
      holdZone = screen() == ui::Id::Trip && adx <= trip_hold_shift();
#endif
      if (!holdZone) started = carouselStartDrag(dx < 0 ? 1 : -1);
    } else {
      const ui::Id to = verticalScreen(screen(), dy < 0 ? -1 : 1);
      if (to != screen()) started = modalStartDrag(to, dy < 0 ? 1 : -1);
    }
    if (started) {
      finger_claim(&slideGestureOwner);
      navInput.swipeHandled = true;
      SD_LOG("[UI] swipe %d,%d -> screen %d\n", (int)dx, (int)dy, (int)slideAnim.to);
    }
  }
  if (slideAnim.phase == SlideAnim::Phase::Dragging &&
      f.owner == &slideGestureOwner) {
    if (f.released) {
      slideReleaseDrag(now);
      return;
    }
    if (f.down) {
      const float axisLen =
          (float)(slideAnim.vertical ? SCREEN_HEIGHT : SCREEN_WIDTH);
      const int32_t d = slideAnim.vertical ? (f.y - f.y0) : (f.x - f.x0);
      float o = (float)d;
      // Кадр едет только в сторону выбранного соседа и не дальше оси.
      if (slideAnim.dir > 0) {
        if (o > 0) o = 0;
        if (o < -axisLen) o = -axisLen;
      } else {
        if (o < 0) o = 0;
        if (o > axisLen) o = axisLen;
      }
      slideAnim.spring.x = o;
      slideAnim.spring.target = o;
      slideAnim.spring.v = slideAnim.vertical ? f.vy : f.vx;
      slideAnim.offset = (int32_t)lroundf(o);
    }
    return;
  }

  if (f.down) return;
  if (!f.released) return;
  if (navInput.swipeHandled) return;
  // Жест забрал слой перехода — тап ему, а не навигации.
  if (f.owner) return;

  const int32_t dx = f.x - f.x0;
  const int32_t dy = f.y - f.y0;
  const int32_t adx = dx < 0 ? -dx : dx;
  const int32_t ady = dy < 0 ? -dy : dy;

  const bool isTap = f.tap;
  // Двойной тап распознаётся по паре подряд идущих тапов не дальше 400 мс.
  // Серию собирают Drag (сброс замера) и Nav (смена темы карты): на остальных
  // экранах тап одиночный.
  const bool secondTap = navInput.lastTapAt && now - navInput.lastTapAt <= 400;
  const bool doubleTapScreen =
      (SMARTDASH_FEATURE_SPORT && screen() == ui::Id::Drag) ||
      (SMARTDASH_FEATURE_NAV && screen() == ui::Id::Nav);
  // Удержание на Trip. Сброс выполняется на отпускании, а не в момент порога:
  // так палец сначала видит подсказку RELEASE NOW, а увести палец в сторону до
  // отпускания — значит передумать. Условие пересчитывается по конечному
  // положению пальца, поэтому «отмена» работает буквально. Порог и допуск
  // живут в ui_trip.cpp — там же, где подсказка удержания.
#if SMARTDASH_FEATURE_SPORT
  if (screen() == ui::Id::Trip &&
      trip_hold_reset_gesture(adx, ady, now - f.t0)) {
    // Касание не должно заодно засчитаться тапом и попасть в серию двойных.
    navInput.lastTapAt = 0;
    navInput.lastClick = now;
    SD_LOGln("[UI] trip reset (hold)");
    trip_reset_run();
    return;
  }
#endif
  if (isTap && !doubleTapScreen) navInput.lastTapAt = 0;
  if (isTap && doubleTapScreen && secondTap) {
    // Второй тап за 400 мс; третий не продолжает серию.
    navInput.lastTapAt = 0;
    navInput.lastClick = now;
#if SMARTDASH_FEATURE_SPORT
    if (screen() == ui::Id::Drag) {
      SD_LOGln("[UI] drag reset (double tap)");
      drag_reset_run();
      return;
    }
#endif
#if SMARTDASH_FEATURE_NAV
    if (screen() == ui::Id::Nav) {
      SD_LOGln("[UI] nav theme next (double tap)");
      screen_for(ui::Id::Nav).doubleTap(f.x);
      return;
    }
#endif
  }
  if (isTap) navInput.lastTapAt = now;
  if (isTap && now - navInput.lastClick > 250) {
    navInput.lastClick = now;
    SD_LOG("[UI] tap %d,%d\n", (int)f.x, (int)f.y);
    handle_tap(f.x, f.y);
  }
}

// Разобрать накопленные отсчёты тача. Если отдельной задачи нет (не удалось
// создать), читаем CST816S напрямую в такте UI — экран остаётся рабочим.
void poll_touch() {
  if (!touchQueue) {
    int32_t x = 0, y = 0;
    const uint_fast8_t count = display_get().getTouch(&x, &y);
    process_touch_sample(count > 0, x, y, millis());
    return;
  }
  TouchSample s;
  for (int i = 0; i < TOUCH_QUEUE_LEN; i++) {
    if (xQueueReceive(touchQueue, &s, 0) != pdTRUE) break;
    process_touch_sample(s.down, s.x, s.y, s.ms);
  }
}

// Пин BOOT — резервная кнопка: с модального экрана (ELM/About/Phone) уходит
// на домашний экран, иначе делает один шаг вперёд по карусели доступных экранов.
void poll_button() {
  static bool last = true;
  bool level = digitalRead(BTN_PIN) == LOW;
  if (level && !last && millis() - navInput.lastClick > 250) {
    navInput.lastClick = millis();
    SD_LOGln("[UI] button press");
    bool modal = (SMARTDASH_FEATURE_ELM && screen() == ui::Id::ElmConnect) ||
                 screen() == ui::Id::About ||
                 (SMARTDASH_FEATURE_NAV && screen() == ui::Id::PhoneConnect);
    ui::Id target = modal ? homeScreen() : otherMainScreen(screen());
    if (screenAvailable(target)) switchScreen(target);
  }
  last = level;
}

// --- Переход с перетаскиванием ----------------------------------------------
// Горизонтальный жест на экране карусели и вертикальный на экранах с
// модальным соседом ведут кадр за пальцем: передний экран съезжает по оси,
// второй приезжает на его место. После отпускания пружина доводит смещение до
// перехода (если ушли дальше трети оси или бросили с достаточной скоростью)
// или возвращает кадр назад. Пока кадр смещён, панель собирается из двух
// спрайтов: переднего (уезжающий экран) и заднего (приезжающий). Шов идёт по
// offset, и каждый спрайт выводится только своей видимой половиной.
//
// Задний экран готовится целиком в начале перетаскивания: иначе второй экран
// пришлось бы рисовать уже на глазах.

// Собрать сдвинутый кадр: механика двух спрайтов и обрезка видимых половин
// живёт в композиторе (ui_compositor.cpp). Здесь остаётся только текущее
// смещение анимации.
void slideDraw() {
  ui::slide_blit(display_get(),
                 slideAnim.vertical ? 0 : slideAnim.offset,
                 slideAnim.vertical ? slideAnim.offset : 0);
}

// Сбросить состояние отрисовки: следующий кадр соберётся с нуля. Вызывается
// перед отрисовкой кадра в задний спрайт и после обмена спрайтов: экраны
// перестают «знать», что нарисовано, потому что рисуют уже в другом буфере.
void resetDrawCaches() {
  // Полоса точек больше не описывает панель: экран будет собран заново.
  hideBusyLine();
  for (uint8_t i = 0; i < (uint8_t)ui::Id::Count; i++)
    ui::screen_for((ui::Id)i).invalidate();
}

// Вход на экран кроме отрисовки включает побочные эффекты: Drag начинает замер
// и включает race-режим, Diag включает опрос DTC. Такие кадры нельзя держать
// в кэше заднего спрайта: повторный вход обязан выполнить эффекты заново.
bool screenHasEntryEffects(ui::Id s) { return ui::screen_for(s).entryEffects(); }

// Подготовить второй экран в заднем спрайте. Состояние экрана не меняется:
// рисуем «как будто» мы уже на нём, а enter()/leave() выполнятся при фиксации
// перехода. Кэши виджетов при этом портятся (draw_* пишут в них то, что
// попало в задний спрайт), поэтому перед отрисовкой их сбрасывают; при отмене
// жеста они сбрасываются ещё раз, чтобы передний экран перерисовался заново.
void slidePrepare(ui::Id to) {
  if (!ui::slide_ready()) return;
  slideAnim.backDrawn = false;
  // Кадр уже лежит в заднем спрайте (обратный свайп после предыдущего) — он
  // снят с этого же экрана и не устарел, если прошло немного времени.
  // Перерисовка Dash стоит 41 мс, и делать её на старте анимации незачем.
  // Экраны с побочными эффектами входа кэшировать нельзя.
  if (!screenHasEntryEffects(to) && slideAnim.backValid &&
      slideAnim.backScreen == to &&
      millis() - slideAnim.backAt <= SLIDE_CACHE_MS) {
    return;
  }
  resetDrawCaches();

  // Кадр собирается в задний спрайт и молчит: flush()/flushDirty() из draw_*
  // на панель не попадут, её выведет slideDraw() после подготовки. preview
  // запрещает экрану побочные эффекты до фактического перехода.
  ui::begin_frame(ui::back_canvas(), true, true);
  drawScreenFrame(to, true);
  ui::target_front();
  slideAnim.backDrawn = true;
  if (!screenHasEntryEffects(to)) {
    slideAnim.backValid = true;
    slideAnim.backScreen = to;
    slideAnim.backAt = millis();
  } else {
    // Готовый кадр есть, но повторное открытие экрана без эффектов нельзя.
    slideAnim.backValid = false;
  }
}

// Начать переход с перетаскиванием. vertical — ось перехода, dir: +1 —
// передний кадр едет влево/вверх (к следующему экрану), -1 — вправо/вниз.
// Возвращает false, если переход сейчас не положен.
bool slideStartDrag(ui::Id to, bool vertical, int dir) {
  if (slideAnim.phase != SlideAnim::Phase::Idle) return false;
  const ui::Id from = screen();
  if (from == to || !screenAvailable(from) || !screenAvailable(to)) return false;
  // Пока прошивка записывается, экран About нельзя покидать: экран показывает
  // прогресс, а сброс и возврат радио после ошибки привязаны к этой задаче.
  if (from == ui::Id::About && ota_is_busy()) return false;
  if (!ui::slide_ready()) return false;

  // Состояние экрана не меняется, пока жест не доведёт кадр до соседа:
  // leave(from)/enter(to) выполнятся на фиксации перехода, поэтому отменённый
  // жест не запускает и не отменяет замер Drag и не трогает режимы ELM.
  slidePrepare(to);
  slideAnim.from = from;
  slideAnim.to = to;
  slideAnim.vertical = vertical;
  slideAnim.dir = dir;
  slideAnim.spring = Spring{};
  slideAnim.offset = 0;
  slideAnim.lastDrawn = 0;
  slideAnim.stepAt = millis();
  slideAnim.accum = 0;
  slideAnim.phase = SlideAnim::Phase::Dragging;
  return true;
}

// Начать перетаскивание карусели в сторону dir (+1 — следующий экран
// приезжает справа, -1 — слева). Возвращает false, если жест карусели не
// положен: крутится только карусель (Dash, Trip, Drag, Diag, Nav), модальные
// экраны и About остаются на месте.
bool carouselStartDrag(int dir) {
  const ui::Id from = screen();
  if (!screenAvailable(from) || !ui::screen_for(from).inCarousel()) return false;
  const ui::Id to = carouselMainScreen(from, dir > 0);
  if (to == from || !screenAvailable(to) || !ui::screen_for(to).inCarousel())
    return false;
  return slideStartDrag(to, false, dir);
}

// Начать вертикальное перетаскивание на модальный экран: dir > 0 — передний
// кадр едет вверх (палец вверх), dir < 0 — вниз.
bool modalStartDrag(ui::Id to, int dir) {
  return slideStartDrag(to, true, dir);
}

// Отпустили палец: решаем, переходит кадр к соседу или возвращается, и
// запускаем пружину с сохранённой скоростью пальца. Порог — треть оси экрана
// или бросок от 0.6 оси в секунду в нужную сторону.
void slideReleaseDrag(uint32_t now) {
  if (slideAnim.phase != SlideAnim::Phase::Dragging) return;
  const float axisLen =
      (float)(slideAnim.vertical ? SCREEN_HEIGHT : SCREEN_WIDTH);
  const float targetPx = slideAnim.dir > 0 ? -axisLen : axisLen;
  float progress = slideAnim.spring.x / targetPx;
  if (progress < 0) progress = 0;
  if (progress > 1) progress = 1;
  const float along = slideAnim.dir > 0 ? -slideAnim.spring.v : slideAnim.spring.v;
  const float flick = SLIDE_FLICK_AXIS * axisLen;
  const bool commit = along > flick ||
                      (progress > SLIDE_SWIPE_FRAC && along > -flick);
  slideAnim.spring.target = commit ? targetPx : 0.0f;
  slideAnim.stepAt = now;
  slideAnim.accum = 0;
  slideAnim.phase = SlideAnim::Phase::Settling;
  navInput.lastClick = now;
  SD_LOG("[UI] %s drag dir=%d offset=%d v=%.0f -> %s\n",
         slideAnim.vertical ? "modal" : "carousel", slideAnim.dir,
         (int)slideAnim.offset, along, commit ? "next" : "back");
}

// Довести перетаскивание или пружину на такте UI. Пока фаза не Idle, обычная
// отрисовка экрана не идёт: на панель выводится сдвинутый кадр.
void slideUpdate(uint32_t now) {
  if (slideAnim.phase == SlideAnim::Phase::Idle) return;

  if (slideAnim.phase == SlideAnim::Phase::Settling) {
    static const SpringK k = makeSpringK(SLIDE_RESPONSE, SLIDE_DAMPING);
    // Метка отпускания приходит из очереди тача и может опережать now этого
    // такта; знаковая разность не даёт переполнению превратить её в огромный dt.
    const int32_t elapsedMs = (int32_t)(now - slideAnim.stepAt);
    slideAnim.stepAt = now;
    const float dt = elapsedMs > 0 ? (float)elapsedMs / 1000.0f : 0.0f;
    slideAnim.accum += dt;
    if (slideAnim.accum > 0.1f) slideAnim.accum = 0.1f;
    int steps = (int)(slideAnim.accum * 60.0f);
    slideAnim.accum -= (float)steps / 60.0f;
    for (int i = 0; i < steps; i++) springStep(slideAnim.spring, k);
    if (fabsf(slideAnim.spring.x - slideAnim.spring.target) <= SLIDE_SNAP_PX &&
        fabsf(slideAnim.spring.v) <= SLIDE_SNAP_V) {
      slideAnim.spring.x = slideAnim.spring.target;
      slideAnim.spring.v = 0;
    }
    slideAnim.offset = (int32_t)lroundf(slideAnim.spring.x);

    if (slideAnim.spring.x == slideAnim.spring.target) {
      const bool committed = slideAnim.spring.target != 0.0f;
      const ui::Id from = slideAnim.from;
      const uint32_t doneAt = millis();
      slideAnim.spring = Spring{};
      slideAnim.offset = 0;
      slideAnim.lastDrawn = 0;
      slideAnim.phase = SlideAnim::Phase::Idle;
      if (committed) {
        // Доехали. Меняем спрайты местами: приезжавший экран становится
        // передним, и обычный путь снова работает без швов. Только теперь
        // применяются побочные эффекты перехода — leave(from) → enter(to).
        ui::swap_canvases();
        applyScreenState(slideAnim.to, false);
        slideDraw();          // показать новый экран целиком
        // В заднем спрайте остался кадр, с которого уехали: обратный жест
        // покажет его без подготовки. Свежесть отсчитываем отсюда.
        // Экраны с побочными эффектами входа кэшировать нельзя: повторный вход
        // в Drag обязан снова вызвать drag_begin().
        slideAnim.backScreen = from;
        slideAnim.backValid = !screenHasEntryEffects(from);
        slideAnim.backAt = doneAt;
        // Кэши описывают задний экран, только если его перерисовывали. При
        // попадании в кэш они относятся к уехавшему экрану, который стал
        // задним, поэтому кэши сбрасываются, чтобы передний перерисовался.
        if (!slideAnim.backDrawn) resetDrawCaches();
      } else {
        // Отмена: состояние экрана не менялось, но кэши могли испортиться
        // подготовкой заднего кадра — перерисовываем передний с нуля.
        resetDrawCaches();
        slideDraw();
      }
      slideAnim.backDrawn = false;
      return;
    }
  }

  // Кадр выводим только при изменении смещения, а не каждый такт: вывод
  // полного экрана по QSPI стоит ~18 мс, и на такте 2 мс это съело бы всю
  // UI-задачу.
  if (slideAnim.offset != slideAnim.lastDrawn) {
    slideAnim.lastDrawn = slideAnim.offset;
    slideDraw();
  }
}

// Нарисовать кадр одного экрана в текущий спрайт. Анимации перехода нужно
// нарисовать второй экран заранее, в задний спрайт, ещё до начала движения.
// Побочных эффектов входа здесь больше нет: их выполняет enter() при переходе.
// tick() вызывается, потому что экран рисует не «живое состояние», а свою view:
// без сборки кадр взялся бы из прошлого захода или из нулей. Снимка нет —
// haveSample = false, поэтому автомат замера этот вызов не сдвинет.
void drawScreenFrame(ui::Id s, bool preview) {
  const ui::Frame frame{cur, false, millis(), preview};
  ui::Screen& scr = ui::screen_for(s);
  scr.tick(frame);
  scr.frame(frame);
}

// Побочные эффекты перехода и сброс кэшей — без отрисовки: вход на экран
// (drag_begin, режимы ELM) выполняется один раз и в известном порядке.
// Порядок важен: leave(prev) → enter(next). Иначе drag_cancel() снял бы
// режим race уже после того, как Diag его включил. Переход с перетаскиванием
// вызывает это на фиксации, обычный — сразу.
void applyScreenState(ui::Id next, bool resetCaches) {
  if (screen() == next || !screenAvailable(next)) return;
  const ui::Id prev = screen();
  if (next == ui::Id::ElmConnect) screenState.elmReturn = prev;
  if (next == ui::Id::PhoneConnect) screenState.phoneReturn = prev;
  if (next == ui::Id::About && screenAvailable(prev)) screenState.aboutReturn = prev;
  screenState.cur = next;
  // Серия двойного тапа живёт внутри одного экрана: тап, которым ушли с Drag,
  // не должен «доклеиться» к тапу на About или ELM.
  navInput.lastTapAt = 0;

  ui::screen_for(prev).leave(next);
  ui::screen_for(next).enter(prev);

  if (!resetCaches) return;
  slideInvalidateCache();
  resetDrawCaches();
}

// Сбросить перетаскивание или пружину, если они шли: спрайты и состояние
// экрана должны совпадать.
void slideCancel() {
  slideAnim.phase = SlideAnim::Phase::Idle;
  slideAnim.vertical = false;
  slideAnim.spring = Spring{};
  slideAnim.offset = 0;
  slideAnim.lastDrawn = 0;
  slideAnim.accum = 0;
  slideAnim.backDrawn = false;
}

void switchScreen(ui::Id next) {
  if (screen() == next || !screenAvailable(next)) return;
  if (screen() == ui::Id::About && ota_is_busy()) return;
  slideCancel();
  applyScreenState(next, true);
  drawScreenFrame(screen());
}

}  // namespace

// Инвалидация экрана извне ui.cpp: вместе с кэшем differ сбрасывается и кадр в
// заднем спрайте перехода, или следующий свайп показал бы устаревшую картинку.
void invalidate_screen(ui::Id id) {
  ui::screen_for(id).invalidate();
  slideInvalidateCache();
}

// Таблица экранов. Порядок обязан совпадать с ui::Id: static_assert ниже не даст
// им разъехаться, а обращение идёт по индексу, без поиска. Объекты экранов живут
// в своих файлах (src/ui_<экран>.cpp) — здесь только указатели на них.
static Screen* const kScreens[] = {
    &dash_screen(),  &trip_screen(),  &drag_screen(),  &diag_screen(),
    &nav_screen(),   &about_screen(), &elm_screen(),   &phone_screen(),
};

static_assert(sizeof(kScreens) / sizeof(kScreens[0]) == (size_t)Id::Count,
              "таблица экранов должна совпадать с ui::Id");

// --- Такт UI-задачи --------------------------------------------------------
// Публичный фасад include/ui.h — пять обёрток внизу файла. Сами тела живут
// здесь, внутри ui::internal: такт UI обращается к общему состоянию (cur,
// finger, карусель, кэши экранов) без квалификации, а наружу торчат только
// имена из заголовка.

// Выделить спрайт и сбросить экраны, чтобы первый же кадр собрался с нуля.
static void initUi() {
  pinMode(BTN_PIN, INPUT_PULLUP);
  apply_rotation();  // первый кадр рисуется в нужной ориентации
  apply_brightness();  // сохранённая в NVS яркость подсветки
  ui::compositor_init();
  ui::finger_reset();

  cur = {};
  ui::drop_frame();
#if SMARTDASH_FEATURE_DASH
  boot_sweep_init(gSettings.bootAnim);
  if (boot_sweep_done()) {
    // Анимация отключена: сразу показываем нули.
    cur.rpm = 0;
    cur.speed_kmh = 0;
    cur.coolant_c = 0;
    cur.volt = 0.0f;
  }
#endif
  settingsRedrawPending = false;
#if SMARTDASH_FEATURE_SPORT
  drag_screen_init();
#endif
  // Все экраны начинают с чистого листа: в спрайтах ещё ничего нет.
  for (uint8_t i = 0; i < (uint8_t)ui::Id::Count; i++)
    kScreens[i]->invalidate();
  if (!touchQueue) {
    touchQueue = xQueueCreate(TOUCH_QUEUE_LEN, sizeof(TouchSample));
    if (touchQueue &&
        xTaskCreatePinnedToCore(touchTask, "touch", 3072, nullptr, 2, nullptr, 1) != pdPASS) {
      vQueueDelete(touchQueue);
      touchQueue = nullptr;
    }
  }
}

// Веб-форма сохранила новые значения. Обработка идёт в loopUi(), чтобы не
// рисовать из обработчика HTTP и не гнать полный кадр на каждое поле формы.
static void settingsChanged() {
  settingsRedrawPending = true;
  slideInvalidateCache();
#if SMARTDASH_FEATURE_NAV
  nav_map_set_theme((uint8_t)gSettings.navTheme);
#endif
}

static void webStateChanged() {
  slideInvalidateCache();
  ui::screen_for(ui::Id::About).invalidate();
}

// Основной тик UI. Порядок важен: сначала ввод может сменить экран, затем
// отрисовывается активный. Данные от реального ELM останавливают анимацию.
static void loopUi() {
  uint32_t now = millis();
  uint32_t t = micros();

  // Настройки пришли из веба: сбрасываем кэши виджетов и статики дашборда.
  // Полный кадр нужен, потому что изменились риски и зоны дуги.
  if (settingsRedrawPending) {
    settingsRedrawPending = false;
    apply_rotation();
    apply_brightness();
    slideInvalidateCache();
    ui::request_full_frame();
#if SMARTDASH_FEATURE_DASH
    // Выключение анимации действует сразу, включение — после перезагрузки.
    if (!gSettings.bootAnim) boot_sweep_finish();
#endif
    // Изменились шкала, зоны дуги и подписи: перерисоваться обязан любой экран,
    // а не только тот, что открыт сейчас.
    for (uint8_t i = 0; i < (uint8_t)ui::Id::Count; i++)
      ui::screen_for((ui::Id)i).invalidate();
  }
  perf_add(PERF_UI_SETUP, micros() - t);

  // Тестовый режим имитирует подключённый адаптер: стартовая анимация
  // останавливается, индикатор "ELM OK" загорается.
  const bool sim = sim_is_active();
#if SMARTDASH_FEATURE_ELM
  const bool connected = elm_is_connected() || sim;
#else
  const bool connected = sim;
#endif

  // Забираем новый снимок до обработки ввода: экран замера получит сэмпл с
  // таймштампом, а дашборд — актуальные значения. Источник у снимка свой, но
  // канал один: sim публикует в ту же почту, что и elmTask, поэтому тестовый и
  // живой поток проходят через один и тот же код UI.
  VehicleSample sample;
  bool haveSample = vehicle_take(sample);
  if (haveSample) {
    cur = sample;
#if SMARTDASH_FEATURE_SPORT
    // Поездка копится непрерывно, независимо от открытого экрана. Расход
    // приходит редко (раз в 5 с, медленный слот), флаг hasFuel отделяет «PID не
    // поддерживается» от честного нуля. Состояние линка — из фасада ELM, а не
    // из снимка: снимок приходит и тогда, когда связь только что пропала.
    trip_feed(cur.t_ms, cur.speed_kmh, cur.rpm, cur.coolant_c, cur.volt, connected,
              cur.fuel_lph, cur.hasFuel, cur.fuel_ms,
              cur.engine_load, cur.hasLoad, cur.load_ms);
#endif
  }
#if SMARTDASH_FEATURE_SPORT
  // Раз в 30 с счётчики уходят в NVS: писать пробег в флеш чаще нельзя.
  trip_tick(now);
#endif

  // Команды канала с телефоном разбираются здесь же, в UI-задаче: кольцо
  // отдаёт строку копией, а подсказка навигатора живёт в этой же задаче.
  // Пакет `NV|` обновляет подсказку, `nav end` её гасит, остальное — в журнал.
#if SMARTDASH_FEATURE_NAV
  // Пока прошивка пишется, команды канала не разбираются: иначе оставшиеся в
  // кольце IMG/SCN команды и чанки заново запустили бы декодер фона или рендер
  // карты на время стирания флеша. Подсказка при выключенном канале гаснет
  // как обычно.
  if (!ota_is_busy()) {
    link_cmds_poll();
    nav_map_poll();
    nav_bg_poll();
  }
  nav_track();
#endif

  t = micros();
  const ui::Id screenBeforeInput = screen();
  poll_touch();
  poll_button();
#if SMARTDASH_FEATURE_SPORT
  // Радио у телефона («ELM OFF»): Trip, Drag и Diag без OBD бессмысленны, а
  // свайпами обратно на них не попасть. Если экран открыт в этот момент, уводим
  // его на домашний экран.
  if (radioHeldByPhone() && (screen() == ui::Id::Trip || screen() == ui::Id::Drag ||
                             screen() == ui::Id::Diag)) {
    storage_log("UI screen: phone holds radio, leave %s",
                screen() == ui::Id::Trip ? "trip"
                                         : (screen() == ui::Id::Drag ? "drag" : "diag"));
    switchScreen(homeScreen());
  }
#endif
  perf_add(PERF_UI_INPUT, micros() - t);

  t = micros();
#if SMARTDASH_FEATURE_SPORT
  // Снимок взят до обработки ввода. На входе в Drag он ещё с дашборда: такой
  // сэмпл мог бы сразу прервать замер (ELM LOST) или испортить интерполяцию.
  if (screen() == ui::Id::Drag && screenBeforeInput != ui::Id::Drag) haveSample = false;
#endif

#if SMARTDASH_FEATURE_DASH
  // Стартовая анимация приборов: идёт только пока ELM не подключён и только на
  // экранах, где есть что анимировать. Подключившийся адаптер прерывает её —
  // дальше значения приходят из OBD, а кадр снова выводится кусками.
#if SMARTDASH_FEATURE_SPORT
  const bool sweepAllowed = screen() != ui::Id::Drag && screen() != ui::Id::Diag &&
                            screen() != ui::Id::Trip;
#else
  const bool sweepAllowed = true;
#endif
  boot_sweep_tick(now, sweepAllowed);
#endif

  // Состояние связи живёт в фасаде ELM, а не в снимке, поэтому переход
  // «был линк → линка нет» обрабатывается здесь:
  //  - накопитель поездки обязан сбросить интервал, иначе следующий снимок
  //    начислит пробег по последней скорости за всё время простоя;
  //  - автомат замера должен прервать заезд как LinkLost, иначе он остался бы в
  //    Running и CSV закрылся бы только при возврате на экран.
  const bool linkWas = linkWasConnected;
  linkWasConnected = connected;
  if (linkWas && !connected) {
#if SMARTDASH_FEATURE_SPORT
    trip_feed(0, 0, 0, COOLANT_NO_DATA, 0.0f, false);
    if (screen() == ui::Id::Drag) drag_feed(0, 0, 0, false);
#endif
  }

#if SMARTDASH_FEATURE_ELM && SMARTDASH_FEATURE_NAV
  // Радио перешло к телефону: OBD молчит, и прошлые значения показывать нельзя —
  // иначе нулевой тахометр выглядит как потерянный адаптер.
  const bool phoneHolds = elm_is_paused() && !sim;
  if (phoneHolds != phoneHoldsRadio)
  {
    phoneHoldsRadio = phoneHolds;
    if (phoneHolds)
    {
      cur = VehicleSample();
      ui::request_full_frame();
      storage_log("UI dash cleared: radio held by phone");
    }
  }
#endif

  // Переход с перетаскиванием: пока кадр ведут пальцем или доводит пружина,
  // frame() активного экрана не вызывается — на панель уходят две видимые
  // половины спрайтов. tick() при этом идёт как обычно: экран, с которого
  // уезжают, обязан продолжать принимать сэмплы (замер Drag и его CSV).
  if (slideAnim.phase != SlideAnim::Phase::Idle) {
    slideUpdate(now);
    if (slideAnim.phase != SlideAnim::Phase::Idle) {
      const ui::Frame frame{cur, haveSample, now, false};
      ui::screen_for(screen()).tick(frame);
    }
    perf_add(PERF_UI_DRAW, micros() - t);
    return;
  }

  // Экран получает каждый такт, независимо от того, будет ли кадр: подача
  // сэмплов в автомат замера и режимы ELM обязаны работать и в «тихие» такты.
  // frame() сам решает, что показать: собрать view, сравнить с нарисованным и
  // покрасить разницу. Отдельного due() больше нет.
  ui::Screen& active = ui::screen_for(screen());
  const ui::Frame frame{cur, haveSample, now};
  active.tick(frame);
  active.frame(frame);
  perf_add(PERF_UI_DRAW, micros() - t);
}

// Отладочный переход по имени экрана — для проверки скриншотом. Делает то же,
// что свайп: switchScreen перерисовывает статику и инвалидирует кэши виджетов.
static bool showScreenByName(const char *name)
{
  if (!name)
    return false;
  static const struct
  {
    const char *key;
    ui::Id screen;
  } map[] = {
      {"dash", ui::Id::Dash},
      {"trip", ui::Id::Trip},
      {"drag", ui::Id::Drag},
      {"diag", ui::Id::Diag},
      {"nav", ui::Id::Nav},
      {"phone", ui::Id::PhoneConnect},
      {"elm", ui::Id::ElmConnect},
      {"about", ui::Id::About},
  };
  for (const auto &m : map)
  {
    if (strcmp(name, m.key) == 0)
    {
      if (!screenAvailable(m.screen)) return false;
      switchScreen(m.screen);
      return true;
    }
  }
  return false;
}

static const uint8_t *framebuffer(int *width, int *height)
{ // Спрайты создаются один раз в ui_init() и живут в PSRAM. Вызов допустим только
  // из UI-задачи: так кадр не меняется во время чтения. Отдаётся видимый
  // (передний) буфер.
  LGFX_Sprite* front = ui::front_canvas();
  if (!ui::compositor_ready() || !front) return nullptr;
  if (width) *width = SCREEN_WIDTH;
  if (height) *height = SCREEN_HEIGHT;
  return static_cast<const uint8_t*>(front->getBuffer());
}

}  // namespace internal

Screen& screen_for(Id id) { return *internal::kScreens[(size_t)id]; }

}  // namespace ui

// Публичный фасад include/ui.h. Тонкие обёртки: всё состояние UI-задачи живёт
// в ui::internal, и снаружи к нему доступа нет.

void ui_init() { ui::internal::initUi(); }

void ui_settings_changed() { ui::internal::settingsChanged(); }

void ui_web_state_changed() { ui::internal::webStateChanged(); }

void ui_loop() { ui::internal::loopUi(); }

bool ui_show_screen(const char *name) { return ui::internal::showScreenByName(name); }

const uint8_t *ui_framebuffer(int *width, int *height) {
  return ui::internal::framebuffer(width, height);
}