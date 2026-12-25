/*
 * Оркестратор UI-задачи: такт loop(), ввод, карусель и таблица экранов.
 *
 * Здесь только общая логика: снимок OBD, распознавание жестов, переходы между
 * экранами и анимация карусели. Каждый экран целиком (view, differ, paint,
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
#include "perf.h"
#include "settings.h"
#include "sim.h"
#include "storage.h"
#include "trip.h"
#include "ui_compositor.h"
#include "ui_internal.h"
#include "ui_screen.h"

namespace ui {
namespace internal {

// Снимок OBD и автомат тача живут здесь: их видит любой экран через
// include/ui_internal.h, а пишет только такт UI.
VehicleSample cur;
TouchInput touch;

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

void switchScreen(ui::Id next);  // определено ниже, после анимации карусели

// Анимация карусели: определена ниже, но нужна poll_touch() и loopUi(),
// которые стоят раньше.
bool carouselBegin(ui::Id from, ui::Id to, int dir);
void carouselDraw();
void carouselPrepare(ui::Id to);
bool carouselStep();
void applyScreenState(ui::Id next, bool resetCaches);
void drawScreenFrame(ui::Id s);
void resetDrawCaches();

// phoneHoldsRadio помнит, что Dash уже переведён в «нет данных», пока радио
// держит телефон: снимок обнуляется один раз на переходе, а не каждый такт.
bool phoneHoldsRadio = false; // elm_is_paused() в прошлом такте
// Состояние линка в прошлом такте: нужно, чтобы заметить именно переход
// «был → пропал». Снимок данных этого перехода больше не несёт (connected из
// него убран), а накопителю поездки нужно знать, что интервал разорван.
bool linkWasConnected = false;

// Переход карусели: экран не тащится за пальцем, а проигрывается анимация
// фиксированной длительности — событие свайпа уже поймано, и его направление
// известно. Пока кадр смещён, на панель уходят две обрезанные половины:
// уезжающий кадр из frontSprite и приезжающий из backSprite. Как только
// смещение добито до полной ширины, буферы меняются местами, и обычный путь
// (один спрайт) снова работает без накладных расходов.
//
// Состояния:
//   Idle   — анимации нет, панель показывает frontSprite;
//   Moving — идёт анимация перехода, offset едет к ±SCREEN_WIDTH.
struct CarouselAnim {
  enum class Phase { Idle, Moving };
  Phase phase = Phase::Idle;
  ui::Id from = ui::Id::Dash;   // экран в frontSprite
  ui::Id to = ui::Id::Dash;     // экран в backSprite
  // +1 — следующий экран приезжает справа (свайп влево), -1 — слева.
  int dir = 1;
  int32_t offset = 0;           // смещение переднего кадра, px
  int32_t lastDrawn = 0;        // смещение, уже выведенное на панель
  uint32_t moveStart = 0;
  // Какой экран сейчас лежит в заднем спрайте. После обмена спрайтами там
  // остаётся кадр, с которого уехали, поэтому обратный свайп не требует
  // перерисовки: Dash в спрайт рисуется 41 мс, а Trip — 12.7 мс, и платить
  // это на старте анимации незачем.
  bool backValid = false;
  bool backDrawn = false;      // кэши описывают задний экран (см. carouselPrepare)
  ui::Id backScreen = ui::Id::Dash;
  uint32_t backAt = 0;          // когда задний кадр снят
};
CarouselAnim carousel;

// Длительность перехода. 220 мс — привычный по мобильным ОС темп «смена
// экрана»: движение читается, но ждать его не приходится. Кадр из двух
// обрезанных половин стоит ~18 мс, это ~10 кадров.
constexpr uint32_t CAROUSEL_MOVE_MS = 220;
// Сколько задний кадр считается свежим. Пока он актуален, обратный свайп
// обходится без подготовки: у Dash это 41 мс, и на старте анимации они видны
// как «кадр замер, потом поехал». Дольше держать нельзя: на приезжающем экране
// видны значения с момента съёмки, а они успевают устареть.
constexpr uint32_t CAROUSEL_CACHE_MS = 1500;

// Экран About показывает только данные устройства и кнопку WEB; настройки
// правятся в веб-форме. web_loop() выставляет флаг, ui_loop() инвалидирует
// экраны и перерисовывает кадр.
bool settingsRedrawPending = false;
int appliedRotation = -1;  // уже применённый к панели поворот, градусы
int appliedBrightness = -1;  // уже применённая к подсветке яркость, проценты

// Поворот меняет MADCTL панели и адресацию спрайта, поэтому применяется только
// здесь — в UI-задаче — и всегда сопровождается полной перерисовкой кадра.
void apply_rotation() {
  if (appliedRotation == gSettings.rotation) return;
  appliedRotation = gSettings.rotation;
  display_set_rotation(appliedRotation);
  ui::request_full_frame();
}

// Яркость меняется только уровнем PWM подсветки; перерисовка кадра не нужна.
void apply_brightness() {
  if (appliedBrightness == gSettings.brightness) return;
  appliedBrightness = gSettings.brightness;
  display_set_brightness(appliedBrightness);
}

// Тап-зоны: на ELM — Scan/список, на Phone — Connect/Disconnect, на About —
// только кнопка WEB. Дашборд, Nav, Drag и Diag тапы игнорируют: навигация
// свайпом, а случайное касание не должно меняться радио. Листания уведомлений
// на Nav больше нет: экран показывает одну подсказку навигатора.
//
// Разбор тапа принадлежит экрану: он один знает свою геометрию и свои
// побочные эффекты. Здесь только порядок — модальные экраны первыми, потому что
// их кнопки могут перекрываться с чужими по координатам.
void handle_tap(int32_t x, int32_t y) {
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
// реальными.
void process_touch_sample(bool down, int32_t x, int32_t y, uint32_t now) {
  if (down) {
    if (!touch.pressed) {
      touch.pressed = true;
      touch.swipeHandled = false;
      touch.startX = x;
      touch.startY = y;
      touch.startedAt = now;
    }
    touch.x = x;
    touch.y = y;

    // Определяем свайп сразу после превышения порога, пока палец ещё движется:
    // ожидание отпускания добавляет заметную задержку.
    if (!touch.swipeHandled) {
      int32_t dx = x - touch.startX;
      int32_t dy = y - touch.startY;
      int32_t adx = dx < 0 ? -dx : dx;
      int32_t ady = dy < 0 ? -dy : dy;
      // Новый переход не начинается, пока кадр едет: задний спрайт сейчас
      // наполовину виден, и подготовка в него была бы видна глазом.
      if (now - touch.startedAt < 1000 && now - touch.lastClick > 150 &&
          carousel.phase == CarouselAnim::Phase::Idle) {
        ui::Id target = screen();
        bool vertical = ady >= SWIPE_MIN_PX && ady > adx * SWIPE_RATIO;
        bool horizontal = adx >= SWIPE_MIN_PX && adx > ady * SWIPE_RATIO &&
                          screen() != ui::Id::ElmConnect && screen() != ui::Id::About &&
                          screen() != ui::Id::PhoneConnect;

        if (SMARTDASH_FEATURE_DASH && vertical && dy < 0 &&
            screen() == ui::Id::Dash) {
          target = ui::Id::ElmConnect;
        } else if (SMARTDASH_FEATURE_DASH && vertical && dy > 0 &&
                   screen() == ui::Id::Dash) {
          target = ui::Id::About;
        }
        else if (SMARTDASH_FEATURE_NAV && vertical && dy < 0 &&
                 screen() == ui::Id::Nav)
        {
          target = ui::Id::PhoneConnect;
        }
        else if (SMARTDASH_FEATURE_NAV && vertical && dy > 0 &&
                 screen() == ui::Id::Nav)
        {
          target = ui::Id::About;
        }
        else if (vertical && dy < 0 && screen() == ui::Id::About)
        {
          target = screenState.aboutReturn;
        }
        else if (vertical && dy > 0 && screen() == ui::Id::ElmConnect)
        {
          target = screenState.elmReturn;
        }
        else if (vertical && dy > 0 && screen() == ui::Id::PhoneConnect)
        {
          target = screenState.phoneReturn;
        }
        else if (horizontal)
        {
          // Свайп влево (dx < 0) листает карусель вперёд, вправо — назад.
          target = carouselMainScreen(screen(), dx < 0);
        }

        if (target != screen() && screenAvailable(target)) {
          touch.swipeHandled = true;
          touch.lastClick = now;
          SD_LOG("[UI] swipe %d,%d -> screen %d\n", (int)dx, (int)dy, (int)target);
          // Переход внутри карусели проигрывается анимацией: кадр едет вбок.
          // Если анимация для этого перехода не положена (модальный экран,
          // About), экран меняется сразу.
          const int dir = dx < 0 ? 1 : -1;  // влево — следующий приезжает справа
          if (!carouselBegin(screen(), target, dir)) {
            switchScreen(target);
          }
        }
      }
    }
    return;
  }

  if (!touch.pressed) return;
  touch.pressed = false;

  if (touch.swipeHandled) return;

  int32_t dx = touch.x - touch.startX;
  int32_t dy = touch.y - touch.startY;
  int32_t adx = dx < 0 ? -dx : dx;
  int32_t ady = dy < 0 ? -dy : dy;

  const bool isTap = now - touch.startedAt < 800 && adx < TAP_MAX_SHIFT &&
                     ady < TAP_MAX_SHIFT;
  // Двойной тап распознаётся по паре подряд идущих тапов не дальше 400 мс.
  // Серию собирают Drag (сброс замера) и Nav (смена темы карты): на остальных
  // экранах тап одиночный.
  const bool secondTap = touch.lastTapAt && now - touch.lastTapAt <= 400;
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
      trip_hold_reset_gesture(adx, ady, now - touch.startedAt)) {
    // Касание не должно заодно засчитаться тапом и попасть в серию двойных.
    touch.lastTapAt = 0;
    touch.lastClick = now;
    SD_LOGln("[UI] trip reset (hold)");
    trip_reset_run();
    return;
  }
#endif
  if (isTap && !doubleTapScreen) touch.lastTapAt = 0;
  if (isTap && doubleTapScreen && secondTap) {
    // Второй тап за 400 мс; третий не продолжает серию.
    touch.lastTapAt = 0;
    touch.lastClick = now;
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
      screen_for(ui::Id::Nav).doubleTap(touch.x);
      return;
    }
#endif
  }
  if (isTap) touch.lastTapAt = now;
  if (isTap && now - touch.lastClick > 250) {
    touch.lastClick = now;
    SD_LOG("[UI] tap %d,%d\n", (int)touch.x, (int)touch.y);
    handle_tap(touch.x, touch.y);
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
  if (level && !last && millis() - touch.lastClick > 250) {
    touch.lastClick = millis();
    SD_LOGln("[UI] button press");
    bool modal = (SMARTDASH_FEATURE_ELM && screen() == ui::Id::ElmConnect) ||
                 screen() == ui::Id::About ||
                 (SMARTDASH_FEATURE_NAV && screen() == ui::Id::PhoneConnect);
    ui::Id target = modal ? homeScreen() : otherMainScreen(screen());
    if (screenAvailable(target)) switchScreen(target);
  }
  last = level;
}

// --- Анимация карусели -----------------------------------------------------
// Переход проигрывается после того, как свайп распознан: кадр уезжает вбок за
// 220 мс, следующий приезжает на его место. Пока кадр смещён, панель
// собирается из двух спрайтов: переднего (уезжающий экран) и заднего
// (приезжающий). Шов идёт по offset, и каждый спрайт выводится только своей
// видимой половиной.
//
// Задний экран готовится целиком до начала движения: иначе второй экран
// пришлось бы рисовать уже на глазах.

// Собрать сдвинутый кадр: механика двух спрайтов и обрезка видимых половин
// живёт в композиторе (ui_compositor.cpp). Здесь остаётся только текущее
// смещение анимации.
void carouselDraw() { ui::carousel_blit(display_get(), carousel.offset); }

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
// рисуем «как будто» мы уже на нём. Кэши виджетов при этом портятся (draw_*
// пишут в них то, что попало в задний спрайт), поэтому перед отрисовкой их
// сбрасывают, а после — сбрасывают ещё раз, уже под передний.
void carouselPrepare(ui::Id to) {
  if (!ui::compositor_ready()) return;
  carousel.backDrawn = false;
  // Кадр уже лежит в заднем спрайте (обратный свайп после предыдущего) — он
  // снят с этого же экрана и не устарел, если прошло немного времени.
  // Перерисовка Dash стоит 41 мс, и делать её на старте анимации незачем.
  // Экраны с побочными эффектами входа кэшировать нельзя.
  if (!screenHasEntryEffects(to) && carousel.backValid && carousel.backScreen == to &&
      millis() - carousel.backAt <= CAROUSEL_CACHE_MS) {
    return;
  }
  resetDrawCaches();

  // Кадр собирается в задний спрайт и молчит: flush()/flushDirty() из draw_*
  // на панель не попадут, её выведет carouselDraw() после подготовки.
  ui::begin_frame(ui::back_canvas(), true, true);
  drawScreenFrame(to);
  ui::target_front();
  carousel.backDrawn = true;
  if (!screenHasEntryEffects(to)) {
    carousel.backValid = true;
    carousel.backScreen = to;
    carousel.backAt = millis();
  } else {
    // Готовый кадр есть, но повторно войти на экран без эффектов нельзя.
    carousel.backValid = false;
  }
}

// Начать переход. Возвращает false, если анимация для этого перехода не
// положена: крутится только карусель (Dash, Trip, Drag, Diag, Nav); модальные
// экраны и About едут вбок.
bool carouselBegin(ui::Id from, ui::Id to, int dir) {
  if (!screenAvailable(from) || !screenAvailable(to) ||
      !ui::screen_for(from).inCarousel() || !ui::screen_for(to).inCarousel() ||
      !ui::compositor_ready())
    return false;

  // Сначала побочные эффекты ухода со старого экрана, потом отрисовка нового:
  // иначе drag_cancel() снял бы режим race уже после того, как Diag его включил.
  applyScreenState(to, false);
  carouselPrepare(to);
  carousel.from = from;
  carousel.to = to;
  carousel.dir = dir;
  carousel.offset = 0;
  carousel.lastDrawn = 0;
  carousel.moveStart = millis();
  carousel.phase = CarouselAnim::Phase::Moving;
  return true;
}

// Шаг анимации перехода. Возвращает true, пока кадр ещё едет.
bool carouselStep() {
  if (carousel.phase != CarouselAnim::Phase::Moving) return false;
  const uint32_t now = millis();
  const uint32_t dt = now - carousel.moveStart;
  const int32_t target = carousel.dir > 0 ? -SCREEN_WIDTH : SCREEN_WIDTH;
  if (dt >= CAROUSEL_MOVE_MS) {
    carousel.offset = target;
  } else {
    // ease-in-out: трогается мягко и так же мягко встаёт на место. Линейный
    // проезд на 360 px читается как рывок в начале и удар в конце.
    const float t = (float)dt / (float)CAROUSEL_MOVE_MS;
    const float k = t < 0.5f ? 2.0f * t * t
                             : 1.0f - 2.0f * (1.0f - t) * (1.0f - t);
    carousel.offset = (int32_t)lroundf((float)target * k);
  }

  if (carousel.offset == target) {
    // Доехали. Меняем спрайты местами: приезжавший экран становится передним,
    // и обычный путь снова работает без швов.
    ui::swap_canvases();
    carousel.offset = 0;
    carouselDraw();          // показать новый экран целиком
    // В заднем спрайте остался кадр, с которого уехали: обратный свайп покажет
    // его без подготовки. Свежесть отсчитываем отсюда.
    // Экраны с побочными эффектами входа кэшировать нельзя: повторный вход в
    // Drag обязан снова вызвать drag_begin().
    carousel.backScreen = carousel.from;
    carousel.backValid = !screenHasEntryEffects(carousel.from);
    carousel.backAt = now;
    // Кэши описывают задний экран, только если его перерисовывали. При
    // попадании в кэш они относятся к уехавшему экрану, который стал задним,
    // поэтому кэши сбрасываются, чтобы передний перерисовался.
    if (!carousel.backDrawn) resetDrawCaches();
    carousel.backDrawn = false;
    carousel.phase = CarouselAnim::Phase::Idle;
    return false;
  }

  // Кадр выводим только при заметном сдвиге, а не каждый такт: два обрезанных
  // вывода стоят ~18 мс, и на такте 2 мс это съело бы всю UI-задачу.
  if (carousel.offset != carousel.lastDrawn) {
    carousel.lastDrawn = carousel.offset;
    carouselDraw();
  }
  return true;
}

// Нарисовать кадр одного экрана в текущий спрайт. Анимации карусели нужно
// нарисовать второй экран заранее, в задний спрайт, ещё до начала движения.
// Побочных эффектов входа здесь больше нет: их выполняет enter() при переходе.
// tick() вызывается, потому что экран рисует не «живое состояние», а свою view:
// без сборки кадр взялся бы из прошлого захода или из нулей. Снимка нет —
// haveSample = false, поэтому автомат замера этот вызов не сдвинет.
void drawScreenFrame(ui::Id s) {
  const ui::Frame frame{cur, false, millis()};
  ui::Screen& scr = ui::screen_for(s);
  scr.tick(frame);
  scr.frame(frame);
}

// Побочные эффекты перехода и сброс кэшей — без отрисовки: анимация карусели
// применяет состояние отдельно от рисования кадра, а вход на экран (drag_begin,
// режимы ELM) выполняется один раз и в известном порядке.
// Порядок важен: leave(prev) → enter(next) → подготовка кадра. Иначе
// drag_cancel() снял бы режим race уже после того, как Diag его включил.
void applyScreenState(ui::Id next, bool resetCaches) {
  if (screen() == next || !screenAvailable(next)) return;
  const ui::Id prev = screen();
  if (next == ui::Id::ElmConnect) screenState.elmReturn = prev;
  if (next == ui::Id::PhoneConnect) screenState.phoneReturn = prev;
  if (next == ui::Id::About && screenAvailable(prev)) screenState.aboutReturn = prev;
  screenState.cur = next;
  // Серия двойного тапа живёт внутри одного экрана: тап, которым ушли с Drag,
  // не должен «доклеиться» к тапу на About или ELM.
  touch.lastTapAt = 0;

  ui::screen_for(prev).leave(next);
  ui::screen_for(next).enter(prev);

  if (!resetCaches) return;
  resetDrawCaches();
}

// Сбросить анимацию, если она шла: спрайты и состояние экрана должны совпадать.
void carouselCancel() {
  carousel.phase = CarouselAnim::Phase::Idle;
  carousel.offset = 0;
  carousel.lastDrawn = 0;
}

void switchScreen(ui::Id next) {
  if (screen() == next || !screenAvailable(next)) return;
  carouselCancel();
  applyScreenState(next, true);
  drawScreenFrame(screen());
}

}  // namespace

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
// здесь, внутри ui::internal: такт UI обращается к общему состоянию (cur, touch,
// карусель, кэши экранов) без квалификации, а наружу торчат только имена из
// заголовка.

// Выделить спрайт и сбросить экраны, чтобы первый же кадр собрался с нуля.
static void initUi() {
  pinMode(BTN_PIN, INPUT_PULLUP);
  apply_rotation();  // первый кадр рисуется в нужной ориентации
  apply_brightness();  // сохранённая в NVS яркость подсветки
  ui::compositor_init();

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
#if SMARTDASH_FEATURE_NAV
  nav_map_set_theme((uint8_t)gSettings.navTheme);
#endif
}

static void webStateChanged() { ui::screen_for(ui::Id::About).invalidate(); }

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
  link_cmds_poll();
  nav_track();
  nav_map_poll();
  nav_bg_poll();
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

  // Анимация карусели: пока кадр едет, обычная отрисовка экрана не нужна — на
  // панель уходят две видимые половины спрайтов. Данные продолжают копиться,
  // поэтому после фиксации экран актуален.
  if (carousel.phase != CarouselAnim::Phase::Idle) {
    carouselStep();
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