/*
 * Экран замера разгона (Drag): состояние автомата, таймер и таблица отметок.
 *
 * Сам автомат живёт в src/dragrace.cpp: экран только подаёт ему сэмплы в tick(),
 * пишет CSV заезда и рисует состояние. Полная перерисовка идёт не чаще 100 мс
 * (см. DragScreen::frame) — таблица и сегментная строка дороже differ.
 * Архитектура и контракт экрана — docs/UI_DEV.md; общие имена экранов берут
 * из include/ui_internal.h.
 */
#include "ui_internal.h"

#include <string.h>

#include "config.h"
#include "dragrace.h"
#include "elm327.h"
#include "sim.h"
#include "storage.h"
#include "ui_compositor.h"

namespace ui {
namespace internal {
namespace {

// Состояние экрана замера разгона. Цель фиксированная: замер завершается по
// сбросу оборотов, а результат пишется по реально достигнутой скорости.
uint32_t lastDragDraw = 0;
DragState lastDragState = DragState::Disabled;
bool dragSampleSeen = false;  // был ли хотя бы один сэмпл именно на экране Drag

// "3.10" = 3 с 10 сотых. Для замеров длиннее 100 с — минуты через ':'.
// padSec — дополнить секунды до двух разрядов ("05.35") для поля фиксированной
// ширины: в таблице отметок ведущий ноль не нужен.
void format_cs(uint32_t cs, char* buf, size_t len, bool padSec = false) {
  if (cs >= 10000) {
    snprintf(buf, len, "%u:%02u.%02u", (unsigned)(cs / 6000),
             (unsigned)((cs % 6000) / 100), (unsigned)(cs % 100));
  } else if (padSec) {
    snprintf(buf, len, "%02u.%02u", (unsigned)(cs / 100), (unsigned)(cs % 100));
  } else {
    snprintf(buf, len, "%u.%02u", (unsigned)(cs / 100), (unsigned)(cs % 100));
  }
}

// Сохраняем последний и лучший замер. В общий журнал пишем только итог; все
// сэмплы уже лежат в отдельном CSV заезда.
void saveDragResult() {
  DragResult r = drag_result();
  String line = drag_serialize(r);
  storage_save_drag_last(line);

  // Лучший результат хранится отдельно по целям: время 0-60 не должно
  // считаться рекордом 0-100. Прерванный замер в рекорды не идёт.
  if (r.abort == DragAbort::None) {
    String best = storage_get_drag_best(r.target);
    if (best.length() == 0 || drag_serialized_total(line) < drag_serialized_total(best)) {
      storage_save_drag_best(r.target, line);
    }
  }
  storage_log("DRAG %s", line.c_str());
}

// Экран замера: состояние, живой таймер и таблица отметок 10..100 км/ч.
// Полная перерисовка идёт не чаще 100 мс (`DragScreen::frame`): таблица и
// сегментная строка стоят дороже, чем differ по отдельным полям, поэтому
// разбивать кадр на прямоугольники здесь не нужно.
// Что видно на экране замера: состояние автомата, текущая (или максимальная)
// скорость, время, отметки и признак «данных ещё не было». Единственный вход в
// рисование: differ сравнивает те же поля, которые попадут на панель.
struct DragView {
  uint8_t state = 0;    // DragState числом
  uint8_t abort = 0;    // DragAbort: по нему текст и цвет прерванного заезда
  uint32_t cs = 0;      // время на табло: текущее или пиковое после финиша
  int speed = 0;        // км/ч на табло
  bool haveData = false;  // false — строка скорости вся серая
  bool has[DRAG_MAX_SPLITS] = {};
  uint16_t split_cs[DRAG_MAX_SPLITS] = {};
  uint16_t delta_cs[DRAG_MAX_SPLITS] = {};
};

bool sameDragView(const DragView& a, const DragView& b) {
  if (a.state != b.state || a.abort != b.abort || a.cs != b.cs ||
      a.speed != b.speed || a.haveData != b.haveData)
    return false;
  for (int i = 0; i < DRAG_MAX_SPLITS; i++)
    if (a.has[i] != b.has[i] || a.split_cs[i] != b.split_cs[i] ||
        a.delta_cs[i] != b.delta_cs[i])
      return false;
  return true;
}

void draw_drag_screen(const DragView& v) {
  auto& d = g();
  const DragState st = (DragState)v.state;

  // Заголовок экрана фиксированный: цель заранее не выбирается, а достигнутая
  // скорость выводится вместе со временем в основной строке ниже.
  screenHeader(d, "DRAG MOD", 24, 2);

  const char* stateText = "IDLE";
  uint16_t stateColor = UI_LABEL;
  switch (st) {
    case DragState::Waiting:  stateText = "WAIT IDLE RPM"; stateColor = TFT_ORANGE; break;
    case DragState::Armed:    stateText = "ARMED - GO!";   stateColor = TFT_GREEN;  break;
    case DragState::Running:  stateText = "RUNNING";       stateColor = TFT_GREEN;  break;
    case DragState::Finished: stateText = "DONE";          stateColor = TFT_CYAN;   break;
    case DragState::Aborted:
      stateText = drag_abort_text((DragAbort)v.abort);
      stateColor = TFT_RED;
      break;
    default: break;
  }
  d.setTextColor(stateColor, TFT_BLACK);
  d.drawString(stateText, SCREEN_CENTER_X, 48, 2);

  // В одной строке и текущая (или максимальная) скорость, и время: "055 - 05.35".
  // Слева всегда три разряда, справа четыре (для замеров >99 с — минуты через ':').
  char tbuf[16];
  format_cs(v.cs, tbuf, sizeof(tbuf), true);
  char lineBuf[32];
  snprintf(lineBuf, sizeof(lineBuf), "%03d - %s", v.speed, tbuf);
  const uint16_t off = UI_DIM;
  const uint16_t on = st == DragState::Aborted ? TFT_RED : TFT_WHITE;
  const bool idle = st == DragState::Waiting || st == DragState::Armed;
  draw_seg_line(d, lineBuf, SCREEN_CENTER_X, 90, on, off, !v.haveData, idle);

  // Три равные колонки по 72 px, текст выровнен по центру каждой.
  // Таблица 216 px с полями по 72 px слева и справа — симметрия по центру экрана.
  constexpr int TABLE_LEFT = 72;
  constexpr int TABLE_WIDTH = 216;
  constexpr int COL_W = 72;
  constexpr int COL_SPEED_X = TABLE_LEFT + COL_W / 2;
  constexpr int COL_TIME_X = TABLE_LEFT + COL_W * 3 / 2;
  constexpr int COL_SPLIT_X = TABLE_LEFT + COL_W * 5 / 2;
  constexpr int TABLE_HEADER_Y = 130;
  constexpr int TABLE_FIRST_ROW_Y = 150;

  d.setTextDatum(middle_center);
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString("KM/H", COL_SPEED_X, TABLE_HEADER_Y, 1);
  d.drawString("TIME", COL_TIME_X, TABLE_HEADER_Y, 1);
  d.drawString("SPLIT", COL_SPLIT_X, TABLE_HEADER_Y, 1);
  d.drawFastHLine(TABLE_LEFT, TABLE_HEADER_Y + 10, TABLE_WIDTH, UI_RULE);

  for (int i = 0; i < DRAG_MAX_SPLITS; i++) {
    int k = (i + 1) * DRAG_SPLIT_STEP;
    int y = TABLE_FIRST_ROW_Y + i * 17;

    // Следующая недостигнутая отметка подсвечивается, чтобы было видно цель.
    bool next = st == DragState::Running && !v.has[i] && (i == 0 || v.has[i - 1]);
    uint16_t color = v.has[i] ? (next ? TFT_GREEN : TFT_WHITE) : (next ? TFT_ORANGE : UI_DIM);

    char buf[12];
    snprintf(buf, sizeof(buf), "%d", k);
    d.setTextColor(color, TFT_BLACK);
    d.drawString(buf, COL_SPEED_X, y, 2);

    if (v.has[i]) {
      format_cs(v.split_cs[i], buf, sizeof(buf));
      d.drawString(buf, COL_TIME_X, y, 2);
      format_cs(v.delta_cs[i], buf, sizeof(buf));
      d.drawString(buf, COL_SPLIT_X, y, 2);
    } else {
      d.drawString("--.--", COL_TIME_X, y, 2);
      d.drawString("--.--", COL_SPLIT_X, y, 2);
    }
  }

  d.setTextDatum(middle_center);
  drawSwipeHint(d, "DOUBLE TAP - RESET", 328);
  drawSwipeHint(d, "SWIPE L/R - DASH", 348);
  flush();
}

// Собрать view экрана замера. Источник — автомат и последний снимок: рисование
// ничего не решает, поэтому «что видно» и «что сравниваем» — один объект.
DragView drag_view() {
  DragView v;
  const DragState st = drag_state();
  const DragResult r = drag_result();
  v.state = (uint8_t)st;
  v.abort = (uint8_t)r.abort;

  if (st == DragState::Running) v.cs = drag_elapsed_cs();
  // После финиша оставляем максимум скорости и момент его достижения.
  else if (st == DragState::Finished || st == DragState::Aborted) v.cs = r.peak_cs;

  // До первого сэмпла на Drag не показываем последнее значение с Dash как живое.
  v.speed = dragSampleSeen ? cur.speed_kmh : 0;
  if (st == DragState::Finished || st == DragState::Aborted) v.speed = r.peak_speed;

  // Готовый заезд сохраняется на экране даже после sim off/потери ELM.
  const bool haveResult =
      (st == DragState::Finished || st == DragState::Aborted) && r.peak_speed > 0;
  v.haveData = dragSampleSeen || haveResult;

  for (int i = 0; i < DRAG_MAX_SPLITS; i++) {
    v.has[i] = r.has[i];
    v.split_cs[i] = r.split_cs[i];
    v.delta_cs[i] = r.delta_cs[i];
  }
  return v;
}

}  // namespace

// Двойной тап по экрану замера: прервать заезд и вернуть автомат в ожидание
// холостых, не оставляя незавершённый CSV. Состояние отрисовки живёт здесь же,
// поэтому сброс приходит через этот хук, а не из ui.cpp.
void drag_reset_run() {
  storage_drag_reset();
  drag_begin();
  dragSampleSeen = false;
  elm_set_race_mode(elm_is_connected());
  lastDragState = drag_state();
  storage_log("DRAG RESET");
  // Кадр соберётся в этом же такте: poll_touch() идёт до вызова экрана в
  // ui_loop(), а invalidate() сдвигает отсчёт таймера и сбрасывает drawn-копию.
  invalidate_screen(ui::Id::Drag);
}

// Стартовое состояние экрана замера: после загрузки автомат выключен и сэмплов
// ещё не было, иначе первый же differ сравнил бы кадр с прошлой сессией.
void drag_screen_init() {
  lastDragDraw = 0;
  lastDragState = DragState::Disabled;
  dragSampleSeen = false;
}

// Класс экрана — во внутренней линковке: снаружи виден только аксессор
// drag_screen(), а хуки сброса принадлежат контракту include/ui_internal.h.
namespace {

class DragScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Drag; }
  bool entryEffects() const override { return true; }
  void enter(ui::Id) override {
    drag_begin();
    dragSampleSeen = false;
    elm_set_race_mode(elm_is_connected());
    lastDragState = drag_state();
    lastDragDraw = millis();
    drawnValid_ = false;
  }
  void leave(ui::Id) override {
    // Уходим с экрана посреди заезда: закрываем CSV и сохраняем итог.
    const DragState st = drag_state();
    if (st == DragState::Armed || st == DragState::Running) {
      storage_drag_finish(0, "", true, "Cancelled");
      const String line = drag_serialize(drag_result());
      storage_save_drag_last(line);
      storage_log("DRAG %s,CANCELLED", line.c_str());
    }
    drag_cancel();
    elm_set_race_mode(false);
    dragSampleSeen = false;
    drawnValid_ = false;
  }
  void invalidate() override {
    drawnValid_ = false;
    // Сброс замера (двойной тап) обязан отразиться в этом же такте: ограничение
    // 100 мс только уменьшает частоту кадров в Running, откладывать сброс ему
    // нечего.
    lastDragDraw = millis() - repaintMs();
  }
  // Частота кадра в Running: таймер тикает каждые 10 мс, но таблица и
  // сегментная строка дороже differ по прямоугольникам, поэтому строку
  // обновляем не чаще 100 мс. Вне Running кадр нужен только при смене картинки.
  static constexpr uint32_t repaintMs() { return 100; }

  void tick(const ui::Frame& f) override;
  void frame(const ui::Frame& f) override {
    if (drawnValid_) {
      // Ничего не изменилось: кадр не нужен вовсе.
      if (sameDragView(drawn_, view_)) return;
      // Пока автомат ведёт заезд, таблица и строка времени обновляются не чаще
      // 100 мс: каждый сэмпл меняет только доли секунды.
      if (drag_state() == DragState::Running &&
          f.now - lastDragDraw < repaintMs())
        return;
    }
    lastDragDraw = f.now;
    draw_drag_screen(view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  DragView view_{};
  DragView drawn_{};
  bool drawnValid_ = false;
};

void DragScreen::tick(const ui::Frame& f) {
  // Кадр для перетаскивания: показываем состояние сразу после входа
  // (drag_begin), не трогая автомат, CSV и режим ELM — экран ещё не открыт.
  if (f.preview) {
    view_ = DragView{};
    view_.state = (uint8_t)DragState::Waiting;
    return;
  }
  // Профиль опроса следует за подключением: если ELM инициализировался уже
  // после входа на Drag, флаг race-mode иначе остался бы выключенным.
  elm_set_race_mode(true);
  // Экран замера работает только с реальными снимками (ELM или тест через
  // USB Serial): без данных автомат не двигается.
  if (f.haveSample && f.sample.t_ms != 0) {
    const VehicleSample& s = f.sample;
    dragSampleSeen = true;
    // Только новый снимок: повторная подача того же t_ms не двигает автомат
    // (время холостых не накапливается и пересечения отметок не считаются).
    const DragState before = drag_state();
    // «Есть связь» для автомата замера — по фасаду ELM, а не по снимку:
    // снимок с нулевыми значениями приходит и при живом линке, и наоборот.
    drag_feed(s.t_ms, s.rpm, s.speed_kmh, elm_is_connected() || sim_is_active());
    // Все сэмплы от Armed до финиша идут в отдельный CSV заезда; в общий
    // ELM-журнал попадает только итог.
    if (before == DragState::Armed || before == DragState::Running) {
      storage_drag_sample(s.t_ms, s.t_tx_ms, s.t_rx_ms, s.rpm, s.speed_kmh,
                          before == DragState::Armed ? "ARM" : "RUN");
    }
  }

  DragState st = drag_state();
  if (st != lastDragState) {
    if (st == DragState::Armed && lastDragState == DragState::Waiting) {
      storage_drag_begin(drag_result().target, f.sample.t_ms);
    }
    if (st == DragState::Aborted && drag_result().abort == DragAbort::NoLaunch) {
      // Разгазовка на месте: ни одной отметки не пройдено. Удаляем начатый
      // CSV и возвращаемся к ожиданию холостых без записи в NVS и журнал.
      storage_drag_reset();
      drag_begin();
      dragSampleSeen = false;
      st = drag_state();
    } else if (st == DragState::Finished || st == DragState::Aborted) {
      DragResult r = drag_result();
      String splits;
      for (int i = 0; i < DRAG_MAX_SPLITS; i++) {
        if (i) splits += "|";
        splits += r.has[i] ? String(r.split_cs[i]) : String("-1");
      }
      storage_drag_finish(r.total_cs, splits.c_str(), st == DragState::Aborted,
                          drag_abort_text(r.abort));
      saveDragResult();
    }
    lastDragState = st;
    // Кадр соберётся в этом же такте: differ увидит новый state в view.
    lastDragDraw = f.now - repaintMs();
  }

  // View строится после подачи сэмпла: таймер и отметки должны отражать тот
  // снимок, который автомат только что принял.
  view_ = drag_view();
}

}  // namespace

Screen& drag_screen() {
  static DragScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
