/*
 * Экран поездки (Trip): счётчики, расход и удержание для сброса.
 *
 * Счётчики копит src/trip.cpp независимо от открытого экрана; здесь только
 * view и отрисовка. Перерисовка идёт по изменению видимого изображения
 * (сравнение TripView с нарисованной копией), а не по таймеру. Удержание пальца
 * распознаёт trip_hold_reset_gesture(), а исполняет сброс trip_reset_run().
 * Архитектура и контракт экрана — docs/UI_DEV.md; общие имена экранов берут
 * из include/ui_internal.h.
 */
#include "ui_internal.h"

#include <math.h>
#include <string.h>

#include "config.h"
#include "settings.h"
#include "trip.h"
#include "ui_compositor.h"

namespace ui {
namespace internal {
namespace {

// --- Экран поездки (Trip) --------------------------------------------------
// Компоновка под круглый экран 360x360:
//
//             TRIP MOD
//            018.1 km          <- пробег, золотом, seven-segment
//   ─────────────────────     <- разделитель
//    104      58      6.2
//   MAX km/h  AVG km/h  AVG L/100km
//    0:21          5241
//  ENGINE TIME    MAX RPM
//    108°        14.1
//  MAX COOLANT  MIN VOLTS
//       HOLD TO RESET
//     SWIPE L/R - DASH
//
// Первая строка — три колонки: скорость и расход нужны чаще всего; время
// двигателя и обороты — вторая строка, температура и напряжение — третья.
// Заголовок постоянный, «нет данных» видно по прочеркам вместо чисел. Уровня
// топлива и заряда в OBD у Dunk нет, поэтому вместо выдуманного остатка бака
// внизу подсказка про свайпы.
//
// Пробег набран тем же процедурным seven-segment рендером, что скорость на Dash
// и таймер на Drag (draw_seg_digit()). Остальные значения идут обычными шрифтами
// LovyanGFX: на TRIP важна плотность — семь значений в три строки влезают только
// так. Font4 (26 px) для значений и Font0 (6x8) для подписей.
// #D4A448 в RGB565 — 0xD529 (213,165,74).
constexpr uint16_t TRIP_GOLD = 0xD529;
constexpr uint16_t TRIP_RED = TFT_RED;      // перегрев/просадка, как на Dash
// Колонки. В первой строке их три, в остальных — две: три делят экран ровно
// (72 / 180 / 288, средняя под пробегом), нижние ряды стоят по 116 и 243.
constexpr int TRIP_COL_1 = 72;
constexpr int TRIP_COL_2 = 180;
constexpr int TRIP_COL_3 = 288;
constexpr int TRIP_COL_L = 116;
constexpr int TRIP_COL_R = 243;
// Ряды сетки. Шаг 56 px, подпись — на 22 px ниже значения (Font4 занимает
// 26 px, Font0 — 8 px).
constexpr int TRIP_ROW1_Y = 140;
constexpr int TRIP_ROW1_LABEL_Y = 162;
constexpr int TRIP_ROW2_Y = 194;
constexpr int TRIP_ROW2_LABEL_Y = 216;
constexpr int TRIP_ROW3_Y = 248;
constexpr int TRIP_ROW3_LABEL_Y = 270;
// Подсказки под сеткой. Между подписью последнего ряда (270) и «HOLD TO RESET»
// остаётся 28 px — больше, чем между рядами, иначе подсказка читалась бы как
// ещё одна подпись сетки.
constexpr int TRIP_HOLD_Y = 308;
constexpr int TRIP_SWIPE_Y = 328;
// Удержание для сброса: короче срабатывало бы от случайного касания.
constexpr uint32_t TRIP_HOLD_MS = 1200;
// Порог, после которого подсказка начинает реагировать («KEEP HOLDING»).
// Меньше порога сброса, иначе текст менялся бы ровно в момент отпускания.
// 400 мс — дольше обычного тапа.
constexpr uint32_t TRIP_HOLD_HINT_MS = 400;
// Допуск смещения пальца за время удержания. Больше FINGER_TAP_SHIFT (24): за
// 1.2 с рука сдвигается, но это ещё не свайп.
constexpr int TRIP_HOLD_SHIFT = 40;

// Состояние удержания на экране поездки. Сброс срабатывает на отпускании,
// поэтому подсказка ведёт палец в три шага: Idle — обычный текст, Hint —
// «держи дальше», Ready — «можно отпускать». Считается по текущему положению
// пальца: увести палец в сторону — значит передумать.
enum class TripHold { Idle, Hint, Ready };

// Пробег — тот же процедурный seven-segment рендер, что таймер на экране замера:
// цифра 24×36, сегмент 4 px, шаг 3 px, знакоместо точки 12 px. Поле постоянной
// ширины — четыре разряда и точка между третьим и четвёртым: до 100 км
// показываются километры и десятые («018.1»), дальше целые километры («9999»).
// Точка занимает своё знакоместо и в целом режиме, иначе группа цифр прыгала бы
// вбок на первой же сотне.
constexpr int TRIP_SEG_W = 24;
constexpr int TRIP_SEG_H = 36;
constexpr int TRIP_SEG_T = 4;
constexpr int TRIP_SEG_GAP = 3;    // как у разрядов таймера на Drag
constexpr int TRIP_SEG_DOT = 12;   // знакоместо точки, как у '.' в draw_seg_line
constexpr int TRIP_SEG_Y = 75;     // центр цифр по вертикали

// Разряды и режим поля. Ведущие нули не выбрасываются: под ними остаются серые
// нули, поэтому поле одной ширины и не читается как пустое. Золотом горит первая
// ненулевая цифра и всё правее неё; при нулевом счётчике горит разряд десятых.
// Пробег — процедурный seven-segment: сотни метров, то есть ровно то, что
// видно. Десятые километра — младший разряд, поэтому метры в рисование не
// попадают и кадр не перерисовывается от невидимых изменений.
void drawTripDistance(lgfx::LGFX_Device& d, uint32_t dist100, int centerX) {
  uint8_t digit[4];
  bool tenths;
  if (dist100 < 1000u) {
    const uint32_t kms = dist100 / 10u;   // 0…99
    digit[0] = 0;                         // сотни всегда нуль: поле не уже
    digit[1] = (uint8_t)((kms / 10u) % 10u);
    digit[2] = (uint8_t)(kms % 10u);
    digit[3] = (uint8_t)(dist100 % 10u);
    tenths = true;
  } else {
    uint32_t kms = dist100 / 10u;
    if (kms > 9999u) kms = 9999u;   // переполнение снимает уже накопитель
    digit[0] = (uint8_t)((kms / 1000u) % 10u);
    digit[1] = (uint8_t)((kms / 100u) % 10u);
    digit[2] = (uint8_t)((kms / 10u) % 10u);
    digit[3] = (uint8_t)(kms % 10u);
    tenths = false;
  }

  // Ведущие нули рисуются серым нулём: поле всегда одной ширины и не читается
  // как «пусто». Горит первая ненулевая цифра и всё правее неё, а в режиме
  // десятых ещё и единицы километров: без них нулевой пробег выглядел бы как
  // «.0». В режиме целых километров целая часть — все четыре разряда.
  const int lastIntDigit = tenths ? 2 : 3;
  int firstInk = lastIntDigit;
  for (int i = 0; i < lastIntDigit; ++i) {
    if (digit[i] != 0) {
      firstInk = i;
      break;
    }
  }

  static const char* const units = "km";
  constexpr int UNIT_GAP = 8;
  // Поле центрируется по цифрам, а не по группе с подписью: цифры — это
  // показание, и они должны стоять ровно под заголовком, как скорость на Dash.
  const int fieldW = 4 * TRIP_SEG_W + 3 * TRIP_SEG_GAP + TRIP_SEG_DOT;
  const int left = centerX - fieldW / 2;
  const int top = TRIP_SEG_Y - TRIP_SEG_H / 2;
  constexpr int STEP = TRIP_SEG_W + TRIP_SEG_GAP;

  for (int i = 0; i < 4; ++i) {
    const int x = left + i * STEP + (i == 3 ? TRIP_SEG_DOT : 0);
    const bool leadZero = i < firstInk && digit[i] == 0;
    draw_seg_digit(d, x, top, TRIP_SEG_W, TRIP_SEG_H, TRIP_SEG_T,
                   leadZero ? 0 : digit[i], leadZero ? UI_LABEL : TRIP_GOLD,
                   UI_DIM);
  }
  if (tenths) {
    // Точка по нижней кромке цифр, как '.' в draw_seg_line. Цвет всегда
    // золотой: она стоит между целой частью и десятыми, а десятые — последний
    // разряд поля, то есть ведущим нулём быть не могут.
    d.fillCircle(left + 3 * STEP + TRIP_SEG_DOT / 2,
                 top + TRIP_SEG_H - TRIP_SEG_T / 2, TRIP_SEG_T / 2, TRIP_GOLD);
  }

  // «km» обычным шрифтом и серым, как подписи сетки: единицы — не показание.
  // По нижней кромке цифр: чернила Font2 занимают строки 3…14 из 16, поэтому
  // центр строки на 6 px выше низа цифр.
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.setTextDatum(lgfx::middle_left);
  d.drawString(units, left + fieldW + UNIT_GAP, top + TRIP_SEG_H - 6, &fonts::Font2);
  d.setTextDatum(lgfx::middle_center);
}

// Время работы двигателя: «0:21» — минуты и секунды. После часа — «1:02:03».
void formatTripTime(uint32_t ms, char* out, size_t len) {
  const uint32_t total_s = ms / 1000u;
  const uint32_t s = total_s % 60u;
  const uint32_t m = (total_s / 60u) % 60u;
  const uint32_t h = total_s / 3600u;
  if (h) {
    snprintf(out, len, "%u:%02u:%02u", (unsigned)h, (unsigned)m, (unsigned)s);
  } else {
    snprintf(out, len, "%u:%02u", (unsigned)m, (unsigned)s);
  }
}

// Что сейчас видно на экране поездки. Счётчики меняются на каждом сэмпле
// (пробег — по метрам), поэтому сравнивается именно видимое изображение:
// десятая километра, секунда времени, любой из максимумов и состояние
// подсказки сброса. Это и ключ перерисовки, и единственный вход в рисование —
// отдельного набора условий больше нет (docs/UI_DEV.md).
struct TripView {
  uint32_t dist100;  // пробег в сотнях метров — то, что видно на экране
  uint32_t seconds;  // время двигателя
  uint16_t max_speed;
  uint16_t max_rpm;
  int16_t max_coolant;
  uint16_t min_volt_dv;
  uint16_t fuel_x10;    // видимый расход; 0, пока он не показывается
  bool fuelMissing;     // «--» вместо числа: нет данных или мало расстояния
  uint8_t avg_speed;
  uint8_t hold;         // TripHold как число: 0/1/2
};

// Источник данных (ELM/симуляция/нет связи) в view не входит: на экране его не
// видно, а «нет данных» выражается прочерками; иначе кадр перерисовывался бы при
// каждом переподключении адаптера.
TripView trip_view(const TripStats& st, TripHold hold) {
  TripView v;
  v.dist100 = st.distance_m / 100u;
  v.seconds = st.engine_ms / 1000u;
  v.max_speed = st.max_speed;
  v.max_rpm = st.max_rpm;
  v.max_coolant = st.max_coolant;
  v.min_volt_dv = st.min_volt_dv;
  // Меньше 100 м с известным расходом на экране выглядит как «--», поэтому всё
  // это в view одно состояние: иначе кадр перерисовывался бы от каждой десятой
  // литра, пока значение ещё не показывается.
  v.fuelMissing = st.fuel_dist_m < 100u || !st.hasFuel;
  v.fuel_x10 = v.fuelMissing ? 0 : st.avg_l100_x10;
  v.avg_speed = st.avg_speed;
  v.hold = (uint8_t)hold;
  return v;
}

bool sameTripView(const TripView& a, const TripView& b) {
  return a.dist100 == b.dist100 && a.seconds == b.seconds &&
         a.max_speed == b.max_speed && a.max_rpm == b.max_rpm &&
         a.max_coolant == b.max_coolant && a.min_volt_dv == b.min_volt_dv &&
         a.fuel_x10 == b.fuel_x10 && a.fuelMissing == b.fuelMissing &&
         a.avg_speed == b.avg_speed && a.hold == b.hold;
}

// Значения сетки. Номера kind общие с tripValueMissing() и таблицей TRIP_CELLS:
// 0 — время, 1 — средняя скорость, 2 — максимальная, 3 — максимальные обороты,
// 4 — температура, 5 — напряжение, 6 — средний расход.
// Скорости целые км/ч без единиц, они в подписи; вольты и расход — с одной
// десятой, как на Dash.
void formatTripValue(int kind, const TripView& v, char* out, size_t len) {
  switch (kind) {
    case 0: formatTripTime(v.seconds * 1000u, out, len); break;
    case 1: snprintf(out, len, "%u", (unsigned)v.avg_speed); break;
    case 2: snprintf(out, len, "%u", (unsigned)v.max_speed); break;
    // Обороты — просто числом, без разделителя тысяч: в плотной сетке запятая
    // читалась бы как десятичный разделитель.
    case 3: snprintf(out, len, "%u", (unsigned)v.max_rpm); break;
    case 4: snprintf(out, len, "%d", (int)v.max_coolant); break;
    case 6:
      snprintf(out, len, "%u.%u", (unsigned)(v.fuel_x10 / 10u),
               (unsigned)(v.fuel_x10 % 10u));
      break;
    default:  // 5 — MIN VOLTS
      snprintf(out, len, "%u.%u", (unsigned)(v.min_volt_dv / 10),
               (unsigned)(v.min_volt_dv % 10));
      break;
  }
}

// Значение ещё не накоплено: прочерк вместо нуля. Ноль как «максимум» выглядит
// как показание, а не как отсутствие данных.
bool tripValueMissing(int kind, const TripView& v) {
  switch (kind) {
    case 4: return v.max_coolant <= COOLANT_NO_DATA;
    case 5: return v.min_volt_dv == 0;
    case 0: return v.seconds == 0;
    // Расход неизвестен, пока не набралось 100 м с известным расходом или пока
    // ЭБУ вообще не отдаёт 015E/0110. Ноль при известном расходе — честное
    // «0.0»: двигатель работал, машина не ехала.
    case 6: return v.fuelMissing;
    default:
      return v.seconds == 0 && v.max_rpm == 0 && v.dist100 == 0;
  }
}

TripHold tripHoldState() {
  if (screen() != ui::Id::Trip || !finger.down) return TripHold::Idle;
  const int32_t dx = finger.x - finger.x0;
  const int32_t dy = finger.y - finger.y0;
  const int32_t adx = dx < 0 ? -dx : dx;
  const int32_t ady = dy < 0 ? -dy : dy;
  if (adx >= TRIP_HOLD_SHIFT || ady >= TRIP_HOLD_SHIFT) return TripHold::Idle;
  const uint32_t held = millis() - finger.t0;
  if (held >= TRIP_HOLD_MS) return TripHold::Ready;
  return held >= TRIP_HOLD_HINT_MS ? TripHold::Hint : TripHold::Idle;
}

// Одна ячейка сетки: что за показатель, где стоит и как подписан. Таблица вместо
// двух вложенных циклов, потому что строки разной длины (3 + 2 + 2): раскладка
// читается целиком, а не собирается из i % 2 и i / 2.
struct TripCell {
  int kind;         // индекс в formatTripValue()/tripValueMissing()
  int x;            // центр колонки
  int y;            // центр значения
  int labelY;       // центр подписи
  const char* text; // подпись
};

// Порядок строк — «что нужнее в дороге»: скорость и расход сверху, время
// двигателя и пиковые обороты под ними, температура и питание внизу.
constexpr TripCell TRIP_CELLS[] = {
    {2, TRIP_COL_1, TRIP_ROW1_Y, TRIP_ROW1_LABEL_Y, "MAX km/h"},
    {1, TRIP_COL_2, TRIP_ROW1_Y, TRIP_ROW1_LABEL_Y, "AVG km/h"},
    {6, TRIP_COL_3, TRIP_ROW1_Y, TRIP_ROW1_LABEL_Y, "AVG L/100km"},
    {0, TRIP_COL_L, TRIP_ROW2_Y, TRIP_ROW2_LABEL_Y, "ENGINE TIME"},
    {3, TRIP_COL_R, TRIP_ROW2_Y, TRIP_ROW2_LABEL_Y, "MAX RPM"},
    {4, TRIP_COL_L, TRIP_ROW3_Y, TRIP_ROW3_LABEL_Y, "MAX COOLANT"},
    {5, TRIP_COL_R, TRIP_ROW3_Y, TRIP_ROW3_LABEL_Y, "MIN VOLTS"},
};

void draw_trip_screen(const TripView& v) {
  auto& d = g();
  const TripHold hold = (TripHold)v.hold;

  // Заголовок постоянный, как «DRAG MOD» на экране замера: MOD — от «mode».
  screenHeader(d, "TRIP MOD", 24, 2);

  // Пробег — процедурный seven-segment того же размера, что таймер на экране
  // замера (см. drawTripDistance()). Центр 75: цифры идут 57…93, то есть по
  // 17 px до заголовка (он доходит до 40) и до разделителя на 110 — число стоит
  // ровно посередине оставшейся полосы.
  drawTripDistance(d, v.dist100, SCREEN_CENTER_X);

  drawRule(d, 110, 70, 220);

  for (const TripCell& cell : TRIP_CELLS) {
    char val[16];
    uint16_t color = TFT_WHITE;
    if (tripValueMissing(cell.kind, v)) {
      snprintf(val, sizeof(val), "--");
      color = UI_LABEL;
    } else {
      formatTripValue(cell.kind, v, val, sizeof(val));
      // Красный только там, где он значит проблему: перегрев и просадка
      // питания по тем же порогам, что иконки на главном экране.
      if (cell.kind == 4 && v.max_coolant > gSettings.coolantHigh) color = TRIP_RED;
      if (cell.kind == 5 &&
          v.min_volt_dv < (uint16_t)lroundf(gSettings.voltLow * 10.0f))
        color = TRIP_RED;
    }
    d.setTextColor(color, TFT_BLACK);
    d.drawString(val, cell.x, cell.y, &fonts::Font4);
    // Знак «°» у температуры — цветом значения, как на Dash: он часть числа, а
    // не подписи. Font4 рисует отдельный символ градуса как «?», поэтому кружок
    // дорисовывается вручную справа от цифр.
    if (cell.kind == 4 && !tripValueMissing(4, v)) {
      const int w = d.textWidth(val, &fonts::Font4);
      d.drawCircle(cell.x + w / 2 + 5, cell.y - 9, 4, color);
      d.drawCircle(cell.x + w / 2 + 5, cell.y - 9, 3, color);
    }
    d.setTextColor(UI_LABEL, TFT_BLACK);
    d.drawString(cell.text, cell.x, cell.labelY, 1);
  }

  // Сброс — удержанием, поэтому подсказка стоит под данными, а не кнопкой:
  // случайное касание не должно обнулять поездку. Пока палец на экране, текст
  // проходит три состояния, чтобы 1.2 с ожидания не выглядели как «экран не
  // отвечает»: сначала приглашение, потом «держи дальше», и только когда
  // отпускание уже сбросит — «отпускай».
  static const char* const holdText[3] = {"HOLD TO RESET", "KEEP HOLDING", "RELEASE NOW"};
  const bool holdReady = hold == TripHold::Ready;
  d.setTextColor(holdReady ? TFT_ORANGE : UI_LABEL, TFT_BLACK);
  d.drawString(holdText[(int)hold], SCREEN_CENTER_X, TRIP_HOLD_Y, 1);
  drawSwipeHint(d, "SWIPE L/R - DASH", TRIP_SWIPE_Y, UI_DIM);

  flush();
}

class TripScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Trip; }
  void invalidate() override { drawnValid_ = false; }
  void tick(const ui::Frame&) override {
    // Подсказка сброса меняется по времени удержания, поэтому view строится на
    // каждом такте, а не только когда пришёл снимок.
    view_ = trip_view(trip_stats(), tripHoldState());
  }
  void frame(const ui::Frame&) override {
    // Перерисовка по изменению видимого изображения, а не по таймеру.
    if (drawnValid_ && sameTripView(drawn_, view_)) return;
    draw_trip_screen(view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  TripView view_{};    // что видно сейчас
  TripView drawn_{};   // что нарисовано: compare и paint говорят об одном
  bool drawnValid_ = false;
};

}  // namespace

// Распознавание жеста сброса: палец больше TRIP_HOLD_MS в любой точке экрана и
// со смещением меньше TRIP_HOLD_SHIFT. Порог и допуск — часть экрана, поэтому
// решение принимается здесь, а сам сброс исполняет ui.cpp: ему принадлежит
// защита от дребезга и серия двойных тапов.
bool trip_hold_reset_gesture(int32_t adx, int32_t ady, uint32_t heldMs) {
  return heldMs >= TRIP_HOLD_MS && adx < TRIP_HOLD_SHIFT &&
         ady < TRIP_HOLD_SHIFT;
}

int trip_hold_shift() { return TRIP_HOLD_SHIFT; }

void trip_reset_run() {
  trip_reset();
  // Кадр перерисуется в этом же такте: poll_touch() идёт до вызова экрана в
  // ui_loop(), а invalidate() заставляет его собрать view заново. Отдельный
  // немедленный кадр дал бы вторую полную передачу 252 КБ по QSPI.
  invalidate_screen(ui::Id::Trip);
}

Screen& trip_screen() {
  static TripScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
