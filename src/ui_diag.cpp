/*
 * Экран диагностики (Diag): кольцо секторов с показателями и коды DTC.
 *
 * Сектор получает значение, цвет и долю дуги в DiagView; differ сравнивает
 * строки и цвета, поэтому новое показание перерисовывает только свой сектор и
 * свою дугу. Разбор DTC — в драйвере ELM, здесь только снимок.
 * Архитектура и контракт экрана — docs/UI_DEV.md; общие имена экранов берут
 * из include/ui_internal.h.
 */
#include "ui_internal.h"

#include <math.h>
#include <string.h>

#include "config.h"
#include "elm327.h"
#include "settings.h"
#include "sim.h"
#include "ui_compositor.h"

namespace ui {
namespace internal {
namespace {

// --- Экран диагностики -----------------------------------------------------
// Компоновка повторяет приборную панель:
//   - в центре окружность радиусом 90 — статус DTC;
//   - вокруг неё 9 секторов с показателями; в каждом блок «подпись / значение»
//     стоит горизонтально, подпись мелкая серая сверху, значение крупнее и
//     цветное под ней;
//   - по внешнему периметру сектора — толстая дуга, длина которой соответствует
//     значению в своём диапазоне;
//   - нижний слот кольца (52° внизу, между COOLANT и VOLT) отдан подсказкам:
//     состояние связи с ELM и напоминание про свайп.
// Кольцо неравномерное: верхний сектор оборотов шире остальных (44°), чтобы
// пятизначное «12000» в Font4 влезало между кругом и дугой. Подсказкам нужен
// ещё более широкий слот. Поэтому нижний слот занимает 52°, обороты — 44°, а
// оставшиеся 264° делятся поровну между восемью метриками (по 33°).
// Статика (окружность и приглушённые дуги) рисуется один раз; при изменении
// значения перерисовываются только его блок и его дуга. Профиль опроса
// включается только пока экран открыт, а сам DTC приходит раз в 5 с из elmTask.

constexpr int DIAG_SECTOR_COUNT = 9;
constexpr float DIAG_HINT_DEG = 52.0f;    // нижний слот под подсказки
constexpr float DIAG_RPM_DEG = 44.0f;     // верхний сектор оборотов шире прочих
constexpr float DIAG_SEG_DEG = 33.0f;     // остальные восемь секторов
constexpr int DIAG_RPM_IDX = 4;           // индекс сектора оборотов в списке
// Кольцо начинается у левого края нижнего слота и идёт по часовой стрелке:
// левая половина снизу вверх (COOLANT, INTAKE, TPS, THROTL), сверху RPM,
// правая половина сверху вниз (SPEED, LOAD, ADV, VOLT), затем снова слот.
constexpr float DIAG_RING_START = 90.0f + DIAG_HINT_DEG * 0.5f;  // 116°
constexpr float DIAG_SEG_GAP = 6.0f;      // промежуток между дугами соседей
constexpr int DIAG_CENTER_R = 90;         // диаметр центральной окружности = 1/2 экрана
// Блок «подпись + значение» одного сектора. Значение — Font4 (26 px), подпись —
// Font0 (8 px). Высота 38 px = 8 + зазор 4 + 26, плюс 1 px стирания по краям.
// Ширина у каждого сектора своя: она берётся по худшему содержимому своего
// сектора (значение по максимуму шкалы или подпись, если она длиннее) плюс 2 px
// запаса, иначе широкий блок вылезал бы за сектор в дугу.
constexpr int DIAG_BLOCK_R = 125;
constexpr int DIAG_BLOCK_W[DIAG_SECTOR_COUNT] = {
    44,  // COOLANT  «215» / подпись COOLANT — по 42 px
    38,  // INTAKE   «-40» / подпись INTAKE
    44,  // TPS      «100» — 42 px
    44,  // THROTL   «100» — 42 px
    72,  // RPM      «12000» — 70 px
    44,  // SPEED    «100» / подпись SPEED
    44,  // LOAD     «100»
    59,  // ADV      «-10.5» — 57 px
    51,  // VOLT     «19.9» — 49 px
};
constexpr int DIAG_BLOCK_H = 38;
constexpr int DIAG_LABEL_DY = -15;        // подпись — над значением
constexpr int DIAG_VALUE_DY = 6;
// Дуга значения — по внешнему периметру. Наружный радиус упирается в край
// экрана (180 − 175 = 5 px), внутренний задаёт толщину 10 px.
constexpr int DIAG_ARC_R_IN = 165;
constexpr int DIAG_ARC_R_OUT = 175;
constexpr int DIAG_ARC_CAP = (DIAG_ARC_R_OUT - DIAG_ARC_R_IN) / 2;  // 5 — скругление концов
constexpr uint8_t DIAG_ARC_DIM = 22;      // яркость незаполненной части, %
// Подсказки в нижнем слоте: две строки по центру круга. Статус связи — Font2,
// напоминание про свайп — Font0. Обе опущены ниже центральной окружности, чтобы
// не задевать блоки COOLANT/VOLT.
constexpr int DIAG_HINT_Y1 = 126;         // смещение от центра: состояние связи
constexpr int DIAG_HINT_Y2 = 156;         // и напоминание про свайп

// Два байта DTC по SAE J2012: биты 15-14 — категория P/C/B/U, биты 13-12 —
// старший разряд номера, затем младшая полубайта старшего байта (биты 11-8) и
// целиком младший байт: 0x0133 -> P0133.
void formatDtcCode(uint16_t code, char* out, size_t len) {
  static const char kind[4] = {'P', 'C', 'B', 'U'};
  snprintf(out, len, "%c%X%X%02X", kind[(code >> 14) & 3],
           (code >> 12) & 3, (code >> 8) & 0xF, code & 0xFF);
}

// Начало и ширина сектора i. Кольцо идёт по часовой стрелке от левого края
// нижнего слота. Сектор оборотов шире остальных, поэтому его ширина берётся из
// DIAG_RPM_DEG.
float diagSectorFrom(int i) {
  float a = DIAG_RING_START;
  for (int k = 0; k < i; k++) a += (k == DIAG_RPM_IDX ? DIAG_RPM_DEG : DIAG_SEG_DEG);
  return a + DIAG_SEG_GAP * 0.5f;
}
float diagSectorTo(int i) {
  return diagSectorFrom(i) + (i == DIAG_RPM_IDX ? DIAG_RPM_DEG : DIAG_SEG_DEG) - DIAG_SEG_GAP;
}
float diagSectorCenter(int i) {
  return (diagSectorFrom(i) + diagSectorTo(i)) * 0.5f;
}

void diagPos(float deg, int r, int& x, int& y) {
  const float a = deg * (float)M_PI / 180.0f;
  x = SCREEN_CENTER_X + (int)lroundf(cosf(a) * (float)r);
  y = SCREEN_CENTER_Y + (int)lroundf(sinf(a) * (float)r);
}

const char* diagSectorLabel(int i) {
  static const char* const labels[DIAG_SECTOR_COUNT] = {
      "COOLANT", "INTAKE", "TPS", "THROTL", "RPM", "SPEED", "LOAD", "ADV", "VOLT"};
  return labels[i];
}

// Что сейчас видно на экране диагностики: по сектору — готовая строка, цвет и
// процент дуги, плюс состояние связи и картинка центра. Это одновременно ключ
// перерисовки и вход в рисование: differ сравнивает view, а не отдельный кэш,
// который надо не забыть обновить (docs/UI_DEV.md). Готовые строки здесь не
// случайно: экран диагностики перерисовывается посекторно, и сравнивать надо
// именно то, что попадёт на панель.
struct DiagView {
  char text[DIAG_SECTOR_COUNT][12] = {};
  uint16_t color[DIAG_SECTOR_COUNT] = {};  // цвет значения (у температуры/вольт — по порогам)
  uint8_t pct[DIAG_SECTOR_COUNT] = {};
  uint8_t link = 0;     // 0 — нет связи, 1 — ELM, 2 — симуляция
  uint8_t dtcKind = 0;  // как в diagDtcKind(): 1…5
  uint8_t dtcCount = 0; // сколько кодов показано/есть
  uint16_t dtcCodes[4] = {};
};

bool sameDiagView(const DiagView& a, const DiagView& b) {
  if (a.link != b.link || a.dtcKind != b.dtcKind || a.dtcCount != b.dtcCount)
    return false;
  for (int i = 0; i < DIAG_SECTOR_COUNT; i++)
    if (a.color[i] != b.color[i] || a.pct[i] != b.pct[i] ||
        strcmp(a.text[i], b.text[i]) != 0)
      return false;
  for (int i = 0; i < 4; i++)
    if (a.dtcCodes[i] != b.dtcCodes[i]) return false;
  return true;
}

// Дуга сектора со скруглёнными концами: fillArc концы не скругляет, кружки по
// краям дают «каплю», как на приборной панели, и убирают срез на стыке яркой и
// приглушённой частей. Секторы ADV и VOLT переходят через 360°; fillArc заливает
// меньший клин между двумя лучами, а сектор всегда уже 180°, поэтому обёртка
// через ноль ничего не ломает.
void diagArcSpan(float fromDeg, float toDeg, uint16_t color) {
  auto& d = g();
  if (toDeg <= fromDeg) return;
  d.fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_ARC_R_OUT, DIAG_ARC_R_IN,
            fromDeg, toDeg, color);
  const int rMid = (DIAG_ARC_R_IN + DIAG_ARC_R_OUT) / 2;
  int x, y;
  diagPos(fromDeg, rMid, x, y);
  d.fillCircle(x, y, DIAG_ARC_CAP, color);
  diagPos(toDeg, rMid, x, y);
  d.fillCircle(x, y, DIAG_ARC_CAP, color);
}

// Приглушённая дуга на весь сектор — фон для яркой части значения. При смене
// значения её перерисовывают, чтобы стереть старую яркую часть, когда показатель
// уменьшился.
//
// Перед заливкой кольцо сектора стирается чёрным на 1 px шире с обеих сторон:
// fillArc красит с допуском ±0.5 px, а кружки-капли по концам дуги достают до
// rIn − 0.5, поэтому яркая часть оставляет за пределами базы кайму в 1 px.
// Стирание расширено по углу на DIAG_ARC_CAP_DEG: половина капли выступает за
// конец дуги. Расширение меньше свободной середины зазора (6° − 2.04° капли
// соседа), поэтому чужие концы не задеваются.
constexpr float DIAG_ARC_CAP_DEG =
    DIAG_ARC_CAP * 180.0f / ((float)M_PI * ((DIAG_ARC_R_IN + DIAG_ARC_R_OUT) * 0.5f));
constexpr float DIAG_ARC_ERASE_PAD_DEG = DIAG_ARC_CAP_DEG + 0.6f;

void diagArcBase(int i) {
  auto& d = g();
  const float from = diagSectorFrom(i);
  const float to = diagSectorTo(i);
  d.fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_ARC_R_OUT + 1, DIAG_ARC_R_IN - 1,
            from - DIAG_ARC_ERASE_PAD_DEG, to + DIAG_ARC_ERASE_PAD_DEG, TFT_BLACK);
  diagArcSpan(from, to, rpmColor(TFT_WHITE, DIAG_ARC_DIM));
}

// Статичный фон: чёрный экран, обводка центрального круга и приглушённые дуги
// всех секторов. Полностью покрывает экран, поэтому нужен полный кадр.
void draw_diag_static() {
  auto& d = g();
  d.fillScreen(TFT_BLACK);
  d.drawCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_CENTER_R, UI_RULE);
  for (int i = 0; i < DIAG_SECTOR_COUNT; i++) diagArcBase(i);
  ui::request_full_frame();
}

// Значение одного сектора: строка, доля для дуги и цвет. Диапазоны подобраны
// по рабочим значениям Honda Dunk; неподдерживаемый PID даёт прочерк и пустую
// дугу. Порядок case соответствует diagSectorLabel().
void diagSectorValue(int i, bool live, char* out, size_t len, float& frac,
                     uint16_t& color) {
  auto spans = [&](float v, float lo, float hi) {
    const float f = (v - lo) / (hi - lo);
    frac = f <= 0.0f ? 0.0f : (f >= 1.0f ? 1.0f : f);
  };
  frac = 0.0f;
  bool hasData = live;
  switch (i) {
    case 0:  // температура ОЖ
      color = temp_status_color(cur.coolant_c);
      hasData = live && cur.coolant_c > COOLANT_NO_DATA;
      if (!hasData) break;
      snprintf(out, len, "%d", cur.coolant_c);
      spans((float)cur.coolant_c, 0.0f, 120.0f);
      break;
    case 1:  // температура воздуха на входе
      // Пороги Diag, а не дашборда: на впуске норма ниже, чем в системе ОЖ.
      color = intake_status_color(cur.intake_c);
      hasData = live && cur.hasIntake;
      if (!hasData) break;
      snprintf(out, len, "%d", cur.intake_c);
      spans((float)cur.intake_c, -20.0f, 80.0f);
      break;
    case 2:  // абсолютное положение дроссельной заслонки
      color = TFT_ORANGE;
      hasData = live && cur.hasThrottle;
      if (!hasData) break;
      snprintf(out, len, "%d", (int)lroundf(cur.throttle));
      spans(cur.throttle, 0.0f, 100.0f);
      break;
    case 3:  // относительное положение дроссельной заслонки
      color = TFT_ORANGE;
      hasData = live && cur.hasThrottleRel;
      if (!hasData) break;
      snprintf(out, len, "%d", (int)lroundf(cur.throttle_rel));
      spans(cur.throttle_rel, 0.0f, 100.0f);
      break;
    case 4:  // обороты
      // Те же зоны, что на главном экране: зелёная, оранжевая, красная.
      color = rpm_zone_color(rpm_zone_index(cur.rpm));
      if (!live) break;
      snprintf(out, len, "%d", cur.rpm);
      spans((float)cur.rpm, 0.0f, (float)gSettings.rpmMax);
      break;
    case 5:  // скорость
      color = TFT_ORANGE;
      if (!live) break;
      snprintf(out, len, "%d", cur.speed_kmh);
      spans((float)cur.speed_kmh, 0.0f, 100.0f);
      break;
    case 6:  // расчётная нагрузка на двигатель
      color = TFT_ORANGE;
      hasData = live && cur.hasLoad;
      if (!hasData) break;
      snprintf(out, len, "%d", (int)lroundf(cur.engine_load));
      spans(cur.engine_load, 0.0f, 100.0f);
      break;
    case 7:  // угол опережения зажигания
      color = TFT_ORANGE;
      hasData = live && cur.hasTiming;
      if (!hasData) break;
      snprintf(out, len, "%.1f", cur.timing_adv);
      spans(cur.timing_adv, -10.0f, 45.0f);
      break;
    default:  // напряжение
      color = volt_status_color(cur.volt);
      hasData = live && cur.volt > 0.0f;
      if (!hasData) break;
      snprintf(out, len, "%.1f", cur.volt);
      spans(cur.volt, 8.0f, 16.0f);
      break;
  }
  if (!hasData) {
    snprintf(out, len, "--");
    color = UI_LABEL;
  }
}

// Центральный блок: статус сохранённых кодов (Mode 03) и состояние связи.
// Возвращает ключ картинки, чтобы вызывающий сравнил его с нарисованным.
// dtcLive = есть реальный адаптер: симуляция Mode 03 не эмулирует, поэтому в ней
// центр честно показывает DTC N/A, а не вечное «ждём ответ».
uint8_t diagDtcKind(bool dtcLive, bool haveDtc, const ElmDtcInfo& dtc) {
  if (!dtcLive) return 1;                                       // DTC N/A
  if (!haveDtc || dtc.state == ElmDtcState::Unknown) return 2;  // ждём первый ответ
  if (dtc.state == ElmDtcState::NoData ||
      (dtc.state == ElmDtcState::Ok && dtc.count == 0))
    return 3;                                                   // кодов нет
  if (dtc.state == ElmDtcState::Ok) return 4;                   // коды найдены
  return 5;                                                     // адаптер не ответил
}

// Источник DTC для центра. В симуляции Mode 03 ответить нечем, поэтому
// подменённый снимок важнее реального; вне неё работает обычный путь.
bool diagTakeDtc(ElmDtcInfo& out) {
  if (sim_is_dtc_overridden()) return sim_get_dtc(out);
  return elm_get_dtc(out);
}

void draw_diag_center(const DiagView& v) {
  auto& d = g();
  const uint8_t kind = v.dtcKind;

  d.fillCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_CENTER_R - 1, TFT_BLACK);
  d.drawCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_CENTER_R, UI_RULE);
  addDirtyRect(SCREEN_CENTER_X - DIAG_CENTER_R, SCREEN_CENTER_Y - DIAG_CENTER_R,
               DIAG_CENTER_R * 2 + 1, DIAG_CENTER_R * 2 + 1);
  d.setTextDatum(middle_center);

  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString("STORED DTC", SCREEN_CENTER_X, SCREEN_CENTER_Y - 46, 1);

  // Строки короткие намеренно: длинная фраза в Font2 не влезает в круг вместе с
  // двумя рядами кодов. Состояние связи вынесено в нижний слот кольца.
  const char* dtcText;
  uint16_t dtcColor;
  switch (kind) {
    case 1:  dtcText = "DTC N/A";    dtcColor = UI_LABEL; break;
    case 2:  dtcText = "WAIT...";    dtcColor = TFT_ORANGE;       break;
    case 3:  dtcText = "NO CODES";   dtcColor = TFT_GREEN;        break;
    case 4:  dtcText = "DTC FOUND";  dtcColor = TFT_RED;          break;
    default: dtcText = "NO ANSWER";  dtcColor = TFT_ORANGE;       break;
  }
  d.setTextColor(dtcColor, TFT_BLACK);
  d.drawString(dtcText, SCREEN_CENTER_X, SCREEN_CENTER_Y - 20, 2);

  // Коды — сеткой 2×2 под статусом, тем же шрифтом Font2. Что не влезло,
  // показывает счётчик. Непарный последний код центрируется.
  const uint8_t shown = (kind == 4) ? (v.dtcCount > 4 ? 4 : v.dtcCount) : 0;
  for (uint8_t i = 0; i < shown; i++) {
    char code[8];
    formatDtcCode(v.dtcCodes[i], code, sizeof(code));
    const bool rowEnds = (i + 1 >= shown);           // последний код в наборе
    const bool oddRow = ((i / 2) * 2 + 2 > shown);   // в его ряду только один
    int x;
    if (rowEnds && oddRow) x = SCREEN_CENTER_X;      // одинокий — по центру
    else x = (i % 2 == 0) ? SCREEN_CENTER_X - 34 : SCREEN_CENTER_X + 34;
    const int y = SCREEN_CENTER_Y + (i < 2 ? 14 : 36);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString(code, x, y, 2);
  }
  if (shown && v.dtcCount > shown) {
    char buf[16];
    snprintf(buf, sizeof(buf), "+%u MORE", (unsigned)(v.dtcCount - shown));
    d.setTextColor(UI_LABEL, TFT_BLACK);
    // Отступ от нижнего ряда кодов: нижняя точка строки (+66) остаётся внутри
    // круга r=90.
    d.drawString(buf, SCREEN_CENTER_X, SCREEN_CENTER_Y + 62, 1);
  }
}

// Блок одного сектора: подпись сверху, значение под ней. Позиция фиксирована,
// поэтому при смене значения достаточно стереть прямоугольник целиком — так не
// остаётся хвостов от более длинного прошлого числа.
void draw_diag_block(int i, const char* text, uint16_t color) {
  auto& d = g();
  int x, y;
  diagPos(diagSectorCenter(i), DIAG_BLOCK_R, x, y);
  const int w = DIAG_BLOCK_W[i];
  const int bx = x - w / 2;
  const int by = y - DIAG_BLOCK_H / 2;
  d.fillRect(bx - 1, by - 1, w + 2, DIAG_BLOCK_H + 2, TFT_BLACK);
  addDirtyRect(bx - 1, by - 1, w + 2, DIAG_BLOCK_H + 2);
  d.setTextDatum(middle_center);
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString(diagSectorLabel(i), x, y + DIAG_LABEL_DY, 1);
  d.setTextColor(color, TFT_BLACK);
  // Font4 (26 px) крупнее встроенного Font2; Font2 ×2 не подходит — «12000» в
  // нём занимает 80 px и не влезает между кругом и дугой.
  d.drawString(text, x, y + DIAG_VALUE_DY, 4);
}

// Нижний слот кольца: состояние связи с адаптером и напоминание про свайп.
// Дуги у него нет, поэтому он не входит в цикл показателей. Стирается только
// прямоугольник самого текста: по краям слота стоят блоки COOLANT/VOLT.
void draw_diag_hints(uint8_t link) {
  auto& d = g();
  const int y1 = SCREEN_CENTER_Y + DIAG_HINT_Y1;
  const int y2 = SCREEN_CENTER_Y + DIAG_HINT_Y2;

  const char* linkText = link == 2 ? "SIMULATION" : (link == 1 ? "ELM OK" : "ELM OFFLINE");
  const uint16_t linkColor =
      link == 2 ? TFT_ORANGE : (link == 1 ? TFT_GREEN : UI_LABEL);
  static const char* const swipeText = "SWIPE L/R - DASH";

  // Ширины считаются по худшему случаю: статус меняется ("ELM OK" короче
  // "ELM OFFLINE"), и стирать надо по самой длинной строке, иначе останется хвост.
  const int wStatus = d.textWidth("ELM OFFLINE", &fonts::Font2);
  const int hStatus = d.fontHeight(&fonts::Font2);
  const int wSwipe = d.textWidth(swipeText, &fonts::Font0);
  const int hSwipe = d.fontHeight(&fonts::Font0);

  auto erase = [&](int centerX, int centerY, int w, int h) {
    const int x = centerX - w / 2 - 2;
    const int y = centerY - h / 2 - 2;
    d.fillRect(x, y, w + 4, h + 4, TFT_BLACK);
    addDirtyRect(x, y, w + 4, h + 4);
  };
  erase(SCREEN_CENTER_X, y1, wStatus, hStatus);
  erase(SCREEN_CENTER_X, y2, wSwipe, hSwipe);

  d.setTextDatum(middle_center);
  d.setTextColor(linkColor, TFT_BLACK);
  d.drawString(linkText, SCREEN_CENTER_X, y1, &fonts::Font2);
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString(swipeText, SCREEN_CENTER_X, y2, &fonts::Font0);
}

// Собрать view экрана диагностики: ровно то, что видно. Источник данных
// (адаптер, симуляция, DTC) спрашивается здесь один раз, чтобы ключ и рисование
// не разошлись.
DiagView diag_view() {
  DiagView v;
  const bool simMode = sim_is_active();
  const bool linked = elm_is_connected();
  const bool live = simMode || linked;
  v.link = simMode ? 2 : (linked ? 1 : 0);
  // DTC приходит только от реального адаптера (Mode 03). В симуляции ответа
  // нет, поэтому центр показывает "DTC N/A" — если только состояние не задано
  // вручную командой "sim dtc ...", тогда оно считается живым.
  const bool dtcLive = linked || sim_is_dtc_overridden();

  for (int i = 0; i < DIAG_SECTOR_COUNT; i++) {
    float frac;
    diagSectorValue(i, live, v.text[i], sizeof(v.text[i]), frac, v.color[i]);
    v.pct[i] = (uint8_t)lroundf(frac * 100.0f);
  }

  ElmDtcInfo dtc;
  const bool haveDtc = diagTakeDtc(dtc);
  v.dtcKind = diagDtcKind(dtcLive, haveDtc, dtc);
  v.dtcCount = v.dtcKind == 4 ? dtc.count : 0;
  for (uint8_t i = 0; i < 4; i++)
    v.dtcCodes[i] = i < v.dtcCount ? dtc.codes[i] : (uint16_t)0;
  return v;
}

// Нарисовать экран по view. prev == nullptr — кадр с нуля: сначала статика, затем
// всё остальное. Иначе каждый сектор, подсказки и центр обновляются только при
// изменении своего куска картинки: снимок OBD приходит 10 раз в секунду, а
// меняется в нём обычно одно-два значения.
void draw_diag_screen(const DiagView* prev, const DiagView& v) {
  const bool fresh = prev == nullptr;
  if (fresh) draw_diag_static();

  for (int i = 0; i < DIAG_SECTOR_COUNT; i++) {
    if (fresh || strcmp(prev->text[i], v.text[i]) != 0 ||
        prev->color[i] != v.color[i]) {
      draw_diag_block(i, v.text[i], v.color[i]);
    }

    if (fresh || prev->pct[i] != v.pct[i]) {
      // Сначала приглушённая дуга на весь сектор, затем яркая на долю значения:
      // так уменьшение значения не оставляет старых пикселей.
      const float a0 = diagSectorFrom(i);
      const float a1 = diagSectorTo(i);
      diagArcBase(i);
      diagArcSpan(a0, a0 + (a1 - a0) * ((float)v.pct[i] / 100.0f), v.color[i]);
      // Дуга с каплями выходит за углы сектора на радиус капли, поэтому
      // «грязный» прямоугольник считается по расширенным границам — ровно тем
      // же, что и стирание в diagArcBase(), иначе на панели останется кайма.
      markRingDirty(a0 - DIAG_ARC_ERASE_PAD_DEG, a1 + DIAG_ARC_ERASE_PAD_DEG,
                    DIAG_ARC_R_IN - DIAG_ARC_CAP, DIAG_ARC_R_OUT + DIAG_ARC_CAP,
                    DIAG_ARC_CAP + 1);
    }
  }

  // Подсказки в нижнем слоте зависят только от состояния связи.
  if (fresh || prev->link != v.link) draw_diag_hints(v.link);

  // Центр — по «ключу картинки»: статус, число кодов и сами коды.
  bool centerChanged = fresh || prev->dtcKind != v.dtcKind ||
                       prev->dtcCount != v.dtcCount;
  if (!centerChanged) {
    for (uint8_t i = 0; i < 4; i++)
      if (prev->dtcCodes[i] != v.dtcCodes[i]) centerChanged = true;
  }
  if (centerChanged) draw_diag_center(v);

  flushDirty();
}

class DiagScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Diag; }
  bool entryEffects() const override { return true; }
  void enter(ui::Id) override {
    // Race и diag взаимно исключаются в elmTask: race важнее для замера.
    elm_set_diag_mode(true);
    // В спрайте лежит предыдущий экран, поэтому следующий кадр собирается с
    // нуля: статика и все значения, иначе секторы лягут на чужие пиксели.
    drawnValid_ = false;
  }
  void leave(ui::Id) override {
    // DTC опрашивается только пока экран открыт; уходя, сбрасываем список.
    elm_set_diag_mode(false);
    // Кадр в спрайте устарел: вернувшись, экран обязан собраться заново.
    drawnValid_ = false;
  }
  void invalidate() override { drawnValid_ = false; }
  void tick(const ui::Frame& f) override {
    // Держим флаг включённым: если ELM инициализировался уже после входа на
    // экран, профиль применится на ближайшем такте elmTask. Кадр для
    // перетаскивания (preview) экран ещё не открывает.
    if (!f.preview) elm_set_diag_mode(true);
    // Снимок OBD приходит не каждый такт, поэтому view строится и здесь.
    view_ = diag_view();
  }
  void frame(const ui::Frame&) override {
    // Полный кадр по расписанию не нужен: изменения находит сравнение view, а
    // DTC входит в view, поэтому новый код перерисует центр сразу.
    if (drawnValid_ && sameDiagView(drawn_, view_)) return;
    draw_diag_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  DiagView view_{};    // что видно сейчас
  DiagView drawn_{};   // что нарисовано: compare и paint говорят об одном
  bool drawnValid_ = false;
};

}  // namespace

Screen& diag_screen() {
  static DiagScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
