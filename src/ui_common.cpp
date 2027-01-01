/*
 * Общие примитивы отрисовки приборной панели.
 *
 * Дуга RPM, сегментные цифры и маски, нижний блок и индикатор «идёт попытка»
 * одинаковы на нескольких экранах, поэтому живут здесь, а не в файле первого
 * экрана, которому понадобились. Экраны (src/ui_<экран>.cpp) получают эти имена
 * через include/ui_internal.h; спрайты и вывод кадра — в ui_compositor.cpp.
 *
 * Всё это вызывается только из UI-задачи и рисует в ui::target() — спрайт
 * текущего кадра.
 */
#include "ui_internal.h"

#include <math.h>
#include <string.h>

#include "battery_icon.h"
#include "busy_dots.h"
#include "config.h"
#include "elm327.h"
#include "font_digits.h"
#include "segment_digits.h"
#include "settings.h"
#include "sim.h"
#include "snowflake_icon.h"
#include "temp_icon.h"
#include "ui_aa.h"
#include "ui_compositor.h"

namespace ui {
namespace internal {

// Внешняя дуга индикатора. Центр (180,180); старт 150° ставит ноль внизу слева,
// разворот 240° заканчивается внизу справа. Дуга сплошная.
constexpr int RPM_ARC_R_OUT = 176;
constexpr int RPM_ARC_R_IN = 160;
constexpr float RPM_ARC_START = 150.0f;  // всего 240 градусов
constexpr float RPM_ARC_SWEEP = 240.0f;

// Красный указатель на горящем конце заливки: радиальная полоска, выступающая
// за внутренний и внешний край дуги. Внутрь она заходит дальше, чем наружу.
constexpr uint16_t RPM_MARKER_COLOR = TFT_RED;
constexpr int RPM_MARKER_W = 4;        // толщина по касательной
constexpr int RPM_MARKER_EXTEND_OUT = 2;  // выступ наружу
constexpr int RPM_MARKER_EXTEND_IN = 9;   // выступ внутрь до внешнего края шкалы RPM (r=150)
constexpr int RPM_MARKER_R_OUT = RPM_ARC_R_OUT + RPM_MARKER_EXTEND_OUT;  // 178
constexpr int RPM_MARKER_R_IN = RPM_ARC_R_IN - RPM_MARKER_EXTEND_IN;     // 151
// Растр fillArc захватывает радиус r ± 0.5 px. Чтобы стирание выступа не
// задевало саму дугу (176/160), чёрные полосы идут 177..178 и 159..151.
constexpr int RPM_ERASE_OUT_IN = RPM_ARC_R_OUT + 1;
constexpr int RPM_ERASE_IN_OUT = RPM_ARC_R_IN - 1;
// Незаполненная часть дуги окрашивается приглушённым цветом своей зоны:
// яркая заливка оборотов рисуется поверх неё.

// Отдельная внутренняя шкала: риски каждые 1000 об/мин, цифры каждые 2000.
// Меньший радиус делает её читаемой и не задевает закрашенную дугу.
constexpr int RPM_SCALE_R_OUT = 150;
constexpr int RPM_SCALE_R_IN = 138;
constexpr int RPM_SCALE_TICK_PX = 2;
constexpr int RPM_SCALE_LABEL_R = 122;
constexpr uint16_t RPM_SCALE_COLOR = 0x8044;  // #820826, тёмно-красная шкала с рисками

// Стираемая область вокруг цифр. По бокам и сверху запас есть, снизу его почти
// нет: под разрядами сразу начинается подпись "km/h", и щедрый отступ снизу
// срезал бы её верх.
constexpr int SPEED_CLEAR_PAD_X = 7;
constexpr int SPEED_CLEAR_PAD_TOP = 6;
constexpr int SPEED_CLEAR_PAD_BOTTOM = 2;

// ЖК-блок в стиле Honda Dunk: окно 206x56, утопленное в чёрную рамку.
// Фон — приглушённый желтоватый «old-school LCD», символы — чёрные сегменты;
// погашенные сегменты чуть темнее.
constexpr int BOTTOM_X = 77;
constexpr int BOTTOM_Y = 259;
constexpr int BOTTOM_W = 206;
constexpr int BOTTOM_H = 56;
constexpr uint16_t LCD_BG_COLOR = 0xFD80;        // #FFB300, оранжевая подсветка
constexpr uint16_t LCD_SEG_OFF_COLOR = 0xDCC0;   // #D99A00, погашенные сегменты
constexpr uint16_t LCD_EDGE_DARK = 0x7AA0;       // #7A5400, тёмная кромка по всему периметру
// Эффект утопления делается внутри окна: подсветка у краёв чуть темнее, к
// центру переходит в основной оранжевый. Снаружи рамки нет.
constexpr int LCD_VIGNETTE_W = 4;
constexpr uint16_t LCD_VIGNETTE[LCD_VIGNETTE_W] = {
  0x6A40, 0x9B40, 0xC440, 0xED00  // #6B4900 → #ECA100
};
constexpr int LCD_RADIUS = 6;
// Высота цифр нижнего блока; сами сегменты заданы масками в
// tools/segment-digit-mask.txt (получаются 20×28 пикселей).
constexpr int LCD_DIGIT_H = 28;

// Цвета варианта LED: активный сегмент — как у статуса ELM, погашенный —
// такой же тёмно-серый, как у цифр скорости.
constexpr uint16_t LED_SEG_ON_COLOR = TFT_ORANGE;
constexpr uint16_t LED_SEG_OFF_COLOR = UI_FRAME;

// Красная зона иконки батареи зафиксирована на 11 В (см. docs/SMARTDASH_DEV.md).
constexpr float LED_BATT_RED_V = 11.0f;

// Статус ELM выводится сразу под ЖК-окном (дуга RPM проходит по верхней
// половине, поэтому под окном свободно).
constexpr int STATUS_CLEAR_X = 110;
constexpr int STATUS_CLEAR_Y = 328;
constexpr int STATUS_CLEAR_W = 140;
constexpr int STATUS_CLEAR_H = 18;
constexpr int STATUS_Y = 336;  // между нижним краем ЖК (315) и краем экрана (360)

// Порядок проверок задаёт приоритет: подключённый адаптер важнее паузы, потому
// что на паузе elm_is_connected() уже false, а пауза с живым линком невозможна.
LinkIndicator linkIndicator() {
  if (elm_is_connected() || sim_is_active()) return LinkIndicator::Ok;
  if (elm_is_paused()) return LinkIndicator::Off;
  return LinkIndicator::Busy;
}

// Цель отрисовки: спрайт текущего кадра; без кадра — передний спрайт. Панель
// напрямую — только аварийный путь, когда PSRAM не хватило на спрайты.
lgfx::LGFX_Device& g() { return ui::target(); }

// Обёртки экранов над композитором. flush() — кадр целиком (экраны, которые
// всегда рисуются с нуля), addDirtyRect() — накопить область, flushDirty() —
// вывести накопленное. Решение «полный кадр или кусками» принимает композитор
// по allowsPartial() экрана: экраны о выводе не думают.
void flush() {
  ui::request_full_frame();
  ui::end_frame();
}

void addDirtyRect(int x, int y, int w, int h) { ui::dirty(x, y, w, h); }

void flushDirty() {
  // Полный кадр или кусками — свойство экрана, а не номер: пока идёт стартовая
  // анимация Dash, кадр выводится целиком, а физически это тот же частичный путь.
  ui::set_partial_allowed(ui::screen_for(screen()).allowsPartial());
  ui::end_frame();
}

// Индикатор «идёт попытка»: строка статуса и три сегмента справа от неё.
// Сегменты зажигаются по одному слева направо — погашены все, горит первый,
// первый со вторым, все три, — и цикл начинается заново. Фаза считается от
// millis(), а не от перерисовки экрана, поэтому на Dash, ELM Monitor, Nav и
// Phone индикатор идёт одинаково. У промежуточных состояний (скан, подключение,
// инициализация) текст один и тот же, а сегменты показывают, что процесс жив.
constexpr uint32_t BUSY_STEP_MS = 260;
constexpr int BUSY_GAP = 9;    // от правого края текста до группы сегментов
// Фаза — это число зажжённых сегментов: 0 (все погашены), 1, 2, 3.
constexpr int BUSY_PHASES = BUSY_DOTS_COUNT + 1;

// Фаза сегментов — часть view, а не скрытое состояние: экран считает её из
// времени такта (Frame::now), поэтому differ видит смену фазы как обычное поле
// картинки. -1 — индикатора нет.
int8_t busyPhaseAt(uint32_t now) {
  return (int8_t)((now / BUSY_STEP_MS) % BUSY_PHASES);
}

// Что уже выведено на панель: по этой записи экран перерисовывает только группу
// сегментов при смене фазы, не собирая кадр целиком (полный кадр ELM Monitor
// стоит ~50 мс). Геометрия запоминается, а не пересчитывается: текст к этому
// моменту может быть уже другим. Экрана здесь нет намеренно: сегменты трогает
// только тот экран, который их нарисовал, а чужие экраны зовут hideBusyLine().
struct BusyLine {
  bool shown = false;
  int x = 0;          // левый верхний угол группы сегментов
  int y = 0;
  uint16_t color = 0;
  int8_t phase = -1;  // фаза, выведенная на панель
};
static BusyLine busyLine;

// Текстовая маска определена ниже, в блоке иконок.
static void draw_mask(lgfx::LGFX_Device& d, int x0, int y0, int w, int h,
                      const char* const* rows, uint16_t color);

// Группа сегментов в левом верхнем углу (x, y): погашенная основа, поверх неё —
// зажжённые по фазе. Основа из той же маски, поэтому контуры сегментов не
// сдвигаются, когда они гаснут.
static void drawBusySegments(lgfx::LGFX_Device& d, int x, int y, uint16_t color,
                             int phase) {
  draw_mask(d, x, y, BUSY_DOTS_W, BUSY_DOTS_H, BUSY_DOTS_ROWS, UI_DIM);
  for (int i = 0; i < phase && i < BUSY_DOTS_COUNT; i++) {
    draw_mask(d, x, y, BUSY_DOTS_W, BUSY_DOTS_H, BUSY_DOTS_SEGMENT_ROWS[i], color);
  }
}

// Единственная функция индикатора «идёт попытка»: текст по центру экрана и три
// сегмента сразу за его правым краем. Фаза приходит полем view, поэтому экран
// сам решает, когда её менять, и перерисовка группы тоже принадлежит ему.
//
// Геометрия запоминается для частичной перерисовки: смену фазы делает
// drawBusySegmentsOnly(), и рисовать ради неё весь экран не нужно.
void drawBusyLine(lgfx::LGFX_Device& d, const char* text, int y, uint16_t color,
                  int phase, bool clearBackground) {
  const int textW = d.textWidth(text, &fonts::Font2);
  const int x = SCREEN_CENTER_X + textW / 2 + BUSY_GAP;
  d.setTextDatum(lgfx::middle_center);
  if (clearBackground) d.setTextColor(color, TFT_BLACK);
  else d.setTextColor(color);
  d.drawString(text, SCREEN_CENTER_X, y, 2);
  drawBusySegments(d, x, y - BUSY_DOTS_H / 2, color, phase);
  // Кадр для карусели рисуется в задний спрайт, но запись описывает экран,
  // который в него нарисован. Пока кадр едет, сегменты не трогаются; после
  // обмена спрайтов кэши сбрасываются и строка рисуется заново.
  busyLine.shown = true;
  busyLine.x = x;
  busyLine.y = y - BUSY_DOTS_H / 2;
  busyLine.color = color;
  busyLine.phase = (int8_t)phase;
}

// Экран перерисован целиком или перешёл в состояние без сегментов: запись о
// нарисованной строке больше не описывает панель.
void hideBusyLine() { busyLine.shown = false; }

// Смена фазы: перерисовываем только группу сегментов, текст не трогаем — иначе
// он мигал бы на каждой смене. Вызывается экраном, который владеет строкой.
void drawBusySegmentsOnly(int phase) {
  if (!busyLine.shown || busyLine.phase == phase) return;
  auto& d = g();
  d.fillRect(busyLine.x, busyLine.y, BUSY_DOTS_W, BUSY_DOTS_H, TFT_BLACK);
  drawBusySegments(d, busyLine.x, busyLine.y, busyLine.color, phase);
  busyLine.phase = (int8_t)phase;
  addDirtyRect(busyLine.x, busyLine.y, BUSY_DOTS_W, BUSY_DOTS_H);
}

// Ограничивающий прямоугольник участка кольца rIn..rOut между двумя углами.
// Учитываются оба радиуса: по одному наружному внутренняя часть дуги выходит за
// границы, и на панели остаются старые пиксели. stepDeg — шаг выборки по углу,
// padPx — запас по всем сторонам: скругления на концах дуги лежат
// перпендикулярно радиусу и выходят за крайние точки выборки, поэтому расширять
// углы бесполезно — проще раздуть готовый прямоугольник.
void markRingDirty(float fromDeg, float toDeg, int rIn, int rOut, int padPx,
                   float stepDeg) {
  if (toDeg < fromDeg) { const float t = fromDeg; fromDeg = toDeg; toDeg = t; }
  int minX = SCREEN_WIDTH, minY = SCREEN_HEIGHT, maxX = 0, maxY = 0;
  auto add = [&](float deg, int r) {
    const float a = deg * (float)M_PI / 180.0f;
    const int x = SCREEN_CENTER_X + (int)lroundf(cosf(a) * (float)r);
    const int y = SCREEN_CENTER_Y + (int)lroundf(sinf(a) * (float)r);
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
  };
  for (int r : {rIn, rOut}) {
    add(fromDeg, r);
    add(toDeg, r);
    for (float a = ceilf(fromDeg / stepDeg) * stepDeg; a < toDeg; a += stepDeg) add(a, r);
  }
  addDirtyRect(minX - padPx, minY - padPx,
               maxX - minX + 2 * padPx + 1, maxY - minY + 2 * padPx + 1);
}

// Участок дуги RPM вместе с выступом указателя.
void markArcDirty(float fromAngle, float toAngle) {
  markRingDirty(fromAngle, toAngle, RPM_MARKER_R_IN, RPM_MARKER_R_OUT, 2, 2.0f);
}

// Неактивная часть тахометра: по всей дуге приглушённый цвет зоны. Рисуется
// только в статике и при полном обновлении; при обычном изменении RPM кусок
// дуги перекрашивается в цвет своей зоны.
static void fillArcRange(int rpmFrom, int rpmTo, uint16_t color);  // определено ниже
static void drawRpmBgRange(int from, int to);                     // определено ниже

void draw_arc_bg() {
  drawRpmBgRange(0, gSettings.rpmMax);
}

void draw_rpm_scale() {
  auto& d = g();

  // Статичная геометрия шкалы. Рисуется один раз в спрайт и больше не трогается:
  // draw_rpm() работает только с внешними радиусами 160..176.
  //
  // Тонкая опорная дуга внутри дуги индикатора и риски каждые 1000 об/мин.
  // При прямом буфере края сглажены; без него — обычные примитивы LovyanGFX.
  const float tickHalf = RPM_SCALE_TICK_PX * 0.5f;
  if (ui::aa::ready()) {
    ui::aa::ringSector(SCREEN_CENTER_X, SCREEN_CENTER_Y,
                       RPM_SCALE_R_OUT - 1.5f, RPM_SCALE_R_OUT + 0.5f,
                       RPM_ARC_START, RPM_ARC_START + RPM_ARC_SWEEP,
                       RPM_SCALE_COLOR);
    for (int rpm = 0; rpm <= gSettings.rpmMax; rpm += 1000) {
      const float a = rpm_angle(rpm) * (float)M_PI / 180.0f;
      const float ca = cosf(a), sa = sinf(a);
      ui::aa::line(SCREEN_CENTER_X + ca * (float)RPM_SCALE_R_OUT,
                   SCREEN_CENTER_Y + sa * (float)RPM_SCALE_R_OUT,
                   SCREEN_CENTER_X + ca * (float)RPM_SCALE_R_IN,
                   SCREEN_CENTER_Y + sa * (float)RPM_SCALE_R_IN,
                   tickHalf, RPM_SCALE_COLOR);
    }
  } else {
    d.fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, RPM_SCALE_R_OUT, RPM_SCALE_R_OUT - 1,
              RPM_ARC_START, RPM_ARC_START + RPM_ARC_SWEEP, RPM_SCALE_COLOR);
    for (int rpm = 0; rpm <= gSettings.rpmMax; rpm += 1000) {
      float a = rpm_angle(rpm) * (float)M_PI / 180.0f;
      float ca = cosf(a), sa = sinf(a);
      float nx = -sa, ny = ca;
      int x1 = SCREEN_CENTER_X + (int)(ca * RPM_SCALE_R_OUT);
      int y1 = SCREEN_CENTER_Y + (int)(sa * RPM_SCALE_R_OUT);
      int x2 = SCREEN_CENTER_X + (int)(ca * RPM_SCALE_R_IN);
      int y2 = SCREEN_CENTER_Y + (int)(sa * RPM_SCALE_R_IN);

      int half = RPM_SCALE_TICK_PX / 2;
      for (int off = -half; off < RPM_SCALE_TICK_PX - half; off++) {
        int ox = (int)(nx * off);
        int oy = (int)(ny * off);
        d.drawLine(x1 + ox, y1 + oy, x2 + ox, y2 + oy, RPM_SCALE_COLOR);
      }
    }
  }

  // Цифры каждые 2000 об/мин (в тысячах).
  d.setTextDatum(middle_center);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  for (int k = 0; k <= gSettings.rpmMax / 1000; k += 2) {
    float a = rpm_angle(k * 1000) * (float)M_PI / 180.0f;
    int x = SCREEN_CENTER_X + (int)(cosf(a) * RPM_SCALE_LABEL_R);
    int y = SCREEN_CENTER_Y + (int)(sinf(a) * RPM_SCALE_LABEL_R);
    char buf[8];  // метки шкалы — тысячи оборотов (до 16), диапазон компилятору неизвестен
    snprintf(buf, sizeof(buf), "%d", k);
    d.drawString(buf, x, y, &RPM_Digits);
  }
}

// Линейное преобразование RPM в угол с ограничением по текущей шкале.
float rpm_angle(int rpm) {
  rpm = constrain(rpm, 0, gSettings.rpmMax);
  return RPM_ARC_START + RPM_ARC_SWEEP * ((float)rpm / (float)gSettings.rpmMax);
}

// Внешние зоны индикатора. Границы берутся из настроек: красная зона задана
// прямо (rpmRed), оранжевая начинается на SETTINGS_RPM_ZONE_SPAN раньше неё.
// color  — активная заливка текущих оборотов;
// bgColor — ещё более приглушённый цвет той же зоны для неактивной части дуги.
struct RpmZone { int from; int to; uint16_t color; uint16_t bgColor; };

// Яркость зон в процентах от базового цвета TFT_*: активная заливка и подложка.
constexpr uint8_t RPM_ACTIVE_BRIGHTNESS = 70;
constexpr uint8_t RPM_IDLE_BRIGHTNESS = 10;

// Граница зелёной зоны: на столько об/мин раньше красной начинается оранжевая.
// settings_normalize() держит красную внутри шкалы, но не гарантирует ей запас
// в SETTINGS_RPM_ZONE_SPAN: при максимуме 8000 и красной 7000 оранжевая вышла бы
// 5000–7000, а при красной 6000 граница 4000. Ниже нуля она не опускается —
// поэтому max(0, ...), иначе зелёная зона получила бы отрицательную длину.
static int rpm_zone_mid() {
  return max(0, gSettings.rpmRed - SETTINGS_RPM_ZONE_SPAN);
}

// Номер зоны тахометра для текущих оборотов: 0 — зелёная, 1 — оранжевая,
// 2 — красная. Единственный источник порогов: и главный экран (через
// getRpmZones), и сектор RPM на Diag берут их отсюда, поэтому смена красной
// зоны в настройках не может развести экраны.
int rpm_zone_index(int rpm) {
  if (rpm < rpm_zone_mid()) return 0;
  if (rpm < gSettings.rpmRed) return 1;
  return 2;
}

// Цвет зоны по её номеру в полную яркость.
uint16_t rpm_zone_color(int zone) {
  return zone == 0 ? TFT_GREEN : (zone == 1 ? TFT_ORANGE : TFT_RED);
}

static void getRpmZones(RpmZone zones[3]) {
  zones[0] = {0, rpm_zone_mid(), rpmColor(rpm_zone_color(0), RPM_ACTIVE_BRIGHTNESS),
              rpmColor(rpm_zone_color(0), RPM_IDLE_BRIGHTNESS)};
  zones[1] = {rpm_zone_mid(), gSettings.rpmRed,
              rpmColor(rpm_zone_color(1), RPM_ACTIVE_BRIGHTNESS),
              rpmColor(rpm_zone_color(1), RPM_IDLE_BRIGHTNESS)};
  zones[2] = {gSettings.rpmRed, gSettings.rpmMax,
              rpmColor(rpm_zone_color(2), RPM_ACTIVE_BRIGHTNESS),
              rpmColor(rpm_zone_color(2), RPM_IDLE_BRIGHTNESS)};
}

// Залить один интервал дуги и пометить только его границы как грязные.
// Используется в аварийном пути без буфера спрайта (тогда сглаживания нет).
static void fillArcRange(int rpmFrom, int rpmTo, uint16_t color) {
  rpmFrom = constrain(rpmFrom, 0, gSettings.rpmMax);
  rpmTo = constrain(rpmTo, 0, gSettings.rpmMax);
  if (rpmFrom >= rpmTo) return;
  const float a0 = rpm_angle(rpmFrom);
  const float a1 = rpm_angle(rpmTo);
  g().fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, RPM_ARC_R_OUT, RPM_ARC_R_IN,
              a0, a1, color);
  markArcDirty(a0, a1);
}

// Залить участок дуги [from, to] с разбивкой по зонам. bg=false — яркая часть
// (текущие обороты), bg=true — приглушённая подложка неактивной части.
static void drawRpmRange(int from, int to, bool bg) {
  RpmZone zones[3];
  getRpmZones(zones);
  for (const auto& z : zones) {
    const int a = max(from, z.from);
    const int b = min(to, z.to);
    if (a < b) fillArcRange(a, b, bg ? z.bgColor : z.color);
  }
}

static void drawRpmBgRange(int from, int to) { drawRpmRange(from, to, true); }
static void drawRpmColorRange(int from, int to) { drawRpmRange(from, to, false); }

// Угловая полуширина полоски: на среднем радиусе дуги она даёт ~RPM_MARKER_W px.
static float rpmMarkerHalfAngle() {
  const float rMid = (RPM_ARC_R_OUT + RPM_ARC_R_IN) / 2.0f;
  return asinf((RPM_MARKER_W / 2.0f) / rMid) * 180.0f / (float)M_PI;
}

// Углы полоски ограничиваются шкалой: иначе у нуля и у максимума её клин
// заходит за торец дуги, а стирание восстанавливает цвет только внутри дуги.
static void rpmMarkerAngles(int rpm, float& from, float& to) {
  const float a = rpm_angle(rpm);
  const float half = rpmMarkerHalfAngle();
  from = max(a - half, RPM_ARC_START);
  to = min(a + half, RPM_ARC_START + RPM_ARC_SWEEP);
}

// Геометрические границы колец со сглаживанием. Растр fillArc захватывает
// радиус r ± 0.5 px, поэтому кольцо rOut..rIn занимает [rIn-0.5, rOut+0.5].
// Внутренний край указателя отставлен от шкалы на её мягкий край (опорная дуга
// и риски доходят покрытием до r≈151.5): перерисовка дуги не должна затирать
// статичную шкалу. Наружный край так же не доходит до внешнего круга, полоса
// которого (178.5..179.5) рисуется один раз в статике.
constexpr float RPM_ARC_R_IN_EDGE = RPM_ARC_R_IN - 0.5f;
constexpr float RPM_ARC_R_OUT_EDGE = RPM_ARC_R_OUT + 0.5f;
constexpr float RPM_MARKER_R_IN_EDGE = RPM_MARKER_R_IN + 1.0f;
constexpr float RPM_MARKER_R_OUT_EDGE = RPM_MARKER_R_OUT;
constexpr float RPM_PAINT_R_MIN = RPM_MARKER_R_IN_EDGE - 0.5f;
constexpr float RPM_PAINT_R_MAX = RPM_MARKER_R_OUT_EDGE;
constexpr float RPM_PAINT_PAD_DEG = 2.0f;

static inline float radialCoverage(float d, float rIn, float rOut) {
  float a = d - rIn + 0.5f;
  if (a < 0.0f) a = 0.0f;
  else if (a > 1.0f) a = 1.0f;
  float b = rOut - d + 0.5f;
  if (b < 0.0f) b = 0.0f;
  else if (b > 1.0f) b = 1.0f;
  return a < b ? a : b;
}

// Прямоугольник, покрывающий перерисовываемый угловой участок кольца с
// указателем. Обе границы радиусов берутся в выборку: у узкого сектора
// внутренняя дуга может выходить за габарит наружной.
static void rpmWindowBounds(float fromDeg, float toDeg, int& x0, int& y0,
                            int& x1, int& y1) {
  const float sweep = toDeg - fromDeg;
  const int steps = max(1, (int)ceilf(sweep / 1.5f));
  float minX = (float)SCREEN_CENTER_X, maxX = minX;
  float minY = (float)SCREEN_CENTER_Y, maxY = minY;
  for (int i = 0; i <= steps; ++i) {
    const float a = (fromDeg + sweep * (float)i / (float)steps) *
                    (float)M_PI / 180.0f;
    const float ca = cosf(a), sa = sinf(a);
    for (float r : {RPM_PAINT_R_MIN, RPM_PAINT_R_MAX}) {
      const float px = SCREEN_CENTER_X + ca * r;
      const float py = SCREEN_CENTER_Y + sa * r;
      if (px < minX) minX = px;
      if (px > maxX) maxX = px;
      if (py < minY) minY = py;
      if (py > maxY) maxY = py;
    }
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

// Перерисовать участок дуги заново из состояния: фон (чёрный), дуга цветами
// зон (неактивная часть приглушена, активная — до текущих оборотов) и красный
// указатель. Пиксель в окне сразу получает итоговый цвет, поэтому на стыках
// соседних участков и на краях зон нет двойного смешивания и швов.
static void paintRpmWindow(float fromDeg, float toDeg, int rpm, bool withMarker) {
  uint16_t* buf = ui::target_buffer();
  if (!buf) return;
  rpm = constrain(rpm, 0, gSettings.rpmMax);
  RpmZone zones[3];
  getRpmZones(zones);
  const float aStart = RPM_ARC_START;
  const float aEnd = RPM_ARC_START + RPM_ARC_SWEEP;
  const float aActive = rpm_angle(rpm);
  const float actSweep = aActive - aStart;
  const float relB0 = rpm_angle(rpm_zone_mid()) - aStart;
  const float relB1 = rpm_angle(gSettings.rpmRed) - aStart;
  float mFrom = 0.0f, mTo = 0.0f;
  if (withMarker) rpmMarkerAngles(rpm, mFrom, mTo);
  const bool marker = withMarker && mTo > mFrom;

  ui::aa::Sector winSec;
  winSec.set(fromDeg, toDeg);
  ui::aa::Sector wholeSec;
  wholeSec.set(aStart, aEnd);
  ui::aa::Sector activeSec;
  if (actSweep > 0.01f && actSweep < RPM_ARC_SWEEP - 0.01f)
    activeSec.set(aStart, aActive);
  ui::aa::Sector markerSec;
  if (marker) markerSec.set(mFrom, mTo);

  int x0, y0, x1, y1;
  rpmWindowBounds(fromDeg, toDeg, x0, y0, x1, y1);
  const float rMin2 = RPM_PAINT_R_MIN * RPM_PAINT_R_MIN;
  const float rMax2 = RPM_PAINT_R_MAX * RPM_PAINT_R_MAX;

  for (int y = y0; y <= y1; ++y) {
    const float dy = (float)(y - SCREEN_CENTER_Y);
    uint16_t* row = buf + y * SCREEN_WIDTH;
    for (int x = x0; x <= x1; ++x) {
      const float dx = (float)(x - SCREEN_CENTER_X);
      const float d2 = dx * dx + dy * dy;
      if (d2 < rMin2 || d2 > rMax2) continue;
      if (winSec.coverage(dx, dy) <= 0.0f) continue;
      const float d = sqrtf(d2);
      uint16_t out = 0;  // чёрный фон под дугой

      const float arcRad = radialCoverage(d, RPM_ARC_R_IN_EDGE, RPM_ARC_R_OUT_EDGE);
      if (arcRad > 0.0f) {
        const float whole = wholeSec.coverage(dx, dy);
        if (whole > 0.0f) {
          float frac = 0.0f;
          if (actSweep >= RPM_ARC_SWEEP - 0.01f) {
            frac = 1.0f;
          } else if (actSweep > 0.01f) {
            frac = activeSec.coverage(dx, dy) / whole;
            if (frac > 1.0f) frac = 1.0f;
          }
          float rel = atan2f(dy, dx) * 57.2957795f - aStart;
          if (rel < 0.0f) rel += 360.0f;
          if (rel >= 360.0f) rel -= 360.0f;
          const int zi = rel < relB0 ? 0 : (rel < relB1 ? 1 : 2);
          const int mix = (int)(frac * 32.0f + 0.5f);
          const uint16_t col = ui::aa::blend565(zones[zi].bgColor, zones[zi].color, mix);
          int ca = (int)(arcRad * whole * 32.0f + 0.5f);
          if (ca > 32) ca = 32;
          out = ui::aa::blend565(0, col, ca);
        }
      }

      if (marker) {
        const float markRad =
            radialCoverage(d, RPM_MARKER_R_IN_EDGE, RPM_MARKER_R_OUT_EDGE);
        if (markRad > 0.0f) {
          const float wc = markerSec.coverage(dx, dy);
          if (wc > 0.0f) {
            int ma = (int)(markRad * wc * 32.0f + 0.5f);
            if (ma > 32) ma = 32;
            out = ui::aa::blend565(out, RPM_MARKER_COLOR, ma);
          }
        }
      }

      row[x] = (uint16_t)((out >> 8) | (out << 8));
    }
  }
}

// Красная полоска на горящем конце заливки (аварийный путь без сглаживания).
static void drawRpmMarkerLegacy(int rpm) {
  rpm = constrain(rpm, 0, gSettings.rpmMax);
  float a0, a1;
  rpmMarkerAngles(rpm, a0, a1);
  if (a0 >= a1) return;
  g().fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, RPM_MARKER_R_OUT, RPM_MARKER_R_IN,
              a0, a1, RPM_MARKER_COLOR);
  markArcDirty(a0, a1);
}

// Стереть предыдущую полоску (аварийный путь без сглаживания).
static void eraseRpmMarkerLegacy(int rpm) {
  rpm = constrain(rpm, 0, gSettings.rpmMax);
  float a0, a1;
  rpmMarkerAngles(rpm, a0, a1);
  const int dRpm = (int)ceilf(rpmMarkerHalfAngle() / RPM_ARC_SWEEP * gSettings.rpmMax);
  drawRpmColorRange(max(rpm - dRpm, 0), rpm);
  drawRpmBgRange(rpm, min(rpm + dRpm, gSettings.rpmMax));
  auto& d = g();
  d.fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, RPM_MARKER_R_OUT, RPM_ERASE_OUT_IN,
            a0, a1, TFT_BLACK);
  d.fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, RPM_ERASE_IN_OUT, RPM_MARKER_R_IN,
            a0, a1, TFT_BLACK);
  markArcDirty(a0, a1);
}

// Полная перерисовка дуги (после смены экрана/статики).
void draw_rpm(int rpm) {
  rpm = constrain(rpm, 0, gSettings.rpmMax);
  if (ui::target_buffer()) {
    const float a0 = RPM_ARC_START - RPM_PAINT_PAD_DEG;
    const float a1 = RPM_ARC_START + RPM_ARC_SWEEP + RPM_PAINT_PAD_DEG;
    paintRpmWindow(a0, a1, rpm, true);
    markArcDirty(RPM_ARC_START, RPM_ARC_START + RPM_ARC_SWEEP);
    return;
  }
  draw_arc_bg();
  drawRpmColorRange(0, rpm);
  drawRpmMarkerLegacy(rpm);
}

// Инкрементальное обновление: перерисовывается только участок между старым и
// новым концом заливки и оба положения указателя.
void update_rpm(int oldRpm, int newRpm) {
  oldRpm = constrain(oldRpm, 0, gSettings.rpmMax);
  newRpm = constrain(newRpm, 0, gSettings.rpmMax);
  if (newRpm == oldRpm) return;
  if (!ui::target_buffer()) {
    eraseRpmMarkerLegacy(oldRpm);
    if (newRpm < oldRpm) drawRpmBgRange(newRpm, oldRpm);
    else drawRpmColorRange(oldRpm, newRpm);
    drawRpmMarkerLegacy(newRpm);
    return;
  }
  float oa0, oa1, na0, na1;
  rpmMarkerAngles(oldRpm, oa0, oa1);
  rpmMarkerAngles(newRpm, na0, na1);
  const float oAct = rpm_angle(oldRpm);
  const float nAct = rpm_angle(newRpm);
  float lo = min(min(oa0, na0), min(oAct, nAct));
  float hi = max(max(oa1, na1), max(oAct, nAct));
  lo -= RPM_PAINT_PAD_DEG;
  hi += RPM_PAINT_PAD_DEG;
  paintRpmWindow(lo, hi, newRpm, true);
  markArcDirty(lo, hi);
}

// Семисегментная цифра из скруглённых прямоугольников. Битовые маски — классическая
// раскладка abcdefg: бит0=A (верх), бит1=B (верхний правый), ... бит6=G (середина).
// draw_seg_mask рисует произвольную маску; gap задаёт зазор между сегментами.
static uint8_t digitMask(int digit) {
  static const uint8_t seg[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
  return (digit >= 0 && digit <= 9) ? seg[digit] : 0;
}

static void draw_seg_mask(lgfx::LGFX_Device& d, int x, int y, int w, int h, int t,
                   uint8_t m, uint16_t on, uint16_t off, int gap,
                   bool evenGaps = false) {
  auto col = [&](bool en) { return en ? on : off; };
  int r = t / 2;
  int mid = evenGaps ? y + (h - t) / 2 : y + h / 2 - t / 2;
  int vTop = y + t + gap;
  int upperH = evenGaps ? mid - vTop - gap : (h - 3 * t) / 2 - gap;
  int lowerTop = evenGaps ? mid + t + gap : mid + t / 2 + gap;
  int lowerH = y + h - t - gap - lowerTop;

  d.fillRoundRect(x + t + gap, y, w - 2 * t - 2 * gap, t, r, col(m & 0x01));             // A
  d.fillRoundRect(x + w - t, vTop, t, upperH, r, col(m & 0x02));                         // B
  d.fillRoundRect(x + w - t, lowerTop, t, lowerH, r, col(m & 0x04));                     // C
  d.fillRoundRect(x + t + gap, y + h - t, w - 2 * t - 2 * gap, t, r, col(m & 0x08));     // D
  d.fillRoundRect(x, lowerTop, t, lowerH, r, col(m & 0x10));                             // E
  d.fillRoundRect(x, vTop, t, upperH, r, col(m & 0x20));                                 // F
  d.fillRoundRect(x + t + gap, mid, w - 2 * t - 2 * gap, t, r, col(m & 0x40));           // G
}

void draw_seg_digit(lgfx::LGFX_Device& d, int x, int y, int w, int h, int t, int digit, uint16_t on, uint16_t off) {
  draw_seg_mask(d, x, y, w, h, t, digitMask(digit), on, off, 1);
}

// Нарисовать табло скорости. Подпись "km/h" здесь не стирается и не рисуется:
// статику с ней рисует вызывающий (Dash — draw_static(), Nav — кадр целиком), а
// здесь перерисовывается только прямоугольник цифр. Стираемая область прижата
// к цифрам снизу — под ними сразу подпись.
//
// Вывод на панель виджет не делает: кадр заканчивает вызывающий. На Dash это
// flushDirty() всего экрана (там же дуга RPM и нижний блок), на Nav — flush()
// целого кадра: и табло, и подпись живут внутри одного кадра, и выводить их
// порознь значило бы показать цифры раньше, чем подпись и остальную раскладку.
void draw_speed_gauge(const SpeedGauge& s, int speed, uint16_t on, uint16_t off,
                      bool clearBackground) {
  auto& d = g();
  speed = constrain(speed, 0, SPEED_GAUGE_MAX);
  const int totalW = s.digitW * 2 + s.spacing;
  const int x0 = s.cx - totalW / 2;

  if (clearBackground) {
    const int clearX = x0 - SPEED_CLEAR_PAD_X;
    const int clearY = s.y0 - SPEED_CLEAR_PAD_TOP;
    const int clearW = totalW + 2 * SPEED_CLEAR_PAD_X;
    const int clearH = s.digitH + SPEED_CLEAR_PAD_TOP + SPEED_CLEAR_PAD_BOTTOM;
    d.fillRect(clearX, clearY, clearW, clearH, TFT_BLACK);
    addDirtyRect(clearX, clearY, clearW, clearH);
  }

  // Десятки у 0…9 гасятся (-1), младший разряд горит всегда.
  const int tens = speed / 10;
  draw_seg_digit(d, x0, s.y0, s.digitW, s.digitH, s.segT, tens == 0 ? -1 : tens,
                 on, off);
  draw_seg_digit(d, x0 + s.digitW + s.spacing, s.y0, s.digitW, s.digitH, s.segT,
                 speed % 10, on, off);
}

// Подпись "km/h" под табло. Правый край совпадает с правым краем младшего
// разряда — так подпись читается как часть индикатора, а не как отдельная строка.
// Шрифт задаётся индексом в fontdata[] (см. labelFont), а не третьим аргументом
// как масштабом: drawString() принимает там индекс шрифта.
void draw_speed_label(const SpeedGauge& s, uint16_t color, bool clearBackground) {
  auto& d = g();
  const int right = s.cx + (s.digitW * 2 + s.spacing) / 2;
  d.setTextDatum(middle_right);
  // Прозрачный текст (один цвет) не затирает фон-карту чёрным прямоугольником.
  if (clearBackground) d.setTextColor(color, TFT_BLACK);
  else d.setTextColor(color);
  d.drawString("km/h", right, s.y0 + s.digitH + s.labelDy, s.labelFont);
  d.setTextDatum(middle_center);
}

// ЖК-окно: скруглённая чёрная рамка, внутри — подсветка с лёгким затемнением
// у краёв по всему периметру. Нужно только LCD-варианту.
[[maybe_unused]] static void draw_lcd_frame(lgfx::LGFX_Device& d) {
  d.fillRoundRect(BOTTOM_X, BOTTOM_Y, BOTTOM_W, BOTTOM_H, LCD_RADIUS, TFT_BLACK);

  const int ix = BOTTOM_X + 2;
  const int iy = BOTTOM_Y + 2;
  const int iw = BOTTOM_W - 4;
  const int ih = BOTTOM_H - 4;
  const int ir = LCD_RADIUS - 2;
  d.fillRoundRect(ix, iy, iw, ih, ir, LCD_BG_COLOR);
  // Внутреннее затемнение по периметру: от тёмного оранжевого у рамки к фону.
  for (int i = 0; i < LCD_VIGNETTE_W; ++i) {
    d.drawRoundRect(ix + i, iy + i, iw - 2 * i, ih - 2 * i,
                    max(0, ir - i), LCD_VIGNETTE[i]);
  }
  // Одинаковая тёмная кромка по всему периметру: затемнение не должно
  // обрываться снизу и справа.
  d.drawRoundRect(ix, iy, iw, ih, ir, LCD_EDGE_DARK);
}

// Текстовая маска: один '#' = один пиксель экрана, без масштабирования.
// Пиксели рисуются горизонтальными отрезками, x0/y0 — левый верхний угол.
static void draw_mask(lgfx::LGFX_Device& d, int x0, int y0, int w, int h,
               const char* const* rows, uint16_t color) {
  for (int row = 0; row < h; ++row) {
    const char* bits = rows[row];
    int run = -1;
    for (int col = 0; col <= w; ++col) {
      const bool ink = col < w && bits[col] == '#';
      if (ink && run < 0) run = col;
      if (!ink && run >= 0) {
        d.drawFastHLine(x0 + run, y0 + row, col - run, color);
        run = -1;
      }
    }
  }
}

// Иконка-маска 1:1, центрированная по точке (x, y).
void draw_icon_mask(lgfx::LGFX_Device& d, int x, int y, int w, int h,
                    const char* const* rows, uint16_t color) {
  draw_mask(d, x - w / 2, y - h / 2, w, h, rows, color);
}

// Цифры нижнего блока: сначала погашенная основа (все сегменты), затем поверх —
// горящие сегменты выбранной цифры. x/y — левый верхний угол разряда.
static void draw_digit_mask(lgfx::LGFX_Device& d, int x, int y, int w,
                     const char* const* rows, uint16_t color) {
  draw_mask(d, x, y, w, SEG_DIGIT_H, rows, color);
}

// Строка «055 - 05.35» на экране замера: тот же процедурный seven-segment
// рендер, что и скорость на Dash, только мельче (цифра 24×36, сегмент 4 px).
// Разряды фиксированные: три под скорость, четыре под таймер. У разряда со
// значением сегменты цифры горят, остальные остаются серыми. Пока данных нет,
// серый весь индикатор. В ожидании активен только младший разряд скорости,
// таймер виден целиком: «0 - 0.00».
void draw_seg_line(lgfx::LGFX_Device& d, const char* text, int centerX, int y,
                   uint16_t on, uint16_t off, bool inactive, bool idle) {
  constexpr int W = 24;
  constexpr int H = 36;
  constexpr int T = 4;
  auto advance = [](char ch) {
    if (ch >= '0' && ch <= '9') return W + 3;
    if (ch == '-') return 20;
    if (ch == '.') return 12;
    return 10;  // пробел и ':'
  };

  int total = 0;
  for (const char* p = text; *p; ++p) total += advance(*p);
  int x = centerX - total / 2;
  const int top = y - H / 2;
  bool inTimer = false;
  bool speedLeading = true;
  int speedIdx = 0;

  for (const char* p = text; *p; ++p) {
    if (*p >= '0' && *p <= '9') {
      bool dim;
      if (inTimer) {
        // Таймер всегда показывает значение целиком, в том числе в ожидании:
        // "0 - 0.00", а не "0 - 0" или ".00" в начале заезда.
        dim = false;
      } else if (idle) {
        // В ожидании активен только младший разряд скорости.
        dim = speedIdx != 2;
      } else {
        dim = speedLeading && *p == '0';
        if (!dim) speedLeading = false;
      }
      const int digit = (inactive || dim) ? -1 : *p - '0';
      draw_seg_digit(d, x, top, W, H, T, digit, on, off);
      ++speedIdx;
    } else if (*p == '-') {
      inTimer = true;
      d.fillRoundRect(x + 4, y - T / 2, W / 2, T, T / 2, inactive ? off : on);
    } else if (*p == '.') {
      d.fillCircle(x + T, top + H - T / 2, T / 2, inactive ? off : on);
    }
    x += advance(*p);
  }
}

static void draw_temp_icon(lgfx::LGFX_Device& d, int x, int y, uint16_t color) {
  draw_icon_mask(d, x, y, TEMP_ICON_W, TEMP_ICON_H, TEMP_ICON_ROWS, color);
}

// Отрицательная температура обозначается снежинкой вместо градусника.
static void draw_snowflake_icon(lgfx::LGFX_Device& d, int x, int y, uint16_t color) {
  draw_icon_mask(d, x, y, SNOWFLAKE_ICON_W, SNOWFLAKE_ICON_H, SNOWFLAKE_ICON_ROWS, color);
}

static void draw_batt_icon(lgfx::LGFX_Device& d, int x, int y, uint16_t color) {
  draw_icon_mask(d, x, y, BATTERY_ICON_W, BATTERY_ICON_H, BATTERY_ICON_ROWS, color);
}

// Общий вывод значений: геометрия иконок/цифр одинакова у обоих вариантов,
// отличаются только цвета. Позиции не выносятся в константы намеренно — это
// уже подобранная под круглый экран компоновка.
static void draw_bottom_content(lgfx::LGFX_Device& d, int coolant_c, float volt,
                         uint16_t segOn, uint16_t segOff,
                         uint16_t tempIconColor, uint16_t voltIconColor,
                         uint16_t dotColor) {
  // Отступ содержимого от верхнего края рамки.
  const int y = BOTTOM_Y + 13;
  // Маска каждой цифры хранится в tools/segment-digit-mask.txt и правится вручную,
  // как маски иконок. Размер разряда — 20×28; -1 гасит разряд.
  auto seg = [&](int x, int digit) {
    draw_digit_mask(d, x, y, SEG_DIGIT_W, SEG_DIGIT_BASE_ROWS, segOff);
    const int idx = digit >= 0 && digit <= 9 ? digit : SEG_DIGIT_BLANK;
    draw_digit_mask(d, x, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[idx], segOn);
  };

  // Иконка стоит слева от числа: перед двумя разрядами помещается третий
  // разряд «1». Отрицательную температуру показывает снежинка, цифры —
  // абсолютное значение.
  const int shownCoolant = coolant_c <= COOLANT_NO_DATA ? 0 : coolant_c;
  const bool negative = shownCoolant < 0;
  // Максимум 199 °C, минимум −99 °C (старший разряд занят иконкой-снежинкой).
  const int absC = constrain(negative ? -shownCoolant : shownCoolant, 0,
                             negative ? 99 : 199);
  if (negative) {
    draw_snowflake_icon(d, 94, y + LCD_DIGIT_H - SNOWFLAKE_ICON_H / 2, tempIconColor);
  } else {
    draw_temp_icon(d, 94, y + LCD_DIGIT_H - TEMP_ICON_H / 2, tempIconColor);
  }
  // Третий разряд всегда виден: два правых вертикальных сегмента DIGIT 1.
  // В неактивном состоянии они тусклые, для 100…199 °C загораются поверх.
  draw_digit_mask(d, 94, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[1], segOff);
  if (!negative && absC >= 100) {
    draw_digit_mask(d, 94, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[1], segOn);
  }
  // Две младшие цифры: для 123 это «2» и «3», старшая единица рисуется выше.
  const int t1 = absC >= 10 ? (absC / 10) % 10 : -1;
  const int t2 = absC % 10;
  seg(118, t1);
  seg(142, t2);
  // Знак «°» — цвет активных цифр, а не цвет иконки температуры.
  d.drawCircle(167, y + 3, 3, segOn);
  // Разделитель по центру между температурой и напряжением.
  d.drawFastVLine(179, y + 2, 24, segOff);

  // Напряжение: батарея, три цифры с десятичной точкой. Иконка прижата к
  // нижнему краю цифр.
  draw_batt_icon(d, 198, y + LCD_DIGIT_H - BATTERY_ICON_H / 2, voltIconColor);
  // Напряжение показываем всегда: при отсутствии данных (volt <= 0.1, NaN,
  // отрицательное значение) выводим 0.0, а не погашенные разряды.
  const float shownVolt = isfinite(volt) && volt > 0.0f ? volt : 0.0f;
  const int tenths = constrain((int)lroundf(shownVolt * 10.0f), 0, 199);
  // Старший разряд — только «1», как у температуры: два правых вертикальных
  // сегмента тусклые и загораются для 10.0…19.9 В.
  draw_digit_mask(d, 200, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[1], segOff);
  if (tenths >= 100) {
    draw_digit_mask(d, 200, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[1], segOn);
  }
  const int v2 = (tenths / 10) % 10;
  const int v3 = tenths % 10;
  seg(224, v2);
  d.fillCircle(246, y + LCD_DIGIT_H - 1, 1, dotColor);
  seg(248, v3);
}

// Индикатор ELM под нижним блоком — одинаковый у LCD и LED вариантов.
// Состояние линка приходит из фасада ELM (linkIndicator()), а не из снимка
// данных: связь с OBD и значения PID — разные вещи, и склеивать их в одно поле
// снимка нельзя, иначе копия живёт своей жизнью.
static void draw_elm_status(LinkIndicator link, int busyPhaseValue) {
  auto& d = g();
  if (link == LinkIndicator::Ok) {
    hideBusyLine();
    d.setTextDatum(middle_center);
    d.setTextColor(TFT_GREEN, TFT_BLACK);
    d.drawString("ELM OK", SCREEN_CENTER_X, STATUS_Y, 2);
  }
  else if (link == LinkIndicator::Off)
  {
    // Радио у телефона: адаптер не «потерян», а отдан сознательно.
    hideBusyLine();
    d.setTextDatum(middle_center);
    d.setTextColor(TFT_ORANGE, TFT_BLACK);
    d.drawString("ELM OFF", SCREEN_CENTER_X, STATUS_Y, 2);
  }
  else
  {
    drawBusyLine(d, "ELM", STATUS_Y, TFT_ORANGE, busyPhaseValue);
  }
}

// Цвета иконок в LED-варианте — по порогам настроек. Нет данных — 0, то есть
// холодно/просадка: иконка показывает нижнее состояние своей шкалы.
uint16_t temp_status_color(int coolant_c) {
  // Нет данных = 0 °C, то есть ниже порога «холодно»: иконка голубая.
  const int shownCoolant = coolant_c <= COOLANT_NO_DATA ? 0 : coolant_c;
  if (shownCoolant < gSettings.coolantLow) return TFT_CYAN;
  if (shownCoolant <= gSettings.coolantHigh) return TFT_GREEN;
  return TFT_RED;
}

uint16_t volt_status_color(float volt) {
  // Нет данных = 0.0 В, то есть ниже 11 В: батарея должна быть красной.
  const float shownVolt = isfinite(volt) && volt > 0.0f ? volt : 0.0f;
  if (shownVolt < LED_BATT_RED_V) return TFT_RED;
  if (shownVolt < gSettings.voltMid) return TFT_ORANGE;
  if (shownVolt <= gSettings.voltHigh) return TFT_GREEN;
  return TFT_RED;
}

// Температура воздуха на входе для сектора Diag: до 15 °C воздух холодный
// (синий), 15…25 — норма (зелёный), выше 25 — перегрев впуска (красный).
// На главном экране этого показателя нет, поэтому границы живут здесь.
constexpr int INTAKE_COOL_C = 15;
constexpr int INTAKE_HOT_C = 25;

uint16_t intake_status_color(int intake_c) {
  if (intake_c < INTAKE_COOL_C) return TFT_BLUE;
  if (intake_c <= INTAKE_HOT_C) return TFT_GREEN;
  return TFT_RED;
}

// Нижний блок: рамка/фон по варианту сборки и содержимое с цветами своего
// варианта. Вариант 0 — LCD: чёрные сегменты на оранжевой подсветке; вариант 1 —
// LED: оранжевые активные сегменты на чёрном фоне, иконки красятся по порогам.
// Линк и фаза сегментов приходят параметрами: они часть view, а не читаются
// заново в середине отрисовки.
void draw_bottom(int coolant_c, float volt, LinkIndicator link, int busyPhaseValue) {
  auto& d = g();
#if SMARTDASH_BOTTOM_STYLE == 1
  d.fillRect(BOTTOM_X, BOTTOM_Y, BOTTOM_W, BOTTOM_H, TFT_BLACK);
#else
  draw_lcd_frame(d);
#endif
  addDirtyRect(BOTTOM_X, BOTTOM_Y, BOTTOM_W, BOTTOM_H);
  // Полоса статуса ELM стирается целиком: в ней меняются и текст, и сегменты.
  d.fillRect(STATUS_CLEAR_X, STATUS_CLEAR_Y, STATUS_CLEAR_W, STATUS_CLEAR_H, TFT_BLACK);
  addDirtyRect(STATUS_CLEAR_X, STATUS_CLEAR_Y, STATUS_CLEAR_W, STATUS_CLEAR_H);

#if SMARTDASH_BOTTOM_STYLE == 1
  draw_bottom_content(d, coolant_c, volt, LED_SEG_ON_COLOR, LED_SEG_OFF_COLOR,
                      temp_status_color(coolant_c), volt_status_color(volt),
                      LED_SEG_ON_COLOR);
#else
  draw_bottom_content(d, coolant_c, volt, TFT_BLACK, LCD_SEG_OFF_COLOR,
                      TFT_BLACK, TFT_BLACK, TFT_BLACK);
#endif
  draw_elm_status(link, busyPhaseValue);
}

// Заголовок экрана: чёрный фон, белая надпись по центру. Так начинается
// каждый полноэкранный вид, кроме Dash и Diag со своей графикой. Заливка
// стирает и группу сегментов, поэтому запись о ней больше не описывает панель.
void screenHeader(lgfx::LGFX_Device& d, const char* title, int y, int scale) {
  d.fillScreen(TFT_BLACK);
  hideBusyLine();
  d.setTextDatum(middle_center);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString(title, SCREEN_CENTER_X, y, scale);
}

// Декоративная линия-разделитель на экранах (цвет общий для всех).
void drawRule(lgfx::LGFX_Device& d, int y, int x, int w) {
  d.drawFastHLine(x, y, w, UI_RULE);
}

// Подсказка внизу экрана: мелкий шрифт, по центру.
void drawSwipeHint(lgfx::LGFX_Device& d, const char* text, int y,
                   uint16_t color, bool clearBackground) {
  if (clearBackground) d.setTextColor(color, TFT_BLACK);
  else d.setTextColor(color);
  d.drawString(text, SCREEN_CENTER_X, y, 1);
}

// Пара «мелкая серая подпись / крупное значение» по центру экрана: одинаковый
// приём на экранах ELM Monitor и Phone Monitor.
void drawField(lgfx::LGFX_Device& d, const char* label, const char* value,
               int labelY, int valueY, uint16_t valueColor) {
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString(label, SCREEN_CENTER_X, labelY, 1);
  d.setTextColor(valueColor, TFT_BLACK);
  d.drawString(value, SCREEN_CENTER_X, valueY, 2);
}

// Тип BLE-адреса: неизвестен до первого advertisement.
const char* addrTypeText(bool typeKnown, uint8_t addrType) {
  return !typeKnown ? "?" : (addrType == 0 ? "Public" : "Random");
}

// Время соединения в формате «м:сс».
void formatUptimeSec(uint32_t sec, char* buf, size_t len) {
  snprintf(buf, len, "UP %u:%02u", (unsigned)(sec / 60), (unsigned)(sec % 60));
}

// Обрезать строку по фактической ширине глифов. Font2 пропорциональный, поэтому
// число символов ничего не говорит о ширине ("WWW" вдвое шире "iii"). Разрез
// посреди многобайтового UTF-8-символа дал бы мусорные глифы, поэтому отступ до
// границы символа.
void fit_text(lgfx::LGFX_Device& d, const char* src, char* dst, size_t cap,
              int maxWidth, const lgfx::IFont* font) {
  if (!cap) return;
  size_t len = strlen(src);
  if (len + 1 > cap) len = cap - 1;
  for (;;) {
    size_t cut = len;
    // Не резать многобайтовый UTF-8: отступаем до его начала, иначе в конце
    // строки окажется половина символа и шрифт нарисует мусор.
    while (cut > 0 && ((unsigned char)src[cut] & 0xC0) == 0x80) cut--;
    if (cut == 0) {
      // Пустую строку не отдаём: ячейка без текста выглядит как сбой отрисовки.
      // Оставляем первый символ целиком, даже если он шире maxWidth.
      size_t first = 1;
      while (first < len && ((unsigned char)src[first] & 0xC0) == 0x80) first++;
      if (first + 1 > cap) first = cap - 1;
      memcpy(dst, src, first);
      dst[first] = '\0';
      return;
    }
    memcpy(dst, src, cut);
    dst[cut] = '\0';
    if (d.textWidth(dst, font) <= maxWidth) return;
    len = cut - 1;
  }
}

// Цвет строки статуса телефона: зелёный при линке, серый при выключенном
// режиме, оранжевый во всех промежуточных состояниях.
uint16_t link_status_color(bool linked, LinkStatus st) {
  if (linked) return TFT_GREEN;
  return st == LinkStatus::Off ? UI_LABEL : TFT_ORANGE;
}

// Идёт попытка поднять линк: рядом со статусом телефона горят сегменты.
bool link_busy(LinkStatus st) {
  return st == LinkStatus::WaitRadio || st == LinkStatus::Advertising;
}

const char* link_status_text(LinkStatus st) {
  switch (st) {
    case LinkStatus::WaitRadio:
      return "WAITING FOR RADIO";
    case LinkStatus::Advertising:
      return "ADVERTISING";
    case LinkStatus::Connected:
      return "PHONE LINKED";
    default:
      return "PHONE OFF";
  }
}

}  // namespace internal
}  // namespace ui
