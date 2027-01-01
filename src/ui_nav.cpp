/*
 * Экран навигации (Nav): подсказка навигатора и статус телефона.
 *
 * Единственный источник подсказки — пакет NV| от ScooterNav (docs/LINK_DEV.md);
 * разбор живёт в src/nav.cpp, экран только копирует готовые поля в NavView и
 * сравнивает их. Чужие команды канала здесь не показываются: экран отвечает на
 * один вопрос — куда и сколько.
 * Архитектура и контракт экрана — docs/UI_DEV.md; общие имена экранов берут
 * из include/ui_internal.h.
 */
#include "ui_internal.h"

#include <math.h>
#include <string.h>

#include "config.h"
#include "nav.h"
#include "nav_arrows.h"
#include "nav_bg.h"
#include "nav_map.h"
#include "settings.h"
#include "storage.h"
#include "ui_aa.h"
#include "ui_compositor.h"
#include "web.h"

namespace ui {
namespace internal {
namespace {

// Что видно на экране навигации. Единственный источник — пакет NV| от
// ScooterNav (docs/LINK_DEV.md): манёвр, расстояние до него, скорость, прогресс и
// остаток маршрута приходят готовыми, разбор делает src/nav.cpp. Всё, что
// рисуется, лежит здесь — differ сравнивает те же поля, которые попадут на
// панель.
//
// Чужие команды канала экран не показывает вовсе: прибор в дороге отвечает на
// один вопрос — куда и сколько, а посторонняя строка только сбивает. Пока
// пакета нет (навигация не запущена), экран остаётся пустым с подсказкой, что
// делать.
struct NavView {
  uint8_t status = 0;   // LinkStatus числом
  bool linked = false;
  int8_t busyPhase = -1; // сколько сегментов внизу зажжено, -1 — нет
  bool haveGuide = false;
  uint8_t maneuver = 0;  // NavManeuver числом
  uint32_t dist_m = 0;
  uint16_t speed = 0;
  uint8_t progress = 0;
  uint32_t remain_m = 0;
  bool stale = false;  // пакет давно не обновлялся: цифры гаснут до серого
  bool hasBg = false;  // есть фон-карта с телефона
  bool hasMap = false;  // есть векторная карта (сцена + поза)
  uint8_t theme = 0;    // тема векторной карты (значение navTheme)
  uint32_t bgVersion = 0;  // версия фона: меняется — кадр перерисовывается целиком
  uint32_t mapVersion = 0;  // версия векторной карты
};

bool sameNavViewExceptBusy(const NavView& a, const NavView& b) {
  if (a.status != b.status || a.linked != b.linked || a.haveGuide != b.haveGuide ||
      a.stale != b.stale || a.hasBg != b.hasBg || a.bgVersion != b.bgVersion ||
      a.hasMap != b.hasMap || a.mapVersion != b.mapVersion || a.theme != b.theme)
    return false;
  if (a.haveGuide &&
      (a.maneuver != b.maneuver || a.dist_m != b.dist_m || a.speed != b.speed ||
       a.progress != b.progress || a.remain_m != b.remain_m))
    return false;
  return true;
}

bool sameNavView(const NavView& a, const NavView& b) {
  return a.busyPhase == b.busyPhase && sameNavViewExceptBusy(a, b);
}

// Сколько подсказка терпит молчание навигатора, прежде чем погаснуть.
//
// Порог заведомо большой, и не только потому, что пакеты идут не чаще 1 Гц.
// Навигатор не отправляет пакет, если он не изменился (docs/LINK_DEV.md),
// поэтому на светофоре или в пробке поток замолкает на минуты при живом
// маршруте: расстояние не меняется — пакета нет. Короткий порог гасил бы
// подсказку ровно тогда, когда она нужнее всего. Реальный признак конца
// навигации — команда `nav end`, она гасит подсказку сразу (nav_end());
// серый цвет здесь страхует только от «приложение умерло молча».
constexpr uint32_t NAV_STALE_MS = 45000;

// Минимальный интервал между полными перерисовками кадра карты в UI-задаче.
// Рендер открывает новый кадр ~20 раз в секунду, а полный вывод спрайта
// занимает заметную часть времени UI; 60 мс (~16 кадров/с) оставляет окна
// для разбора очереди тача и жестов.
constexpr uint32_t NAV_MAP_FRAME_MS = 60;

// Собрать view экрана навигации. Разбор NV|-пакета живёт в src/nav.cpp: экран
// только копирует готовые поля. Нет пакета — нет подсказки: показывать вместо
// неё произвольную строку канала нельзя, иначе чужие команды проскакивают на
// экран вместо навигации.
NavView nav_view(uint32_t now) {
  NavView v;
  const LinkStatus st = blelink_status();
  v.status = (uint8_t)st;
  BleLinkInfo info;
  v.linked = blelink_get_info(info) && info.connected;
  // Индикатор PHONE внизу горит, пока линк не поднялся и канал не выключен:
  // сегменты рисуются во всех промежуточных состояниях, включая рекламу.
  v.busyPhase = (!v.linked && st != LinkStatus::Off) ? busyPhaseAt(now) : -1;
  v.hasBg = nav_bg_available();
  v.bgVersion = nav_bg_version();
  v.hasMap = nav_map_available();
  v.mapVersion = nav_map_version();
  v.theme = (uint8_t)gSettings.navTheme;

  NavGuidance g = {};
  if (nav_get(g)) {
    v.haveGuide = true;
    v.maneuver = (uint8_t)g.maneuver;
    v.dist_m = g.dist_m;
    // Скорость приводится к тому, что рисуется: табло общее с Dash и знает
    // только 0…99. Без этого differ видел бы разницу между 104 и 105 км/ч, при
    // которых кадр одинаков (обе дают 99), и перерисовывал бы табло зря.
    v.speed = g.speed_kmh > SPEED_GAUGE_MAX ? SPEED_GAUGE_MAX : g.speed_kmh;
    v.progress = g.progress;
    v.remain_m = g.remain_m;
    // Пакет разбирается в этом же такте UI, но уже после захвата now: atMs
    // может оказаться на несколько мс впереди, и беззнаковая разница дала бы
    // огромное число и мгновенное «устарело». Знаковая разница трактует такое
    // опережение как свежие данные.
    const int32_t age = (int32_t)(now - g.atMs);
    v.stale = age > (int32_t)NAV_STALE_MS;
  }
  return v;
}

// --- Экран навигации -------------------------------------------------------
// Компоновка (круг 360x360, рабочая окружность r≈175 от центра 180,180):
//
//            NAV                        <- заголовок (поджат вверх)
//        TURN RIGHT                     <- манёвр словом
//   ────────────────────────────────
//   ┌──────┐         ┌───┐
//   │  ↱   │         │042│          <- стрелка манёвра у левого края,
//   └──────┘         └───┘              меньшее табло скорости у правого
//     150 m           km/h           <- расстояние под стрелкой
//
//    To Finish 2.4 km               <- остаток до финиша
//   ██████████░░░░░░░░░░░░░░  37%   <- прогресс маршрута внизу
//   ────────────────────────────────
//              PHONE ON
//
// Манёвр и расстояние — самая важная пара в дороге, поэтому они у левого края
// и крупно; скорость из пакета навигатора у правого края, семисегментным
// рендером, как на Dash и Drag. Обе группы отцентрированы по вертикали
// относительно оси экрана. Остаток и прогресс стоят внизу, статус телефона под
// ними.

// Геометрия. Раскладка повторяет компоновку экрана:
//   заголовок NAV (y=26), манёвр словом Font4 (y=52), линия 68,
//   слева значок манёвра 80x80 (центр x=56, y=163) и расстояние (y=224),
//   справа табло скорости (центр x=306, y=167) и «km/h» (y=213),
//   полоса прогресса с процентами (y=266), остаток «To Finish …» (y=288),
//   линия 294, статус телефона (y=312), подсказка свайпа (y=338).
//
// Верхние строки поджаты: линия 68 короче (240 px), потому что круг на этой
// высоте уже. Слева значок и расстояние стоят у самого края, справа табло
// меньше (32x56, сегмент 5 px) и тоже прижато к краю. Обе группы — значок с
// расстоянием (123…237) и табло с подписью (139…221) — центрированы на
// y=180. Внизу полоса прогресса, под ней остаток «To Finish …»: полоса 170 px
// с процентами (Font2 без масштаба, до 33 px у «100%») занимает 170+8+33 = 211
// и уверенно помещается в круге.
constexpr int NAV_HEADER_Y = 26;    // заголовок NAV MOD
constexpr int NAV_MANEUVER_Y = 52;  // строка манёвра словом
constexpr int NAV_LEFT_CX = 56;     // центр значка и расстояния у левого края
constexpr int NAV_RIGHT_CX = 306;   // центр табло скорости у правого края
constexpr int NAV_MANEUV_Y = 163;   // центр значка манёвра
constexpr int NAV_DIST_Y = 224;     // центр строки расстояния до манёвра
constexpr int NAV_SPEED_Y = 167;    // центр табло скорости
constexpr int NAV_UNIT_Y = 213;     // подпись km/h под табло
constexpr int NAV_REMAIN_Y = 288;   // остаток маршрута под полосой
constexpr int NAV_BAR_Y = 266;      // полоса прогресса
constexpr int NAV_BAR_H = 10;
constexpr int NAV_BAR_W = 170;
constexpr int NAV_PCT_GAP = 8;      // зазор между полосой и процентами
constexpr int NAV_RULE_TOP = 68;    // разделитель под словом манёвра
constexpr int NAV_RULE_BOTTOM = 294; // разделитель над статусом телефона
constexpr int NAV_STATUS_Y = 312;
constexpr int NAV_HINT_Y = 338;

// Подключённый телефон: экран очищается от служебных надписей — заголовка,
// слова манёвра, подсказки свайпа и разделителей. Статус линка уходит к низу
// экрана, полоса прогресса и остаток под ней опускаются в освободившееся место.
constexpr int NAV_LINKED_REMAIN_Y = 312;
constexpr int NAV_LINKED_BAR_Y = 286;
constexpr int NAV_LINKED_STATUS_Y = 338;

// Через сколько секунд открытого экрана Nav канал с телефоном включается сам.
// На экране навигации телефон нужен для подсказки, поэтому ждать свайпа в Phone
// Monitor незачем; тап Connect по-прежнему доступен в окне Phone.
constexpr uint32_t NAV_AUTO_LINK_MS = 5000;

// Один нижний сегмент-подложка под прогрессбаром, остатком и статусом: затемняет
// пиксели спрайта чёрным с прозрачностью NAV_BACKING_ALPHA (из 32), чтобы текст,
// полоса прогресса и статус не терялись на карте и фоне. Сегмент доходит до
// нижнего края экрана и обрезается круглой панелью, поэтому его низ повторяет
// дугу экрана.
constexpr int NAV_PANEL_W = 280;
constexpr int NAV_PANEL_R = 18;
constexpr int NAV_BACKING_ALPHA = 16;  // 50% чёрного

inline uint16_t navBswap16(uint16_t v) { return (uint16_t)((v >> 8) | (v << 8)); }

inline uint32_t navSpread565(uint16_t c) {
  return (c | ((uint32_t)c << 16)) & 0x07E0F81F;
}

// Залить скруглённый прямоугольник чёрным с прозрачностью в буфере цели
// отрисовки (он хранится в порядке swap565, как буферы спрайтов). Внутри
// строки заливка сплошная, сглаживание считается только на краях скругления:
// так подложка рисуется без sqrtf на каждый пиксель.
void draw_nav_backing(int x, int y, int w, int h) {
  uint16_t* buf = ui::target_buffer();
  if (!buf || w <= 0 || h <= 0) return;
  int x0 = x, y0 = y, x1 = x + w, y1 = y + h;
  if (x0 < 0) x0 = 0;
  if (y0 < 0) y0 = 0;
  if (x1 > SCREEN_WIDTH) x1 = SCREEN_WIDTH;
  if (y1 > SCREEN_HEIGHT) y1 = SCREEN_HEIGHT;
  if (x0 >= x1 || y0 >= y1) return;
  const float cx = x + w * 0.5f;
  const float cy = y + h * 0.5f;
  const float hw = w * 0.5f;
  const float hh = h * 0.5f;
  const float r = fminf((float)NAV_PANEL_R, fminf(hw, hh));
  for (int py = y0; py < y1; ++py) {
    const float qy = fabsf(py + 0.5f - cy) - (hh - r);
    if (qy >= r) continue;
    float half = hw;
    if (qy > 0.0f) half = (hw - r) + sqrtf(fmaxf(r * r - qy * qy, 0.0f));
    const float left = cx - half;
    const float right = cx + half;
    int xa = (int)floorf(left) - 1;
    int xb = (int)ceilf(right) + 1;
    if (xa < x0) xa = x0;
    if (xb > x1) xb = x1;
    uint16_t* row = buf + py * SCREEN_WIDTH;
    for (int px = xa; px < xb; ++px) {
      const float cover =
          fminf(fminf((float)(px + 1) - left, right - (float)px), 1.0f);
      if (cover <= 0.0f) continue;
      const int a = (int)(NAV_BACKING_ALPHA * cover + 0.5f);
      if (a <= 0) continue;
      uint16_t* cell = row + px;
      uint32_t v = navSpread565(navBswap16(*cell));
      v = ((v * (uint32_t)(32 - a)) >> 5) & 0x07E0F81F;
      *cell = navBswap16((uint16_t)(v | (v >> 16)));
    }
  }
}

// Значок манёвра: синий скруглённый квадрат с белой стрелкой внутри. Стрелки —
// маски 56x56 по размеру стрелки в значке, рисуются 1:1 без масштабирования.
constexpr int NAV_BADGE_W = 80;                  // сторона подложки
constexpr int NAV_BADGE_R = 17;                  // радиус скругления
constexpr uint16_t NAV_BADGE_BG = 0x1C7F;        // синий фон значка
constexpr uint16_t NAV_BADGE_INK = 0xFFFF;       // белая стрелка на синем

// Табло скорости на Nav — то же, что на Dash, только меньше: разряды 32x56,
// сегмент 5 px. Форма одна (два разряда и "km/h"), поэтому отрисовка общая —
// draw_speed_gauge() из блока Dash. В правой верхней части табло должно
// читаться боковым зрением, но спорить размером со стрелкой манёвра ему незачем.
constexpr int NAV_DIGIT_W = 32;
constexpr int NAV_DIGIT_H = 56;
constexpr int NAV_SEG_T = 5;
constexpr int NAV_DIGIT_GAP = 8;
constexpr SpeedGauge NAV_SPEED_GAUGE = {
    NAV_RIGHT_CX,
    NAV_SPEED_Y - NAV_DIGIT_H / 2,
    NAV_DIGIT_W,
    NAV_DIGIT_H,
    NAV_SEG_T,
    NAV_DIGIT_GAP,
    NAV_UNIT_Y - (NAV_SPEED_Y - NAV_DIGIT_H / 2) - NAV_DIGIT_H,  // 18
    2};

const char* const* nav_arrow_rows(uint8_t maneuver)
{
  switch ((NavManeuver)maneuver)
  {
  case NavManeuver::Right:       return NAV_ARROW_RIGHT;
  case NavManeuver::Left:        return NAV_ARROW_LEFT;
  case NavManeuver::Straight:    return NAV_ARROW_STRAIGHT;
  case NavManeuver::Uturn:       return NAV_ARROW_UTURN;
  case NavManeuver::Arrive:      return NAV_ARROW_ARRIVE;
  case NavManeuver::SlightRight: return NAV_ARROW_SLIGHT_RIGHT;
  case NavManeuver::SlightLeft:  return NAV_ARROW_SLIGHT_LEFT;
  case NavManeuver::KeepRight:   return NAV_ARROW_KEEP_RIGHT;
  case NavManeuver::KeepLeft:    return NAV_ARROW_KEEP_LEFT;
  case NavManeuver::ExitRight:   return NAV_ARROW_EXIT_RIGHT;
  case NavManeuver::ExitLeft:    return NAV_ARROW_EXIT_LEFT;
  case NavManeuver::Exit:        return NAV_ARROW_EXIT;
  case NavManeuver::Merge:       return NAV_ARROW_MERGE;
  case NavManeuver::Roundabout:  return NAV_ARROW_ROUNDABOUT;
  }
  return nullptr;
}

// Расстояние до манёвра: до 999 м в метрах, до 10 км — километры с одной
// десятой, дальше — целые километры. Один знак после запятой осмыслен только
// там, где он различим на приборе; «245.3 km» — это лишний разряд, который
// ещё и не влезает в половину экрана.
// Прибытие (A с расстоянием 0) — не «0 m», а «NOW»: пакет NV|A|0|… штатный и
// означает, что до финиша не осталось пути.
void format_nav_dist(uint32_t m, char* out, size_t len)
{
  if (m < 1000)
    snprintf(out, len, "%u m", (unsigned)m);
  else if (m < 10000)
    snprintf(out, len, "%.1f km", (double)m / 1000.0);
  else
    snprintf(out, len, "%u km", (unsigned)((m + 500) / 1000));
}

// Остаток маршрута — та же единица, что у расстояния до манёвра, но с подписью
// слева, чтобы строка читалась как «осталось всего»: "To Finish 2.4 km".
void format_nav_remain(uint32_t m, char* out, size_t len)
{
  char dist[16];
  format_nav_dist(m, dist, sizeof(dist));
  snprintf(out, len, "To Finish %s", dist);
}

// Подсказка манёвра словом: пакет передаёт только код, а на экране нужно
// направление для того, кто смотрит на прибор, а не на телефон. Стрелка
// повторяет то же самое крупно, поэтому слово мелкое и служебное.
const char* nav_maneuver_text(uint8_t maneuver)
{
  switch ((NavManeuver)maneuver)
  {
  case NavManeuver::Right:       return "TURN RIGHT";
  case NavManeuver::Left:        return "TURN LEFT";
  case NavManeuver::Straight:    return "STRAIGHT";
  case NavManeuver::Uturn:       return "U-TURN";
  case NavManeuver::Arrive:      return "ARRIVE";
  case NavManeuver::SlightRight: return "SLIGHT RIGHT";
  case NavManeuver::SlightLeft:  return "SLIGHT LEFT";
  case NavManeuver::KeepRight:   return "KEEP RIGHT";
  case NavManeuver::KeepLeft:    return "KEEP LEFT";
  case NavManeuver::ExitRight:   return "EXIT RIGHT";
  case NavManeuver::ExitLeft:    return "EXIT LEFT";
  case NavManeuver::Exit:        return "EXIT";
  case NavManeuver::Merge:       return "MERGE";
  case NavManeuver::Roundabout:  return "ROUNDABOUT";
  }
  return "";
}

// Значок манёвра: синий скруглённый квадрат с белой стрелкой. Подложка — не
// украшение: белая стрелка на чёрном экране сливалась с белыми цифрами скорости,
// а цветной значок сразу отделяет «куда ехать» от «с какой скоростью». Радиус
// скругления повторяет пропорцию плиток интерфейса (22 из 104), поэтому значок
// читается как элемент того же набора, а не как случайный прямоугольник.
void draw_nav_badge(lgfx::LGFX_Device& d, int cx, int cy, const char* const* rows,
                    bool dim)
{
  const int x = cx - NAV_BADGE_W / 2;
  const int y = cy - NAV_BADGE_W / 2;
  // Устаревшая подсказка гаснет целиком: синяя плитка, оставшаяся яркой, врала
  // бы о живых данных сильнее, чем посеревшая стрелка.
  const uint16_t bg = dim ? UI_FRAME : NAV_BADGE_BG;
  const uint16_t ink = dim ? UI_DIM : NAV_BADGE_INK;
  if (ui::aa::ready())
    ui::aa::roundRect(x, y, NAV_BADGE_W, NAV_BADGE_W, (float)NAV_BADGE_R, bg);
  else
    d.fillRoundRect(x, y, NAV_BADGE_W, NAV_BADGE_W, NAV_BADGE_R, bg);
  if (rows)
    draw_icon_mask(d, cx, cy, NAV_ARROW_W, NAV_ARROW_H, rows, ink);
}

// Полоса прогресса маршрута: пройденная часть горит цветом активных цифр,
// оставшаяся — тёмная рамка. Рамка рисуется всегда, чтобы полоса не «прыгала»
// при 0 % и 100 %.
//
// Полоса стоит ровно по центру экрана: это главный индикатор «сколько пройдено»,
// и его середина должна совпадать с осью прибора, а не с серединой пары
// «полоса + проценты». Проценты рисуются следом справа и на центр не влияют:
// иначе при смене разрядности (37% -> 100%) полоса уезжала бы с оси.
void draw_nav_progress(lgfx::LGFX_Device& d, uint8_t progress, bool dim,
                       const char* pct, bool overBackground, int barY)
{
  const int barX = SCREEN_CENTER_X - NAV_BAR_W / 2;
  d.drawRoundRect(barX, barY, NAV_BAR_W, NAV_BAR_H, NAV_BAR_H / 2, UI_DIM);
  const int innerX = barX + 2;
  const int innerW = NAV_BAR_W - 4;
  const int fillW = innerW * (int)progress / 100;
  if (fillW > 0)
    d.fillRoundRect(innerX, barY + 2, fillW, NAV_BAR_H - 4, (NAV_BAR_H - 4) / 2,
                    dim ? UI_DIM : TFT_WHITE);
  // Проценты — Font2 без масштаба: их ширина уже посчитана textWidth(), а
  // третий аргумент drawString() — индекс шрифта, а не масштаб (см. расстояние).
  const int pctW = d.textWidth(pct, &fonts::Font2);
  if (overBackground) d.setTextColor(dim ? UI_DIM : UI_SUBTLE);
  else d.setTextColor(dim ? UI_DIM : UI_SUBTLE, TFT_BLACK);
  d.drawString(pct, barX + NAV_BAR_W + NAV_PCT_GAP + pctW / 2,
               barY + NAV_BAR_H / 2, &fonts::Font2);
}

// Экран навигации показывает подсказку навигатора и статус радио внизу;
// выключение канала и отключение телефона по-прежнему доступны в окне Phone
// Monitor, а после NAV_AUTO_LINK_MS на открытом экране Nav канал включается сам.
//
// Если телефон прислал фон-карту, она копируется в кадр первой, а UI рисуется
// прозрачным текстом; нижние элементы (остаток, полоса прогресса с процентами
// и статус телефона) лежат на одном чёрном полупрозрачном нижнем сегменте,
// чтобы читаться на пёстром фоне. Без фона экран заливается чёрным.
void draw_nav_screen(const NavView* prev, const NavView& v)
{
  auto &d = g();
  const bool bg = v.hasBg || v.hasMap;

  // Изменилась только фаза внизу — перерисовываем сегменты, а не кадр.
  // С фоном или векторной картой фазу не трогаем: перерисовка куска затёрла бы
  // карту и подложку под статусом.
  if (prev && !bg && prev->busyPhase >= 0 && v.busyPhase >= 0 &&
      prev->busyPhase != v.busyPhase && sameNavViewExceptBusy(*prev, v)) {
    drawBusySegmentsOnly(v.busyPhase);
    flushDirty();
    return;
  }

  if (v.hasMap) {
    // Векторная карта рисует кадр целиком (фон, улицы, маршрут, стрелку).
    // Готовый кадр забирается подменой буфера спрайта — без копирования 252 КБ
    // из PSRAM; прежний буфер спрайта уходит карте под следующий кадр.
    uint16_t* buf = ui::target_buffer();
    if (buf) {
      if (!prev || !prev->hasMap) {
        // Спрайт ещё не содержит карты: просим кадр и ждём его, иначе под HUD
        // остался бы чужой экран.
        nav_map_request_refresh();
        nav_map_wait_frame(120);
      }
      uint16_t* fresh = nav_map_take_frame(buf);
      if (fresh) {
        ui::swap_target_buffer(fresh);
      } else if (!prev || !prev->hasMap) {
        d.fillScreen(TFT_BLACK);
      }
    } else {
      d.fillScreen(TFT_BLACK);
    }
  } else if (v.hasBg) {
    if (!nav_bg_draw(d)) {
      d.fillScreen(TFT_BLACK);
    }
  } else {
    d.fillScreen(TFT_BLACK);
  }
  hideBusyLine();

  const LinkStatus st = (LinkStatus)v.status;
  const bool linked = v.linked;
  char buf[48];

  d.setTextDatum(middle_center);
  const int remainY = linked ? NAV_LINKED_REMAIN_Y : NAV_REMAIN_Y;
  const int barY = linked ? NAV_LINKED_BAR_Y : NAV_BAR_Y;
  const int statusY = linked ? NAV_LINKED_STATUS_Y : NAV_STATUS_Y;

  // Один нижний сегмент под всем блоком прогресса/остатка/статуса: верх с
  // отступом над полосой прогресса (или над статусом, когда подсказки нет),
  // низ уходит за круглый край экрана.
  if (bg) {
    const int panelTop = v.haveGuide ? barY - 13 : statusY - 20;
    draw_nav_backing(SCREEN_CENTER_X - NAV_PANEL_W / 2, panelTop, NAV_PANEL_W,
                     SCREEN_HEIGHT - panelTop);
  }

  // Пока телефон не подключён, сверху стоят заголовок и слово манёвра с
  // разделителем. С подключённым телефоном служебные строки скрыты.
  if (!linked) {
    // Заголовок как на About и на Drag/Trip: шрифт Font2 size 2, а не крупные
    // цифры. Слово MOD ставит Nav в один ряд с замерами — экран показывает режим,
    // а не отдельную величину, и крупный заголовок тут только спорил со стрелкой.
    d.setTextColor(TFT_WHITE);
    d.drawString("NAV MOD", SCREEN_CENTER_X, NAV_HEADER_Y, 2);

    // Вторая строка — направление манёвра словом. Она же служит подписью к
    // стрелке: крупная иконка и слово повторяют друг друга намеренно —
    // стрелка читается сразу, слово уточняет разворот и прибытие.
    if (bg) d.setTextColor(UI_SUBTLE);
    else d.setTextColor(UI_SUBTLE, TFT_BLACK);
    d.drawString(v.haveGuide ? nav_maneuver_text(v.maneuver) : "",
                 SCREEN_CENTER_X, NAV_MANEUVER_Y, &fonts::Font4);
    drawRule(d, NAV_RULE_TOP, 60, 240);
  }

  if (v.haveGuide)
  {
    // Цвет подсказки: белый, пока пакеты идут, серый — если навигатор замолчал
    // дольше NAV_STALE_MS. Устаревшее значение не должно выглядеть живым.
    const uint16_t main = v.stale ? UI_DIM : TFT_WHITE;
    const uint16_t muted = v.stale ? UI_DIM : UI_SUBTLE;

    // Левая половина — значок манёвра и расстояние до него.
    draw_nav_badge(d, NAV_LEFT_CX, NAV_MANEUV_Y, nav_arrow_rows(v.maneuver),
                   v.stale);

    char dist[16];
    if (v.maneuver == (uint8_t)NavManeuver::Arrive && v.dist_m == 0)
      snprintf(dist, sizeof(dist), "NOW");
    else
      format_nav_dist(v.dist_m, dist, sizeof(dist));
    // Расстояние — первое, что нужно водителю, поэтому оно крупное: Font4
    // (26 px), без масштабирования, с полными глифами «.», «k», «m», «/».
    // «9.9 km» занимает 69 px из ~150 доступных в половине.
    if (bg) d.setTextColor(main);
    else d.setTextColor(main, TFT_BLACK);
    d.drawString(dist, NAV_LEFT_CX, NAV_DIST_Y, &fonts::Font4);

    // Правая половина — скорость из пакета навигатора. Табло то же, что на
    // главном экране (draw_speed_gauge): диапазон 0…99, оба разряда видны
    // всегда, у 0…9 десятки погашены. Устаревшая подсказка гасит и цифры, и
    // подпись.
    draw_speed_gauge(NAV_SPEED_GAUGE, v.speed, main, UI_FRAME, !bg);
    draw_speed_label(NAV_SPEED_GAUGE, muted, !bg);

    // Остаток маршрута над полосой, прогресс — в самом низу области подсказки.
    char remain[32];
    format_nav_remain(v.remain_m, remain, sizeof(remain));
    if (bg) d.setTextColor(main);
    else d.setTextColor(main, TFT_BLACK);
    d.drawString(remain, SCREEN_CENTER_X, remainY, 2);

    snprintf(buf, sizeof(buf), "%u%%", (unsigned)v.progress);
    draw_nav_progress(d, v.progress, v.stale, buf, bg, barY);
  }
  else
  {
    // Пакета NV| нет: навигация в ScooterNav не запущена либо пакет ещё не
    // дошёл. Чужие команды канала здесь не показываются — см. комментарий к
    // NavView. Подсказка зависит от линка: без телефона идти в PHONE, с
    // телефоном — запускать маршрут.
    if (bg) d.setTextColor(UI_SUBTLE);
    else d.setTextColor(UI_DIM, TFT_BLACK);
    const char* line1 = linked ? "no navigation yet" : "phone not connected";
    const char* line2 = linked ? "start a route in ScooterNav" : "open PHONE to connect";
    d.drawString(line1, SCREEN_CENTER_X, 164, &fonts::Font4);
    d.drawString(line2, SCREEN_CENTER_X, 196, &fonts::Font2);
    if (!linked) {
      char themeLine[32];
      snprintf(themeLine, sizeof(themeLine), "THEME: %s",
               settings_nav_theme_name(v.theme));
      if (bg) d.setTextColor(UI_LABEL);
      else d.setTextColor(UI_LABEL, TFT_BLACK);
      d.drawString(themeLine, SCREEN_CENTER_X, 222, &fonts::Font2);
    }
  }

  if (!linked && !v.haveGuide) drawRule(d, NAV_RULE_BOTTOM, 60, 240);

  // Статус телефона внизу: два состояния — отключён и подключён. Промежуточные
  // (реклама, подключение) показываются сегментами, пока линк не поднялся.
  const uint16_t statusColor = link_status_color(linked, st);
  if (bg) d.setTextColor(statusColor);
  else d.setTextColor(statusColor, TFT_BLACK);
  if (linked)
  {
    hideBusyLine();
    d.drawString("PHONE ON", SCREEN_CENTER_X, statusY, 2);
  }
  else if (st == LinkStatus::Off)
  {
    hideBusyLine();
    d.drawString("PHONE OFF", SCREEN_CENTER_X, statusY, 2);
  }
  else
  {
    drawBusyLine(d, "PHONE", statusY, TFT_ORANGE,
                 v.busyPhase < 0 ? 0 : v.busyPhase, !bg);
  }

  if (!linked) drawSwipeHint(d, "SWIPE UP - PHONE", NAV_HINT_Y, UI_DIM, !bg);

  flush();
}

class NavScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Nav; }
  void invalidate() override { drawnValid_ = false; }
  // Двойной тап по экрану Nav переключает тему векторной карты по кругу.
  bool doubleTap(int32_t) override {
    int cur = 0;
    for (int i = 0; i < SETTINGS_NAV_THEME_COUNT; i++)
      if (SETTINGS_NAV_THEME[i] == gSettings.navTheme) {
        cur = i;
        break;
      }
    cur = (cur + 1) % SETTINGS_NAV_THEME_COUNT;
    gSettings.navTheme = SETTINGS_NAV_THEME[cur];
    settings_save();
    nav_map_set_theme((uint8_t)gSettings.navTheme);
    storage_log("UI nav theme %s", settings_nav_theme_name(gSettings.navTheme));
    return true;
  }
  void enter(ui::Id) override {
    navOff_ = false;
    navOffSince_ = 0;
    mapShownAt_ = 0;
  }
  void leave(ui::Id) override {
    // Состояния листания больше нет: экран каждый раз собирается заново по
    // текущей подсказке, а кэш кадра при возврате не нужен.
    drawnValid_ = false;
    built_ = false;
    navOff_ = false;
    navOffSince_ = 0;
    mapShownAt_ = 0;
  }
  void tick(const ui::Frame& f) override {
    // Открытый экран Nav через NAV_AUTO_LINK_MS возвращает радио телефону:
    // если поднята точка доступа, она выключается (канал с телефоном включает
    // следующая строка), а если канал уже включён — таймер сбрасывается. Пока
    // экран About открыт, Nav не тикает, поэтому запущенная там точка доступа
    // остаётся работать, пока пользователь не вернётся на Nav и не пробудет на
    // нём NAV_AUTO_LINK_MS. Кадр для перетаскивания (preview) экран ещё не
    // открывает.
    if (!f.preview) {
      if (blelink_is_enabled()) {
        navOff_ = false;
      } else if (!navOff_) {
        navOff_ = true;
        navOffSince_ = f.now;
      } else if ((int32_t)(f.now - navOffSince_) >= (int32_t)NAV_AUTO_LINK_MS) {
        web_set_enabled(false);
        blelink_set_enabled(true);
        storage_log("UI nav auto link on");
        navOff_ = false;
      }
    }
    // View строится не каждый такт: tick() зовётся сотни раз в секунду, а
    // подсказка меняется не чаще раза в секунду. Дешёвый ключ — версия
    // подсказки (растёт на каждый принятый пакет и на её сброс) и состояние линка.
    const LinkStatus st = blelink_status();
    BleLinkInfo info;
    const bool linked = blelink_get_info(info) && info.connected;
    const uint32_t gver = nav_version();
    const uint32_t bgver = nav_bg_version();
    uint32_t mapver = nav_map_available() ? nav_map_version() : 0;
    if (built_ && mapver != 0 && mapVer_ != 0 && mapver != mapVer_ &&
        (int32_t)(f.now - mapShownAt_) < (int32_t)NAV_MAP_FRAME_MS) {
      mapver = mapVer_;
    }
    const uint8_t theme = (uint8_t)gSettings.navTheme;
    // Фаза сегментов меняется сама по времени, поэтому её тоже надо заметить,
    // иначе «PHONE» замрёт. Сама фаза — дешёвое поле: если изменилась только
    // она, копировать поля подсказки заново незачем.
    const int8_t phase =
        (!linked && st != LinkStatus::Off) ? busyPhaseAt(f.now) : -1;
    // Возраст подсказки — тоже часть картинки (цифры гаснут), поэтому раз в
    // NAV_STALE_MS/8 view пересобирается даже без новых пакетов: сравнение с
    // drawn_ тогда само заметит переход «живое → устаревшее».
    const bool staleTick = (f.now - staleCheckedAt_) >= NAV_STALE_MS / 8;
    if (built_ && !staleTick && gver == guideVer_ && st == status_ && linked == linked_ &&
        bgver == bgVer_ && mapver == mapVer_ && theme == theme_) {
      view_.busyPhase = phase;
      busyPhase_ = phase;
      return;
    }
    staleCheckedAt_ = f.now;
    view_ = nav_view(f.now);
    built_ = true;
    guideVer_ = gver;
    bgVer_ = bgver;
    if (mapver != mapVer_ && mapver != 0) mapShownAt_ = f.now;
    mapVer_ = mapver;
    theme_ = theme;
    status_ = st;
    linked_ = linked;
    busyPhase_ = phase;
  }
  // Перерисовка по изменению изображения, а не по таймеру: подсказка и статус
  // входят в view, поэтому differ видит их сам.
  void frame(const ui::Frame&) override {
    if (drawnValid_ && sameNavView(drawn_, view_)) return;
    draw_nav_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  NavView view_{};
  NavView drawn_{};
  bool drawnValid_ = false;
  bool built_ = false;  // view_ собран хотя бы раз
  uint32_t guideVer_ = 0;
  uint32_t bgVer_ = 0;
  uint32_t mapVer_ = 0;
  uint32_t mapShownAt_ = 0;
  uint8_t theme_ = 0xFF;
  LinkStatus status_ = LinkStatus::Off;
  bool linked_ = false;
  uint32_t staleCheckedAt_ = 0;
  bool navOff_ = false;
  uint32_t navOffSince_ = 0;
  int8_t busyPhase_ = -1;
};

}  // namespace

Screen& nav_screen() {
  static NavScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
