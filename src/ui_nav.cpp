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

#include <string.h>

#include "config.h"
#include "nav.h"
#include "nav_arrows.h"
#include "ui_compositor.h"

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
};

bool sameNavViewExceptBusy(const NavView& a, const NavView& b) {
  if (a.status != b.status || a.linked != b.linked || a.haveGuide != b.haveGuide ||
      a.stale != b.stale)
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
    v.stale = (uint32_t)(now - g.atMs) > NAV_STALE_MS;
  }
  return v;
}

// --- Экран навигации -------------------------------------------------------
// Компоновка (круг 360x360, рабочая окружность r≈175 от центра 180,180):
//
//            NAV                        <- заголовок
//   ┌────────────────────┬─────────────┐
//   │    ↱               │             │  <- стрелка манёвра слева,
//   │                    │    042      │     скорость справа
//   │   150 m            │   km/h      │  <- расстояние под стрелкой
//   ├────────────────────┴─────────────┤
//   │  ██████████░░░░░░░░░░░░░░  37%   │  <- прогресс маршрута
//   │      LEFT 2.4 km                 │  <- остаток до финиша
//   └──────────────────────────────────┘
//              PHONE ON
//
// Манёвр и расстояние — самая важная пара в дороге, поэтому они в левой
// половине и крупно; скорость из пакета навигатора справа, семисегментным
// рендером, как на Dash и Drag. Ниже — полоса прогресса и остаток: «сколько
// ещё ехать» одним взглядом. Статус телефона остаётся внизу, как был.

// Геометрия. Раскладка повторяет компоновку экрана:
//   заголовок NAV (y=34), манёвр словом (y=72), линия 90,
//   слева значок манёвра 96x96 (центр y=148) и расстояние (y=220), справа
//   табло скорости (центр y=152) и «km/h» (y=206),
//   полоса прогресса с процентами (y=246), остаток маршрута (y=274),
//   линия 294, статус телефона (y=312), подсказка свайпа (y=338).
// Левая и правая половины — по центру экрана: 90 и 270.
//
// Высоты подобраны по кругу: на y=250 свободная ширина — около 320 px, поэтому
// полоса 170 px с процентами (Font2 без масштаба, до 33 px у «100%») занимает
// 170+8+33 = 211 и уверенно помещается рядом с осью экрана.
constexpr int NAV_LEFT_CX = SCREEN_CENTER_X / 2;                    // 90
constexpr int NAV_RIGHT_CX = SCREEN_CENTER_X + SCREEN_CENTER_X / 2; // 270
constexpr int NAV_MANEUV_Y = 148;   // центр значка манёвра
constexpr int NAV_DIST_Y = 220;     // центр строки расстояния до манёвра
constexpr int NAV_DIST_SIZE = 2;    // Font2 в два раза: «12.4 km» ≈ 98 px в половину
constexpr int NAV_SPEED_Y = 152;    // центр табло скорости
constexpr int NAV_UNIT_Y = 206;     // подпись km/h под табло
constexpr int NAV_BAR_Y = 246;      // полоса прогресса
constexpr int NAV_BAR_H = 10;
constexpr int NAV_BAR_W = 170;
constexpr int NAV_PCT_GAP = 8;      // зазор между полосой и процентами
constexpr int NAV_REMAIN_Y = 274;   // остаток маршрута под полосой
constexpr int NAV_RULE_TOP = 90;    // разделитель под словом манёвра
constexpr int NAV_RULE_BOTTOM = 294; // разделитель над статусом телефона
constexpr int NAV_STATUS_Y = 312;
constexpr int NAV_HINT_Y = 338;

// Значок манёвра: синий скруглённый квадрат с белой стрелкой внутри. Стрелки в
// масках нарисованы на весь кадр 96x96 (максимум 86x85 пикселей чернил), поэтому
// под подложку их надо уменьшить, а не просто положить сверху: иначе белое
// закрасило бы весь значок и синего фона не осталось бы видно.
constexpr int NAV_BADGE_W = 96;                  // сторона подложки
constexpr int NAV_BADGE_R = 20;                  // радиус скругления
constexpr int NAV_BADGE_ARROW = 66;              // стрелка внутри значка
constexpr uint16_t NAV_BADGE_BG = 0x1C7F;        // синий фон значка
constexpr uint16_t NAV_BADGE_INK = 0xFFFF;       // белая стрелка на синем

// Табло скорости на Nav — то же, что на Dash, только меньше: разряды 40x68,
// сегмент 7 px. Форма одна (два разряда и "km/h"), поэтому отрисовка общая —
// draw_speed_gauge() из блока Dash. В правой половине табло должно читаться
// боковым зрением, но спорить размером со стрелкой манёвра ему незачем.
constexpr int NAV_DIGIT_W = 40;
constexpr int NAV_DIGIT_H = 68;
constexpr int NAV_SEG_T = 7;
constexpr int NAV_DIGIT_GAP = 10;
constexpr SpeedGauge NAV_SPEED_GAUGE = {
    NAV_RIGHT_CX,
    NAV_SPEED_Y - NAV_DIGIT_H / 2,
    NAV_DIGIT_W,
    NAV_DIGIT_H,
    NAV_SEG_T,
    NAV_DIGIT_GAP,
    NAV_UNIT_Y - (NAV_SPEED_Y - NAV_DIGIT_H / 2) - NAV_DIGIT_H,  // 20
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
// слева, чтобы строка читалась как «осталось всего»: "LEFT 2.4 km".
void format_nav_remain(uint32_t m, char* out, size_t len)
{
  char dist[16];
  format_nav_dist(m, dist, sizeof(dist));
  snprintf(out, len, "LEFT %s", dist);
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
  d.fillRoundRect(x, y, NAV_BADGE_W, NAV_BADGE_W, NAV_BADGE_R, bg);
  if (rows)
    draw_icon_mask_scaled(d, cx, cy, NAV_ARROW_W, NAV_ARROW_H, NAV_BADGE_ARROW,
                          rows, ink);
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
                       const char* pct)
{
  const int barX = SCREEN_CENTER_X - NAV_BAR_W / 2;
  d.drawRoundRect(barX, NAV_BAR_Y, NAV_BAR_W, NAV_BAR_H, NAV_BAR_H / 2, UI_DIM);
  const int innerX = barX + 2;
  const int innerW = NAV_BAR_W - 4;
  const int fillW = innerW * (int)progress / 100;
  if (fillW > 0)
    d.fillRoundRect(innerX, NAV_BAR_Y + 2, fillW, NAV_BAR_H - 4, (NAV_BAR_H - 4) / 2,
                    dim ? UI_DIM : TFT_WHITE);
  // Проценты — Font2 без масштаба: их ширина уже посчитана textWidth(), а
  // третий аргумент drawString() — индекс шрифта, а не масштаб (см. расстояние).
  const int pctW = d.textWidth(pct, &fonts::Font2);
  d.setTextColor(dim ? UI_DIM : UI_SUBTLE, TFT_BLACK);
  d.drawString(pct, barX + NAV_BAR_W + NAV_PCT_GAP + pctW / 2,
               NAV_BAR_Y + NAV_BAR_H / 2, &fonts::Font2);
}

// Экран навигации пассивен: ни подключение, ни отключение телефона отсюда не
// делаются — только показ подсказки навигатора и статус радио внизу. Управление
// радио — в окне Phone Monitor.
void draw_nav_screen(const NavView* prev, const NavView& v)
{
  auto &d = g();

  // Изменилась только фаза внизу — перерисовываем сегменты, а не кадр.
  if (prev && prev->busyPhase >= 0 && v.busyPhase >= 0 &&
      prev->busyPhase != v.busyPhase && sameNavViewExceptBusy(*prev, v)) {
    drawBusySegmentsOnly(v.busyPhase);
    flushDirty();
    return;
  }

  const LinkStatus st = (LinkStatus)v.status;
  const bool linked = v.linked;
  char buf[48];

  // Заголовок как на About и на Drag/Trip: шрифт Font2 size 2, а не крупные
  // цифры. Слово MOD ставит Nav в один ряд с замерами — экран показывает режим,
  // а не отдельную величину, и крупный заголовок тут только спорил со стрелкой.
  screenHeader(d, "NAV MOD", 34, 2);

  // Вторая строка — направление манёвра словом. Она же служит подписью к
  // стрелке: крупная иконка и мелкое слово повторяют друг друга намеренно —
  // стрелка читается сразу, слово уточняет разворот и прибытие.
  d.setTextColor(UI_SUBTLE, TFT_BLACK);
  d.drawString(v.haveGuide ? nav_maneuver_text(v.maneuver) : "", SCREEN_CENTER_X, 72, 2);
  drawRule(d, NAV_RULE_TOP);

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
    // Расстояние — первое, что нужно водителю, поэтому оно крупное. Это Font2 в
    // два раза, а не Font4: в Font4 нет '.', 'k', 'm' и '/', поэтому «12.4 km»
    // нарисовалось бы с пропусками. Третий аргумент drawString() — индекс шрифта
    // (fontdata[]), а не масштаб, поэтому размер задаётся setTextSize().
    // «245.3 km» в size 2 — это 114 px из ~150 доступных в половине.
    d.setTextSize(NAV_DIST_SIZE);
    d.setTextColor(main, TFT_BLACK);
    d.drawString(dist, NAV_LEFT_CX, NAV_DIST_Y, &fonts::Font2);
    d.setTextSize(1);

    // Правая половина — скорость из пакета навигатора. Табло то же, что на
    // главном экране (draw_speed_gauge): диапазон 0…99, оба разряда видны
    // всегда, у 0…9 десятки погашены. Устаревшая подсказка гасит и цифры, и
    // подпись.
    draw_speed_gauge(NAV_SPEED_GAUGE, v.speed, main, UI_FRAME);
    draw_speed_label(NAV_SPEED_GAUGE, muted);

    // Прогресс маршрута и остаток до финиша.
    snprintf(buf, sizeof(buf), "%u%%", (unsigned)v.progress);
    draw_nav_progress(d, v.progress, v.stale, buf);

    char remain[32];
    format_nav_remain(v.remain_m, remain, sizeof(remain));
    d.setTextColor(main, TFT_BLACK);
    d.drawString(remain, SCREEN_CENTER_X, NAV_REMAIN_Y, 2);
  }
  else
  {
    // Пакета NV| нет: навигация в ScooterNav не запущена либо пакет ещё не
    // дошёл. Чужие команды канала здесь не показываются — см. комментарий к
    // NavView. Подсказка зависит от линка: без телефона идти в PHONE, с
    // телефоном — запускать маршрут.
    d.setTextColor(UI_DIM, TFT_BLACK);
    const char* line1 = linked ? "no navigation yet" : "phone not connected";
    const char* line2 = linked ? "start a route in ScooterNav" : "open PHONE to connect";
    d.drawString(line1, SCREEN_CENTER_X, 168, 2);
    d.drawString(line2, SCREEN_CENTER_X, 196, 1);
  }

  drawRule(d, NAV_RULE_BOTTOM, 60, 240);

  // Статус телефона внизу: два состояния — отключён и подключён. Промежуточные
  // (реклама, подключение) показываются сегментами, пока линк не поднялся.
  const uint16_t statusColor = link_status_color(linked, st);
  d.setTextColor(statusColor, TFT_BLACK);
  if (linked)
  {
    hideBusyLine();
    d.drawString("PHONE ON", SCREEN_CENTER_X, NAV_STATUS_Y, 2);
  }
  else if (st == LinkStatus::Off)
  {
    hideBusyLine();
    d.drawString("PHONE OFF", SCREEN_CENTER_X, NAV_STATUS_Y, 2);
  }
  else
  {
    drawBusyLine(d, "PHONE", NAV_STATUS_Y, TFT_ORANGE,
                 v.busyPhase < 0 ? 0 : v.busyPhase);
  }

  drawSwipeHint(d, "SWIPE UP - PHONE", NAV_HINT_Y);

  flush();
}

class NavScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Nav; }
  void invalidate() override { drawnValid_ = false; }
  void leave(ui::Id) override {
    // Состояния листания больше нет: экран каждый раз собирается заново по
    // текущей подсказке, а кэш кадра при возврате не нужен.
    drawnValid_ = false;
    built_ = false;
  }
  void tick(const ui::Frame& f) override {
    // View строится не каждый такт: tick() зовётся сотни раз в секунду, а
    // подсказка меняется не чаще раза в секунду. Дешёвый ключ — версия
    // подсказки (растёт на каждый принятый пакет и на её сброс) и состояние линка.
    const LinkStatus st = blelink_status();
    BleLinkInfo info;
    const bool linked = blelink_get_info(info) && info.connected;
    const uint32_t gver = nav_version();
    // Фаза сегментов меняется сама по времени, поэтому её тоже надо заметить,
    // иначе «PHONE» замрёт. Сама фаза — дешёвое поле: если изменилась только
    // она, копировать поля подсказки заново незачем.
    const int8_t phase =
        (!linked && st != LinkStatus::Off) ? busyPhaseAt(f.now) : -1;
    // Возраст подсказки — тоже часть картинки (цифры гаснут), поэтому раз в
    // NAV_STALE_MS/8 view пересобирается даже без новых пакетов: сравнение с
    // drawn_ тогда само заметит переход «живое → устаревшее».
    const bool staleTick = (f.now - staleCheckedAt_) >= NAV_STALE_MS / 8;
    if (built_ && !staleTick && gver == guideVer_ && st == status_ && linked == linked_) {
      view_.busyPhase = phase;
      busyPhase_ = phase;
      return;
    }
    staleCheckedAt_ = f.now;
    view_ = nav_view(f.now);
    built_ = true;
    guideVer_ = gver;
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
  LinkStatus status_ = LinkStatus::Off;
  bool linked_ = false;
  uint32_t staleCheckedAt_ = 0;
  int8_t busyPhase_ = -1;
};

}  // namespace

Screen& nav_screen() {
  static NavScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
