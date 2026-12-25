/*
 * Экран ELM Monitor: поиск адаптера, список устройств и данные активного линка.
 *
 * Список найденных устройств и сведения о линке приходят снимком из фасада ELM;
 * view собирается по дешёвому ключу в tick(), потому что снимок берётся под
 * мьютексом. До подключения экран показывает список, после инициализации — имя,
 * адрес, протокол, RSSI и время линка. Тап по кнопке Scan или строке списка
 * разбирает elm_tap() в этом же файле.
 * Архитектура и контракт экрана — docs/UI_DEV.md; общие имена экранов берут
 * из include/ui_internal.h.
 */
#include "ui_internal.h"

#include <string.h>

#include "blelink.h"
#include "config.h"
#include "elm327.h"
#include "ui_compositor.h"

namespace ui {
namespace internal {
namespace {

// Кнопка Scan/To ELM на экране ELM Monitor: под списком найденных устройств.
constexpr UiRect ELM_SCAN_BTN = {130, 294, 100, 28};
// Список найденных адаптеров на ELM Monitor: одна колонка на всю ширину.
//
// Узкая ячейка дробит имена: на 280 px помещается полное имя и RSSI с единицами,
// а при двух колонках имя обрезается уже на середине. Фильтр Apple-пакетов и
// приоритет `compatible` держат в списке единицы, поэтому вторая колонка не нужна.
constexpr int ELM_LIST_X = 40;
constexpr int ELM_LIST_Y = 92;
constexpr int ELM_LIST_W = 280;
constexpr int ELM_LIST_ROW_H = 28;
constexpr int ELM_LIST_PITCH = 30;
constexpr int ELM_LIST_ROWS = 6;
constexpr int ELM_LIST_COUNT = ELM_LIST_ROWS;  // всего ячеек = слотов хранения
// Держать в согласии с MAX_FOUND (include/elm_internal.h): хранилище обязано
// вмещать все видимые строки, иначе часть найденного молча не доедет до экрана.

// Адрес/имя цели подключения для строки статуса ELM Monitor. Часть состояния
// экрана, поэтому differ видит его изменение (см. elm_view()).
String connectTarget;

// Индекс записи под точкой или -1, если точка вне списка/в промежутке.
int elm_list_row_at(int32_t x, int32_t y) {
  if (x < ELM_LIST_X || x > ELM_LIST_X + ELM_LIST_W) return -1;
  if (y < ELM_LIST_Y) return -1;
  const int row = (y - ELM_LIST_Y) / ELM_LIST_PITCH;
  if (row < 0 || row >= ELM_LIST_ROWS) return -1;
  if (y - (ELM_LIST_Y + row * ELM_LIST_PITCH) > ELM_LIST_ROW_H) return -1;
  return row;
}

// Цвет строки статуса ELM: зелёный при линке, серый в простое, оранжевый во
// всех промежуточных состояниях.
uint16_t elm_link_color(bool linked, ElmStatus st) {
  if (linked) return TFT_GREEN;
  return st == ElmStatus::Idle ? UI_LABEL : TFT_ORANGE;
}

// Идёт попытка поднять линк: в этот момент рядом со статусом горят сегменты.
bool elm_busy(ElmStatus st) {
  return st == ElmStatus::Scanning || st == ElmStatus::Connecting ||
         st == ElmStatus::Initializing;
}

// Человекочитаемая строка статуса для ELM Monitor. Если задан конкретный адрес,
// он добавлен в текст. Слово ELM в строках не повторяется: заголовок экрана уже
// называется ELM.
String elm_status_text(ElmStatus s) {
  switch (s) {
    case ElmStatus::Idle:         return "Idle";
    case ElmStatus::Scanning:     return "Scanning devices";
    case ElmStatus::Connecting:   return connectTarget.length() ? ("Connecting " + connectTarget) : String("Connecting...");
    case ElmStatus::Initializing: return "Initializing...";
    case ElmStatus::Connected:    return connectTarget.length() ? ("Connected: " + connectTarget) : String("Connected");
  }
  return "";
}

// Сведения об уже подключённом адаптере. Вместо списка сканирования показываем
// имя, адрес, тип адреса, протокол и время соединения.
void draw_connected_info(lgfx::LGFX_Device& d, const ElmConnectedInfo& info,
                         uint32_t upSec) {
  char buf[64];
  d.setTextDatum(middle_center);

  snprintf(buf, sizeof(buf), "%.22s", info.name);
  drawField(d, "NAME", buf, 104, 122, TFT_WHITE);
  drawField(d, "ADDRESS", info.address, 144, 162, TFT_WHITE);
  drawField(d, "PROTOCOL", info.proto, 184, 202, TFT_GREEN);

  char up[16];
  formatUptimeSec(upSec, up, sizeof(up));
  if (info.rssi > -127) {
    snprintf(buf, sizeof(buf), "%s  %d dBm  %s", addrTypeText(info.typeKnown, info.addrType),
             info.rssi, up);
  } else {
    snprintf(buf, sizeof(buf), "%s  RSSI --  %s", addrTypeText(info.typeKnown, info.addrType),
             up);
  }
  d.setTextColor(UI_SUBTLE, TFT_BLACK);
  d.drawString(buf, SCREEN_CENTER_X, 226, 1);
}

// Что видно на экране ELM Monitor: состояние попытки, данные активного
// адаптера или список найденных устройств. Всё, что рисуется, лежит здесь —
// differ и paint смотрят на один объект, а не читают elm_*() по второму разу.
struct ElmView {
  uint8_t status = 0;       // ElmStatus числом
  bool linked = false;
  bool phoneHolds = false;  // радио у канала с телефоном
  bool busy = false;        // идёт попытка: рядом с текстом горят сегменты
  int8_t busyPhase = -1;
  uint32_t upSec = 0;       // время линка: меняется раз в секунду
  char statusText[48] = {};
  ElmConnectedInfo info{};
  uint8_t count = 0;        // строк списка найденных устройств
  ElmScanEntry entries[ELM_LIST_COUNT] = {};
};

// Сравнение без фазы: по нему видно, что кадр отличается только зажиганием
// сегментов, и тогда перерисовывается их группа, а не весь экран (~50 мс).
bool sameElmViewExceptBusy(const ElmView& a, const ElmView& b) {
  if (a.status != b.status || a.linked != b.linked ||
      a.phoneHolds != b.phoneHolds || a.busy != b.busy || a.upSec != b.upSec ||
      strcmp(a.statusText, b.statusText) != 0 || a.count != b.count)
    return false;
  if (a.linked)
    return strcmp(a.info.name, b.info.name) == 0 &&
           strcmp(a.info.address, b.info.address) == 0 &&
           strcmp(a.info.proto, b.info.proto) == 0 &&
           a.info.rssi == b.info.rssi && a.info.addrType == b.info.addrType &&
           a.info.typeKnown == b.info.typeKnown;
  for (uint8_t i = 0; i < a.count; i++) {
    if (a.entries[i].rssi != b.entries[i].rssi ||
        a.entries[i].compatible != b.entries[i].compatible ||
        strcmp(a.entries[i].name, b.entries[i].name) != 0 ||
        strcmp(a.entries[i].address, b.entries[i].address) != 0)
      return false;
  }
  return true;
}

bool sameElmView(const ElmView& a, const ElmView& b) {
  return a.busyPhase == b.busyPhase && sameElmViewExceptBusy(a, b);
}

// Собрать view. Статусный текст склеивается здесь, а не в рисовании: address
// подключения (connectTarget) — часть состояния экрана, и differ обязан видеть
// его изменение.
ElmView elm_view(uint32_t now) {
  ElmView v;
  const ElmStatus st = elm_status();
  v.status = (uint8_t)st;
  v.linked = elm_get_connected(v.info);
  v.phoneHolds = elm_is_paused();
  const String text = v.linked ? String("CONNECTED")
                               : (v.phoneHolds ? String("PHONE HOLDS RADIO")
                                               : elm_status_text(st));
  snprintf(v.statusText, sizeof(v.statusText), "%s", text.c_str());
  v.busy = !v.linked && !v.phoneHolds && elm_busy(st);
  v.busyPhase = v.busy ? busyPhaseAt(now) : -1;
  if (v.linked)
    v.upSec = (now - v.info.sinceMs) / 1000;
  else
    v.count = (uint8_t)elm_get_found(v.entries, ELM_LIST_COUNT);
  return v;
}

// Полноэкранный экран подключения. Весь контент держится внутри вписанной
// окружности. До подключения — статус и список найденных BLE-устройств с цветом
// по уровню RSSI. После подключения — данные активного ELM; новый поиск только
// по тапу Scan.
void draw_elm_screen(const ElmView* prev, const ElmView& v) {
  auto& d = g();

  // Изменилась только фаза — перерисовываем сегменты, текст не трогаем.
  if (prev && prev->busyPhase >= 0 && v.busyPhase >= 0 &&
      prev->busyPhase != v.busyPhase && sameElmViewExceptBusy(*prev, v)) {
    drawBusySegmentsOnly(v.busyPhase);
    flushDirty();
    return;
  }

  // Круглый экран: у верхнего и нижнего краёв доступная ширина меньше.
  // Держим всё внутри вписанной окружности (радиус ~175 от центра 180,180).
  screenHeader(d, "ELM", 34, 2);

  const ElmStatus st = (ElmStatus)v.status;
  const ElmConnectedInfo& info = v.info;
  const bool linked = v.linked;
  const bool phoneHolds = v.phoneHolds;
  const uint16_t statusColor = elm_link_color(linked, st);
  if (v.busy) {
    drawBusyLine(d, v.statusText, 62, statusColor, v.busyPhase);
  } else {
    hideBusyLine();
    d.setTextDatum(lgfx::middle_center);
    d.setTextColor(phoneHolds ? TFT_ORANGE : statusColor, TFT_BLACK);
    d.drawString(v.statusText, SCREEN_CENTER_X, 62, 2);
  }

  drawRule(d, 84);

  if (linked) {
    draw_connected_info(d, info, v.upSec);
  }
  else if (phoneHolds)
  {
    d.setTextColor(UI_SUBTLE, TFT_BLACK);
    d.drawString("PHONE owns the radio", SCREEN_CENTER_X, 150, 2);
    d.drawString("OBD polling is stopped while", SCREEN_CENTER_X, 182, 1);
    d.drawString("the phone holds the radio", SCREEN_CENTER_X, 200, 1);
    d.setTextColor(UI_LABEL, TFT_BLACK);
    d.drawString("Tap To ELM to switch back", SCREEN_CENTER_X, 232, 1);
  }
  else
  {
    const size_t n = v.count;
    if (n == 0) {
      d.setTextColor(UI_LABEL, TFT_BLACK);
      d.drawString("No BLE devices yet", SCREEN_CENTER_X, 164, 2);
      d.drawString("Keep ELM nearby", SCREEN_CENTER_X, 192, 2);
    } else {
      for (size_t i = 0; i < n; i++) {
        const ElmScanEntry& e = v.entries[i];
        const int y0 = ELM_LIST_Y + (int)i * ELM_LIST_PITCH;
        uint16_t bg = e.compatible ? UI_OK_BG : UI_FRAME;
        d.fillRoundRect(ELM_LIST_X, y0, ELM_LIST_W, ELM_LIST_ROW_H, 5, bg);

        // Имя на всю ширину строки; обрезка по измеренной ширине Font2, потому
        // что шрифт пропорциональный и число символов ничего не говорит о том,
        // влезет строка или нет. Место под RSSI с единицами оставляем заранее.
        char name[40];
        fit_text(d, e.name, name, sizeof(name), ELM_LIST_W - 100, &fonts::Font2);
        d.setTextDatum(middle_left);
        d.setTextColor(TFT_WHITE, bg);
        d.drawString(name, ELM_LIST_X + 10, y0 + 9, 2);

        // Короткий MAC (последние 8 символов) меньшим шрифтом на второй строке.
        const char* shortAddr = e.address;
        size_t len = strlen(shortAddr);
        if (len > 8) shortAddr += len - 8;
        d.setTextColor(UI_LABEL, bg);
        d.drawString(shortAddr, ELM_LIST_X + 10, y0 + 21, 1);

        char rssi[12];
        snprintf(rssi, sizeof(rssi), "%d dBm", e.rssi);
        d.setTextDatum(middle_right);
        d.setTextColor(e.rssi > -70 ? TFT_GREEN : TFT_ORANGE, bg);
        d.drawString(rssi, ELM_LIST_X + ELM_LIST_W - 10, y0 + 14, 2);
      }
    }
  }

  // Кнопка внизу, под списком: сверху она отнимала место у строк, а сам список
  // и есть главное на этом экране.
  d.setTextDatum(middle_center);
  d.drawRoundRect(ELM_SCAN_BTN.x, ELM_SCAN_BTN.y, ELM_SCAN_BTN.w, ELM_SCAN_BTN.h, 6, UI_DIM);
  d.setTextColor(UI_SUBTLE, TFT_BLACK);
  d.drawString(phoneHolds ? "To ELM" : "Scan", SCREEN_CENTER_X,
               ELM_SCAN_BTN.y + ELM_SCAN_BTN.h / 2, 2);

  flush();
}

// Экраны телефона и ELM Monitor обновляются при изменении view, а не по
// таймеру: сегменты «идёт попытка» стали полем view, а полный кадр здесь стоит
// ~50 мс, поэтому по расписанию его собирать незачем. Период ниже — частота
// пересборки view (RSSI и список скана), а не кадра: кадр по-прежнему только
// когда картинка изменилась.
constexpr uint32_t ELM_REFRESH_MS = 600;
class ElmScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::ElmConnect; }
  bool inCarousel() const override { return false; }
  bool entryEffects() const override { return true; }
  void enter(ui::Id) override {
    connectTarget = "";
    drawnValid_ = false;
    // Строка статуса могла содержать адрес прошлой цели: view нужно собрать заново.
    built_ = false;
    // RSSI живого линка опрашиваем только пока экран открыт: HCI-команда встаёт
    // в очередь рядом с запросами OBD и на главном экране лишняя. Поиск и
    // подключение живут в elmTask и продолжаются при любой навигации: открытие
    // экрана не сбрасывает состояние сканера.
    elm_set_rssi_watch(true);
  }
  void leave(ui::Id) override {
    // Уровень сигнала нужен только на этом экране.
    elm_set_rssi_watch(false);
    drawnValid_ = false;
    built_ = false;
  }
  void invalidate() override {
    drawnValid_ = false;
    built_ = false;
  }
  void tick(const ui::Frame& f) override {
    // Дешёвый ключ, как у Nav: сборка ElmView тянет снимок списка под
    // portENTER_CRITICAL и собирает String для статуса, а tick() зовётся сотни
    // раз в секунду. Пересобираем по смене статуса/линка/фазы, раз в секунду
    // (время линка) и раз в ELM_REFRESH_MS — чтобы поймать RSSI и новые
    // устройства в списке скана. Это прежняя частота кадра на этом экране.
    const ElmStatus st = elm_status();
    const bool linked = elm_is_connected();
    const bool holds = elm_is_paused();
    const int8_t phase =
        (!linked && !holds && elm_busy(st)) ? busyPhaseAt(f.now) : -1;
    const uint32_t upSec = linked ? f.now / 1000 : 0;
    if (built_ && st == status_ && linked == linked_ && holds == holds_ &&
        upSec == upSec_ && f.now - builtAt_ < ELM_REFRESH_MS) {
      // Изменилась только фаза: список скана и данные линка не трогаем.
      view_.busyPhase = phase;
      busyPhase_ = phase;
      return;
    }
    view_ = elm_view(f.now);
    built_ = true;
    builtAt_ = f.now;
    status_ = st;
    linked_ = linked;
    holds_ = holds;
    busyPhase_ = phase;
    upSec_ = upSec;
  }
  void frame(const ui::Frame&) override {
    if (drawnValid_ && sameElmView(drawn_, view_)) return;
    draw_elm_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  ElmView view_{};
  ElmView drawn_{};
  bool drawnValid_ = false;
  bool built_ = false;
  uint32_t builtAt_ = 0;
  ElmStatus status_ = ElmStatus::Idle;
  bool linked_ = false;
  bool holds_ = false;
  int8_t busyPhase_ = -1;
  uint32_t upSec_ = 0;
};

}  // namespace

// Тап по экрану ELM Monitor: кнопка Scan/To ELM и строки списка найденных.
// Разбор живёт здесь, потому что геометрия (ELM_SCAN_BTN, ELM_LIST_*) и состояние
// строки статуса (connectTarget) — часть этого экрана.
void elm_tap(int32_t x, int32_t y) {
  if (ELM_SCAN_BTN.contains(x, y)) {
#if SMARTDASH_FEATURE_NAV
    if (elm_is_paused()) {
      // Радио держит телефон (канал `link`): тап по Scan возвращает его
      // адаптеру. Канал снимается целиком — выключение уже выключенного ничего
      // не делает.
      blelink_set_enabled(false);
      ui::screen_for(ui::Id::ElmConnect).invalidate();
      return;
    }
#endif
    connectTarget = "";
    elm_start_scan();
    // Текст статуса берётся из connectTarget и elm_status(): differ поймает
    // это сам, invalidate() нужен только чтобы список стёрся сразу.
    ui::screen_for(ui::Id::ElmConnect).invalidate();
    return;
  }
  // Подключённый адаптер показывается как информация: тапы по области списка
  // игнорируются. Для смены устройства есть кнопка Scan.
  if (elm_is_connected()) return;
  const int row = elm_list_row_at(x, y);
  if (row >= 0) {
    ElmScanEntry entries[ELM_LIST_COUNT];
    size_t n = elm_get_found(entries, ELM_LIST_COUNT);
    if (row < (int)n) {
      connectTarget = entries[row].address;
      elm_connect(connectTarget);
      ui::screen_for(ui::Id::ElmConnect).invalidate();
    }
  }
}

Screen& elm_screen() {
  static ElmScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
