/*
 * Окно подключения к телефону (Phone Monitor).
 *
 * Режимом владеет канал с телефоном (lib/blelink): прибор рекламируется как
 * GATT-сервер, приложение на телефоне подключается к нему само. Экран только
 * включает и выключает режим по тапу и рисует снимок канала.
 * Тап по кнопке Connect/Disconnect разбирает phone_tap() в этом же файле.
 * Архитектура и контракт экрана — docs/UI_DEV.md, канал — docs/LINK_DEV.md;
 * общие имена экранов берут из include/ui_internal.h.
 */
#include "ui_internal.h"

#include <string.h>

#include "blelink.h"
#include "config.h"
#include "ui_compositor.h"
#include "web.h"

namespace ui {
namespace internal {
namespace {

// Кнопка Connect/Disconnect в окне Phone Monitor (шире, на той же строке).
constexpr UiRect PHONE_BTN = {90, 94, 180, 28};

// Что видно в окне подключения к телефону: режим канала, состояние линка и
// данные подключения. Сегменты горят только пока идёт попытка — их фаза тоже
// часть view.
struct PhoneView {
  bool on = false;        // режим канала включён
  uint8_t status = 0;     // LinkStatus числом
  bool linked = false;
  bool busy = false;
  int8_t busyPhase = -1;
  uint32_t upSec = 0;     // время линка
  uint32_t rx = 0;        // принято команд
  uint32_t tx = 0;        // отправлено событий
  uint32_t drop = 0;      // событий не ушло: нет подписки или полное кольцо
  uint16_t mtu = 0;
  uint8_t addrType = 0;
  bool typeKnown = false;
  char address[24] = {};
  char state[BLELINK_STATE_MAX] = {};
};

bool samePhoneViewExceptBusy(const PhoneView& a, const PhoneView& b) {
  return a.on == b.on && a.status == b.status && a.linked == b.linked &&
         a.busy == b.busy && a.upSec == b.upSec && a.rx == b.rx &&
         a.tx == b.tx && a.drop == b.drop && a.mtu == b.mtu &&
         a.addrType == b.addrType && a.typeKnown == b.typeKnown &&
         strcmp(a.address, b.address) == 0 && strcmp(a.state, b.state) == 0;
}

bool samePhoneView(const PhoneView& a, const PhoneView& b) {
  return a.busyPhase == b.busyPhase && samePhoneViewExceptBusy(a, b);
}

PhoneView phone_view(uint32_t now) {
  PhoneView v;
  const LinkStatus st = blelink_status();
  BleLinkInfo info;
  blelink_get_info(info);
  v.on = blelink_is_enabled();
  v.status = (uint8_t)st;
  v.linked = info.connected;
  v.busy = v.on && !v.linked && link_busy(st);
  v.busyPhase = v.busy ? busyPhaseAt(now) : -1;
  v.rx = info.rxCount;
  v.tx = info.txCount;
  v.drop = info.txDropped;
  // Строку состояния подставляет приложение телефона, а встроенные шрифты
  // LovyanGFX покрывают только латиницу: многобайтовые символы превратились бы
  // в мусорные глифы, поэтому всё выше ASCII заменяется на '?'.
  size_t j = 0;
  for (size_t i = 0; info.state[i] && j + 1 < sizeof(v.state); i++) {
    const unsigned char c = (unsigned char)info.state[i];
    v.state[j++] = c < 0x80 ? (char)c : '?';
  }
  v.state[j] = '\0';
  if (v.linked) {
    v.upSec = (now - info.sinceMs) / 1000;
    v.mtu = info.mtu;
    v.addrType = info.addrType;
    v.typeKnown = info.typeKnown;
    // Копируется вручную, а не strncpy(): поле уже обнулено, но завершающий
    // ноль должен быть гарантирован независимо от длины адреса в снимке —
    // иначе экран читал бы за концом буфера.
    strncpy(v.address, info.address, sizeof(v.address) - 1);
    v.address[sizeof(v.address) - 1] = '\0';
  }
  return v;
}

// Окно подключения к телефону — модальный экран: кнопка Connect/Disconnect и
// состояние линка. Только здесь канал просит радио у ELM327.
void draw_phone_screen(const PhoneView* prev, const PhoneView& v)
{
  auto &d = g();

  // Изменились только сегменты — перерисовываем их группу, а не весь экран:
  // полный кадр здесь стоит ~50 мс, а фаза меняется каждые 260 мс.
  if (prev && prev->busyPhase >= 0 && v.busyPhase >= 0 &&
      prev->busyPhase != v.busyPhase && samePhoneViewExceptBusy(*prev, v)) {
    drawBusySegmentsOnly(v.busyPhase);
    flushDirty();
    return;
  }

  const LinkStatus st = (LinkStatus)v.status;
  const bool on = v.on;
  const bool linked = v.linked;

  screenHeader(d, "PHONE", 38, 4);

  const uint16_t statusColor = link_status_color(linked, st);
  if (v.busy)
  {
    // Единственный признак «процесс жив» на этом экране: текст меняется редко,
    // а сегменты идут по общему индикатору.
    drawBusyLine(d, link_status_text(st), 74, statusColor, v.busyPhase);
  }
  else
  {
    hideBusyLine();
    d.setTextColor(statusColor, TFT_BLACK);
    d.drawString(on ? link_status_text(st) : "LINK DISABLED", SCREEN_CENTER_X, 74, 2);
  }

  char buf[48];
  if (!on)
  {
    // Выключено: одна кнопка Connect — включает режим, и прибор начинает
    // рекламироваться. Подключаться надо из приложения: iOS показывает прибор и
    // в «Настройки → Bluetooth», но своего HID-сервиса у прибора нет, и такое
    // соединение живёт без подписки и без команд, занимая единственный линк.
    d.drawRoundRect(PHONE_BTN.x, PHONE_BTN.y, PHONE_BTN.w, PHONE_BTN.h, 6, UI_DIM);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString("Connect", SCREEN_CENTER_X, PHONE_BTN.y + PHONE_BTN.h / 2, 2);
    d.setTextColor(UI_LABEL, TFT_BLACK);
    d.drawString("ELM327 will be disconnected", SCREEN_CENTER_X, 146, 1);
    d.drawString("Connect from the SmartDash app", SCREEN_CENTER_X, 164, 1);
    d.drawString("on the phone", SCREEN_CENTER_X, 180, 1);
  }
  else
  {
    // Включено: одна кнопка Disconnect — возвращает радио адаптеру.
    d.drawRoundRect(PHONE_BTN.x, PHONE_BTN.y, PHONE_BTN.w, PHONE_BTN.h, 6, UI_DIM);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString("Disconnect", SCREEN_CENTER_X, PHONE_BTN.y + PHONE_BTN.h / 2, 2);
  }
  drawRule(d, 128);

  if (linked)
  {
    // STATE — то, что прибор показывает телефону при чтении характеристики
    // состояния: последняя подставленная приложением строка. Это единственный
    // текст с телефонной стороны, который у экрана есть: имя подключённого
    // устройства периферии BLE не сообщает, а читать его отдельным запросом
    // нельзя — ATT-read к централи со стороны сервера не существует.
    drawField(d, "STATE", v.state[0] ? v.state : "-", 148, 166, TFT_WHITE);
    drawField(d, "ADDRESS", v.address, 190, 208, TFT_WHITE);

    char up[16];
    formatUptimeSec(v.upSec, up, sizeof(up));
    d.setTextColor(UI_SUBTLE, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%s  MTU %u  %s",
             addrTypeText(v.typeKnown, v.addrType), (unsigned)v.mtu, up);
    d.drawString(buf, SCREEN_CENTER_X, 232, 1);

    // Счётчики канала: видно, доходят ли команды и уходят ли события. Провал и
    // обрезка живут в консоли (`link info`): на экране это диагностика, а не
    // то, за чем следят в дороге.
    d.setTextColor(UI_LABEL, TFT_BLACK);
    snprintf(buf, sizeof(buf), "rx %lu  tx %lu  drop %lu", (unsigned long)v.rx,
             (unsigned long)v.tx, (unsigned long)v.drop);
    d.drawString(buf, SCREEN_CENTER_X, 254, 1);
  }
  else if (on)
  {
    // Без подключения: прибор рекламируется, приложение на телефоне находит
    // его по UUID сервиса и подключается само.
    d.setTextColor(UI_LABEL, TFT_BLACK);
    d.drawString("Advertising - connect from app", SCREEN_CENTER_X, 176, 2);
    d.drawString("Search for SmartDash in the" , SCREEN_CENTER_X, 198, 1);
    d.drawString("app and connect", SCREEN_CENTER_X, 214, 1);
  }

  drawRule(d, 288);
  drawSwipeHint(d, on ? "Tap Disconnect to free radio" : "ELM327 keeps the radio now", 308);
  drawSwipeHint(d, "SWIPE DOWN - BACK", 322);

  flush();
}

class PhoneScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::PhoneConnect; }
  bool inCarousel() const override { return false; }
  void invalidate() override {
    drawnValid_ = false;
    built_ = false;
  }
  void tick(const ui::Frame& f) override {
    // Те же дешёвые ворота, что у Elm: phone_view() берёт снимок канала под
    // мьютексом, а tick() зовётся сотни раз в секунду. Ключ — статус, режим,
    // признак линка и время линка раз в секунду; счётчики обновляются вместе с ними.
    const LinkStatus st = blelink_status();
    const bool on = blelink_is_enabled();
    BleLinkInfo info;
    const bool linked = blelink_get_info(info) && info.connected;
    const int8_t phase = (on && !linked && link_busy(st))
                             ? busyPhaseAt(f.now)
                             : -1;
    const uint32_t upSec = f.now / 1000;
    if (built_ && st == status_ && on == on_ && linked == linked_ && upSec == upSec_) {
      // Изменилась только фаза: снимок канала переспрашивать не надо.
      view_.busyPhase = phase;
      busyPhase_ = phase;
      return;
    }
    view_ = phone_view(f.now);
    built_ = true;
    status_ = st;
    on_ = on;
    linked_ = linked;
    busyPhase_ = phase;
    upSec_ = upSec;
  }
  void frame(const ui::Frame&) override {
    if (drawnValid_ && samePhoneView(drawn_, view_)) return;
    draw_phone_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  PhoneView view_{};
  PhoneView drawn_{};
  bool drawnValid_ = false;
  bool built_ = false;
  LinkStatus status_ = LinkStatus::Off;
  bool on_ = false;
  bool linked_ = false;
  int8_t busyPhase_ = -1;
  uint32_t upSec_ = 0;
};

}  // namespace

// Тап по кнопке Connect/Disconnect. Режимом владеет lib/blelink, поэтому экран
// только просит его включить или снять; кадр соберётся сам — differ увидит
// новый режим в view.
void phone_tap(int32_t x, int32_t y) {
  if (!PHONE_BTN.contains(x, y)) return;
  const bool enable = !blelink_is_enabled();
  if (enable) web_set_enabled(false);
  blelink_set_enabled(enable);
  ui::screen_for(ui::Id::PhoneConnect).invalidate();
}

Screen& phone_screen() {
  static PhoneScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
