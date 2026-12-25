/*
 * Экран «Об устройстве» (About): плата, дисплей, карта и кнопка WEB.
 *
 * Настройки правятся только веб-формой; здесь — данные устройства, состояние
 * карты и единственный интерактивный элемент: кнопка WEB. Поднятие точки
 * доступа занимает сотни мс и идёт в отдельной задаче, поэтому у кнопки есть
 * промежуточное состояние.
 * Архитектура и контракт экрана — docs/UI_DEV.md; общие имена экранов берут
 * из include/ui_internal.h.
 */
#include "ui_internal.h"

#include <string.h>

#include "config.h"
#include "settings.h"
#include "storage.h"
#include "ui_compositor.h"
#include "web.h"

namespace ui {
namespace internal {
namespace {

// Кнопка WEB: центр между строкой статуса (y=264) и подсказкой про свайп
// (y=340). Один объект и для отрисовки, и для тап-зоны.
constexpr UiRect WEB_BTN = {85, 278, 190, 48};

// --- Экран «Об устройстве» -------------------------------------------------
// Данные устройства (название и модель), идентификация платы, дата сборки,
// состояние карты и кнопка WEB. Настройки правятся только в веб-форме.

// Что видно на About: строки платы/дисплея постоянны, а меняются карта и кнопка
// WEB (она же показывает состояние переключения радио).
struct AboutView {
  bool webOn = false;
  bool webBusy = false;
  bool webRequested = false;  // true — включаем, false — выключаем
  bool sdReady = false;
  char sdLabel[16] = {};
  char webLine[40] = {};      // SSID или "WEB DISABLED"
};

bool sameAboutView(const AboutView& a, const AboutView& b) {
  return a.webOn == b.webOn && a.webBusy == b.webBusy &&
         a.webRequested == b.webRequested && a.sdReady == b.sdReady &&
         strcmp(a.sdLabel, b.sdLabel) == 0 &&
         strcmp(a.webLine, b.webLine) == 0;
}

AboutView about_view() {
  AboutView v;
  v.webOn = web_is_enabled();
  v.webBusy = web_is_busy();
  v.webRequested = web_is_requested();
  v.sdReady = storage_sd_ready();
  snprintf(v.sdLabel, sizeof(v.sdLabel), "%s", storage_sd_label().c_str());
  snprintf(v.webLine, sizeof(v.webLine), "%s",
           v.webOn ? web_ap_ssid().c_str() : "WEB DISABLED");
  return v;
}

void draw_about_screen(const AboutView& v) {
  auto& d = g();
  screenHeader(d, "ABOUT", 34, 2);
  d.setTextColor(TFT_GREEN, TFT_BLACK);
  d.drawString("SmartDash", SCREEN_CENTER_X, 68, 2);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString(gSettings.model, SCREEN_CENTER_X, 96, 2);
  drawRule(d, 120);

  static const char* labels[] = {"BOARD", "DISPLAY", "BUILD", "STORAGE"};
#if SMARTDASH_FEATURE_SD
  constexpr int rowCount = 4;
#else
  constexpr int rowCount = 3;
#endif
  d.setTextDatum(middle_left);
  d.setTextColor(UI_SUBTLE, TFT_BLACK);
  for (int i = 0; i < rowCount; i++) d.drawString(labels[i], 58, 136 + i * 28, 1);
  d.setTextDatum(middle_right);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString("JC3636W518C", 302, 136, 1);
  d.drawString("360x360 ST77916", 302, 164, 1);
  d.drawString(__DATE__ " " __TIME__, 302, 192, 1);
#if SMARTDASH_FEATURE_SD
  // Строка карты: без неё непонятно, почему журналы пустые. NO CARD — красный,
  // как и признак проблемы; рабочая карта — обычный белый.
  d.setTextColor(v.sdReady ? TFT_WHITE : 0xF800, TFT_BLACK);
  d.drawString(v.sdLabel, 302, 220, 1);
#endif

  drawRule(d, 244);
  d.setTextDatum(middle_center);
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString(v.webLine, SCREEN_CENTER_X, 264, 1);

  // Единственный интерактивный элемент экрана: радио включается только по тапу.
  // Поднятие AP занимает сотни мс и делается в отдельной задаче, поэтому есть
  // промежуточное состояние — иначе кажется, что тап не сработал.
  const uint16_t btnBg =
      v.webBusy ? UI_BUSY_BG : (v.webOn ? UI_OK_BG : UI_DIM);
  d.fillRoundRect(WEB_BTN.x, WEB_BTN.y, WEB_BTN.w, WEB_BTN.h, 8, btnBg);
  d.setTextColor(v.webBusy ? TFT_BLACK : (v.webOn ? TFT_GREEN : TFT_BLACK), btnBg);
  const char* btnText =
      v.webBusy ? (v.webRequested ? "WEB STARTING..." : "WEB STOPPING...")
                : (v.webOn ? "WEB ON - TAP TO DISABLE" : "WEB OFF - TAP TO ENABLE");
  d.drawString(btnText, WEB_BTN.x + WEB_BTN.w / 2, WEB_BTN.y + WEB_BTN.h / 2, 1);

  drawSwipeHint(d, "SWIPE UP - BACK", 340);
  flush();
}

// About — событийный экран, но и он собирается по view: строки STORAGE и кнопки
// WEB меняются без действий пользователя (карта, старт/стоп радио). Период —
// только частота пересборки view: кадр выводится, когда картинка изменилась.
constexpr uint32_t ABOUT_REFRESH_MS = 1000;

class AboutScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::About; }
  bool inCarousel() const override { return false; }
  void invalidate() override {
    drawnValid_ = false;
    built_ = false;  // тап по кнопке WEB должен отразиться сразу
  }
  void tick(const ui::Frame& f) override {
    // about_view() зовёт storage_sd_label() (SD_MMC.cardSize()) и собирает две
    // строки. Карта и радио меняются редко, а тап по кнопке сам инвалидирует
    // экран, поэтому пересобираем view по смене дешёвых признаков, а не каждый
    // такт.
    const bool webOn = web_is_enabled();
    const bool webBusy = web_is_busy();
    const bool sd = storage_sd_ready();
    if (built_ && webOn == webOn_ && webBusy == webBusy_ && sd == sd_ &&
        f.now - builtAt_ < ABOUT_REFRESH_MS)
      return;
    view_ = about_view();
    built_ = true;
    builtAt_ = f.now;
    webOn_ = webOn;
    webBusy_ = webBusy;
    sd_ = sd;
  }
  void frame(const ui::Frame&) override {
    if (drawnValid_ && sameAboutView(drawn_, view_)) return;
    draw_about_screen(view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  AboutView view_{};
  AboutView drawn_{};
  bool drawnValid_ = false;
  bool built_ = false;
  uint32_t builtAt_ = 0;
  bool webOn_ = false;
  bool webBusy_ = false;
  bool sd_ = false;
};

}  // namespace

// Тап по кнопке WEB: радио поднимает и опускает веб-задача, поэтому здесь
// только заказ. Кадр соберётся сам — differ увидит «WEB STARTING...».
void about_tap(int32_t x, int32_t y) {
  if (!WEB_BTN.contains(x, y)) return;
  web_set_enabled(!web_is_enabled());
  ui::screen_for(ui::Id::About).invalidate();
}

Screen& about_screen() {
  static AboutScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
