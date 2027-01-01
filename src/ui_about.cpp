/*
 * Экран «Об устройстве» (About): плата, дисплей, карта, кнопки WEB и
 * обновления прошивки.
 *
 * Настройки правятся только веб-формой; здесь — данные устройства, состояние
 * карты, кнопка WEB и кнопка прошивки из /firmware.bin. Поднятие точки
 * доступа и запись прошивки занимают время и идут вне отрисовки, поэтому у
 * кнопок есть промежуточные состояния, а прогресс прошивки приходит из ota.h.
 * Архитектура и контракт экрана — docs/UI_DEV.md; общие имена экранов берут
 * из include/ui_internal.h.
 */
#include "ui_internal.h"

#include <stdio.h>
#include <string.h>

#include "config.h"
#include "ota.h"
#include "settings.h"
#include "storage.h"
#include "ui_compositor.h"
#include "web.h"

namespace ui {
namespace internal {
namespace {

// Кнопки в нижней части экрана: высота 48, ширина по половине экрана.
// С кнопкой прошивки WEB стоит слева, без неё — по центру. Один объект и для
// отрисовки, и для тап-зоны.
constexpr UiRect WEB_BTN_LEFT = {55, 240, 120, 48};
constexpr UiRect WEB_BTN_CENTER = {120, 240, 120, 48};
constexpr UiRect OTA_BTN = {185, 240, 120, 48};

// --- Экран «Об устройстве» -------------------------------------------------
// Данные устройства (название и модель), идентификация платы, дата сборки,
// состояние карты, строка WEB, кнопки WEB и прошивки, строка состояния OTA.
// Настройки правятся только в веб-форме.

// Что видно на About: строки платы/дисплея постоянны, а меняются карта,
// кнопка WEB (она же показывает состояние переключения радио) и блок OTA
// (наличие файла, подтверждение, прогресс, ошибка).
struct AboutView {
  bool webOn = false;
  bool webBusy = false;
  bool webRequested = false;  // true — включаем, false — выключаем
  bool sdReady = false;
  char sdLabel[16] = {};
  char webLine[40] = {};      // SSID или "WEB DISABLED"
  OtaState otaState = OtaState::Idle;
  bool otaFileReady = false;
  char otaLine[48] = {};      // состояние прошивки под кнопками
  char otaBtnLine[32] = {};   // надпись на кнопке прошивки
};

// Кнопка и строка прошивки есть только когда файл готов или состояние OTA уже
// не Idle (подтверждение, запись, ошибка с возвратом).
bool otaVisible(OtaState state, bool fileReady) {
  return state != OtaState::Idle || fileReady;
}

bool sameAboutView(const AboutView& a, const AboutView& b) {
  return a.webOn == b.webOn && a.webBusy == b.webBusy &&
         a.webRequested == b.webRequested && a.sdReady == b.sdReady &&
         strcmp(a.sdLabel, b.sdLabel) == 0 &&
         strcmp(a.webLine, b.webLine) == 0 && a.otaState == b.otaState &&
         a.otaFileReady == b.otaFileReady &&
         strcmp(a.otaLine, b.otaLine) == 0 &&
         strcmp(a.otaBtnLine, b.otaBtnLine) == 0;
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

  const OtaStatus os = ota_status();
  v.otaState = os.state;
  v.otaFileReady = os.fileReady;
  const unsigned kb = os.fileSize
                          ? (unsigned)((os.fileSize + 1023ULL) / 1024ULL)
                          : 0u;
  switch (os.state) {
    case OtaState::Idle:
      if (os.fileReady) {
        snprintf(v.otaLine, sizeof(v.otaLine), "FW: %u KB READY", kb);
        snprintf(v.otaBtnLine, sizeof(v.otaBtnLine), "UPDATE");
      }
      break;
    case OtaState::Confirm:
      snprintf(v.otaLine, sizeof(v.otaLine), "FW: %u KB - CONFIRM?", kb);
      snprintf(v.otaBtnLine, sizeof(v.otaBtnLine), "CONFIRM TAP AGAIN");
      break;
    case OtaState::Preparing:
      snprintf(v.otaLine, sizeof(v.otaLine), "STOPPING RADIO...");
      snprintf(v.otaBtnLine, sizeof(v.otaBtnLine), "PREPARING...");
      break;
    case OtaState::Running:
      snprintf(v.otaLine, sizeof(v.otaLine), "DO NOT POWER OFF");
      snprintf(v.otaBtnLine, sizeof(v.otaBtnLine), "FLASHING %u%%",
               (unsigned)os.percent);
      break;
    case OtaState::Done:
      snprintf(v.otaLine, sizeof(v.otaLine), "UPDATE OK - REBOOTING");
      snprintf(v.otaBtnLine, sizeof(v.otaBtnLine), "REBOOTING...");
      break;
    case OtaState::Error:
      snprintf(v.otaLine, sizeof(v.otaLine), "ERR: %s",
               os.error ? os.error : "FLASH ERROR");
      snprintf(v.otaBtnLine, sizeof(v.otaBtnLine), "TAP TO RESET");
      break;
  }
  return v;
}

void draw_about_screen(const AboutView& v) {
  auto& d = g();
  screenHeader(d, "ABOUT", 28, 2);
  d.setTextColor(TFT_GREEN, TFT_BLACK);
  d.drawString("SmartDash", SCREEN_CENTER_X, 56, 2);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString(gSettings.model, SCREEN_CENTER_X, 82, 2);
  drawRule(d, 100);

  static const char* labels[] = {"BOARD", "DISPLAY", "BUILD", "STORAGE"};
  constexpr int rowCount = 4;
  d.setTextDatum(middle_left);
  d.setTextColor(UI_SUBTLE, TFT_BLACK);
  for (int i = 0; i < rowCount; i++) d.drawString(labels[i], 58, 114 + i * 24, 1);
  d.setTextDatum(middle_right);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString("JC3636W518C", 302, 114, 1);
  d.drawString("360x360 ST77916", 302, 138, 1);
  d.drawString(__DATE__ " " __TIME__, 302, 162, 1);
  // Строка карты: без неё непонятно, почему прошивка и журналы недоступны.
  // NO CARD — красный, как и признак проблемы; рабочая карта — обычный белый.
  d.setTextColor(v.sdReady ? TFT_WHITE : 0xF800, TFT_BLACK);
  d.drawString(v.sdLabel, 302, 186, 1);

  drawRule(d, 204);
  d.setTextDatum(middle_center);
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString(v.webLine, SCREEN_CENTER_X, 217, 1);

  auto drawButton = [&](const UiRect& r, uint16_t bg, uint16_t fg,
                        const char* text) {
    d.fillRoundRect(r.x, r.y, r.w, r.h, 8, bg);
    d.setTextColor(fg, bg);
    d.drawString(text, r.x + r.w / 2, r.y + r.h / 2, 1);
  };

  // Кнопка WEB: радио включается только по тапу; поднятие AP занимает сотни
  // мс и идёт в отдельной задаче, поэтому есть промежуточное состояние.
  const uint16_t webBg =
      v.webBusy ? UI_BUSY_BG : (v.webOn ? UI_OK_BG : UI_DIM);
  const uint16_t webFg =
      v.webBusy ? TFT_BLACK : (v.webOn ? TFT_GREEN : TFT_BLACK);
  const char* webText =
      v.webBusy ? (v.webRequested ? "WEB STARTING..." : "WEB STOPPING...")
                : (v.webOn ? "DISABLE WEB" : "ENABLE WEB");
  const bool otaShown = otaVisible(v.otaState, v.otaFileReady);
  drawButton(otaShown ? WEB_BTN_LEFT : WEB_BTN_CENTER, webBg, webFg, webText);

  // Кнопка прошивки: цвет и надпись отражают состояние OTA. В ожидании без
  // файла кнопки нет — показывать нечего; во время записи кнопка и WEB не
  // реагируют (about_tap и навигация это проверяют).
  if (otaShown) {
    uint16_t otaBg = UI_DIM;
    uint16_t otaFg = TFT_BLACK;
    switch (v.otaState) {
      case OtaState::Idle:
        otaBg = UI_DIM;
        otaFg = TFT_WHITE;
        break;
      case OtaState::Confirm:
        otaBg = 0x6000;
        otaFg = TFT_WHITE;
        break;
      case OtaState::Preparing:
      case OtaState::Running:
        otaBg = UI_BUSY_BG;
        otaFg = TFT_BLACK;
        break;
      case OtaState::Done:
        otaBg = UI_OK_BG;
        otaFg = TFT_GREEN;
        break;
      case OtaState::Error:
        otaBg = UI_DIM;
        otaFg = TFT_WHITE;
        break;
    }
    drawButton(OTA_BTN, otaBg, otaFg, v.otaBtnLine);
  }

  uint16_t otaLineColor = TFT_WHITE;
  switch (v.otaState) {
    case OtaState::Idle:
      otaLineColor = v.otaFileReady ? TFT_GREEN : 0xF800;
      break;
    case OtaState::Confirm:
      otaLineColor = 0xFFE0;
      break;
    case OtaState::Preparing:
    case OtaState::Running:
      otaLineColor = TFT_WHITE;
      break;
    case OtaState::Done:
      otaLineColor = TFT_GREEN;
      break;
    case OtaState::Error:
      otaLineColor = 0xF800;
      break;
  }
  if (otaShown) {
    d.setTextColor(otaLineColor, TFT_BLACK);
    d.drawString(v.otaLine, SCREEN_CENTER_X, 311, 1);
  }

  drawSwipeHint(d, "SWIPE UP - BACK", 338);
  flush();
}

// About — событийный экран, но и он собирается по view: строки STORAGE,
// кнопка WEB и блок прошивки меняются без действий пользователя (карта,
// старт/стоп радио, проверка файла, прогресс OTA). Период — только частота
// пересборки view: кадр выводится, когда картинка изменилась.
constexpr uint32_t ABOUT_REFRESH_MS = 1000;

class AboutScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::About; }
  bool inCarousel() const override { return false; }
  void invalidate() override {
    drawnValid_ = false;
    built_ = false;  // тап по кнопке должен отразиться сразу
  }
  void tick(const ui::Frame& f) override {
    // about_view() зовёт storage_sd_label() (SD_MMC.cardSize()) и собирает
    // строки. Карта и радио меняются редко, а тап по кнопке сам инвалидирует
    // экран, поэтому пересобираем view по смене дешёвых признаков, а не каждый
    // такт. Ревизия OTA меняется на каждом проценте прогресса и смене состояния.
    const bool webOn = web_is_enabled();
    const bool webBusy = web_is_busy();
    const bool webReq = web_is_requested();
    const bool sd = storage_sd_ready();
    const uint32_t otaRev = ota_status().revision;
    if (built_ && webOn == webOn_ && webBusy == webBusy_ &&
        webReq == webRequested_ && sd == sd_ && otaRev == otaRev_ &&
        f.now - builtAt_ < ABOUT_REFRESH_MS)
      return;
    view_ = about_view();
    built_ = true;
    builtAt_ = f.now;
    webOn_ = webOn;
    webBusy_ = webBusy;
    webRequested_ = webReq;
    sd_ = sd;
    otaRev_ = otaRev;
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
  bool webRequested_ = false;
  bool sd_ = false;
  uint32_t otaRev_ = 0;
};

}  // namespace

// Тапы About: кнопка WEB и кнопка прошивки. Во время OTA экран занят — кнопки
// не реагируют, пока идёт подготовка, запись или перезагрузка. Состояние
// меняет ota.cpp, кадр соберётся сам по ревизии view.
void about_tap(int32_t x, int32_t y) {
  if (ota_is_busy()) return;
  const OtaStatus os = ota_status();
  const bool otaShown = otaVisible(os.state, os.fileReady);
  if (otaShown && OTA_BTN.contains(x, y)) {
    ota_button_tap();
    invalidate_screen(ui::Id::About);
    return;
  }
  const UiRect& webBtn = otaShown ? WEB_BTN_LEFT : WEB_BTN_CENTER;
  if (!webBtn.contains(x, y)) return;
  web_set_enabled(!web_is_enabled());
  invalidate_screen(ui::Id::About);
}

Screen& about_screen() {
  static AboutScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
