/*
 * Главный экран (Dash): дуга тахометра, скорость, нижний блок и статус ELM.
 *
 * Единственный экран, который обновляется инкрементально: дуга заливается
 * только в изменившемся интервале, на панель уходят «грязные» прямоугольники.
 * Пока идёт стартовая анимация, кадр собирается целиком.
 * Архитектура и контракт экрана — docs/UI_DEV.md; общие имена экранов берут
 * из include/ui_internal.h.
 */
#include "ui_internal.h"

#include <math.h>

#include "config.h"
#include "elm327.h"
#include "settings.h"
#include "sim.h"
#include "storage.h"
#include "ui_aa.h"
#include "ui_compositor.h"
#include "web.h"

namespace ui {
namespace internal {
namespace {

// Dash: крупное табло по центру круга, подпись рисуется один раз в статике.
constexpr SpeedGauge DASH_SPEED_GAUGE = {
    SCREEN_CENTER_X, SCREEN_CENTER_Y - 56, 56, 96, 10, 14, 18, 2};

// Через сколько секунд открытого Dash радио возвращается адаптеру ELM:
// канал с телефоном и точка доступа выключаются сами. На главном экране нужны
// данные OBD, поэтому задержавшийся линк или AP не должны держать радио.
constexpr uint32_t DASH_AUTO_LINK_MS = 5000;

// Инерция стрелки тахометра: дуга рисуется по сглаженному значению, а не по
// сырому cur.rpm. Падение медленнее роста. Сглаживание идёт каждый тик UI, а не
// только по новым снимкам.
constexpr float RPM_TAU_UP_MS = 250.0f;
constexpr float RPM_TAU_DOWN_MS = 600.0f;
float shownRpm = 0.0f;
uint32_t lastRpmSmoothMs = 0;

// Одноразовая стартовая анимация. Идёт только пока ELM не подключён;
// 40 шагов × 100 мс ≈ 4 секунды, затем все значения остаются нулями.
constexpr uint32_t SWEEP_INTERVAL_MS = 100;
constexpr int SWEEP_STEPS = 40;
uint32_t last_sweep_ms = 0;
int sweep_step = 0;
bool sweep_done = false;

// Однократный фон: чёрная заливка, тонкая внешняя окружность, не закрашенная дуга
// RPM, внутренняя шкала и подпись скорости. Динамические виджеты накладывает
// draw_dash_screen(). Полный кадр: статика обязана попасть на панель целиком.
void draw_static() {
  auto& d = g();
  d.fillScreen(TFT_BLACK);
  if (ui::aa::ready()) {
    ui::aa::ringFull(SCREEN_CENTER_X, SCREEN_CENTER_Y, 178.5f, 179.5f, UI_FRAME);
  } else {
    d.drawCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, 179, UI_FRAME);
  }
  draw_rpm_scale();
  // Подпись скорости тем же шрифтом, что и статус ELM (Font2, без масштабирования).
  draw_speed_label(DASH_SPEED_GAUGE, UI_SUBTLE);

  ui::request_full_frame();
}

// --- Главный экран (Dash) ---------------------------------------------------
// Что видно на дашборде. Дуга, скорость, нижний блок и полоса статуса — это и
// есть ключ перерисовки; сравниваются те же поля, которые попадут на панель.
// Поля rpm/speed уже приведены к тому, что рисуется (сглаженные обороты и
// ограниченная скорость), — иначе differ реагировал бы на невидимые изменения.
struct DashView {
  int rpm = 0;            // сглаженное значение для дуги
  int speed = 0;          // 0…99, как на табло
  int coolant_c = COOLANT_NO_DATA;
  uint16_t volt_dv = 0;   // десятые вольта: цифра показывает именно их
  uint8_t link = 0;       // LinkIndicator числом
  int8_t busyPhase = -1;   // сколько сегментов статуса зажжено, -1 — нет
  bool sweep = false;     // идёт стартовая анимация: кадр выводится целиком
};

bool sameDashView(const DashView& a, const DashView& b) {
  return a.rpm == b.rpm && a.speed == b.speed && a.coolant_c == b.coolant_c &&
         a.volt_dv == b.volt_dv && a.link == b.link &&
         a.busyPhase == b.busyPhase && a.sweep == b.sweep;
}

// Сглаживание оборотов живёт здесь, а не в рисовании: стрелка должна двигаться
// каждый тик UI (~2 мс), даже когда кадр не выводится. Иначе на первом же
// «пропущенном» такте значение скакнуло бы.
int smoothRpm(uint32_t now, bool freshStatic) {
  const float target = constrain(cur.rpm, 0, gSettings.rpmMax);
  if (freshStatic || lastRpmSmoothMs == 0 || now - lastRpmSmoothMs > 1000) {
    shownRpm = target;
  } else {
    const uint32_t dt = now - lastRpmSmoothMs;
    const float tau = target >= shownRpm ? RPM_TAU_UP_MS : RPM_TAU_DOWN_MS;
    shownRpm += (target - shownRpm) * (1.0f - expf(-(float)dt / tau));
  }
  lastRpmSmoothMs = now;
  return (int)lroundf(shownRpm);
}

DashView dash_view(uint32_t now, bool freshStatic) {
  DashView v;
  v.rpm = smoothRpm(now, freshStatic);
  v.speed = constrain(cur.speed_kmh, 0, 99);
  v.coolant_c = cur.coolant_c;
  v.volt_dv = (uint16_t)constrain((int)lroundf(cur.volt * 10.0f), 0, 199);
  v.link = (uint8_t)linkIndicator();
  // Сегменты горят только пока идёт попытка поднять линк, поэтому фаза — часть
  // view: differ перерисует группу, а не весь нижний блок.
  v.busyPhase = linkIndicator() == LinkIndicator::Busy
                   ? busyPhaseAt(now)
                   : -1;
  v.sweep = !sweep_done;
  return v;
}

// Нарисовать разницу. prev == nullptr — свежая статика: дугу и все виджеты
// рисуем целиком. Иначе каждый виджет перерисовывается только при изменении
// своего поля, а дуга — инкрементально (update_rpm).
void draw_dash_screen(const DashView* prev, const DashView& v) {
  if (!prev) draw_static();

  if (!prev || prev->rpm != v.rpm) {
    // prev->rpm < 0 не бывает: сглаживание не уходит ниже нуля, поэтому
    // «свежая статика» — это только отсутствие prev.
    if (!prev) draw_rpm(v.rpm);
    else update_rpm(prev->rpm, v.rpm);
  }

  if (!prev || prev->speed != v.speed)
    draw_speed_gauge(DASH_SPEED_GAUGE, v.speed, TFT_WHITE, UI_FRAME);

  const bool bottomChanged =
      !prev || prev->coolant_c != v.coolant_c || prev->volt_dv != v.volt_dv ||
      prev->link != v.link;
  if (bottomChanged)
    draw_bottom(v.coolant_c, (float)v.volt_dv / 10.0f, (LinkIndicator)v.link,
                v.busyPhase < 0 ? 0 : v.busyPhase);
  // Смена фазы — только группа сегментов: текст «ELM» не перерисовывается,
  // иначе он мигал бы на каждой смене.
  else if (prev && prev->busyPhase >= 0 && v.busyPhase >= 0 &&
           prev->busyPhase != v.busyPhase)
    drawBusySegmentsOnly(v.busyPhase);

  flushDirty();
}

class DashScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Dash; }
  // Пока идёт стартовая анимация, кадр собирается целиком: виджеты мигают
  // поверх полного кадра, и кусками было бы дороже.
  bool allowsPartial() const override { return sweep_done; }
  void invalidate() override { drawnValid_ = false; }
  void enter(ui::Id) override {
    linkOn_ = false;
    linkOffRequested_ = false;
    webOn_ = false;
    webOffRequested_ = false;
  }
  void leave(ui::Id) override {
    linkOn_ = false;
    linkOffRequested_ = false;
    webOn_ = false;
    webOffRequested_ = false;
  }
  void tick(const ui::Frame& f) override {
    // Кадр для перетаскивания (preview) экран ещё не открывает: автовыключение
    // радио привязано к открытому Dash, а не к его появлению в заднем спрайте.
    if (!f.preview) {
#if SMARTDASH_FEATURE_NAV
      // Открытый Dash через DASH_AUTO_LINK_MS сам выключает канал с телефоном:
      // радио возвращается адаптеру ELM. Таймер идёт, только пока канал включён,
      // и сбрасывается, когда он уже выключен.
      if (!blelink_is_enabled()) {
        linkOn_ = false;
        linkOffRequested_ = false;
      } else if (!linkOn_) {
        linkOn_ = true;
        linkOffRequested_ = false;
        linkOnSince_ = f.now;
      } else if (!linkOffRequested_ &&
                 (int32_t)(f.now - linkOnSince_) >= (int32_t)DASH_AUTO_LINK_MS) {
        blelink_set_enabled(false);
        storage_log("UI dash auto link off");
        linkOffRequested_ = true;
      }
#endif
#if SMARTDASH_FEATURE_ELM
      // То же для точки доступа: на Dash она выключается через DASH_AUTO_LINK_MS,
      // после чего драйвер ELM снимается с паузы и возвращается к поиску/опросу.
      if (!web_is_enabled() && !web_is_busy()) {
        webOn_ = false;
        webOffRequested_ = false;
      } else if (!webOn_) {
        webOn_ = true;
        webOffRequested_ = false;
        webOnSince_ = f.now;
      } else if (!webOffRequested_ &&
                 (int32_t)(f.now - webOnSince_) >= (int32_t)DASH_AUTO_LINK_MS) {
        web_set_enabled(false);
        storage_log("UI dash auto web off");
        webOffRequested_ = true;
      }
#endif
    }
    // Сглаживание идёт каждый такт, а не только по новым снимкам: иначе
    // стрелка дёргалась бы на «пропущенных» тактах.
    view_ = dash_view(f.now, !drawnValid_);
  }
  void frame(const ui::Frame&) override {
    // Ничего не изменилось — кадр не выводится вовсе. Разница по одному полю
    // (например, сегментам статуса) уже перерисовывается кусками внутри.
    if (drawnValid_ && sameDashView(drawn_, view_)) return;
    draw_dash_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  DashView view_{};
  DashView drawn_{};
  bool drawnValid_ = false;
  bool linkOn_ = false;
  bool linkOffRequested_ = false;
  uint32_t linkOnSince_ = 0;
  bool webOn_ = false;
  bool webOffRequested_ = false;
  uint32_t webOnSince_ = 0;
};

}  // namespace

// --- Стартовая анимация приборов -------------------------------------------
// Одноразовый проезд стрелок при включении. Идёт только пока ELM не подключён
// и только на экранах, где есть что анимировать: Dash держит настройку в
// gSettings.bootAnim, а Drag/Diag/Trip анимировать нечего. Подключившийся адаптер
// прерывает её — дальше значения приходят из OBD.

void boot_sweep_init(bool enabled) {
  last_sweep_ms = millis();
  sweep_step = 0;
  sweep_done = !enabled;
}

bool boot_sweep_done() { return sweep_done; }

void boot_sweep_finish() { sweep_done = true; }

void boot_sweep_tick(uint32_t now, bool allowed) {
  if (sweep_done) return;
  const bool connected = elm_is_connected() || sim_is_active();
  if (connected) {
    // Данные пришли раньше конца анимации: показывать надо их, а не проезд.
    sweep_done = true;
    return;
  }
  if (!allowed || now - last_sweep_ms < SWEEP_INTERVAL_MS) return;
  last_sweep_ms = now;

  const int s = sweep_step;
  const int half = SWEEP_STEPS / 2;

  // RPM: 0 -> максимум шкалы -> 0.
  cur.rpm = (s <= half) ? (gSettings.rpmMax * s / half)
                        : (gSettings.rpmMax * (SWEEP_STEPS - s) / half);
  // Скорость: 99 -> 0.
  cur.speed_kmh = 99 * (SWEEP_STEPS - s) / SWEEP_STEPS;
  // Температура: 99 -> 0 шагами по 5 градусов.
  cur.coolant_c = 99 - min(s * 5 / 2, 99);
  // Напряжение: 16.0 -> 0 шагами по 0.5 В.
  const float volt = 16.0f - s * 0.5f;
  cur.volt = volt > 0.0f ? volt : 0.0f;

  if (s >= SWEEP_STEPS) {
    sweep_done = true;
    cur.rpm = 0;
    cur.speed_kmh = 0;
    cur.coolant_c = 0;
    cur.volt = 0.0f;
  } else {
    sweep_step++;
  }
}

Screen& dash_screen() {
  static DashScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
