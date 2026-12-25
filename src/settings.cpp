/*
 * Хранилище пользовательских настроек.
 *
 * Всё лежит в том же NVS namespace "smartdash", что и адрес ELM и результаты
 * замера. Напряжение хранится в десятых долях вольта, чтобы не держать float
 * в Preferences. После загрузки и после каждого изменения вызывается
 * settings_normalize(): она восстанавливает шаги значений и порядок порогов,
 * чтобы произвольная комбинация из NVS не сломала рендер.
 *
 * Настройки пишутся и применяются только из UI-задачи (веб-форма, About,
 * Serial), поэтому флаг журнала сразу доезжает до писателя через
 * settings_apply_log().
 */
#include "settings.h"
#include "storage.h"

#include <Preferences.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

Settings gSettings;

namespace {

const char* NS = "smartdash";

// Шаги и границы настроек. Диапазоны намеренно узкие: на круглом экране
// 360x360 произвольные числа просто не поместятся в строку.
int snapInt(int v, int lo, int hi, int step) {
  if (hi < lo) hi = lo;
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  int snapped = lo + ((v - lo + step / 2) / step) * step;
  return snapped > hi ? hi : snapped;
}

// Привести значение к ближайшему пункту фиксированного списка. Списки выросли
// из свободного ввода: подбирать максимум шкалы и красную зону «на глаз»
// бессмысленно — на скутере их всего несколько осмысленных вариантов, а промах
// на 500 об/мин давал дугу, где красная зона занимает половину или не видна.
int snapTo(const int* list, int count, int v) {
  int best = list[0];
  for (int i = 0; i < count; i++)
    if (abs(list[i] - v) < abs(best - v)) best = list[i];
  return best;
}

}  // namespace

const char* settings_nav_theme_name(int theme) {
  static const char* const names[SETTINGS_NAV_THEME_COUNT] = {"Classic", "Blue", "Gray",
                                                              "Pink"};
  for (int i = 0; i < SETTINGS_NAV_THEME_COUNT; i++)
    if (SETTINGS_NAV_THEME[i] == theme) return names[i];
  return names[0];
}

void settings_normalize() {
  // Значения из NVS могут быть какими угодно: не даём нечисловым float
  // попасть в lroundf().
  auto finite = [](float v, float fallback) { return isfinite(v) ? v : fallback; };
  const float voltLow = finite(gSettings.voltLow, 11.0f);
  const float voltMid = finite(gSettings.voltMid, 12.0f);
  const float voltHigh = finite(gSettings.voltHigh, 15.0f);

  gSettings.rpmMax = snapTo(SETTINGS_RPM_MAX, SETTINGS_RPM_MAX_COUNT, gSettings.rpmMax);
  // Единственное ограничение — красная зона должна начинаться внутри шкалы.
  // Если она совпала с максимумом, её ширина нулевая и на дуге её не видно.
  // Ширину оранжевой это не ограничивает: при максимуме 10000 красная 9000
  // даёт оранжевую 7000–9000 и красную 9000–10000 — нормальная картина.
  // Требовать «не уже 2000 об/мин» от самой красной зоны нельзя: тогда выбор
  // 9000 при максимуме 10000 молча откатывался бы на 8000.
  int red = snapTo(SETTINGS_RPM_RED, SETTINGS_RPM_RED_COUNT, gSettings.rpmRed);
  if (red >= gSettings.rpmMax) {
    // Берём наибольший пункт списка, который ещё помещается под шкалой.
    red = SETTINGS_RPM_RED[0];
    for (int i = 1; i < SETTINGS_RPM_RED_COUNT; i++)
      if (SETTINGS_RPM_RED[i] < gSettings.rpmMax) red = SETTINGS_RPM_RED[i];
  }
  gSettings.rpmRed = red;

  gSettings.coolantLow = snapInt(gSettings.coolantLow, 40, 100, 5);
  gSettings.coolantHigh = snapInt(gSettings.coolantHigh, gSettings.coolantLow + 10, 140, 5);

  int lo = snapInt((int)lroundf(voltLow * 10.0f), 90, 130, 5);
  int mid = snapInt((int)lroundf(voltMid * 10.0f), lo + 5, 140, 5);
  int hi = snapInt((int)lroundf(voltHigh * 10.0f), mid + 5, 180, 5);
  gSettings.voltLow = lo / 10.0f;
  gSettings.voltMid = mid / 10.0f;
  gSettings.voltHigh = hi / 10.0f;

  gSettings.bootAnim = gSettings.bootAnim ? true : false;
  gSettings.webEnabled = gSettings.webEnabled ? true : false;
  gSettings.logElm = gSettings.logElm ? true : false;
  gSettings.rotation = snapInt(gSettings.rotation, 0, 270, 90);
  gSettings.brightness = snapTo(SETTINGS_BRIGHTNESS, SETTINGS_BRIGHTNESS_COUNT,
                                gSettings.brightness);
  gSettings.navTheme = snapTo(SETTINGS_NAV_THEME, SETTINGS_NAV_THEME_COUNT,
                              gSettings.navTheme);
  gSettings.model[SETTINGS_MODEL_LEN - 1] = '\0';
}

void settings_init() {
  gSettings.rpmMax = RPM_MAX;
  gSettings.rpmRed = RPM_RED;
  gSettings.coolantLow = 60;
  gSettings.coolantHigh = 90;
  gSettings.voltLow = 11.0f;
  gSettings.voltMid = 12.0f;
  gSettings.voltHigh = 15.0f;
  gSettings.bootAnim = true;
  // По умолчанию AP выключен: радио и HTTP не тратят ресурсы, пока они не нужны.
  gSettings.webEnabled = false;
  gSettings.logElm = true;
  gSettings.rotation = DISPLAY_ROTATION;
  gSettings.brightness = DISPLAY_BRIGHTNESS;
  gSettings.navTheme = 0;
  snprintf(gSettings.model, sizeof(gSettings.model), "%s", VEHICLE_NAME);

  Preferences p;
  p.begin(NS, false);
  gSettings.rpmMax = (int)p.getUInt("cfg_rpm_max", (uint32_t)gSettings.rpmMax);
  // Миграция: раньше хранилась граница зелёного/оранжевого (cfg_rpm_redline), и
  // красная зона начиналась на SETTINGS_RPM_ZONE_SPAN позже. Читаем старый ключ
  // как начало оранжевой и пересчитываем в начало красной; новый ключ пишется
  // сразу, чтобы миграция не повторялась. Пользователь разницы не заметит:
  // дуга остаётся той же.
  gSettings.rpmRed = (int)p.getUInt("cfg_rpm_red", 0);
  if (gSettings.rpmRed == 0) {
    const int legacy = (int)p.getUInt("cfg_rpm_redline", 0);
    gSettings.rpmRed = legacy ? legacy + SETTINGS_RPM_ZONE_SPAN : RPM_RED;
    p.putUInt("cfg_rpm_red", (uint32_t)gSettings.rpmRed);
    p.remove("cfg_rpm_redline");
  }
  gSettings.coolantLow = (int)p.getUInt("cfg_cool_lo", (uint32_t)gSettings.coolantLow);
  gSettings.coolantHigh = (int)p.getUInt("cfg_cool_hi", (uint32_t)gSettings.coolantHigh);
  gSettings.voltLow = p.getUInt("cfg_volt_lo", (uint32_t)lroundf(gSettings.voltLow * 10.0f)) / 10.0f;
  gSettings.voltMid = p.getUInt("cfg_volt_mid", (uint32_t)lroundf(gSettings.voltMid * 10.0f)) / 10.0f;
  gSettings.voltHigh = p.getUInt("cfg_volt_hi", (uint32_t)lroundf(gSettings.voltHigh * 10.0f)) / 10.0f;
  gSettings.bootAnim = p.getUInt("cfg_boot_anim", 1) != 0;
  gSettings.webEnabled = p.getUInt("cfg_web_enabled", 0) != 0;
#if SMARTDASH_FEATURE_LOG
  gSettings.logElm = p.getUInt("cfg_log_elm", 1) != 0;
  // Миграция с двухуровневого флага (мастер `cfg_logs` + канал `cfg_log_elm`)
  // на один. Действовало «мастер И канал», поэтому так и пересчитываем — иначе
  // у выключившего журнал мастера запись вернулась бы после обновления.
  // Ключ мастера удаляем сразу: оставшись в NVS, он при следующей загрузке
  // снова погасил бы канал, и кнопка START в вебе перестала бы работать.
  if (p.isKey("cfg_logs")) {
    const bool master = p.getUInt("cfg_logs", 1) != 0;
    p.putUInt("cfg_log_elm", (master && gSettings.logElm) ? 1u : 0u);
    p.remove("cfg_logs");
    gSettings.logElm = master && gSettings.logElm;
  }
#else
  gSettings.logElm = false;
#endif
  gSettings.rotation = (int)p.getUInt("cfg_rotation", (uint32_t)gSettings.rotation);
  gSettings.brightness = (int)p.getUInt("cfg_brightness", (uint32_t)gSettings.brightness);
  gSettings.navTheme = (int)p.getUInt("cfg_nav_theme", (uint32_t)gSettings.navTheme);
  String savedModel = p.getString("cfg_model", gSettings.model);
  p.end();

  snprintf(gSettings.model, sizeof(gSettings.model), "%s", savedModel.c_str());
  settings_normalize();
  settings_apply_log();   // применить сохранённый флаг до первой строки журнала
}

void settings_save() {
  Preferences p;
  p.begin(NS, false);
  p.putUInt("cfg_rpm_max", (uint32_t)gSettings.rpmMax);
  p.putUInt("cfg_rpm_red", (uint32_t)gSettings.rpmRed);
  p.putUInt("cfg_cool_lo", (uint32_t)gSettings.coolantLow);
  p.putUInt("cfg_cool_hi", (uint32_t)gSettings.coolantHigh);
  p.putUInt("cfg_volt_lo", (uint32_t)lroundf(gSettings.voltLow * 10.0f));
  p.putUInt("cfg_volt_mid", (uint32_t)lroundf(gSettings.voltMid * 10.0f));
  p.putUInt("cfg_volt_hi", (uint32_t)lroundf(gSettings.voltHigh * 10.0f));
  p.putUInt("cfg_boot_anim", gSettings.bootAnim ? 1u : 0u);
  p.putUInt("cfg_web_enabled", gSettings.webEnabled ? 1u : 0u);
#if SMARTDASH_FEATURE_LOG
  p.putUInt("cfg_log_elm", gSettings.logElm ? 1u : 0u);
#endif
  p.putUInt("cfg_rotation", (uint32_t)gSettings.rotation);
  p.putUInt("cfg_brightness", (uint32_t)gSettings.brightness);
  p.putUInt("cfg_nav_theme", (uint32_t)gSettings.navTheme);
  p.putString("cfg_model", gSettings.model);
  p.end();
  settings_apply_log();
}

void settings_apply_log() {
#if SMARTDASH_FEATURE_LOG
  storage_set_log_enabled(gSettings.logElm);
#endif
}

void settings_set_log_enabled(bool on) {
#if SMARTDASH_FEATURE_LOG
  gSettings.logElm = on;
  settings_save();
#else
  (void)on;
#endif
}
