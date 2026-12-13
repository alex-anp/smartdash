#ifndef SETTINGS_H
#define SETTINGS_H

#include "config.h"

// Пользовательские настройки. Значения по умолчанию берутся из config.h,
// сохранённые — из NVS namespace "smartdash" (ключи cfg_*).
// Изменения делает только UI-задача; elmTask эти поля не трогает.
// webEnabled переключается тапом на экране About и применяется web_set_enabled().

constexpr int SETTINGS_MODEL_LEN = 20;
constexpr int SETTINGS_RPM_ZONE_SPAN = 2000;  // красная зона начинается через 2000 об/мин после redline

struct Settings {
  int rpmMax;           // верхняя граница шкалы тахометра
  int rpmRedline;       // граница зелёной/оранжевой зоны
  int coolantLow;       // ниже — голубой, до coolantHigh — зелёный
  int coolantHigh;      // выше — красный
  float voltLow;        // ниже — красный
  float voltMid;        // ниже mid — оранжевый
  float voltHigh;       // до high — зелёный, выше — красный
  bool bootAnim;        // однократная стартовая анимация
  bool webEnabled;      // держать Wi-Fi AP / веб-интерфейс включённым
  // Запись журнала /elm.log. Выключение останавливает запись, но не мешает
  // читать и чистить уже записанное.
  bool logElm;          // /elm.log (диагностика ELM и ANCS)
  int rotation;         // поворот экрана, градусы: 0 / 90 / 180 / 270
  char model[SETTINGS_MODEL_LEN];  // подпись на экране About
};

extern Settings gSettings;

void settings_init();          // Загрузить из NVS, применить границы и дефолты
void settings_save();          // Записать текущие значения в NVS и применить флаг журнала
void settings_apply_log();     // Применить gSettings к писателю (без записи в NVS)
// Включение записи журнала с немедленным сохранением в NVS.
void settings_set_log_enabled(bool on);
void settings_normalize();     // Привести значения к шагам и сохранить взаимные ограничения

#endif
