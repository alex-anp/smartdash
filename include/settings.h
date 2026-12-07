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
  // Запись журналов: мастер-флаг и два подканала. Выключение останавливает
  // запись, но не мешает читать и чистить уже записанное. Флаги подканалов
  // сохраняются, пока выключен мастер, — при включении восстанавливается
  // прежняя комбинация.
  bool logsEnabled;     // мастер: писать журналы вообще
  bool logElm;          // /elm.log (диагностика ELM)
  bool logNav;          // /nav.log (уведомления iPhone, личные данные)
  int rotation;         // поворот экрана, градусы: 0 / 90 / 180 / 270
  char model[SETTINGS_MODEL_LEN];  // подпись на экране About
};

extern Settings gSettings;

void settings_init();          // Загрузить из NVS, применить границы и дефолты
void settings_save();          // Записать текущие значения в NVS и применить флаги журналов
void settings_apply_logs();    // Применить gSettings к писателям (без записи в NVS)
// Переключение записи журналов с немедленным сохранением в NVS. Канал включается
// под мастером: если мастер был выключен, он поднимается сам — иначе кнопка
// «START RECORDING» ничего бы не сделала.
void settings_set_logs_enabled(bool on);
void settings_set_log_channel(bool* flag, bool on);
void settings_normalize();     // Привести значения к шагам и сохранить взаимные ограничения

#endif
