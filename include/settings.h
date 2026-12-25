#ifndef SETTINGS_H
#define SETTINGS_H

#include "config.h"

// Пользовательские настройки. Значения по умолчанию берутся из config.h,
// сохранённые — из NVS namespace "smartdash" (ключи cfg_*).
// Изменения делает только UI-задача; elmTask эти поля не трогает.
// webEnabled переключается тапом на экране About и применяется web_set_enabled().

constexpr int SETTINGS_MODEL_LEN = 20;
// Ширина оранжевой зоны: она начинается на столько об/мин раньше красной.
// Красная зона задаётся прямо (rpmRed), потому что именно её водитель ищет
// глазами на дуге; оранжевая — производная от неё.
constexpr int SETTINGS_RPM_ZONE_SPAN = 2000;

// Фиксированные списки тахометра. Единственный источник и для формы, и для
// нормализации: границы не могут разойтись между min/max поля в web.cpp и
// зажимом в settings.cpp.
//
// Максимум шкалы: 8000 — нижняя граница, ниже красная зона съедала бы дугу
// целиком; 16000 — выше приборов на этом моторе не встречается.
constexpr int SETTINGS_RPM_MAX[] = {8000, 10000, 12000, 14000, 16000};
constexpr int SETTINGS_RPM_MAX_COUNT = sizeof(SETTINGS_RPM_MAX) / sizeof(int);
// Начало красной зоны, шаг 1000: на дуге это одна риска, поэтому прицеливаться
// точнее незачем. 6000 — минимум: при меньшем зелёная зона становится короче
// оранжевой и индикатор теряет смысл. Верх ограничивает шкала: красная зона
// должна начинаться строго внутри неё, иначе её ширина нулевая и на дуге её
// не видно (при максимуме 10000 допустимо 9000, при 8000 — 7000).
constexpr int SETTINGS_RPM_RED[] = {6000, 7000, 8000, 9000, 10000,
                                    11000, 12000, 13000, 14000};
constexpr int SETTINGS_RPM_RED_COUNT = sizeof(SETTINGS_RPM_RED) / sizeof(int);

// Фиксированный список яркости подсветки, проценты. Тот же источник и для
// формы, и для нормализации.
constexpr int SETTINGS_BRIGHTNESS[] = {10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
constexpr int SETTINGS_BRIGHTNESS_COUNT = sizeof(SETTINGS_BRIGHTNESS) / sizeof(int);

// Фиксированный список тем векторной карты экрана Nav. Индексы совпадают с
// палитрами в src/nav_map.cpp: 0 — классическая, 1 — синяя по референсу,
// 2 — серая по второму референсу, 3 — розовая по третьему референсу.
constexpr int SETTINGS_NAV_THEME[] = {0, 1, 2, 3};
constexpr int SETTINGS_NAV_THEME_COUNT = sizeof(SETTINGS_NAV_THEME) / sizeof(int);

// Название темы для веб-формы и экрана Nav: "Classic", "Blue", "Gray", "Pink".
const char* settings_nav_theme_name(int theme);

struct Settings {
  int rpmMax;           // верхняя граница шкалы тахометра (фиксированный список)
  int rpmRed;           // начало красной зоны, об/мин; зелёная — до rpmRed - 2000
  int coolantLow;       // ниже — голубой, до coolantHigh — зелёный
  int coolantHigh;      // выше — красный
  float voltLow;        // ниже — красный
  float voltMid;        // ниже mid — оранжевый
  float voltHigh;       // до high — зелёный, выше — красный
  bool bootAnim;        // однократная стартовая анимация
  bool webEnabled;      // держать Wi-Fi AP / веб-интерфейс включённым
  // Запись журнала /elm.log. Выключение останавливает запись, но не мешает
  // читать и чистить уже записанное.
  bool logElm;          // /elm.log (диагностика ELM и канала с телефоном)
  int rotation;         // поворот экрана, градусы: 0 / 90 / 180 / 270
  int brightness;       // яркость подсветки, проценты (фиксированный список)
  int navTheme;         // тема векторной карты Nav (фиксированный список)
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
