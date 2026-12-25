#ifndef CONFIG_H
#define CONFIG_H

#include "build_config.h"

// Единый источник правды для пинов платы, геометрии экрана и параметров мотоцикла.
// Значения, которые потенциально могут настраиваться, лучше держать здесь, а не
// разбрасывать "магические числа" по модулям UI и BLE.
//
// Плата: JC3636W518C (ESP32-S3R8, 1.8" круглый IPS 360x360, ST77916 QSPI, CST816S touch)
// Пины из демо производителя: JC3636W518EN/2-Program Example/Demo_Arduino_V1.0/ST77916_LVGL_DEMO/pincfg.h

#define SCREEN_WIDTH  360
#define SCREEN_HEIGHT 360

// Поворот изображения в градусах. Панель ST77916 умеет только кратные 90°,
// поэтому остальные значения settings_normalize() округляет до ближайшего.
#define DISPLAY_ROTATION 0

// Яркость подсветки по умолчанию, проценты. В веб-форме выбирается из
// фиксированного списка SETTINGS_BRIGHTNESS (10…100% шагом 10).
#define DISPLAY_BRIGHTNESS 80

// Serial.printf через USB CDC может блокировать задачу на сотни миллисекунд.
// Поэтому служебные логи по умолчанию отключены; включать только для отладки
// через -DSMARTDASH_SERIAL_DEBUG=1. В продуктовых вариантах отладка по USB
// запрещена независимо от флага.
#if SMARTDASH_PRODUCT
#undef SMARTDASH_SERIAL_DEBUG
#define SMARTDASH_SERIAL_DEBUG 0
#endif
#ifndef SMARTDASH_SERIAL_DEBUG
#define SMARTDASH_SERIAL_DEBUG 0
#endif
#if SMARTDASH_SERIAL_DEBUG
#define SD_LOG(...)   Serial.printf(__VA_ARGS__)
#define SD_LOGln(...) Serial.println(__VA_ARGS__)
#else
#define SD_LOG(...)   do {} while (0)
#define SD_LOGln(...) do {} while (0)
#endif

// Дисплей QSPI (ST77916)
#define TFT_BLK  15
#define TFT_RST  47
#define TFT_CS   10
#define TFT_SCK  9
#define TFT_SDA0 11
#define TFT_SDA1 12
#define TFT_SDA2 13
#define TFT_SDA3 14

// Тач I2C (CST816S). Контроллер сидит на порту I2C 0; тач используется для
// свайпов, выбора адаптера ELM и кнопки WEB на экране About.
#define TOUCH_PIN_NUM_I2C_SCL 8
#define TOUCH_PIN_NUM_I2C_SDA 7
#define TOUCH_PIN_NUM_INT     41
#define TOUCH_PIN_NUM_RST     40

// Кнопка
#define BTN_PIN 0

// microSD (TF-слот платы, 4-bit SDMMC). Линии разведены на отдельные GPIO и с
// дисплеем, тачем и звуком не пересекаются. Журналы и CSV заездов живут здесь.
#define SD_CLK 3
#define SD_CMD 4
#define SD_D0  2
#define SD_D1  1
#define SD_D2  6
#define SD_D3  5
// Пауза между попытками смонтировать карту: без карты прибор не должен тратить
// сотни мс на каждой попытке. 1 с -> 2 -> 4 ... до 30 с.
#define SD_RETRY_MIN_MS 1000
#define SD_RETRY_MAX_MS 30000

// Wi-Fi точка доступа для веб-настроек
#define WIFI_AP_SSID "SmartDash"
#define WIFI_AP_PASS "smartdash"

// Параметры мотоцикла
#define VEHICLE_NAME "Honda Dunk AF78"
#define RPM_MAX 12000  // верхняя граница тахометра
#define RPM_RED 10000  // начало красной зоны; оранжевая начинается за 2000 до неё

// Единицы измерения фиксированы рендером: km/h и °C. Флагов mph/°F нет: они
// имеют смысл только вместе с поддержкой этих единиц.

// Период сводки длительностей циклов в журнал (см. src/perf.cpp). Запись на
// карту идёт мелкими строками, поэтому сводка редкая: так накопитель меньше
// влияет на общий такт loop().
#define PERF_REPORT_MS 5000

// Вариант блока температуры/напряжения на главном Dash:
//   0 — LCD: оранжевая подсветка, чёрные сегменты;
//   1 — LED: чёрный фон, оранжевые активные сегменты, серые неактивные.
// Переопределяется через -DSMARTDASH_BOTTOM_STYLE=1 в build_flags.
#ifndef SMARTDASH_BOTTOM_STYLE
#define SMARTDASH_BOTTOM_STYLE 0
#endif
#if SMARTDASH_BOTTOM_STYLE != 0 && SMARTDASH_BOTTOM_STYLE != 1
#error "SMARTDASH_BOTTOM_STYLE must be 0 (LCD) or 1 (LED)"
#endif

// Геометрия UI
#define SCREEN_CENTER_X (SCREEN_WIDTH / 2)
#define SCREEN_CENTER_Y (SCREEN_HEIGHT / 2)

#endif
