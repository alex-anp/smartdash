/*
 * SmartDash — прибор Honda Dunk AF78 на базе OBD-II
 *
 * Плата:   JC3636W518C (ESP32-S3, круглый IPS 360x360, ST77916 QSPI)
 * BT:      только BLE (у ESP32-S3 нет Bluetooth Classic)
 * ELM:     совместимый адаптер ELM327, автоподключение к последнему MAC
 * UI:      полноэкранный спрайт в PSRAM, одноразовая анимация, навигация свайпами
 * Настройки: только веб-форма /settings в Wi-Fi AP; на приборе — экран About с кнопками WEB и прошивки
 *
 * setup() выполняется строго по порядку: NVS -> дисплей -> UI -> AP -> BLE.
 * loop() остаётся лёгким: блокирующая логика BLE живёт в задаче elmTask
 * на core 0 (см. src/elm327.cpp).
 */

#include <Arduino.h>

#include "config.h"
#if SMARTDASH_FEATURE_NAV && !SMARTDASH_FEATURE_ELM
#include <NimBLEDevice.h>
#endif

#include "blelink.h"
#include "blelink_host_impl.h"
#include "display.h"
#include "elm327.h"
#include "fuel_model.h"
#include "nav.h"
#include "nav_bg.h"
#include "nav_map.h"
#include "ota.h"
#include "ui.h"
#include "perf.h"
#include "screenshot.h"
#include "serial_cli.h"
#include "settings.h"
#include "storage.h"
#include "trip.h"
#include "vehicle_state.h"
#include "web.h"

// Мост канала управления к проекту: тот же арбитраж радио и тот же журнал.
static BleLinkHostImpl bleLinkHost;

void setup() {
#if SMARTDASH_FEATURE_USB_CLI
  // USB CDC инициализируем только в отладочной сборке: в продуктовой
  // консоль недоступна.
  Serial.begin(115200);
  delay(100);
#endif

  storage_init();   // Открыть NVS до первого чтения сохранённого адреса ELM
  vehicle_state_init();  // Почта снимков OBD: должна быть готова до elm_init()
  settings_init();  // Загрузить настройки из того же NVS до отрисовки UI
#if SMARTDASH_FEATURE_SPORT
  fuel_model_init();// Калибровка расхода (модель по нагрузке/скорости)
  trip_init();      // Восстановить счётчики поездки из NVS (экран TRIP)
#endif
  // Строку BOOT пишет storage_loop(), когда карта реально смонтирована: в
  // setup() карты ещё нет, монтирование идёт в фоновой задаче.
#if SMARTDASH_FEATURE_USB_CLI
  Serial.println("SmartDash: 'log', 'log all', 'clear', 'sd', 'boot', 'sim rpm=... spd=... coolant=... volt=...', 'link help', 'scr'");
  // Причина прошлого сброса — сразу при подключении. Панику ESP-IDF печатает
  // в UART0, а здесь консоль USB CDC, поэтому текст паники теряется; эта
  // строка показывает, был ли прошлый выход из строя паникой или питанием.
  Serial.printf("reset reason: %s (%d)\r\n", storage_reset_reason_text(),
                storage_reset_reason_code());
#endif
  display_init();  // ST77916 + подсветка + CST816S
  ui_init();       // Выделить спрайт и сбросить кэши отрисовки
  ota_init();      // Обновление прошивки с /firmware.bin; шаги идут в loop()
#if SMARTDASH_FEATURE_NAV
  nav_bg_init();   // Спрайты фона-карты и задача декодирования JPEG
  nav_map_init();  // Векторная навигационная карта
  nav_map_set_theme((uint8_t)gSettings.navTheme);  // Тема карты из настроек
#endif
  // Первый кадр дашборда рисуется в первом же loop(), а BLE начинает подключение
  // сразу после инициализации — стартовой заставки нет.
  web_init();      // Поднять точку доступа SmartDash-<id>
#if SMARTDASH_FEATURE_ELM
  elm_init();      // Запустить BLE-задачу на core 0
#endif
  // Канал управления с телефоном (свой GATT-сервис) поднимается после
  // elm_init(), потому что NimBLE-стек инициализируется там и второй раз не
  // инициализируется. В сборке без ELM стек инициализируется здесь же.
  // Сервер на устройстве один, и его создаёт этот модуль.
  // Режим выключен по умолчанию — радио остаётся у ELM327, пока канал не
  // включит пользователь кнопкой Connect на экране Phone.
#if SMARTDASH_FEATURE_NAV
#if !SMARTDASH_FEATURE_ELM
  NimBLEDevice::init("SmartDash");
#endif
  blelink_init(&bleLinkHost);
#endif

#if SMARTDASH_FEATURE_ELM
  // Автоподключение к сохранённому ELM327 или поиск любого совместимого адаптера.
  String last = storage_get_last_elm();
  if (last.length() > 0) {
    elm_connect_saved(last);
  } else {
    elm_start_scan();
  }
#endif
}

void loop() {
#if SMARTDASH_FEATURE_PERF
  perf_cycle(micros());  // Такт основной задачи; раз в PERF_REPORT_MS пишет сводку
#endif

  uint32_t t = micros();
  ui_loop();    // Ввод, стартовая анимация, точки статуса и перерисовка виджетов
#if SMARTDASH_FEATURE_PERF
  perf_add(PERF_UI, micros() - t);
#endif

  t = micros();
  web_loop();   // Обработать один ожидающий HTTP-запрос, если он есть
#if SMARTDASH_FEATURE_PERF
  perf_add(PERF_WEB, micros() - t);
#endif

  // Обновление прошивки: одна порция чтения/записи за такт. Идёт после
  // web_loop(), чтобы видеть результат остановки точки доступа, и до
  // storage_loop(), чтобы файл на карте был открыт раньше возможного detach.
  ota_step();

  t = micros();
#if SMARTDASH_FEATURE_USB_CLI
  serial_cli_loop();      // Команды 'log' / 'trip' / 'scr' через USB Serial
  screenshot_loop();      // Порционная передача кадра, если запрошен скриншот
#endif
#if SMARTDASH_FEATURE_SD
  storage_loop();         // Монтирование/пропажа карты: только UI-задача трогает mount
#endif
#if SMARTDASH_FEATURE_PERF
  perf_add(PERF_SERIAL, micros() - t);
#endif

  delay(2);     // Отдать управление планировщику; опрос OBD идёт в elmTask
}
