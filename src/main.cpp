/*
 * SmartDash — прибор Honda Dunk AF78 на базе OBD-II
 *
 * Плата:   JC3636W518C (ESP32-S3, круглый IPS 360x360, ST77916 QSPI)
 * BT:      только BLE (у ESP32-S3 нет Bluetooth Classic)
 * ELM:     совместимый адаптер ELM327, автоподключение к последнему MAC
 * UI:      полноэкранный спрайт в PSRAM, одноразовая анимация, навигация свайпами
 * Настройки: только веб-форма /settings в Wi-Fi AP; на приборе — экран About с кнопкой WEB
 *
 * setup() выполняется строго по порядку: NVS -> дисплей -> UI -> AP -> BLE.
 * loop() остаётся лёгким: блокирующая логика BLE живёт в задаче elmTask
 * на core 0 (см. src/elm327.cpp).
 */

#include <Arduino.h>

#include "ancs.h"
#include "ancs_host_impl.h"
#include "config.h"
#include "display.h"
#include "elm327.h"
#include "fuel_model.h"
#include "nav.h"
#include "ui.h"
#include "perf.h"
#include "screenshot.h"
#include "serial_cli.h"
#include "settings.h"
#include "storage.h"
#include "trip.h"
#include "vehicle_state.h"
#include "web.h"

// Мост библиотеки ANCS к проекту: радио у ELM327, журналы на microSD, NVS.
static AncsHostImpl ancsHost;

// Глубина кольца уведомлений: сколько записей шторки хранит прибор.
//
// Кольцо маленькое намеренно. Серверного фильтра в ANCS нет — iOS присылает
// события по всей шторке, — поэтому состав кольца задаёт приемник: в него
// попадают только уведомления с телом, начинающимся с NAV_BODY_PREFIX (см.
// ancs_set_note_filter()). Чужие записи не занимают слотов и не вытесняют
// подсказку навигатора даже всплеском шторки после переподключения. 10 записей
// хватает с запасом: у навигатора активна одна запись на сессию, остальные —
// следы прошлых маршрутов в шторке.
static constexpr size_t NAV_NOTE_RING = 10;

void setup() {
  // USB CDC инициализируем даже при отключённых логах: они понадобятся,
  // если включить SMARTDASH_SERIAL_DEBUG=1.
  Serial.begin(115200);
  delay(100);

  storage_init();   // Открыть NVS до первого чтения сохранённого адреса ELM
  vehicle_state_init();  // Почта снимков OBD: должна быть готова до elm_init()
  settings_init();  // Загрузить настройки из того же NVS до отрисовки UI
  fuel_model_init();// Калибровка расхода (модель по нагрузке/скорости)
  trip_init();      // Восстановить счётчики поездки из NVS (экран TRIP)
  // Строку BOOT пишет storage_loop(), когда карта реально смонтирована: в
  // setup() карты ещё нет, монтирование идёт в фоновой задаче.
  Serial.println("SmartDash: 'log', 'log all', 'clear', 'sd', 'boot', 'sim rpm=... spd=... coolant=... volt=...', 'nav help', 'scr'");
  // Причина прошлого сброса — сразу при подключении. Панику ESP-IDF печатает
  // в UART0, а здесь консоль USB CDC, поэтому текст паники теряется; эта
  // строка показывает, был ли прошлый выход из строя паникой или питанием.
  Serial.printf("reset reason: %s (%d)\r\n", storage_reset_reason_text(),
                storage_reset_reason_code());
  display_init();  // ST77916 + подсветка + CST816S
  ui_init();       // Выделить спрайт и сбросить кэши отрисовки
  // Первый кадр дашборда рисуется в первом же loop(), а BLE начинает подключение
  // сразу после инициализации — стартовой заставки нет.
  web_init();      // Поднять точку доступа SmartDash-<id>
  elm_init();      // Запустить BLE-задачу на core 0
  // ANCS-модуль (этап P0) поднимается после elm_init(), потому что NimBLE-стек
  // инициализируется там и второй раз не инициализируется. Сам режим выключен,
  // пока его не включит 'nav on': радио остаётся у ELM327.
  ancs_set_capacity(NAV_NOTE_RING);
  ancs_set_note_filter(NAV_BODY_PREFIX);
  ancs_init(&ancsHost);

  // Автоподключение к сохранённому ELM327 или поиск любого совместимого адаптера.
  String last = storage_get_last_elm();
  if (last.length() > 0) {
    elm_connect_saved(last);
  } else {
    elm_start_scan();
  }
}

void loop() {
  perf_cycle(micros());  // Такт основной задачи; раз в PERF_REPORT_MS пишет сводку

  uint32_t t = micros();
  ui_loop();    // Ввод, стартовая анимация, точки статуса и перерисовка виджетов
  perf_add(PERF_UI, micros() - t);

  t = micros();
  web_loop();   // Обработать один ожидающий HTTP-запрос, если он есть
  perf_add(PERF_WEB, micros() - t);

  t = micros();
  serial_cli_loop();      // Команды 'log' / 'trip' / 'scr' через USB Serial
  screenshot_loop();      // Порционная передача кадра, если запрошен скриншот
  storage_loop();         // Монтирование/пропажа карты: только UI-задача трогает mount
  perf_add(PERF_SERIAL, micros() - t);

  delay(2);     // Отдать управление планировщику; опрос OBD идёт в elmTask
}
