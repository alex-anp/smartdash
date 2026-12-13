#ifndef PERF_H
#define PERF_H

#include <stdint.h>
#include <stddef.h>

// Измеряемые участки. PERF_PERIOD — интервал между входами в loop(), то есть
// реальный такт основной задачи вместе с задержками и возможными просадками.
// В журнале для него пишутся avg/max, как и для остальных каналов.
enum PerfLane : uint8_t {
  PERF_UI = 0,
  PERF_UI_SETUP,   // разбор флагов настроек перед вводом
  PERF_UI_INPUT,   // тач и кнопка
  PERF_UI_DRAW,    // подготовка и вывод кадра
  PERF_WEB,
  PERF_SERIAL,
  PERF_ELM,        // elm_loop() в задаче на core 0
  PERF_LOG,        // постановка сводки PERF в очередь журнала (запись — в logwr)
  PERF_LOGW,       // одна строка журнала в loggerTask (постановка в очередь — нет)
  PERF_PERIOD,
  PERF_LANES
};

// Добавить длительность участка в микросекундах. Вызывается из обеих задач,
// поэтому накопление идёт под коротким спинлоком.
void perf_add(uint8_t lane, uint32_t us);

// Учёт эфирного времени BLE. esp_coex_statistics() в этой сборке IDF выпилен
// (в libcoexist.a остался только coex_status_get без счётчиков), поэтому загрузку
// радио считаем по факту того, что знает драйвер: идёт ли скан и жив ли линк.
// Вызывать из elmTask на каждом такте: состояния известны только ей, а сводка
// печатается вместе с PERF.
void perf_radio(uint32_t nowUs, bool scanning, bool linked, bool paused);

// Геометрия скана (окно/интервал): при окне, равном интервалу, сессия скана
// занимает радио целиком. Задаётся один раз в elm_init() из констант драйвера,
// чтобы perf.cpp не тянул внутренний заголовок ELM.
void perf_radio_scan_window(uint16_t windowMs, uint16_t intervalMs);

// Один пакет линка: сколько ушло в эфир. Вызывать из elmTask на отправке команды
// и в notifyCB на приёме ответа.
void perf_radio_packet(bool tx, size_t bytes);

// Вызвать в начале loop(): измерить интервал между тактами и раз в PERF_REPORT_MS
// сбросить накопленную статистику в журнал.
void perf_cycle(uint32_t nowUs);

#endif
