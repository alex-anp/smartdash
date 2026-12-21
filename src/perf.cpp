/*
 * Счётчики длительности основных циклов.
 *
 * Замер намеренно дешёвый: micros() в начале/конце участка и накопление трёх
 * чисел под спинлоком. В журнал сводка пишется не на каждом такте, а раз в
 * PERF_REPORT_MS, чтобы sampling не стал сам источником просадок. Строки PERF
 * показывают среднее и максимум за интервал; max и PERF_PERIOD помогают найти
 * редкие долгие просадки, которые по среднему не видны.
 */
#include "perf.h"

#include <Arduino.h>
#include <string.h>
#include <esp_heap_caps.h>

#include "config.h"
#include "storage.h"
#include "web.h"

namespace {

struct Stat {
  uint32_t count;
  uint32_t totalUs;
  uint32_t maxUs;
};

// Занятость радио за отчётный период. esp_coex_statistics() в этой сборке IDF
// выпилен (в libcoexist.a остался только coex_status_get без счётчиков времени),
// поэтому проценты считаются по факту того, что видит драйвер:
//
//   scan  — сколько времени шли сессии скана, умноженное на скважность
//           окно/интервал: при окне, равном интервалу, скан занимает эфир всё
//           это время целиком;
//   link  — сколько времени жил линк, и сколько из этого реально ушло в эфир:
//           пакеты и байты, которые транспорт отправил и принял;
//   phone — сколько времени радио было отпущено телефону (канал `lib/blelink`).
//
// Время пакета считается по 1M PHY: 8 мкс на байт плюс ~250 мкс на преамбулу,
// заголовок, CRC и межкадровый интервал с ACK. Это оценка снизу, без ретрансляций.
constexpr uint32_t PKT_OVERHEAD_US = 250;
constexpr uint32_t BYTE_AIR_US = 8;

struct Radio {
  uint32_t lastUs = 0;
  uint32_t wallUs = 0;      // столько времени наблюдали
  uint32_t scanUs = 0;      // из него шла сессия скана
  uint32_t linkUs = 0;      // из него жил линк
  uint32_t linkAirUs = 0;   // оценка эфира на обмен по линку
  uint32_t phoneUs = 0;     // из него радио было отпущено телефону
  uint32_t txPkts = 0;
  uint32_t rxPkts = 0;
  uint32_t txBytes = 0;
  uint32_t rxBytes = 0;
  uint16_t windowMs = 45;
  uint16_t intervalMs = 45;
};

portMUX_TYPE perfMux = portMUX_INITIALIZER_UNLOCKED;
Stat stats[PERF_LANES];
Radio radio;
uint32_t lastCycleUs = 0;
uint32_t lastReportMs = 0;

uint32_t avgUs(const Stat& s) { return s.count ? s.totalUs / s.count : 0; }

uint32_t pct(uint32_t part, uint32_t whole) {
  return whole ? (uint32_t)((uint64_t)part * 100 / whole) : 0;
}

void report() {
  Stat snap[PERF_LANES];
  portENTER_CRITICAL(&perfMux);
  memcpy(snap, stats, sizeof(snap));
  memset(stats, 0, sizeof(stats));
  portEXIT_CRITICAL(&perfMux);

  // Сначала UI: его просадки виднее всего на экране.
  storage_log("PERF ui n=%u avg=%u max=%u | setup=%u/%u input=%u/%u draw=%u/%u us",
              snap[PERF_UI].count, avgUs(snap[PERF_UI]), snap[PERF_UI].maxUs,
              avgUs(snap[PERF_UI_SETUP]), snap[PERF_UI_SETUP].maxUs,
              avgUs(snap[PERF_UI_INPUT]), snap[PERF_UI_INPUT].maxUs,
              avgUs(snap[PERF_UI_DRAW]), snap[PERF_UI_DRAW].maxUs);
  storage_log("PERF elm n=%u avg=%u max=%u | web=%u/%u serial=%u/%u log=%u/%u period=%u/%u us",
              snap[PERF_ELM].count, avgUs(snap[PERF_ELM]), snap[PERF_ELM].maxUs,
              avgUs(snap[PERF_WEB]), snap[PERF_WEB].maxUs,
              avgUs(snap[PERF_SERIAL]), snap[PERF_SERIAL].maxUs,
              avgUs(snap[PERF_LOG]), snap[PERF_LOG].maxUs,
              avgUs(snap[PERF_PERIOD]), snap[PERF_PERIOD].maxUs);
  // Запись строк теперь в отдельной задаче: `log` выше — только стоимость
  // постановки в очередь, а реальное время на карте видно в `logwr`.
  // `drop` — строки, отброшенные при переполнении очереди: ненулевое значение
  // значит, что карта (или сбойная запись) не успевает, а не что журнал «молчит».
  storage_log("PERF logwr n=%u avg=%u max=%u us | drop=%lu",
              snap[PERF_LOGW].count, avgUs(snap[PERF_LOGW]), snap[PERF_LOGW].maxUs,
              (unsigned long)storage_log_dropped());
  // Остаток стека задач core 0. Task WDT включён с паникой и проверкой idle на
  // core 0 (CONFIG_ESP_TASK_WDT_PANIC, 5 с), поэтому «прибор перезагрузился»
  // без причины чаще всего означает, что одна из этих задач не отдала
  // управление. Остаток ниже 512 байт — предупреждение: следующий вызов уронит
  // кадр стека, а watchpoint в sdkconfig превратит это в панику.
  TaskHandle_t hElm = xTaskGetHandle("elm");
  TaskHandle_t hLink = xTaskGetHandle("blelink");
  TaskHandle_t hLog = xTaskGetHandle("logger");
  TaskHandle_t hNavBg = xTaskGetHandle("navbg");
  TaskHandle_t hNavMap = xTaskGetHandle("navmap");
  storage_log("STACK elm=%u link=%u logger=%u navbg=%u navmap=%u B | wdt_core0=panic",
              hElm ? (unsigned)uxTaskGetStackHighWaterMark(hElm) * sizeof(StackType_t) : 0,
              hLink ? (unsigned)uxTaskGetStackHighWaterMark(hLink) * sizeof(StackType_t) : 0,
              hLog ? (unsigned)uxTaskGetStackHighWaterMark(hLog) * sizeof(StackType_t) : 0,
              hNavBg ? (unsigned)uxTaskGetStackHighWaterMark(hNavBg) * sizeof(StackType_t) : 0,
              hNavMap ? (unsigned)uxTaskGetStackHighWaterMark(hNavMap) * sizeof(StackType_t) : 0);
  // Внутренняя DRAM: свободно сейчас и минимум с загрузки. Минимум показывает
  // настоящий пик (AP + HTTP + BLE), который по статике из отчёта сборки не
  // виден. PSRAM печатается отдельной строкой: полноэкранные спрайты живут там.
  // Две строки, а не одна: storage_log() обрезает сообщение на 168 байтах.
  storage_log("HEAP int free=%u min=%u B",
              (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
              (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
  storage_log("HEAP psram free=%u min=%u B",
              (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
              (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM));

  // Занятость радио. `scan`/`link` — доля времени, когда шёл скан и когда жил
  // линк; `airscan`/`airlink` — сколько из этого реально занято эфиром; `idle` —
  // остаток, то есть время, свободное для Wi-Fi; `phone` — радио отпущено
  // телефону (канал `lib/blelink`), драйвер его не касается. Значения за
  // 5 с, а не с загрузки: так видно переключение режимов.
  //
  // Честная оговорка: это BLE-сторона. Саму Wi-Fi-сторону в этой сборке IDF
  // измерить нечем — esp_coex_statistics() выпилен, а coex_status_get() отдаёт
  // флаги, а не время. `idle` поэтому — не «сколько занял Wi-Fi», а «сколько
  // Bluetooth оставил радио свободным».
  Radio r;
  portENTER_CRITICAL(&perfMux);
  r = radio;
  radio.wallUs = 0;
  radio.scanUs = 0;
  radio.linkUs = 0;
  radio.linkAirUs = 0;
  radio.phoneUs = 0;
  radio.txPkts = radio.rxPkts = 0;
  radio.txBytes = radio.rxBytes = 0;
  portEXIT_CRITICAL(&perfMux);

  const uint32_t scanRfUs = r.windowMs >= r.intervalMs
                                ? r.scanUs
                                : (uint32_t)((uint64_t)r.scanUs * r.windowMs / r.intervalMs);
  const uint32_t scanPct = pct(scanRfUs, r.wallUs);
  const uint32_t linkPctRaw = pct(r.linkAirUs, r.wallUs);
  // Оценка эфира по пакетам может превысить 100%, если за период ушло больше
  // байт, чем позволяет нижняя граница: тогда показываем 100, а не 130.
  const uint32_t linkPct = linkPctRaw < 100 ? linkPctRaw : 100;
  const uint32_t phonePct = pct(r.phoneUs, r.wallUs);
  // Свободное радио — это остаток после нашего скана, нашего линка и времени,
  // отданного телефону. Это время считается занятым намеренно: в этих режимах
  // сканер и клиент принадлежат телефону, и что там происходит, нам не видно —
  // записывать его в «свободно для Wi-Fi» было бы враньём в другую сторону.
  // Складывать без ограничения нельзя: компоненты пересекаются по смыслу.
  const uint32_t busyPct = scanPct + linkPct + phonePct < 100 ? scanPct + linkPct + phonePct : 100;
  storage_log("RADIO scan=%u%% link=%u%% phone=%u%% | airscan=%u%% airlink=%u%% bleidle=%u%%",
              pct(r.scanUs, r.wallUs), pct(r.linkUs, r.wallUs), phonePct, scanPct, linkPct,
              100 - busyPct);
  storage_log("RADIO pkt tx=%lu/%luB rx=%lu/%luB | ap=%d/%d",
              (unsigned long)r.txPkts, (unsigned long)r.txBytes,
              (unsigned long)r.rxPkts, (unsigned long)r.rxBytes,
              web_is_enabled() ? 1 : 0, web_station_count());
}

}  // namespace

void perf_add(uint8_t lane, uint32_t us) {
  if (lane >= PERF_LANES) return;
  portENTER_CRITICAL(&perfMux);
  Stat& s = stats[lane];
  s.count++;
  s.totalUs += us;
  if (us > s.maxUs) s.maxUs = us;
  portEXIT_CRITICAL(&perfMux);
}

void perf_cycle(uint32_t nowUs) {
  if (lastCycleUs != 0) {
    const uint32_t dt = nowUs - lastCycleUs;  // micros() не перескакивает за отчётный период
    perf_add(PERF_PERIOD, dt);
  }
  lastCycleUs = nowUs;

  const uint32_t nowMs = millis();
  if (lastReportMs == 0) lastReportMs = nowMs;
  if (nowMs - lastReportMs >= PERF_REPORT_MS) {
    lastReportMs = nowMs;
    const uint32_t t = micros();
    report();
    perf_add(PERF_LOG, micros() - t);  // в следующей сводке: цена этой записи
  }
}

// Учёт эфирного времени. Вызывается из elmTask каждый такт (~2 мс), поэтому
// здесь только сложение двух чисел: никаких аллокаций и вызовов в стек BLE.
// `paused` — радио отпущено телефону (канал `lib/blelink`): наш драйвер
// к нему не прикасается, но радио при этом занято телефоном, а не свободно.
void perf_radio(uint32_t nowUs, bool scanning, bool linked, bool paused) {
  portENTER_CRITICAL(&perfMux);
  if (radio.lastUs != 0) {
    const uint32_t dt = nowUs - radio.lastUs;
    radio.wallUs += dt;
    if (scanning) radio.scanUs += dt;
    if (linked) radio.linkUs += dt;
    if (paused) radio.phoneUs += dt;
  }
  radio.lastUs = nowUs;
  portEXIT_CRITICAL(&perfMux);
}

void perf_radio_scan_window(uint16_t windowMs, uint16_t intervalMs) {
  portENTER_CRITICAL(&perfMux);
  radio.windowMs = windowMs;
  radio.intervalMs = intervalMs;
  portEXIT_CRITICAL(&perfMux);
}

// Учёт одного пакета линка: сколько их и сколько байт. Время в эфире считается
// из размера пакета, поэтому ретрансляции и ACK в оценку не попадают — это
// нижняя граница, а не точное значение.
void perf_radio_packet(bool tx, size_t bytes) {
  const uint32_t air = PKT_OVERHEAD_US + (uint32_t)bytes * BYTE_AIR_US;
  portENTER_CRITICAL(&perfMux);
  if (tx) {
    radio.txPkts++;
    radio.txBytes += bytes;
  } else {
    radio.rxPkts++;
    radio.rxBytes += bytes;
  }
  radio.linkAirUs += air;
  portEXIT_CRITICAL(&perfMux);
}
