#ifndef ELM327_H
#define ELM327_H

#include <Arduino.h>

// Публичный фасад над BLE-задачей. Функции только копируют запрос и выставляют
// volatile-флаги; вся работа с радио и разделяемым состоянием идёт в elm_loop()
// на core 0, поэтому вызовы из цикла UI остаются быстрыми.
enum class ElmStatus {
  Idle,          // Нет активной попытки подключения
  Scanning,      // Идёт сканирование BLE
  Connecting,    // Асинхронное подключение отправлено, ждём ответа
  Initializing,  // Подключены, отправляем AT-команды инициализации
  Connected      // Инициализация завершена, идёт опрос OBD
};

// Одна строка экрана ELM Monitor. Копируется с мьютексом через elm_get_found().
struct ElmScanEntry {
  char address[24];  // BLE MAC в виде "AA:BB:CC:DD:EE:FF"
  char name[40];     // Широковещательное имя или "<unknown>"
  int8_t rssi;       // Уровень сигнала в dBm
  bool compatible;   // Эвристическое совпадение по имени / UUID сервиса
};

void elm_init();                            // Инициализировать NimBLE и запустить задачу
void elm_start_scan();                      // Отключиться и заново искать все устройства
void elm_connect_saved(const String& addr); // Прямое подключение к адресу из NVS
void elm_connect(const String& addr);       // Сохранить адрес и подключиться к нему
bool elm_is_connected();                    // true только после завершения AT-инициализации
void elm_set_race_mode(bool enabled);       // режим замера: только быстрые PID (010C0D или 010C/010D)

// Информация об уже подключённом адаптере для экрана ELM Monitor. rssi = -127,
// если подключение было прямое по сохранённому MAC и advertisement не принимался.
struct ElmConnectedInfo {
  char name[40];
  char address[24];
  char proto[24];     // например "KWP fast (ATSP5)"
  int8_t rssi;
  uint8_t addrType;   // BLE_ADDR_PUBLIC / BLE_ADDR_RANDOM
  bool typeKnown;
  uint32_t sinceMs;   // millis() завершения AT-инициализации
};

// Состояние, найденные устройства и данные активного соединения для экрана ELM Monitor.
ElmStatus elm_status();
size_t elm_get_found(ElmScanEntry* out, size_t max);
bool elm_get_connected(ElmConnectedInfo& out);

// Состояние запроса DTC (Mode 03) для экрана диагностики. Опрос идёт только
// пока экран открыт; результат забирается в UI потокобезопасным снимком.
enum class ElmDtcState : uint8_t {
  Unknown,  // запрос ещё не выполнялся
  Ok,       // получен ответ 43 (список кодов может быть пустым)
  NoData,   // NO DATA — сохранённых кодов нет
  Error     // 7F / STOPPED / ERROR / таймаут
};

struct ElmDtcInfo {
  uint8_t count = 0;
  uint16_t codes[8] = {};  // 0x0133 -> P0133
  uint32_t updatedAtMs = 0;
  ElmDtcState state = ElmDtcState::Unknown;
};

void elm_set_diag_mode(bool enabled);  // включить/выключить фоновый запрос DTC
// Опрашивать RSSI живого линка: включается на время показа экрана ELM Monitor.
// При подключении по сохранённому MAC advertisement не принимался, поэтому без
// этого опроса экран показывает «RSSI --».
void elm_set_rssi_watch(bool enabled);
bool elm_get_dtc(ElmDtcInfo& out);      // false, если ответа ещё не было

// Заново перебрать PID расхода (015E → 0110 → 0104). Нужен команде `fuel reset`:
// она чистит NVS, но решение «измеренного расхода нет» живёт и в автомате опроса.
// Как и остальные elm_*(), только выставляет флаг.
void elm_reset_fuel_poll();

// Отпустить радио для телефона — канала `lib/blelink` (`link on`, кнопка
// Connect на экране Phone).
// В один момент времени живёт только один NimBLEClient, поэтому на паузе
// elmTask сбрасывает соединение, перестаёт планировать повторы и не трогает
// объект сканирования. Как и остальные elm_*(), функция только выставляет
// флаг — освобождение делает elm_loop().
void elm_set_paused(bool paused);

// true, когда elmTask радио действительно отпустила: владелец телефона
// начинает свои BLE-вызовы только после этого, иначе две задачи дергают один
// сканер.
bool elm_is_paused();

// Придержать поиск адаптера, пока поднята точка доступа WEB. В отличие от
// elm_set_paused(), линк и опрос OBD не рвутся: останавливается только скан.
// Активный BLE-скан с окном 100% делит единственное радио с Wi-Fi, и телефон
// видит поднятую AP через десятки секунд вместо секунд. Как и остальные elm_*(),
// функция только выставляет флаг; скан останавливает elm_loop().
void elm_set_scan_hold(bool hold);

#endif
