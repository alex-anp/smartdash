/*
 * Драйвер ELM327 по BLE.
 *
 * Особенности архитектуры:
 *  - Вся блокирующая работа с BLE (старт сканирования, подключение, discovery GATT)
 *    выполняется в отдельной задаче FreeRTOS на core 0. Цикл UI/web на core 1
 *    никогда не ждёт радио-операций.
 *  - Публичные функции только выставляют volatile-флаги запросов. Рабочая задача
 *    разбирает их в elm_loop(), поэтому вызовы из setup()/UI быстрые и повторно входимые.
 *  - AT-команды работают через неблокирующий конечный автомат: отправить -> ждать
 *    приглашения '>' или таймаута -> разобрать. Приглашение уже означает готовность,
 *    поэтому дополнительная пауза не нужна; она вырастает только если клон ответил
 *    по таймауту или без 410C, и медленно уменьшается после серии удачных ответов.
 *    Профиль опроса зависит от экрана: Dash берёт быстрые PID как можно чаще и
 *    температуру/напряжение раз в 2 с, Drag — только обороты и скорость, Diag —
 *    обычный опрос плюс редкий запрос DTC (Mode 03). Если клон не понимает
 *    010C0D (7F 01 12), быстрые PID уходят раздельно: 010C/010D.
 *  - Ответы приходят асинхронно в notifyCB() из задачи NimBLE-хоста: колбэк
 *    пишет байты в кольцо фиксированного размера (rxMux), а rxBuf собирает и
 *    разбирает только elmTask — строки не аллоцируются под критической секцией.
 *    Список результатов сканирования защищён foundMux; состояние соединения
 *    (connected/connecting/chrWrite/chrNotify/dash) изменяет только elmTask,
 *    колбэки ставят лишь volatile-флаги.
 *
 * Разобранные значения передаются в UI через ui_set_data(); UI сам выполняет
 * отрисовку и никогда не обращается к BLE-объектам напрямую.
 */
#include "elm327.h"

#include <NimBLEDevice.h>
#include <ctype.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <string.h>
#include <vector>

#include "config.h"
#include "perf.h"
#include "storage.h"
#include "ui.h"

namespace {

// Тайминги. Сканирование короткое, чтобы отклик ощущался быстрым; таймауты команд
// запасные, поскольку дешёвые клоны ELM могут делать паузу перед ответом.
// Для ATZ и 0100 в handleInit() задан ещё больший таймаут.
constexpr uint32_t SCAN_TIME_MS = 4000;
constexpr uint32_t CMD_TIMEOUT_MS = 1200;
// '>' в конце ответа уже говорит, что ELM принял команду и готов к следующей.
// Старые 120 мс добавлялись к времени ответа и были главным тормозом опроса.
// Стартуем без паузы; дешёвые клоны иногда выдают '>' раньше, чем сбрасывают
// приёмник команд, — тогда ответ приходит без 410C или по таймауту, и пауза
// автоматически удваивается. После длинной серии удачных ответов она снова
// уменьшается, чтобы не залипать на избыточной задержке после помехи.
constexpr uint32_t POLL_GAP_MS = 0;
constexpr uint32_t POLL_GAP_STEP_MS = 8;
constexpr uint32_t POLL_GAP_MAX_MS = 120;
constexpr uint8_t POLL_GOOD_TO_RELAX = 12;  // ~2 с удачных ответов перед уменьшением паузы
constexpr uint32_t SLOW_POLL_MS = 1000;     // 0105 и ATRV по очереди: каждый раз в 2 с
constexpr uint8_t MULTI_FAIL_LIMIT = 3;     // Столько ответов без 41 0C — и уходим на раздельные PID
constexpr uint32_t DTC_POLL_MS = 5000;      // DTC опрашиваем раз в 5 с, только на экране диагностики
constexpr uint32_t DTC_TIMEOUT_MS = 2000;   // ответ Mode 03 длиннее обычного PID
constexpr uint8_t MAX_DTC = 8;              // сколько кодов помещается в снимке
constexpr uint32_t POLLSTAT_MS = 5000;      // Период строки о реальной скорости опроса OBD
constexpr uint32_t CONNECT_TIMEOUT_MS = 6000;
constexpr uint32_t STEADY_MS = 300000;      // 5 мин быстрых повторов после старта/потери связи
constexpr uint32_t PAUSE_MIN = 2000;        // Быстрый повтор в окне STEADY_MS
constexpr uint32_t PAUSE_MAX = 60000;       // Долгая стоянка: 2→4→8→…→60 с
constexpr size_t MAX_FOUND = 8;             // Максимум строк в списке на экране

// Объекты GATT принадлежат и используются только BLE-задачей. Адрес найденного
// устройства копируется в защищённый снимок: указатель NimBLEAdvertisedDevice
// живёт только внутри onResult() и не может использоваться из elmTask. Буферы
// фиксированные, чтобы копирование под portMUX не выделяло память.
struct PendingAdv {
  bool valid = false;
  char address[24];
  char name[40];
  int8_t rssi = -127;
  uint8_t type = BLE_ADDR_PUBLIC;
  bool byTarget = false;  // совпадение по сохранённому адресу, а не «любой ELM»
};
PendingAdv pendingAdv;
portMUX_TYPE pendingAdvMux = portMUX_INITIALIZER_UNLOCKED;
NimBLEClient* client = nullptr;
NimBLERemoteCharacteristic* chrWrite = nullptr;
NimBLERemoteCharacteristic* chrNotify = nullptr;

// Флаги для обмена между задачами: пишутся API или колбэками, читаются в elm_loop().
volatile bool doConnect = false;
volatile bool connecting = false;
volatile bool connected = false;
volatile bool needScanRestart = false;
volatile bool requestScanStart = false;
uint32_t connectStartedAt = 0;
uint32_t retryAt = 0;               // когда можно делать следующую попытку
uint32_t reconnectGap = PAUSE_MIN;  // текущая пауза между неудачными попытками
uint32_t steadyUntil = 0;           // до этого момента повторяем часто
bool directConnectNext = false;     // следующая попытка — прямой connect к сохранённому MAC
bool requestDirectConnect = false;  // запрос к рабочей задаче (аналог requestScanStart)
String pendingAddr;                 // Адрес, к которому подключаемся; при успехе сохраняется в NVS
volatile ElmStatus status = ElmStatus::Idle;
volatile bool raceMode = false;  // экран замера: опрашиваем только обороты и скорость
volatile bool diagMode = false;  // экран диагностики: обычный опрос + редкий запрос DTC
volatile bool profileSwitch = false;  // запрос смены профиля из UI-задачи
volatile bool profileRace = false;    // новое значение профиля, применяем в elmTask
volatile bool profileDiag = false;    // новое значение diag-профиля

// Пауза радио для ANCS: elm_set_paused() только пишет запрос, освобождением
// занимается elm_loop(). Пока радио на паузе, здесь не создаются клиенты, не
// планируются повторы и не трогается объект сканирования — его владелец ANCS.
volatile bool radioPaused = false;
volatile bool radioPauseReq = false;

// Состояние AT-инициализации нужно уже в колбэке onDisconnect(): при потере
// связи сбрасываем его здесь, чтобы handleInit() не застрял в INIT_WAIT.
enum InitState { INIT_IDLE, INIT_SEND, INIT_WAIT, INIT_DONE, INIT_FAIL };
volatile int initState = INIT_IDLE;

// targetAddr меняется из UI, поэтому запись/чтение фиксированного буфера идут
// под общим portMUX без выделения памяти внутри критической секции.
portMUX_TYPE targetMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool requestDisconnect = false;  // запрос на сброс текущего соединения в elm_loop()
volatile bool intentionalDisconnect = false;  // onDisconnect не должен считать это неудачей MAC

// Колбэки NimBLE работают в своей задаче и потому только выставляют эти флаги, а
// весь разбор делает elm_loop(). Иначе dash, cmdState, chrWrite/chrNotify и поля
// плана повтора (retryAt/reconnectGap/steadyUntil) писались бы из двух задач
// одновременно, а sendCmdAsync() в момент обрыва мог бы разыменовать уже
// освобождённую характеристику.
volatile bool linkLost = false;
volatile bool linkLostWasConnected = false;
volatile int linkLostReason = 0;
volatile bool connectFailed = false;
volatile int connectFailErr = 0;
volatile bool scanEndedNoMatch = false;

// Общий снимок, который читает draw_elm_screen() на ядре UI.
ElmScanEntry found[MAX_FOUND];
size_t foundCount = 0;
ElmConnectedInfo linked;  // данные активного соединения, тот же мьютекс, что и found
portMUX_TYPE foundMux = portMUX_INITIALIZER_UNLOCKED;  // Защищает found/foundCount/linked/dtc
ElmDtcInfo dtc;  // последний ответ Mode 03, защищён тем же мьютексом, что и linked
uint32_t lastDtcPoll = 0;
bool requestDtcSoon = false;  // первый DTC уходит сразу после включения диагностики

// notifyCB() вызывается из задачи NimBLE-хоста, а ответы разбирает elmTask.
// Между ними — кольцевой буфер фиксированного размера: в колбэке нельзя трогать
// String, потому что рост rxBuf сделал бы realloc под portENTER_CRITICAL, то есть
// с отключёнными прерываниями. rxRing принимает байты, rxBuf собирает из них
// ответ и принадлежит только elmTask.
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
constexpr size_t RX_RING_SIZE = 512;
char rxRing[RX_RING_SIZE];
size_t rxWriteIdx = 0;  // заполняет notifyCB
size_t rxReadIdx = 0;   // выбирает elmTask

void setStatus(ElmStatus s) { status = s; }

void clearFound() {
  portENTER_CRITICAL(&foundMux);
  foundCount = 0;
  portEXIT_CRITICAL(&foundMux);
}

// Сброс DTC под тем же мьютексом, под которым UI берёт снимок.
void clearDtc() {
  portENTER_CRITICAL(&foundMux);
  dtc = ElmDtcInfo();
  portEXIT_CRITICAL(&foundMux);
}

// Запоминаем, к чему подключаемся. Вызывается до начала подключения, поэтому
// при неудаче эти данные просто не попадут на экран (elm_get_connected()
// проверяет initState == INIT_DONE).
void rememberLink(const String& addr, uint8_t type, bool typeKnown, const String& name, int8_t rssi) {
  portENTER_CRITICAL(&foundMux);
  snprintf(linked.address, sizeof(linked.address), "%s", addr.c_str());
  snprintf(linked.name, sizeof(linked.name), "%s", name.length() ? name.c_str() : "<unknown>");
  linked.proto[0] = 0;
  linked.rssi = rssi;
  linked.addrType = type;
  linked.typeKnown = typeKnown;
  linked.sinceMs = millis();
  portEXIT_CRITICAL(&foundMux);
}

// Добавить или обновить результат сканирования. Если список фиксированного размера
// заполнен, заменяем запись с самым слабым RSSI, чтобы ближайшие адаптеры оставались видимыми.
// Массив всегда отсортирован по убыванию RSSI: сильнейший сигнал первый.
void recordFound(const NimBLEAdvertisedDevice* d, bool compatible) {
  const String addr = String(d->getAddress().toString().c_str());
  if (!addr.length()) return;
  std::string name = d->haveName() ? d->getName() : "";
  if (name.empty()) name = "<unknown>";

  portENTER_CRITICAL(&foundMux);
  int idx = -1;
  for (size_t i = 0; i < foundCount; i++) {
    if (strcmp(found[i].address, addr.c_str()) == 0) {
      idx = (int)i;
      break;
    }
  }
  if (idx < 0) {
    if (foundCount < MAX_FOUND) {
      idx = (int)foundCount++;
    } else {
      // При переполнении списка оставляем самые сильные сигналы.
      int weakest = 0;
      for (size_t i = 1; i < foundCount; i++) {
        if (found[i].rssi < found[weakest].rssi) weakest = (int)i;
      }
      idx = weakest;
    }
  }
  snprintf(found[idx].address, sizeof(found[idx].address), "%s", addr.c_str());
  snprintf(found[idx].name, sizeof(found[idx].name), "%s", name.c_str());
  found[idx].rssi = d->getRSSI();
  found[idx].compatible = compatible;

  // Переставляем запись в нужное место: вверх при усилении сигнала,
  // вниз при ослаблении. Остальные записи уже отсортированы.
  while (idx > 0 && found[idx].rssi > found[idx - 1].rssi) {
    ElmScanEntry tmp = found[idx - 1];
    found[idx - 1] = found[idx];
    found[idx] = tmp;
    idx--;
  }
  while (idx + 1 < (int)foundCount && found[idx].rssi < found[idx + 1].rssi) {
    ElmScanEntry tmp = found[idx + 1];
    found[idx + 1] = found[idx];
    found[idx] = tmp;
    idx++;
  }
  portEXIT_CRITICAL(&foundMux);
}

char targetAddr[24] = "";                  // MAC цели, фиксированный буфер для portMUX
uint8_t targetType = BLE_ADDR_PUBLIC;       // тип адреса сохранённого адаптера
bool targetTypeKnown = false;               // false = старая запись NVS без типа
uint8_t pendingAddrType = BLE_ADDR_PUBLIC;  // тип адреса текущей попытки
String rxBuf;
// Разбор ответов идёт только в elmTask. Эти буферы переиспользуются: локальные
// String/vector в горячем цикле опроса (5–10 Гц) давали бы alloc/free на каждый
// ответ и со временем фрагментировали кучу.
String cmdResp;     // результат readCmdResult()
String hexCompact;  // ответ без пробелов для поиска PID

void getTarget(char* out, size_t len) {
  portENTER_CRITICAL(&targetMux);
  strncpy(out, targetAddr, len - 1);
  out[len - 1] = '\0';
  portEXIT_CRITICAL(&targetMux);
}

void setTarget(const String& addr) {
  portENTER_CRITICAL(&targetMux);
  strncpy(targetAddr, addr.c_str(), sizeof(targetAddr) - 1);
  targetAddr[sizeof(targetAddr) - 1] = '\0';
  portEXIT_CRITICAL(&targetMux);
}

void clearTarget() {
  portENTER_CRITICAL(&targetMux);
  targetAddr[0] = '\0';
  portEXIT_CRITICAL(&targetMux);
}

// Если сохранённый MAC не отвечает (например, дешёвый адаптер сменил случайный
// адрес), после нескольких неудач возвращаемся к поиску любого совместимого ELM.
uint8_t targetFailCount = 0;
void noteTargetFailure() {
  char addr[24];
  getTarget(addr, sizeof(addr));
  if (!addr[0]) return;
  storage_log("TARGET fail %u/3 addr=%s", targetFailCount + 1, addr);
  if (++targetFailCount >= 3) {
    targetFailCount = 0;
    storage_log("TARGET fallback: scan any ELM");
    clearTarget();
    targetTypeKnown = false;
    directConnectNext = false;
  }
}

// Единая точка планирования повтора. После потери выбранного адаптера или в
// первые 5 минут после старта повторяем через 2 с; дальше пауза удваивается
// до 60 с, чтобы долгий простой не жег батарею и не мешал телефону.
void scheduleRetry(bool immediate, bool directNext) {
  const uint32_t now = millis();
  if (immediate) {
    reconnectGap = PAUSE_MIN;
    retryAt = now;
  } else {
    // Сравнение через разность, а не напрямую: steadyUntil = millis() + STEADY_MS
    // переполняется вместе с millis(), и тогда «окно стабильности» инвертировалось
    // бы в обратную сторону.
    const bool pastSteady = (int32_t)(now - steadyUntil) >= 0;
    if (pastSteady && reconnectGap < PAUSE_MAX) {
      reconnectGap *= 2;
      if (reconnectGap > PAUSE_MAX) reconnectGap = PAUSE_MAX;
    }
    retryAt = now + (pastSteady ? reconnectGap : PAUSE_MIN);
  }
  char addr[24];
  getTarget(addr, sizeof(addr));
  directConnectNext = directNext && addr[0] != '\0';
  needScanRestart = true;
  storage_log("RETRY in %u ms direct=%d", immediate ? 0u : (uint32_t)(retryAt - now),
              directConnectNext ? 1 : 0);
}

DashData dash;
uint32_t lastPoll = 0;
uint32_t pollGap = POLL_GAP_MS;       // адаптивная пауза: растёт только после сбоев
uint8_t pollGoodStreak = 0;           // подряд удачных ответов перед уменьшением паузы
uint32_t lastSlowPoll = 0;            // когда последний раз отправляли медленный запрос
bool slowVoltageNext = false;         // false = следующий медленный запрос 0105, true = ATRV
bool useMultiPid = true;              // 010C0D даёт обороты и скорость за один ответ
uint8_t multiFails = 0;               // ответы без 41 0C — сигнал к откату на раздельные запросы
uint8_t pollLogBudget = 0;  // первые несколько ответов опроса пишем в журнал
uint32_t pollStatAt = 0;    // когда последний раз писали POLLSTAT
uint32_t statCount = 0;     // сэмплов с прошлого POLLSTAT
uint32_t statRttSum = 0;
uint32_t statRttMax = 0;
uint32_t statSampleSum = 0;
uint32_t statSampleMax = 0;
uint32_t statLastSampleAt = 0;
uint32_t statBad = 0;       // ответов без нужного PID / по таймауту

enum CmdState { CMD_IDLE, CMD_WAIT };
CmdState cmdState = CMD_IDLE;
String cmdPending;
uint32_t cmdSentAt = 0;
uint32_t cmdTimeout = CMD_TIMEOUT_MS;
uint8_t cmdPidStep = 0;
bool fastPairHasRpm = false;  // раздельные 010C/010D: результат пары считаем один раз

// Таймштамп ставим в BLE-задаче. Для ответа OBD берём середину интервала
// запрос→ответ: значение EFI относится к моменту обработки команды, а не к моменту,
// когда парсер дочитал последний байт. Для служебных снимков tx/rx остаются нулями.
void pushData(const DashData& d, bool fromCmd = false) {
  DashData snap = d;
  const uint32_t now = millis();
  if (fromCmd && cmdSentAt != 0) {
    snap.t_tx_ms = cmdSentAt;
    snap.t_rx_ms = now;
    // Безопасная середина даже при переполнении millis(): разница < 2^31.
    snap.t_ms = snap.t_tx_ms + (uint32_t)(now - snap.t_tx_ms) / 2;
  } else {
    snap.t_tx_ms = 0;
    snap.t_rx_ms = 0;
    snap.t_ms = now;
  }
  ui_set_data(snap);
}

// Пауза между запросами нужна только адаптерам, которые выдают '>' раньше, чем
// готовы принять следующую команду. Такой ответ приходит по таймауту или без
// нужного PID — тогда быстро уходим на большую задержку. Длинная серия чистых
// ответов, наоборот, позволяет снова её уменьшить.
void notePollResult(bool ok) {
  const uint32_t prev = pollGap;
  if (ok) {
    if (pollGap > 0 && ++pollGoodStreak >= POLL_GOOD_TO_RELAX) {
      pollGoodStreak = 0;
      pollGap /= 2;
    }
  } else {
    pollGoodStreak = 0;
    statBad++;
    pollGap = min(max(pollGap * 2, (uint32_t)POLL_GAP_STEP_MS), (uint32_t)POLL_GAP_MAX_MS);
  }
  if (pollGap != prev) storage_log("POLL gap=%u", pollGap);
}

// Сброс кольца без выделения памяти — безопасен и из колбэка NimBLE.
void resetRxRing() {
  portENTER_CRITICAL(&rxMux);
  rxReadIdx = 0;
  rxWriteIdx = 0;
  portEXIT_CRITICAL(&rxMux);
}

// Перелить принятые байты в rxBuf. Только из elmTask: String растёт здесь, где
// аллокации разрешены.
void drainRxRing(String& dst) {
  char chunk[128];
  for (;;) {
    portENTER_CRITICAL(&rxMux);
    size_t got = 0;
    while (got < sizeof(chunk) && rxReadIdx != rxWriteIdx) {
      chunk[got++] = rxRing[rxReadIdx];
      rxReadIdx = (rxReadIdx + 1) % RX_RING_SIZE;
    }
    portEXIT_CRITICAL(&rxMux);
    if (got) dst.concat(chunk, (unsigned)got);
    if (got < sizeof(chunk)) break;
  }
}

// Ответы ELM — куски обычного ASCII с завершающим приглашением '>'. Кладём их в
// кольцо, а конечный автомат команд в elmTask решает, когда ответ считается
// полным.
void notifyCB(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  portENTER_CRITICAL(&rxMux);
  for (size_t i = 0; i < len; i++) {
    const size_t next = (rxWriteIdx + 1) % RX_RING_SIZE;
    // Кольцо полно: остаток не принимаем. Ответ без '>' уйдёт по таймауту и
    // будет засчитан как неудачный — это корректнее, чем рваная строка.
    if (next == rxReadIdx) break;
    rxRing[rxWriteIdx] = (char)data[i];
    rxWriteIdx = next;
  }
  portEXIT_CRITICAL(&rxMux);
}

// Только эвристика: она определяет, какое устройство подсвечивать на экране ELM
// и кого выбрать, если конкретный адрес не был задан явно.
bool isElmName(const std::string& name) {
  String n = String(name.c_str());
  n.toUpperCase();
  return n.indexOf("OBD") >= 0 || n.indexOf("ELM") >= 0 || n.indexOf("V-LINK") >= 0 ||
         n.indexOf("VLINK") >= 0 || n.indexOf("ICAR") >= 0 || n.indexOf("VEEPEAK") >= 0 ||
         n.indexOf("OBDLINK") >= 0 || n.indexOf("VGATE") >= 0 || n.indexOf("KONNWEI") >= 0 ||
         n.indexOf("CARISTA") >= 0 || n.indexOf("MEATPI") >= 0;
}

// Многие BLE-адаптеры ELM327 передают один из этих UUID UART; проверка ловит
// модули с пустым или безликим широковещательным именем.
bool looksLikeElm(const NimBLEAdvertisedDevice* d) {
  if (d->haveName() && isElmName(d->getName())) return true;
  if (d->haveServiceUUID()) {
    for (int i = 0; i < d->getServiceUUIDCount(); i++) {
      String us = d->getServiceUUID(i).toString().c_str();
      us.toUpperCase();
      if (us.indexOf("FFF0") >= 0 || us.indexOf("FFE0") >= 0 || us.indexOf("18F0") >= 0 ||
          us.indexOf("6E400001") >= 0) return true;
    }
  }
  return false;
}

// Колбэки сканирования выполняются внутри NimBLE. Копируем подходящее устройство
// и поднимаем doConnect; само подключение позже делает рабочая задача.
class ScanCB : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* d) override {
    String addr = d->getAddress().toString().c_str();
    std::string name = d->haveName() ? d->getName() : "";
    bool compatible = looksLikeElm(d);
    recordFound(d, compatible);

    char wanted[24];
    getTarget(wanted, sizeof(wanted));
    bool match = false;
    if (wanted[0] && addr.equalsIgnoreCase(wanted)) match = true;
    if (!match && !wanted[0] && compatible) match = true;
    if (match) {
      SD_LOG("[ELM] match %s %s\n", addr.c_str(), name.c_str());
      // Строку MATCH пишет connectToAdv(): storage_log() берёт мьютекс и пишет в
      // LittleFS, а этот колбэк выполняется в задаче NimBLE-хоста.
      NimBLEDevice::getScan()->stop();
      portENTER_CRITICAL(&pendingAdvMux);
      pendingAdv.valid = true;
      pendingAdv.byTarget = wanted[0] != '\0';
      strncpy(pendingAdv.address, addr.c_str(), sizeof(pendingAdv.address) - 1);
      pendingAdv.address[sizeof(pendingAdv.address) - 1] = '\0';
      strncpy(pendingAdv.name, name.c_str(), sizeof(pendingAdv.name) - 1);
      pendingAdv.name[sizeof(pendingAdv.name) - 1] = '\0';
      pendingAdv.rssi = d->getRSSI();
      pendingAdv.type = d->getAddress().getType();
      portEXIT_CRITICAL(&pendingAdvMux);
      doConnect = true;
    }
  }

  void onScanEnd(const NimBLEScanResults&, int) override {
    // scheduleRetry() пишет retryAt/reconnectGap/directConnectNext и тянет LittleFS:
    // всё это делает elm_loop() по флагу, а не колбэк хост-задачи.
    if (!connected && !connecting && !doConnect) scanEndedNoMatch = true;
  }
};

// Объект живёт всё время работы прошивки. NimBLE не забирает колбэк скана в
// владение и не удаляет его: второй аргумент setScanCallbacks() — это
// wantDuplicates, а не deleteOnDestroy. Поэтому экземпляр должен быть статичным.
ScanCB scanCB;

// Объект сканирования в NimBLE один на всё устройство. Пока ANCS держит радио,
// он ставит свои колбэки и фильтры, поэтому перед каждым стартом возвращаем
// себе настройки — setScanCallbacks() и параметры идемпотентны.
void useOwnScan() {
  NimBLEScan* s = NimBLEDevice::getScan();
  s->setScanCallbacks(&scanCB, false);  // false = дубликаты не нужны (фильтр включён)
  s->setActiveScan(true);
  s->setInterval(45);
  s->setWindow(15);
}

// Колбэк отключения только фиксирует факт обрыва: он выполняется в задаче
// NimBLE-хоста, а chrWrite/chrNotify, dash, cmdState и план повтора принадлежат
// elmTask и разбираются в handleLinkLost().
class ClientCB : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient*) override {
    intentionalDisconnect = false;
    SD_LOGln("[ELM] connected");
    // Отдельную строку в журнал отсюда не пишем: elm_loop() зовёт finishConnect()
    // и логирует «GATT connected addr=...» — там есть и адрес.
  }
  void onDisconnect(NimBLEClient*, int reason) override {
    SD_LOGln("[ELM] disconnected");
    // Потеря во время поездки — норма (отключилось питание адаптера): это не
    // «не тот MAC», а значит не считаем неудачей и не уходим в scan any.
    linkLostWasConnected = connected;
    linkLostReason = reason;
    connected = false;
    linkLost = true;
  }
  // Обрыв асинхронного connect() NimBLE сообщает именно здесь, а не возвратом
  // из connect(). Без этого connecting висел бы до CONNECT_TIMEOUT_MS, и каждая
  // ветка ретраев растягивалась бы вдвое против расписания 2→4→8 с.
  void onConnectFail(NimBLEClient*, int reason) override {
    if (!connecting) return;  // отказ уже разобран cleanupLink() или таймаутом
    SD_LOGln("[ELM] connect failed");
    connectFailErr = reason;
    connectFailed = true;
  }
};

ClientCB clientCB;

// Короткий UUID без префикса 0x — удобно сравнивать и писать в журнал.
String charUuid(NimBLERemoteCharacteristic* ch) {
  String u = ch->getUUID().toString().c_str();
  u.toUpperCase();
  u.replace("0X", "");
  return u;
}

bool canWriteChar(NimBLERemoteCharacteristic* ch) {
  return ch && (ch->canWrite() || ch->canWriteNoResponse());
}

bool canNotifyChar(NimBLERemoteCharacteristic* ch) {
  return ch && (ch->canNotify() || ch->canIndicate());
}

bool useChars(NimBLERemoteCharacteristic* w, NimBLERemoteCharacteristic* n) {
  if (!canWriteChar(w) || !canNotifyChar(n)) return false;
  chrWrite = w;
  chrNotify = n;
  return true;
}

// Чем больше баллов, тем вероятнее, что это UART-характеристика ELM.
// Стандартные GAP/Device Info (2Axx) не подходят: в логе уже было
// write=0x2a00 (Device Name), из-за чего AT-команды не доходили до адаптера.
int uartScore(const String& u, bool write) {
  // Vgate vLinker / iCar Pro: сервис 18F0, notify=2AF0, write=2AF1.
  // Это единственные 2Axx, которые могут быть UART; 2A00 (Device Name)
  // по-прежнему исключён, из-за него и появился этот запрет.
  if (u == "2AF0" || u == "2AF1") {
    if (write) return u == "2AF1" ? 95 : 70;
    return u == "2AF0" ? 95 : 70;
  }
  if (u.startsWith("2A")) return -1000;
  if (write) {
    if (u.indexOf("FFF1") >= 0 || u.indexOf("FFE1") >= 0) return 100;
    if (u.indexOf("6E400002") >= 0) return 90;
    if (u.indexOf("FFF2") >= 0 || u.indexOf("FFE2") >= 0) return 80;
  } else {
    if (u.indexOf("FFF2") >= 0 || u.indexOf("FFE1") >= 0) return 100;
    if (u.indexOf("6E400003") >= 0) return 90;
    if (u.indexOf("FFF1") >= 0 || u.indexOf("FFE2") >= 0) return 80;
  }
  if (u.startsWith("FFF") || u.startsWith("FFE")) return 40;
  return 0;
}

// Ищем характеристики с записью и уведомлениями. Важный момент из проекта
// obd-ble-serial: у OBDLink CX и множества клонов FFF1 = Notify, FFF2 = Write,
// то есть направление противоположно «очевидному». Сначала делаем полный
// discovery GATT, затем пробуем именно этот профиль, потом остальные.
bool pickChars(NimBLEClient* c) {
  chrWrite = nullptr;
  chrNotify = nullptr;

  struct Cand {
    NimBLERemoteCharacteristic* ch;
    String uuid;
    String svc;
    bool write;
    bool notify;
  };
  std::vector<Cand> cands;
  // Полный discovery обязателен до getService(): часть адаптеров не отдаёт
  // сервисы по одиночному запросу сразу после connection event. Заодно пишем
  // таблицу GATT в журнал — пригодится для диагностики.
  for (auto* svc : c->getServices(true)) {
    String su = svc->getUUID().toString().c_str();
    su.toUpperCase();
    su.replace("0X", "");
    for (auto* ch : svc->getCharacteristics(true)) {
      const String u = charUuid(ch);
      const bool w = canWriteChar(ch);
      const bool n = canNotifyChar(ch);
      storage_log("GATT %s/%s w=%d n=%d", su.c_str(), u.c_str(), w ? 1 : 0, n ? 1 : 0);
      if (w || n) cands.push_back({ch, u, su, w, n});
    }
  }

  // Профиль из ESP32-S3-Touch-OBD2: у Vgate vLinker / iCar Pro BLE сервис 18F0,
  // запись идёт в 2AF1, уведомления приходят от 2AF0. Пробуем его первым.
  if (!chrWrite || !chrNotify) {
    NimBLERemoteService* vg = c->getService("18F0");
    if (!vg) vg = c->getService("18f0");
    if (vg) {
      NimBLERemoteCharacteristic* a0 = vg->getCharacteristic("2AF0");
      if (!a0) a0 = vg->getCharacteristic("2af0");
      NimBLERemoteCharacteristic* a1 = vg->getCharacteristic("2AF1");
      if (!a1) a1 = vg->getCharacteristic("2af1");
      if (useChars(a1, a0)) storage_log("PROFILE 18F0 write=2AF1 notify=2AF0");
    }
  }

  if (!chrWrite || !chrNotify) {
    NimBLERemoteService* s = c->getService("FFF0");
    if (!s) s = c->getService("fff0");
    if (s) {
      NimBLERemoteCharacteristic* f1 = s->getCharacteristic("FFF1");
      if (!f1) f1 = s->getCharacteristic("fff1");
      NimBLERemoteCharacteristic* f2 = s->getCharacteristic("FFF2");
      if (!f2) f2 = s->getCharacteristic("fff2");

      // Проверенный профиль: FFF1 = уведомления, FFF2 = запись.
      if (!useChars(f2, f1)) {
        // У части клонов направление обратное: FFF1 = запись, FFF2 = уведомления.
        if (!useChars(f1, f2)) {
          // Одна характеристика на оба направления.
          if (!useChars(f1, f1)) useChars(f2, f2);
        }
      }
    }
  }

  if (!chrWrite || !chrNotify) {
    NimBLERemoteService* ffe = c->getService("FFE0");
    if (!ffe) ffe = c->getService("ffe0");
    if (ffe) {
      NimBLERemoteCharacteristic* e1 = ffe->getCharacteristic("FFE1");
      if (!e1) e1 = ffe->getCharacteristic("ffe1");
      NimBLERemoteCharacteristic* e2 = ffe->getCharacteristic("FFE2");
      if (!e2) e2 = ffe->getCharacteristic("ffe2");
      if (!useChars(e1, e1) && !useChars(e2, e2)) {
        if (!useChars(e1, e2)) useChars(e2, e1);
      }
    }
  }

  if (!chrWrite || !chrNotify) {
    // Nordic UART: в RX-характеристику пишем, TX-характеристика уведомляет.
    NimBLERemoteService* nus = c->getService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
    if (nus) {
      NimBLERemoteCharacteristic* w = nus->getCharacteristic("6E400002-B5A3-F393-E0A9-E50E24DCCA9E");
      NimBLERemoteCharacteristic* n = nus->getCharacteristic("6E400003-B5A3-F393-E0A9-E50E24DCCA9E");
      useChars(w, n);
    }
  }

  if (!chrWrite || !chrNotify) {
    // Крайняя мера: выбираем лучшую пару среди всех подходящих характеристик.
    int best = -1;
    for (const auto& a : cands) {
      if (!a.write) continue;
      for (const auto& b : cands) {
        if (!b.notify) continue;
        int sc = uartScore(a.uuid, true) + uartScore(b.uuid, false);
        if (a.svc == b.svc) sc += 20;
        if (a.ch == b.ch) sc += 5;
        if (sc > best) {
          best = sc;
          chrWrite = a.ch;
          chrNotify = b.ch;
        }
      }
    }
  }

  bool subscribed = false;
  if (chrNotify) subscribed = chrNotify->subscribe(chrNotify->canNotify(), notifyCB);
  SD_LOG("[ELM] write=%s notify=%s\n", chrWrite ? chrWrite->getUUID().toString().c_str() : "-",
                 chrNotify ? chrNotify->getUUID().toString().c_str() : "-");
  storage_log("CHARS write=%s notify=%s sub=%d", chrWrite ? charUuid(chrWrite).c_str() : "-",
              chrNotify ? charUuid(chrNotify).c_str() : "-", subscribed ? 1 : 0);
  // Без канала уведомлений адаптер не вернёт ни одного ответа на AT-команду,
  // поэтому такой «половинчатый» профиль не считаем пригодным.
  return chrWrite != nullptr && chrNotify != nullptr && subscribed;
}

// Неблокирующий запрос AT/OBD: очищаем RX-буфер, пишем "CMD\r", запускаем таймаут.
// Одновременно может быть только одна команда (cmdState == CMD_IDLE).
bool sendCmdAsync(const char* cmd, uint32_t timeoutMs = CMD_TIMEOUT_MS) {
  if (!cmd || !*cmd) return false;
  if (!client || !client->isConnected() || !chrWrite || cmdState != CMD_IDLE) return false;
  resetRxRing();  // байты прошлого запроса не должны попасть в новый ответ
  rxBuf.clear();  // setLen(0): ёмкость сохраняется, realloc не нужен
  // Всё, что вмещает кольцо, должно влезть в rxBuf без realloc. Повторный
  // reserve() ничего не аллоцирует: ёмкость уже есть после первой команды.
  rxBuf.reserve(RX_RING_SIZE - 1);
  // Команда уходит на каждом ответе адаптера; String(cmd + "\r") здесь
  // аллоцировал бы небольшой блок в куче несколько раз в секунду.
  char out[32];
  const size_t outLen = strlen(cmd);
  if (outLen + 1 > sizeof(out)) return false;
  memcpy(out, cmd, outLen);
  out[outLen] = '\r';
  // WRITE_REQ можно запрашивать только у характеристики с флагом WRITE.
  // У клонов с FFF1 = WRITE_NO_RSP старый код (!canWrite()) запрашивал
  // неподдерживаемый WRITE_REQ и все AT-команды падали.
  bool response = chrWrite->canWrite();
  bool ok = chrWrite->writeValue((uint8_t*)out, outLen + 1, response);
  if (!ok) return false;
  cmdPending = cmd;
  cmdSentAt = millis();
  cmdTimeout = timeoutMs;
  cmdState = CMD_WAIT;
  return true;
}

// Ответ готов, когда пришло приглашение ELM '>' или истёк срок ожидания.
// false означает «вызови позже», а не ошибку. Вызывается только из elmTask.
bool readCmdResult(String& resp) {
  if (cmdState != CMD_WAIT) return false;
  drainRxRing(rxBuf);
  if (rxBuf.indexOf('>') < 0 && (uint32_t)(millis() - cmdSentAt) <= cmdTimeout)
    return false;
  resp = rxBuf;
  rxBuf.clear();  // setLen(0): ёмкость остаётся, следующий ответ допишется без realloc
  resp.replace('\r', '\n');
  cmdState = CMD_IDLE;
  return true;
}

int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// Байт из двух hex-символов по индексу. Работает и с String, и с обычным
// буфером разбора, не создавая временных строк.
int hexByteAt(const char* s, size_t len, int idx) {
  if (!s || idx < 0 || (size_t)idx + 1 >= len) return -1;
  const int hi = hexNibble(s[idx]);
  const int lo = hexNibble(s[idx + 1]);
  return (hi < 0 || lo < 0) ? -1 : ((hi << 4) | lo);
}

int hexByte(const String& s, int idx) {
  if (idx + 1 >= (int)s.length()) return -1;
  return hexByteAt(s.c_str(), s.length(), idx);
}

// В ответе OBD могут быть пробелы, CRLF и эхо команды. Оставляем только hex-цифры;
// для одного запроса с несколькими PID строку уплотняем один раз и ищем в ней
// каждый pattern (0x40 | service, pid) по отдельности.
void compactHex(const String& resp, String& compact) {
  compact = "";
  compact.reserve(resp.length());
  for (size_t i = 0; i < resp.length(); i++) {
    char c = resp[i];
    if ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))
      compact += (char)toupper(c);
  }
}

bool findPid(const String& compact, uint8_t service, uint8_t pid, int* bytes, size_t& count) {
  count = 0;
  char pat[6];  // 4 hex-цифры + '\0'; 6 убирает предупреждение format-truncation
  snprintf(pat, sizeof(pat), "%02X%02X", service + 0x40, pid);
  int pos = compact.indexOf(pat);
  if (pos < 0) return false;
  pos += 4;
  while (pos + 1 < (int)compact.length() && count < 8) {
    int b = hexByte(compact, pos);
    if (b < 0) break;
    bytes[count++] = b;
    pos += 2;
  }
  return count != 0;
}

bool parsePid(const String& resp, uint8_t service, uint8_t pid, int* bytes, size_t& count) {
  compactHex(resp, hexCompact);
  return findPid(hexCompact, service, pid, bytes, count);
}

// Разбор ответа с двумя быстрыми PID. В пакетном ответе нет разделителей, поэтому
// идём последовательно: после заголовка 41 <PID> пропускаем известное число байт
// этого PID. Иначе байты оборотов, случайно равные 41 0D (~4187 об/мин),
// принимались бы за заголовок скорости.
struct FastPids {
  bool hasRpm = false;
  bool hasSpeed = false;
  int rpmRaw = 0;
  int speed = 0;
};

FastPids parseFastPids(const String& resp) {
  compactHex(resp, hexCompact);
  FastPids out;
  int pos = 0;
  while (pos + 3 < (int)hexCompact.length()) {
    const int h = hexCompact.indexOf("41", pos);
    if (h < 0) break;
    const int pid = hexByte(hexCompact, h + 2);
    int nbytes = 0;
    if (pid == 0x0C) nbytes = 2;
    else if (pid == 0x0D) nbytes = 1;
    if (nbytes == 0 || h + 4 + 2 * nbytes > (int)hexCompact.length()) {
      pos = h + 2;  // не наш PID (например, часть CAN-адреса) — ищем дальше
      continue;
    }
    const int b0 = hexByte(hexCompact, h + 4);
    if (pid == 0x0C) {
      const int b1 = hexByte(hexCompact, h + 6);
      if (b0 >= 0 && b1 >= 0) {
        out.rpmRaw = b0 * 256 + b1;
        out.hasRpm = true;
      }
    } else if (b0 >= 0) {
      out.speed = b0;
      out.hasSpeed = true;
    }
    pos = h + 4 + 2 * nbytes;
  }
  return out;
}

// Конечный автомат инициализации. Избегает блокирующего ожидания после GATT-подключения:
// за такт отправляется следующая команда или забирается предыдущий ответ.
enum InitPhase { INIT_AT, INIT_PROTO, INIT_PID };
InitPhase initPhase = INIT_AT;
int initIdx = 0;

// ATZ — сброс; отключаем эхо, переводы строк, пробелы и заголовки.
const char* initCmds[] = {"ATZ", "ATE0", "ATL0", "ATS0", "ATH0"};
constexpr int INIT_N = sizeof(initCmds) / sizeof(initCmds[0]);

// По данным телефонного приложения мотоцикл работает по ISO 14230-4 KWP.
// ATSP0 (авто) у дешёвых клонов ELM327 может искать протокол дольше, чем
// ждёт прошивка, поэтому сначала пробуем явные KWP-варианты, затем авто.
const char* protoCmds[] = {"ATSP5", "ATSP4", "ATSP0"};  // fast init / slow init / auto
constexpr uint32_t protoPidTimeout[] = {6000, 6000, 8000};
constexpr int PROTO_N = 3;
uint8_t protoIdx = 0;

// Человекочитаемое название протокола для экрана подключённого ELM.
const char* protoLabel(int idx) {
  if (idx == 0) return "KWP fast (ATSP5)";
  if (idx == 1) return "KWP slow (ATSP4)";
  return "Auto (ATSP0)";
}

void startInit() {
  initState = INIT_SEND;
  initPhase = INIT_AT;
  initIdx = 0;
  protoIdx = 0;
  pollLogBudget = 0;
  pollGap = POLL_GAP_MS;
  pollGoodStreak = 0;
  lastSlowPoll = millis();
  slowVoltageNext = false;
  clearDtc();
  lastDtcPoll = millis();
  requestDtcSoon = diagMode;  // если диагностика уже открыта — опросим сразу
  // Если адаптер уже «провалил» 010C0D, не повторяем зондирование при каждой
  // загрузке: оно стоит несколько секунд адаптивной паузы после старта.
  useMultiPid = !storage_get_no_multi_elm().equalsIgnoreCase(pendingAddr);
  multiFails = 0;
  cmdState = CMD_IDLE;
  setStatus(ElmStatus::Initializing);
  storage_log("INIT start addr=%s", pendingAddr.c_str());
  if (!useMultiPid) storage_log("PROFILE legacy (saved) addr=%s", pendingAddr.c_str());
}

// Поиск ASCII-подстроки без создания копии String: ответы разбираются в elmTask
// постоянно, а toUpperCase()/substring() в горячем пути давали alloc/free.
bool containsIgnoreCase(const String& haystack, const char* needle) {
  const size_t n = haystack.length();
  const size_t m = needle ? strlen(needle) : 0;
  if (m == 0) return true;
  if (m > n) return false;
  for (size_t i = 0; i + m <= n; ++i) {
    size_t j = 0;
    while (j < m) {
      char a = haystack[i + j];
      char b = needle[j];
      if (a >= 'a' && a <= 'z') a = (char)(a - 'a' + 'A');
      if (b >= 'a' && b <= 'z') b = (char)(b - 'a' + 'A');
      if (a != b) break;
      ++j;
    }
    if (j == m) return true;
  }
  return false;
}

bool respHasError(const String& s) {
  return containsIgnoreCase(s, "ERROR") || containsIgnoreCase(s, "STOPPED") ||
         containsIgnoreCase(s, "NO DATA");
}

// 0100 считается удачным только если пришел ответ сервиса 41 — иначе ELM
// не нашёл ECU на выбранном протоколе, и нужно попробовать следующий.
// Подстроку «41» в сыром ответе искать нельзя: на мёртвом протоколе в текст
// попадают CAN-адреса вида 1DA1A041 и другой hex-мусор. Разбираем ответ на
// токены (пробелы и переводы строк, `readCmdResult()` уже заменил CR на LF) и
// требуем, чтобы токен именно начинался с «41»; префикс multi-frame «N:» снимаем.
bool respHasPid(const String& s) {
  if (respHasError(s)) return false;
  const int n = s.length();
  int i = 0;
  while (i < n) {
    while (i < n && (s[i] == ' ' || s[i] == '\n' || s[i] == '\t' || s[i] == '\r')) ++i;
    int j = i;
    while (j < n && s[j] != ' ' && s[j] != '\n' && s[j] != '\t' && s[j] != '\r') ++j;
    if (j > i) {
      int tokenStart = i;
      for (int k = i; k < j; ++k) {
        if (s[k] == ':') tokenStart = k + 1;
      }
      if (j - tokenStart >= 2 && s[tokenStart] == '4' && s[tokenStart + 1] == '1') {
        return true;
      }
    }
    i = j + 1;
  }
  return false;
}

// Продвинуть автомат AT-инициализации на один шаг. Ошибка на любом протоколе
// не обрывает поиск сразу: перебираются ATSP5 -> ATSP4 -> ATSP0.
void handleInit() {
  if (initState != INIT_SEND && initState != INIT_WAIT) return;

  if (initState == INIT_SEND) {
    const char* cmd = nullptr;
    uint32_t tmo = CMD_TIMEOUT_MS;
    switch (initPhase) {
      case INIT_AT:
        cmd = initCmds[initIdx];
        tmo = (initIdx == 0) ? 2500 : 1200;  // ATZ отвечает дольше
        break;
      case INIT_PROTO:
        cmd = protoCmds[protoIdx];
        tmo = 1500;
        break;
      case INIT_PID:
        cmd = "0100";
        tmo = protoPidTimeout[protoIdx];
        break;
    }
    if (sendCmdAsync(cmd, tmo)) initState = INIT_WAIT;
    else initState = INIT_FAIL;
    return;
  }

  if (!readCmdResult(cmdResp)) return;
  const char* sent = initPhase == INIT_AT ? initCmds[initIdx]
                     : initPhase == INIT_PROTO ? protoCmds[protoIdx]
                                              : "0100";
  (void)sent;  // при выключенных логах аргумент SD_LOG не используется
  SD_LOG("[ELM] %s -> %s\n", sent, cmdResp.c_str());
  storage_log("AT %s -> %s", sent, cmdResp.c_str());

  if (initPhase == INIT_AT) {
    if (respHasError(cmdResp)) {
      initState = INIT_FAIL;
      return;
    }
    if (++initIdx >= INIT_N) initPhase = INIT_PROTO;
    initState = INIT_SEND;
    return;
  }

  if (initPhase == INIT_PROTO) {
    if (respHasError(cmdResp)) {
      storage_log("PROTO %s rejected", protoCmds[protoIdx]);
      if (++protoIdx >= PROTO_N) {
        initState = INIT_FAIL;
        return;
      }
    } else {
      initPhase = INIT_PID;
    }
    initState = INIT_SEND;
    return;
  }

  if (respHasPid(cmdResp)) {
    initState = INIT_DONE;
    connected = true;
    targetFailCount = 0;
    directConnectNext = true;  // следующая потеря связи: сразу к этому MAC
    pollLogBudget = 8;
    // Первый после инициализации запрос — быстрый 010C0D; медленные подождут 1 с.
    lastSlowPoll = millis();
    pollGap = POLL_GAP_MS;
    pollGoodStreak = 0;
    // Сохраняем только подтверждённый адаптер и тип его адреса — он нужен
    // для прямого reconnect без сканирования после перезагрузки.
    storage_save_last_elm(pendingAddr);
    storage_save_last_elm_type(pendingAddrType);
    // Данные для экрана active-соединения: протокол выбран после 0100, имя и
    // адрес уже запомнены на этапе подключения.
    String nameToSave;
    portENTER_CRITICAL(&foundMux);
    if (!linked.address[0]) {
      snprintf(linked.address, sizeof(linked.address), "%s", pendingAddr.c_str());
    }
    snprintf(linked.proto, sizeof(linked.proto), "%s", protoLabel(protoIdx));
    if (!linked.name[0]) snprintf(linked.name, sizeof(linked.name), "<unknown>");
    linked.sinceMs = millis();
    nameToSave = linked.name;
    portEXIT_CRITICAL(&foundMux);
    if (nameToSave.length() && nameToSave != "<unknown>") storage_save_last_elm_name(nameToSave);
    setStatus(ElmStatus::Connected);
    dash.connected = true;
    pushData(dash);
    SD_LOG("[ELM] init done, proto %s\n", protoCmds[protoIdx]);
    storage_log("INIT done proto=%s addr=%s", protoCmds[protoIdx], pendingAddr.c_str());
    return;
  }

  storage_log("PROTO %s no PID in 0100 -> next", protoCmds[protoIdx]);
  if (++protoIdx >= PROTO_N) {
    initState = INIT_FAIL;
    return;
  }
  initPhase = INIT_PROTO;
  initState = INIT_SEND;
}

void finishConnect() {
  if (!client) return;
  if (!pickChars(client)) {
    SD_LOGln("[ELM] no usable chars");
    storage_log("CHARS fail: no write/notify pair");
    // Отключение обрабатываем здесь, чтобы onDisconnect не считал его второй
    // неудачей и не планировал повтор поверх нашего.
    intentionalDisconnect = true;
    client->disconnect();
    connecting = false;
    setStatus(ElmStatus::Idle);
    noteTargetFailure();
    scheduleRetry(false, false);
    return;
  }
  connecting = false;
  // Адрес сохраняется только после подтверждённого 0100 (см. handleInit).
  startInit();
}

// Общий путь асинхронного подключения: и по найденному advertisement, и напрямую
// к сохранённому MAC. connect(..., true) включает exchangeMTU и не блокирует UI.
bool startConnect(const NimBLEAddress& addr, const String& addrText, uint8_t type, const char* how) {
  // Пока попытка в пути, второй connect() на том же клиенте NimBLE отвергнет
  // запрос (m_connStatus != DISCONNECTED), а эта ветка сбросила бы connecting и
  // запланировала повтор. Поднявшееся соединение осталось бы без GATT discovery.
  // Новую цель просто откладываем: needScanRestart вернёт нас в скан позже.
  if (connecting) {
    needScanRestart = true;
    return false;
  }
  connecting = true;
  intentionalDisconnect = false;
  setStatus(ElmStatus::Connecting);
  initState = INIT_IDLE;
  cmdState = CMD_IDLE;
  needScanRestart = false;  // не держим старый запрос скана параллельно с connect
  fastPairHasRpm = false;

  pendingAddr = addrText;
  pendingAddrType = type;
  storage_log("CONNECT %s addr=%s type=%d", how, pendingAddr.c_str(), (int)type);

  client = NimBLEDevice::getClientByPeerAddress(addr);
  if (!client) client = NimBLEDevice::getDisconnectedClient();
  if (!client) {
    if (NimBLEDevice::getCreatedClientCount() >= NIMBLE_MAX_CONNECTIONS) {
      connecting = false;
      setStatus(ElmStatus::Idle);
      storage_log("CONNECT no free client");
      scheduleRetry(false, false);
      return false;
    }
    client = NimBLEDevice::createClient();
    client->setClientCallbacks(&clientCB, false);
    // 24..40 = 30..50 мс, supervision timeout 200 = 2 с: надёжнее для клонов,
    // чем прежние 15 мс / 510 мс.
    client->setConnectionParams(24, 40, 0, 200);
    // Внимание: аргумент — МИЛЛИСЕКУНДЫ. Прежнее значение 3 означало 3 мс,
    // из-за чего попытка подключения обрывалась почти сразу.
    client->setConnectTimeout(5000);
  }

  if (!client->isConnected()) {
    // Асинхронное подключение возвращается сразу; блокирующее connect() могло
    // остановить главный цикл на секунды и заморозить UI.
    if (!client->connect(addr, true, true, true)) {
      SD_LOGln("[ELM] connect failed");
      storage_log("CONNECT rejected by NimBLE addr=%s", pendingAddr.c_str());
      connecting = false;
      setStatus(ElmStatus::Idle);
      noteTargetFailure();
      scheduleRetry(false, false);
      return false;
    }
    connectStartedAt = millis();
    return true;  // завершение обрабатывается в elm_loop()
  }

  finishConnect();
  return true;
}

bool connectToAdv() {
  PendingAdv chosen;
  portENTER_CRITICAL(&pendingAdvMux);
  chosen = pendingAdv;
  pendingAdv.valid = false;
  portEXIT_CRITICAL(&pendingAdvMux);
  if (!chosen.valid || !chosen.address[0]) return false;
  storage_log("MATCH addr=%s name=%s rssi=%d target=%s", chosen.address, chosen.name,
              (int)chosen.rssi, chosen.byTarget ? "saved" : "any");
  NimBLEAddress addr(chosen.address, chosen.type);
  rememberLink(String(chosen.address), chosen.type, true, String(chosen.name), chosen.rssi);
  return startConnect(addr, String(chosen.address), chosen.type, "adv");
}

// Прямое подключение без сканирования: адрес и тип адреса сохранены после
// предыдущего успешного 0100. Если тип неизвестен (старая запись), пробуем
// public; неудача всё равно приведёт к сканированию, где тип станет известен.
bool connectToSavedAddr() {
  char addrText[24];
  getTarget(addrText, sizeof(addrText));
  if (!addrText[0]) return false;
  NimBLEAddress addr(addrText, targetType);
  // Advertisement в этой сессии не было — имя берём из NVS, RSSI неизвестен.
  rememberLink(String(addrText), targetType, targetTypeKnown, storage_get_last_elm_name(), -127);
  return startConnect(addr, String(addrText), targetType, "direct");
}

// ATRV возвращает что-то вроде "12.6V\r>". Берём первое десятичное число и
// отбрасываем неправдоподобные значения (глубокий разряд / всплески зарядки).
bool parseVoltage(const String& resp, float& volt) {
  // Разбираем исходную строку без копий и replace(): ATRV вызывается регулярно,
  // а каждый String в этом пути — это alloc/free в куче.
  char buf[24] = {0};
  int j = 0;
  for (size_t i = 0; i < resp.length() && j < 23; i++) {
    const char c = resp[i];
    if ((c >= '0' && c <= '9') || c == '.') buf[j++] = c;
    else if (c == 'V' || c == 'v' || c == ' ') continue;  // как старый replace("V"/" ")
    else if (j > 0 && buf[j - 1] != '.') break;
  }
  const float v = atof(buf);
  if (v <= 5.0f || v >= 20.0f) return false;
  volt = v;
  return true;
}

// Разбор ответа Mode 03. В ISO 14230 (KWP, наши ATSP5/ATSP4) после 43 сразу
// идут пары байт кодов — байта-счётчика нет (он появляется только в CAN).
// Якортимся на начало строки ответа, а не на indexOf("43"): 0x43 может быть
// младшим байтом кода (P0143 = 01 43). Паддинг 00 00 / FF FF пропускаем.
ElmDtcState parseDtcReply(const String& resp, ElmDtcInfo& out) {
  out = ElmDtcInfo();
  out.updatedAtMs = millis();

  if (containsIgnoreCase(resp, "NO DATA")) {
    out.state = ElmDtcState::NoData;
    return out.state;
  }
  if (resp.indexOf('?') >= 0 || containsIgnoreCase(resp, "BUFFER FULL") ||
      containsIgnoreCase(resp, "UNABLE TO CONNECT") || respHasError(resp)) {
    out.state = ElmDtcState::Error;
    return out.state;
  }

  // Строку режем по '\n'/'\r'/'>' прямо в исходном буфере, а compact собираем
  // в фиксированный массив. String/substring/remove здесь давали несколько
  // alloc/free на каждый ответ Mode 03 (раз в 5 с на экране диагностики).
  const char* text = resp.c_str();
  const size_t n = resp.length();
  char compact[RX_RING_SIZE + 1];
  bool sawReply = false;
  size_t start = 0;
  while (start <= n) {
    size_t end = start;
    while (end < n && text[end] != '\n' && text[end] != '\r' && text[end] != '>') ++end;
    size_t lineStart = start;
    size_t lineEnd = end;
    start = end + 1;

    while (lineStart < lineEnd && isspace((unsigned char)text[lineStart])) ++lineStart;
    while (lineEnd > lineStart && isspace((unsigned char)text[lineEnd - 1])) --lineEnd;
    if (lineEnd - lineStart == 2 && text[lineStart] == '0' && text[lineStart + 1] == '3')
      continue;  // эхо команды при включённом ATE

    // CAN multi-frame иногда приходит как "0: 43 ..."; у KWP его нет, но
    // такая нормализация строки не мешает.
    size_t colon = lineStart;
    while (colon < lineEnd && text[colon] != ':') ++colon;
    if (colon > lineStart && colon - lineStart < 4) {
      lineStart = colon + 1;
      while (lineStart < lineEnd && isspace((unsigned char)text[lineStart])) ++lineStart;
    }

    bool hexOnly = lineEnd - lineStart >= 2;
    for (size_t i = lineStart; i < lineEnd && hexOnly; ++i) {
      const char c = text[i];
      hexOnly = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') ||
                (c >= 'a' && c <= 'f') || c == ' ';
    }
    if (!hexOnly) continue;

    size_t clen = 0;
    for (size_t i = lineStart; i < lineEnd; ++i) {
      const char c = text[i];
      if ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))
        compact[clen++] = (char)toupper((unsigned char)c);
    }
    compact[clen] = '\0';

    // Эхо, склеенное с ответом при ATL0: "0343 01 33 ...".
    if (clen >= 6 && compact[0] == '0' && compact[1] == '3' &&
        compact[2] == '4' && compact[3] == '3') {
      memmove(compact, compact + 2, clen - 2);
      clen -= 2;
      compact[clen] = '\0';
    }
    if (clen >= 4 && memcmp(compact, "7F03", 4) == 0) {  // 7F 03 11 / 7F 03 12
      out.state = ElmDtcState::Error;
      return out.state;
    }
    if (clen < 4 || compact[0] != '4' || compact[1] != '3') continue;

    sawReply = true;
    // Шаг 4 hex-символа = 2 байта одного DTC. Не ищем "43" внутри строки.
    for (int pos = 2; pos + 3 < (int)clen && out.count < MAX_DTC; pos += 4) {
      const int hi = hexByteAt(compact, clen, pos);
      const int lo = hexByteAt(compact, clen, pos + 2);
      if (hi < 0 || lo < 0) break;
      const uint16_t code = (uint16_t)((hi << 8) | lo);
      if (code == 0x0000 || code == 0xFFFF) continue;  // паддинг
      out.codes[out.count++] = code;
    }
  }

  if (out.count) out.state = ElmDtcState::Ok;
  else if (sawReply) out.state = ElmDtcState::Ok;  // ответ 43 без кодов
  else out.state = ElmDtcState::Error;             // таймаут или мусор
  return out.state;
}

// Профили опроса зависят от рабочего экрана:
//   Dash — быстрые PID (обороты и скорость) как можно чаще; температура и
//          напряжение чередуются раз в SLOW_POLL_MS (каждый раз в 2 с).
//   Drag — только обороты и скорость, медленные PID не запрашиваются вовсе;
//   Diag — обычный опрос Dash плюс редкий Mode 03, только пока экран открыт.
// Разбор быстрых ответов общий для всех профилей: так откат 010C0D ->
// 010C/010D (этот адаптер отвечает 7F 01 12) работает и во время замера.

// Разобрать ответ на быстрый запрос. Возвращает true, когда сэмпл пора отдать
// в UI: при 010C0D сразу, при раздельных PID — после ответа 010D (в нём оба
// значения уже свежие).
bool handleFastReply(const String& resp, bool fresh) {
  if (useMultiPid) {
    const FastPids p = parseFastPids(resp);
    // Публикуем сэмпл только когда пришли оба PID. Иначе в Drag попадёт
    // прошлый dash с новым t_ms, что испортит интерполяцию старта/финиша.
    const bool valid = p.hasRpm && p.hasSpeed;
    notePollResult(fresh && valid);
    // Откат на раздельные PID — только когда пауза уже максимальна: иначе
    // missing 410C может быть просто признаком слишком короткой паузы.
    // Условия достаточно, если адаптер вообще что-то ответил: клоны, которые
    // отдают «7F 01 12» или «SEARCHING…BUS INIT…?» без приглашения '>', иначе
    // никогда не набрали бы MULTI_FAIL_LIMIT и в гонке остался бы неверный запрос.
    const bool answered = resp.length() > 0;
    if (answered && !p.hasRpm && pollGap >= POLL_GAP_MAX_MS) {
      if (++multiFails >= MULTI_FAIL_LIMIT) {
        useMultiPid = false;
        cmdPidStep = 0;
        // Сразу после отката приоритет у быстрых PID: медленные отложим.
        lastSlowPoll = millis();
        slowVoltageNext = false;
        storage_save_no_multi_elm(pendingAddr);
        storage_log("POLL multi-PID unsupported -> legacy 010C/010D/0105/ATRV");
      }
    } else if (p.hasRpm) {
      multiFails = 0;
    }
    if (p.hasRpm) dash.rpm = p.rpmRaw / 4;
    if (p.hasSpeed) dash.speed_kmh = p.speed;
    return valid;
  }

  int bytes[8];
  size_t nbytes = 0;
  if (cmdPending == "010C") {
    fastPairHasRpm = parsePid(resp, 0x01, 0x0C, bytes, nbytes) && nbytes >= 2;
    if (fastPairHasRpm) dash.rpm = (bytes[0] * 256 + bytes[1]) / 4;
    return false;  // ждём скорость; пара считается после ответа 010D
  }
  if (cmdPending == "010D") {
    bool hasSpeed = false;
    if (parsePid(resp, 0x01, 0x0D, bytes, nbytes) && nbytes >= 1) {
      dash.speed_kmh = bytes[0];
      hasSpeed = true;
    }
    // Пару считаем сэмплом только когда пришли оба PID. Иначе в Drag ушёл бы
    // свежий t_ms со старыми оборотами (или наоборот) и интерполяция
    // старта/финиша испортилась бы — как и в multi-PID ветке выше.
    const bool valid = fastPairHasRpm && hasSpeed;
    notePollResult(fresh && valid);
    fastPairHasRpm = false;
    return valid;
  }
  return false;  // useMultiPid мог переключиться посреди запроса
}

// Следующий быстрый запрос: одна команда на оба PID или две раздельные.
const char* nextFastCmd() {
  if (useMultiPid) return "010C0D";
  const char* cmd = (cmdPidStep % 2 == 0) ? "010C" : "010D";
  cmdPidStep++;
  return cmd;
}

void handlePoll() {
  if (!connected || initState != INIT_DONE) return;
  static const char* legacyCmds[] = {"010C", "010D", "0105", "ATRV"};
  uint32_t now = millis();

  if (cmdState == CMD_WAIT) {
    if (!readCmdResult(cmdResp)) return;
    const bool fresh = cmdResp.indexOf('>') >= 0;
    if (pollLogBudget > 0) {
      storage_log("POLL %s -> %s", cmdPending.c_str(), cmdResp.c_str());
      pollLogBudget--;
    }
    dash.connected = true;

    // DTC — не сэмпл для дашборда: не зовём pushData() и не крутим pollGap,
    // иначе NO DATA разогнал бы адаптивную паузу и испортил бы замер.
    if (cmdPending == "03") {
      ElmDtcInfo snap;
      const ElmDtcState st = parseDtcReply(cmdResp, snap);
      portENTER_CRITICAL(&foundMux);
      dtc = snap;
      dtc.state = st;
      dtc.updatedAtMs = now;
      portEXIT_CRITICAL(&foundMux);
      storage_log("DTC state=%d n=%u", (int)st, (unsigned)snap.count);
      lastPoll = now;
      return;
    }

    const bool fast = cmdPending == "010C0D" || cmdPending == "010C" || cmdPending == "010D";
    bool push = false;
    if (fast) {
      push = handleFastReply(cmdResp, fresh);
    } else {
      // Медленные PID есть только на основном экране.
      int bytes[8];
      size_t nbytes = 0;
      if (cmdPending == "0105") {
        if (parsePid(cmdResp, 0x01, 0x05, bytes, nbytes) && nbytes >= 1)
          dash.coolant_c = bytes[0] - 40;
      } else if (cmdPending == "ATRV") {
        float v;
        if (parseVoltage(cmdResp, v)) dash.volt = v;
      }
      // Для медленных запросов проверяем только таймаут: NO DATA у 0105 нормальна.
      notePollResult(fresh);
      push = true;
    }
    // При таймауте '>' нет — это не свежий ответ, середину интервала не используем.
    if (push) pushData(dash, fresh);
    // Реальный отклик оборотов/скорости: время запрос->ответ и интервал между
    // сэмплами. PERF меряет только CPU, а здесь видно задержку самого OBD.
    if (push && fresh && fast && cmdSentAt != 0) {
      const uint32_t rtt = now - cmdSentAt;
      statCount++;
      statRttSum += rtt;
      if (rtt > statRttMax) statRttMax = rtt;
      if (statLastSampleAt != 0) {
        const uint32_t dt = now - statLastSampleAt;
        statSampleSum += dt;
        if (dt > statSampleMax) statSampleMax = dt;
      }
      statLastSampleAt = now;
    }
    lastPoll = now;
    return;
  }

  if (now - lastPoll < pollGap) return;
  const char* cmd;
  uint32_t cmdTimeout = 900;
  // DTC занимает уже существующий медленный слот: число команд в секунду не
  // растёт, температура/напряжение получают одно обновление позже.
  const bool slowDue = !raceMode && (now - lastSlowPoll >= SLOW_POLL_MS);
  if (diagMode && slowDue && (requestDtcSoon || now - lastDtcPoll >= DTC_POLL_MS)) {
    cmd = "03";
    cmdTimeout = DTC_TIMEOUT_MS;
    lastDtcPoll = now;
    lastSlowPoll = now;
    requestDtcSoon = false;
  } else if (raceMode) {
    // Экран замера: только обороты и скорость.
    cmd = nextFastCmd();
  } else if (useMultiPid) {
    // Медленные параметры не вытесняют быстрые: между ними хотя бы секунда.
    // Температура и напряжение чередуются, поэтому каждый приходит раз в 2 с.
    if (now - lastSlowPoll >= SLOW_POLL_MS) {
      cmd = slowVoltageNext ? "ATRV" : "0105";
      slowVoltageNext = !slowVoltageNext;
      lastSlowPoll = now;
    } else {
      cmd = "010C0D";
    }
  } else {
    // Адаптер без multi-PID: обороты/скорость каждый цикл, температуру и
    // напряжение — по очереди раз в SLOW_POLL_MS, как и в multi-PID-профиле.
    if (now - lastSlowPoll >= SLOW_POLL_MS) {
      cmd = legacyCmds[2 + (slowVoltageNext ? 1 : 0)];  // 0105 / ATRV
      slowVoltageNext = !slowVoltageNext;
      lastSlowPoll = now;
    } else {
      cmd = legacyCmds[cmdPidStep % 2];  // 010C / 010D
      cmdPidStep++;
    }
  }
  if (!sendCmdAsync(cmd, cmdTimeout)) lastPoll = now;  // чтобы не было частого повтора
}

}  // namespace

void elmTask(void*);

void elm_init() {
  // Имя NimBLE видят другие телефоны; низкая мощность передатчика экономит ток
  // и уменьшает помехи другим приборам рядом.
  NimBLEDevice::init("SmartDash");
  NimBLEDevice::setPower(9);
  setStatus(ElmStatus::Idle);
  clearFound();
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCB, false);  // false = дубликаты не нужны (фильтр включён)
  scan->setActiveScan(true);
  scan->setInterval(45);
  scan->setWindow(15);

  // Вся работа с BLE вынесена с ядра UI: вызовы сканирования/подключения могут
  // блокироваться на сотни миллисекунд и раньше замораживали тач и анимацию.
  xTaskCreatePinnedToCore(elmTask, "elm", 6144, nullptr, 1, nullptr, 0);
}

// Публичный запрос: только флаги и копия цели. Все радио-вызовы и сброс
// разделяемого состояния делает elm_loop() на своей задаче.
void elm_start_scan() {
  char logged[24];
  getTarget(logged, sizeof(logged));
  clearTarget();
  storage_log("SCAN start target=%s", logged[0] ? logged : "any");
  targetFailCount = 0;
  setStatus(ElmStatus::Scanning);
  requestDisconnect = true;
  requestScanStart = true;
  requestDirectConnect = false;
  directConnectNext = false;
  needScanRestart = false;
  SD_LOGln("[ELM] scan start");
}

// Стартовый путь: сначала подключаемся к сохранённому MAC напрямую, без 4-секундного
// сканирования. При неудаче рабочая задача сама перейдёт к сканированию.
void elm_connect_saved(const String& addr) {
  const int type = storage_get_last_elm_type();
  setTarget(addr);
  targetTypeKnown = type >= 0;
  targetType = targetTypeKnown ? (uint8_t)type : BLE_ADDR_PUBLIC;
  targetFailCount = 0;
  setStatus(ElmStatus::Connecting);
  requestDisconnect = true;
  requestScanStart = false;
  requestDirectConnect = true;
  directConnectNext = true;
  needScanRestart = false;
  SD_LOG("[ELM] direct connect to %s\n", addr.c_str());
  storage_log("AUTO direct addr=%s type=%d known=%d", addr.c_str(), (int)targetType,
              targetTypeKnown ? 1 : 0);
}

// Пользовательский путь: тап по строке на экране ELM перезапускает поиск с этим
// MAC в качестве цели. В NVS адрес попадёт только после успешной инициализации.
void elm_connect(const String& addr) {
  setTarget(addr);
  targetFailCount = 0;
  setStatus(ElmStatus::Scanning);
  requestDisconnect = true;
  requestScanStart = true;
  requestDirectConnect = false;
  directConnectNext = false;
  needScanRestart = false;
  SD_LOG("[ELM] connect to %s\n", addr.c_str());
  storage_log("TAP target=%s", addr.c_str());
}

// Применить смену профиля только тогда, когда адаптер не занят предыдущим
// запросом. Иначе первый CMD уходит на фоне ещё не дочитанного ответа, клон
// отвечает мусором и адаптивная пауза зря разгоняется до 120 мс.
void applyProfile() {
  const bool wasPolling = connected && initState == INIT_DONE;
  const bool prevDiag = diagMode;
  raceMode = profileRace;
  diagMode = profileDiag;
  // Race важнее: замер не должен ждать ответа Mode 03.
  if (raceMode && diagMode) diagMode = false;
  profileSwitch = false;

  if (diagMode != prevDiag) {
    requestDtcSoon = diagMode;
    if (diagMode) {
      lastSlowPoll = 0;  // первый DTC уходит на ближайшем такте
    } else {
      clearDtc();       // старые коды не показываем после ухода с экрана
      lastDtcPoll = 0;
    }
  }

  if (wasPolling) {
    resetRxRing();
    rxBuf.clear();  // reserve делает sendCmdAsync перед первой командой нового профиля
    cmdState = CMD_IDLE;
    cmdPidStep = 0;
    fastPairHasRpm = false;
    lastPoll = 0;
  }
  storage_log("PROFILE race=%d diag=%d", raceMode ? 1 : 0, diagMode ? 1 : 0);
}

// Сброс текущего соединения и автомата команд. Выполняется только в elm_loop():
// раньше elm_start_scan()/elm_connect() дёргали NimBLE из UI-задачи.
void cleanupLink() {
  requestDisconnect = false;
  if (client && client->isConnected()) {
    intentionalDisconnect = true;
    client->disconnect();
  } else {
    intentionalDisconnect = false;
  }
  chrWrite = nullptr;
  chrNotify = nullptr;
  connected = false;
  connecting = false;
  initState = INIT_IDLE;
  cmdState = CMD_IDLE;
  doConnect = false;
  needScanRestart = false;
  fastPairHasRpm = false;
  retryAt = 0;
  reconnectGap = PAUSE_MIN;
  steadyUntil = millis() + STEADY_MS;
  clearFound();
  portENTER_CRITICAL(&pendingAdvMux);
  pendingAdv = PendingAdv();
  portEXIT_CRITICAL(&pendingAdvMux);
  dash = {};
  dash.connected = false;
  clearDtc();
  requestDtcSoon = diagMode;
  pushData(dash);
}

// Разбор обрыва связи, зафиксированного колбэком. Работает в elmTask: только эта
// задача меняет chrWrite/chrNotify, cmdState, dash и поля плана повтора.
void handleLinkLost() {
  const bool wasConnected = linkLostWasConnected;
  const int reason = linkLostReason;

  // Если за это время поднялся новый канал, старый обрыв считаем недействительным:
  // соединение разберёт блок connecting в этом же такте elm_loop().
  if (client && client->isConnected()) {
    intentionalDisconnect = false;
    return;
  }

  storage_log("GATT onDisconnect reason=%d", reason);
  // Кэшированные характеристики после разрыва невалидны: дескрипторы следующего
  // подключения другие, а connect(..., deleteAttributes=true) освобождает старые
  // объекты. Сбрасываем их здесь, а не в колбэке.
  chrWrite = nullptr;
  chrNotify = nullptr;
  connected = false;
  connecting = false;
  setStatus(ElmStatus::Idle);
  cmdState = CMD_IDLE;
  // Инициализация могла быть на полпути (INIT_WAIT): без сброса handleInit()
  // бесконечно ждал бы ответ, который уже никогда не придёт.
  initState = INIT_IDLE;
  resetRxRing();  // rxBuf принадлежит elmTask, но кольцо всё равно чистим
  dash.connected = false;
  pushData(dash);
  if (intentionalDisconnect) {
    intentionalDisconnect = false;
    storage_log("GATT disconnect by request, skip retry");
    return;
  }
  if (wasConnected) {
    targetFailCount = 0;
    steadyUntil = millis() + STEADY_MS;
    scheduleRetry(true, true);  // сразу тот же MAC, без сканирования
  } else {
    noteTargetFailure();
    scheduleRetry(false, false);
  }
}

// Такт рабочей задачи, вызываемый elmTask каждые 2 мс. Запросы обрабатываются
// по приоритету: сканирование -> подключение -> AT-инициализация -> смена
// профиля -> опрос OBD -> пауза переподключения.
void elm_loop() {
  // Смена владельца радио. NimBLE-клиент и объект сканирования на устройстве
  // одни, поэтому ANCS получает их только после того, как здесь всё сброшено.
  if (radioPauseReq != radioPaused) {
    const bool toPause = radioPauseReq;
    radioPaused = toPause;
    if (toPause) {
      // Активное асинхронное подключение cleanupLink() не прерывает: он знает
      // только о состоявшемся соединении.
      if (connecting && client && !client->isConnected()) client->cancelConnect();
      cleanupLink();
      setStatus(ElmStatus::Idle);
      storage_log("ELM radio -> ANCS (paused)");
    } else {
      storage_log("ELM radio <- ANCS (resumed)");
      const String saved = storage_get_last_elm();
      if (saved.length()) {
        elm_connect_saved(saved);
      } else {
        // Адаптер никогда не подключался: ищем, как при первой загрузке.
        elm_start_scan();
      }
    }
  }

  // На паузе здесь не создаются клиенты, не планируются повторы и не трогается
  // сканер — его владелец ANCS. Флаги запросов сохраняются и разбираются после
  // снятия паузы.
  if (radioPaused) return;

  if (requestDisconnect) cleanupLink();

  // Первым делом разбираем обрыв: дальше идут уже операции «живого» канала.
  if (linkLost) {
    linkLost = false;
    handleLinkLost();
  }

  // Обрыв асинхронного connect() разбираем здесь, а не в колбэке хост-задачи.
  if (connectFailed) {
    connectFailed = false;
    const int err = connectFailErr;
    if (connecting) {
      storage_log("CONNECT fail err=%d addr=%s", err, pendingAddr.c_str());
      connecting = false;
      chrWrite = nullptr;
      chrNotify = nullptr;
      cmdState = CMD_IDLE;
      initState = INIT_IDLE;
      setStatus(ElmStatus::Idle);
      noteTargetFailure();
      scheduleRetry(false, false);
    }
  }

  // Завершение скана без совпадения планировалось прямо из колбэка NimBLE —
  // теперь только отсюда, чтобы retryAt/reconnectGap писал один владелец.
  if (scanEndedNoMatch) {
    scanEndedNoMatch = false;
    storage_log("SCAN end: no match");
    scheduleRetry(false, false);
  }

  if (requestScanStart) {
    requestScanStart = false;
    // Этот вызов может блокироваться на сотни миллисекунд; он выполняется только
    // в BLE-задаче, поэтому цикл UI/тача его не дожидается.
    // Во время активной попытки подключения NimBLE вернёт BLE_HS_EBUSY, и тогда
    // запрос скана оставляем на потом: иначе поиск глох бы до ручного тапа «Scan».
    useOwnScan();
    if (connecting || !NimBLEDevice::getScan()->start(SCAN_TIME_MS, false)) {
      needScanRestart = true;
    }
  }

  if (doConnect) {
    doConnect = false;
    connectToAdv();
  }

  if (requestDirectConnect) {
    requestDirectConnect = false;
    char addr[24];
    getTarget(addr, sizeof(addr));
    if (addr[0]) {
      directConnectNext = false;  // одна прямая попытка, затем сканирование
      connectToSavedAddr();
    }
  }

  if (connecting && client) {
    if (client->isConnected()) {
      SD_LOGln("[ELM] async connect done");
      storage_log("GATT connected addr=%s", pendingAddr.c_str());
      finishConnect();
    } else if (millis() - connectStartedAt > CONNECT_TIMEOUT_MS) {
      SD_LOGln("[ELM] async connect timeout");
      storage_log("CONNECT timeout addr=%s", pendingAddr.c_str());
      client->cancelConnect();
      connecting = false;
      setStatus(ElmStatus::Idle);
      noteTargetFailure();
      scheduleRetry(false, false);
    }
  }

  if (initState != INIT_IDLE && initState != INIT_DONE && initState != INIT_FAIL) {
    handleInit();
    if (initState == INIT_FAIL) {
      storage_log("INIT fail addr=%s", pendingAddr.c_str());
      if (client && client->isConnected()) {
        intentionalDisconnect = true;  // повтор запланирован ниже, без onDisconnect
        client->disconnect();
      }
      setStatus(ElmStatus::Idle);
      noteTargetFailure();
      scheduleRetry(false, false);
    }
  }

  if (profileSwitch) {
    if (connected && initState == INIT_DONE && cmdState == CMD_WAIT) {
      // Дождаться/выбросить ответ предыдущей команды, чтобы не слать новую
      // поверх ещё занятого адаптера. Таймаут в readCmdResult() ограничен.
      if (!readCmdResult(cmdResp)) return;
    }
    applyProfile();
  }

  if (connected) handlePoll();

  if (connected && initState == INIT_DONE && millis() - pollStatAt >= POLLSTAT_MS) {
    pollStatAt = millis();
    if (statCount) {
      storage_log("POLLSTAT n=%u rtt=%u/%u sample=%u/%u bad=%u gap=%u multi=%d",
                  statCount, statRttSum / statCount, statRttMax,
                  statSampleSum / statCount, statSampleMax, statBad,
                  pollGap, useMultiPid ? 1 : 0);
    }
    statCount = statRttSum = statRttMax = 0;
    statSampleSum = statSampleMax = statBad = 0;
    statLastSampleAt = 0;
  }

  if (needScanRestart && !connected && !connecting && !doConnect && !requestDirectConnect) {
    const uint32_t now = millis();
    if ((int32_t)(now - retryAt) >= 0) {
      needScanRestart = false;
      char addr[24];
      getTarget(addr, sizeof(addr));
      if (directConnectNext && addr[0]) {
        directConnectNext = false;
        requestDirectConnect = true;
      } else {
        setStatus(ElmStatus::Scanning);
        SD_LOGln("[ELM] restart scan");
        // BLE_HS_EBUSY случается, если хост ещё не освободил скан после прошлой
        // попытки. Без проверки результата флаг уже снят и поиск не возобновился
        // бы до ручного тапа «Scan», поэтому запрос оставляем и откладываем его.
        useOwnScan();
        if (!NimBLEDevice::getScan()->start(SCAN_TIME_MS, false)) {
          needScanRestart = true;
          retryAt = now + PAUSE_MIN;
        }
      }
    }
  }
}

// Стека 6 КБ достаточно для колбэков NimBLE и разбора String. Приоритет 1 на core 0
// поддерживает автомат радио, не конкурируя с ядром UI.
void elmTask(void*) {
  for (;;) {
    const uint32_t t = micros();
    elm_loop();
    perf_add(PERF_ELM, micros() - t);
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// «Подключено» означает и поднятое GATT-соединение, и завершённую AT-инициализацию; тогда начинается опрос OBD.
bool elm_is_connected() { return connected && initState == INIT_DONE; }

// Переход в режим замера и обратно. Публичная функция только выставляет флаг:
// сам сброс автомата команд и очистка rxBuf делаются в elmTask, когда
// предыдущий ответ дочитан. Так первый запрос нового профиля не уходит поверх
// занятого адаптера и не провоцирует разгон адаптивной паузы.
void elm_set_race_mode(bool enabled) {
  if (profileSwitch ? profileRace == enabled : raceMode == enabled) return;
  profileRace = enabled;
  profileSwitch = true;
}

// Диагностический профиль включает редкий запрос DTC поверх обычного опроса.
// Как и race-режим, только выставляет флаг для elmTask.
void elm_set_diag_mode(bool enabled) {
  if (profileSwitch ? profileDiag == enabled : diagMode == enabled) return;
  profileDiag = enabled;
  profileSwitch = true;
}

// Отпустить/вернуть радио. Здесь только заявка: освобождение клиента, сброс
// плана повторов и переподключение делает elm_loop() на core 0.
void elm_set_paused(bool paused) { radioPauseReq = paused; }

bool elm_is_paused() { return radioPaused; }

ElmStatus elm_status() { return status; }

// Снимок для отрисовки. Копируем под foundMux, чтобы UI не обходил массив,
// который одновременно могут менять колбэки сканирования.
size_t elm_get_found(ElmScanEntry* out, size_t max) {
  if (!out || max == 0) return 0;
  portENTER_CRITICAL(&foundMux);
  size_t n = foundCount < max ? foundCount : max;
  for (size_t i = 0; i < n; i++) {
    memcpy(&out[i], &found[i], sizeof(ElmScanEntry));
  }
  portEXIT_CRITICAL(&foundMux);
  return n;
}

// Информация показывается только после завершённой AT-инициализации: во время
// поиска/подключения экран продолжает выводить список найденных устройств.
bool elm_get_connected(ElmConnectedInfo& out) {
  if (!connected || initState != INIT_DONE) return false;
  portENTER_CRITICAL(&foundMux);
  out = linked;
  portEXIT_CRITICAL(&foundMux);
  return true;
}

// Снимок последнего ответа Mode 03. false, если запрос ещё не завершался.
bool elm_get_dtc(ElmDtcInfo& out) {
  portENTER_CRITICAL(&foundMux);
  out = dtc;
  portEXIT_CRITICAL(&foundMux);
  return out.state != ElmDtcState::Unknown;
}
