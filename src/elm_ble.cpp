/*
 * Транспорт ELM327 по BLE: скан, подключение, GATT и обмен AT-командами.
 *
 * Сюда входит всё, что касается BLE-объектов NimBLE и байтов на проводе:
 *  - поиск адаптера (эвристика по имени и service UUID) и список найденных;
 *  - асинхронное подключение и полный discovery GATT с выбором пары
 *    write/notify-характеристик;
 *  - кольцо ответов: колбэк уведомлений только копирует байты под portMUX, а
 *    собирает и разбирает их задача опроса;
 *  - неблокирующая отправка команды и приём ответа до '>' или таймаута.
 *
 * Колбэки NimBLE выполняются в задаче хоста и потому только выставляют флаги и
 * копируют данные в защищённые буферы. Решения по ним принимает автомат в
 * elm327.cpp: он же владеет планом повторов и сменой профиля.
 */
#include "elm_internal.h"

#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <string.h>
#include <vector>

#include "config.h"
#include "perf.h"
#include "storage.h"

namespace elm {

namespace {

// Найденное, но ещё не отданное в connect() устройство. Указатель на
// NimBLEAdvertisedDevice живёт только внутри onResult(), поэтому адрес и имя
// копируются в фиксированные буферы под portMUX.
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

}  // namespace

// --- Состояние, общее для транспорта, автомата и разбора OBD ---

// Объекты GATT принадлежат и используются только BLE-задачей.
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
String pendingAddr;  // Адрес, к которому подключаемся; при успехе сохраняется в NVS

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

// notifyCB() вызывается из задачи NimBLE-хоста, а ответы разбирает elmTask.
// Между ними — кольцевой буфер фиксированного размера: в колбэке нельзя трогать
// String, потому что рост rxBuf сделал бы realloc под portENTER_CRITICAL, то есть
// с отключёнными прерываниями. rxRing принимает байты, rxBuf собирает из них
// ответ и принадлежит только elmTask.
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
char rxRing[RX_RING_SIZE];
size_t rxWriteIdx = 0;  // заполняет notifyCB
size_t rxReadIdx = 0;   // выбирает elmTask

// Снимок активного соединения: его же дополняет автомат протоколом после 0100.
ElmConnectedInfo linked;
portMUX_TYPE foundMux = portMUX_INITIALIZER_UNLOCKED;  // linked + найденные + DTC

namespace {

// Найденные устройства и снимок DTC читают только обёртки elm_get_*() из этого
// же файла, поэтому в elm_internal.h они не объявлены.
ElmScanEntry found[MAX_FOUND];
uint32_t foundSeenAt[MAX_FOUND];  // millis() последнего пакета от записи
size_t foundCount = 0;
uint32_t lastRssiAt = 0;  // millis() последнего запроса RSSI активного линка
ElmDtcInfo dtc;  // последний ответ Mode 03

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

// Убрать записи, от которых давно не было пакетов. Вызывается под foundMux.
// Порядок записей сохраняется (он задан entryBetter()), поэтому удаление —
// сдвиг хвоста влево, а не обмен с последней.
void pruneFoundLocked(uint32_t now) {
  size_t w = 0;
  for (size_t i = 0; i < foundCount; i++) {
    if (now - foundSeenAt[i] > FOUND_TTL_MS) continue;
    if (w != i) {
      found[w] = found[i];
      foundSeenAt[w] = foundSeenAt[i];
    }
    w++;
  }
  foundCount = w;
}

// Порядок строк: сначала то, что похоже на адаптер ELM327, затем по убыванию
// RSSI. Одной сортировки по сигналу мало: телефон или наушники рядом дают
// −40 dBm, а адаптер в бардачке — −85, и адаптер уезжает за нижний край.
bool entryBetter(const ElmScanEntry& a, const ElmScanEntry& b) {
  if (a.compatible != b.compatible) return a.compatible;
  return a.rssi > b.rssi;
}

// Apple-устройства (iPhone, iPad, Watch, AirPods) и их служебные пакеты AirDrop/
// Handoff несут manufacturer id 0x004C. Адаптер ELM327 не может быть
// Apple-устройством, поэтому такие пакеты для экрана ELM — заведомый мусор, и в
// эфире их большинство: без фильтра они занимают весь список и вытесняют адаптер.
//
// Проверяем ещё и имя: manufacturer data приходит в scan response, поэтому
// первый пакет устройства успевает попасть в список как `<unknown>`. Имя
// приходит в том же scan response, но проверка по нему дешевле и срабатывает,
// даже если Apple не прислала mfg (Watch бывает и без неё).
bool isAppleDevice(const NimBLEAdvertisedDevice* d) {
  if (d->haveName()) {
    String n = String(d->getName().c_str());
    n.toUpperCase();
    // Сравнение с начала строки, а не подстрокой: "IPAD" внутри "MYIPADLOCK"
    // или "BEATS" внутри "HEARTBEATS" — не Apple, и скрывать их нельзя.
    static const char* const kPrefixes[] = {
        "AIRPODS", "IPHONE", "IPAD", "APPLE WATCH", "MACBOOK", "MAGIC MOUSE", "BEATS"};
    for (const char* p : kPrefixes) {
      if (n.startsWith(p)) return true;
    }
  }
  if (d->getManufacturerDataCount() == 0) return false;
  const std::string mfg = d->getManufacturerData();
  if (mfg.size() < 2) return false;
  // Company Identifier в manufacturer data — little-endian.
  const uint16_t company = (uint16_t)((uint8_t)mfg[0] | ((uint8_t)mfg[1] << 8));
  return company == 0x004C;
}

// Добавить или обновить результат сканирования. Если список фиксированного
// размера заполнен, вытесняем худшую запись по тому же правилу entryBetter():
// сильный сигнал не отдаёт место слабому, а не-адаптер уступает даже слабому
// адаптеру. Массив всегда упорядочен entryBetter() — в начале лучшее.
void recordFound(const NimBLEAdvertisedDevice* d, bool compatible) {
  // Отсекаем до взятия мьютекса: это самая частая ветка, а портить ею
  // критическую секцию незачем.
  if (isAppleDevice(d)) return;
  const String addr = String(d->getAddress().toString().c_str());
  if (!addr.length()) return;
  // Пустое имя — это не «устройство без имени», а «scan response ещё не пришёл».
  // Имя прилетает отдельным пакетом, и следующий advertisement без него не должен
  // стирать уже показанное: иначе строка мигает между именем и `<unknown>`.
  std::string name = d->haveName() ? d->getName() : "";
  const uint32_t now = millis();

  portENTER_CRITICAL(&foundMux);
  pruneFoundLocked(now);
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
      // Список заполнен. Вытесняем худшую запись, но сильный сигнал не должен
      // отдавать место слабому: иначе поток далёких пакетов постоянно выбивал бы
      // ближний адаптер. Не-адаптер уступает место даже слабому адаптеру.
      ElmScanEntry candidate;
      memset(&candidate, 0, sizeof(candidate));
      candidate.rssi = d->getRSSI();
      candidate.compatible = compatible;
      int worst = 0;
      for (size_t i = 1; i < foundCount; i++) {
        if (entryBetter(found[worst], found[i])) worst = (int)i;
      }
      if (!entryBetter(candidate, found[worst])) {
        portEXIT_CRITICAL(&foundMux);
        return;  // пришло то, что хуже всего уже известного — не запоминаем
      }
      idx = worst;
    }
    // Новая строка: если имени ещё нет, будет видно `<unknown>` до scan response.
    snprintf(found[idx].name, sizeof(found[idx].name), "%s",
             name.empty() ? "<unknown>" : name.c_str());
  } else if (!name.empty()) {
    snprintf(found[idx].name, sizeof(found[idx].name), "%s", name.c_str());
  }
  snprintf(found[idx].address, sizeof(found[idx].address), "%s", addr.c_str());
  found[idx].rssi = d->getRSSI();
  found[idx].compatible = compatible;
  foundSeenAt[idx] = now;

  // Переставляем запись в нужное место: приоритет у похожих на ELM327, внутри
  // группы — по силе сигнала. Остальные записи уже упорядочены тем же правилом.
  while (idx > 0 && entryBetter(found[idx], found[idx - 1])) {
    ElmScanEntry tmp = found[idx - 1];
    found[idx - 1] = found[idx];
    found[idx] = tmp;
    const uint32_t t = foundSeenAt[idx - 1];
    foundSeenAt[idx - 1] = foundSeenAt[idx];
    foundSeenAt[idx] = t;
    idx--;
  }
  while (idx + 1 < (int)foundCount && entryBetter(found[idx + 1], found[idx])) {
    ElmScanEntry tmp = found[idx + 1];
    found[idx + 1] = found[idx];
    found[idx] = tmp;
    const uint32_t t = foundSeenAt[idx + 1];
    foundSeenAt[idx + 1] = foundSeenAt[idx];
    foundSeenAt[idx] = t;
    idx++;
  }
  portEXIT_CRITICAL(&foundMux);
}

}  // namespace

// Уровень сигнала активного линка обновляется только пока открыт экран ELM
// Monitor. Флаг ставит UI-задача, читает elmTask — как diagMode.
//
// Зачем флаг, а не постоянный опрос: ble_gap_conn_rssi() — HCI-команда в
// контроллер, и она встаёт в очередь команд рядом с запросами OBD. На главном
// экране RSSI никто не видит, а опрос там важнее любого лишнего обмена.
volatile bool rssiWatch = false;

// Обновить RSSI активного линка запросом к контроллеру. При подключении по
// сохранённому MAC advertisement не принимался и rememberLink() кладёт
// rssi = -127, поэтому без этого запроса экран показывает «RSSI --».
//
// ble_gap_conn_rssi() не требует ATT и шифрования, поэтому её отказ не может
// сам стать причиной ложного обрыва (в отличие от чтения Device Name). Чаще
// раза в секунду не спрашиваем: экран всё равно обновляется раз в 600 мс.
// Неудачу пропускаем — обрыв определяет колбэк onDisconnect, дублировать эту
// логику здесь нельзя.
void refreshLinkRssi() {
  if (!rssiWatch) return;
  if (!client || !connected || initState != INIT_DONE) return;
  const uint32_t now = millis();
  if (now - lastRssiAt < RSSI_POLL_MS) return;
  lastRssiAt = now;
  const uint16_t handle = client->getConnHandle();
  if (handle == BLE_HS_CONN_HANDLE_NONE) return;
  int8_t rssi = 0;
  if (ble_gap_conn_rssi(handle, &rssi) != 0) return;
  portENTER_CRITICAL(&foundMux);
  if (connected) linked.rssi = rssi;
  portEXIT_CRITICAL(&foundMux);
}

void setRssiWatch(bool enabled) { rssiWatch = enabled; }

void clearFound() {
  portENTER_CRITICAL(&foundMux);
  foundCount = 0;
  portEXIT_CRITICAL(&foundMux);
}

// MAC цели: меняется из UI, читается в задаче, поэтому фиксированный буфер под
// portMUX (без выделения памяти внутри критической секции).
char targetAddr[24] = "";
portMUX_TYPE targetMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t targetType = BLE_ADDR_PUBLIC;       // тип адреса сохранённого адаптера
bool targetTypeKnown = false;               // false = старая запись NVS без типа
uint8_t pendingAddrType = BLE_ADDR_PUBLIC;  // тип адреса текущей попытки

// Ответы разбираются только в elmTask. Буферы переиспользуются: String в горячем
// цикле опроса (5–10 Гц) давал бы alloc/free на каждый ответ и фрагментировал кучу.
String rxBuf;     // собирается из кольца только в elmTask
String cmdResp;   // результат readCmdResult()
String cmdPending;  // команда, ответ на которую сейчас ждём
CmdState cmdState = CMD_IDLE;
uint32_t cmdSentAt = 0;
uint32_t cmdTimeout = CMD_TIMEOUT_MS;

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

// Сброс кольца без выделения памяти — безопасен и из колбэка NimBLE.
void resetRxRing() {
  portENTER_CRITICAL(&rxMux);
  rxReadIdx = 0;
  rxWriteIdx = 0;
  portEXIT_CRITICAL(&rxMux);
}

namespace {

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
  // Сколько реально пришло по линку: PERF считает по этому эфирное время.
  perf_radio_packet(false, len);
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
      // Строку MATCH пишет connectToAdv() в elmTask: storage_log() из этого
      // колбэка (задача NimBLE-хоста) кладёт строку в очередь без ожидания
      // карты и мьютекса, но разбор advertisement всё равно принадлежит elmTask.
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
    // scheduleRetry() пишет retryAt/reconnectGap/directConnectNext и тянет диск:
    // всё это делает elm_loop() по флагу, а не колбэк хост-задачи.
    if (!connected && !connecting && !doConnect) scanEndedNoMatch = true;
  }
};

// Объект живёт всё время работы прошивки. NimBLE не забирает колбэк скана в
// владение и не удаляет его: второй аргумент setScanCallbacks() — это
// wantDuplicates, а не deleteOnDestroy. Поэтому экземпляр должен быть статичным.
ScanCB scanCB;

}  // namespace

// Объект сканирования в NimBLE один на всё устройство. Пока канал с телефоном
// держит радио, он ставит свои колбэки и фильтры, поэтому перед каждым стартом
// возвращаем себе настройки — setScanCallbacks() и параметры идемпотентны.
//
// Второй аргумент setScanCallbacks() — wantDuplicates, и здесь обязано быть true.
// С false библиотека включает filter_duplicates, а контроллер ESP32 в режиме
// CONFIG_BT_CTRL_SCAN_DUPL_TYPE_DEVICE репортит адрес только один раз за всё
// время после загрузки. Scan response приходит с того же адреса, поэтому
// отбрасывается вместе с именем: NimBLE держит устройство в waiting list до
// таймаута, а кэш дубликатов (reset time = 0, не сбрасывается) блокирует и
// обновление RSSI. С true контроллер отдаёт каждый пакет, NimBLE сам склеивает
// adv + scan response и вызывает onResult() уже с именем.
//
// Окно скана равно интервалу: scan response приходит в ответ на наш scan request,
// и при узком окне часть запросов остаётся без ответа. Скан идёт короткими
// сессиями по SCAN_TIME_MS, так что непрерывное слушание не мешает опросу OBD.
void useOwnScan() {
  NimBLEScan* s = NimBLEDevice::getScan();
  s->setScanCallbacks(&scanCB, true);  // true = дубликаты нужны (фильтр выключен)
  s->setActiveScan(true);
  s->setInterval(SCAN_INTERVAL_MS);
  s->setWindow(SCAN_WINDOW_MS);
  // Иначе NimBLE ждёт scan response до 10.24 с и отдаёт устройство без имени,
  // когда скан закончился раньше ответа.
  s->setScanResponseTimeout(SCAN_RSP_TIMEOUT_MS);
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
// Стандартные GAP/Device Info (2Axx) не подходят: AT-команды через них до
// адаптера не доходят.
int uartScore(const String& u, bool write) {
  // Vgate vLinker / iCar Pro: сервис 18F0, notify=2AF0, write=2AF1.
  // Это единственные 2Axx, которые могут быть UART; остальные 2Axx исключены.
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
bool sendCmdAsync(const char* cmd, uint32_t timeoutMs) {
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
  // WRITE_REQ можно запрашивать только у характеристики с флагом WRITE:
  // у клонов FFF1 бывает WRITE_NO_RSP, и запрос WRITE_REQ обрывает AT-команды.
  bool response = chrWrite->canWrite();
  bool ok = chrWrite->writeValue((uint8_t*)out, outLen + 1, response);
  if (!ok) return false;
  perf_radio_packet(true, outLen + 1);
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

// Отбросить недособранный ответ и текущую команду. Нужно при смене профиля
// опроса и при сбросе линка: иначе следующий запрос уйдёт поверх остатка
// прошлого ответа и получит мусор.
void bleResetCommand() {
  resetRxRing();
  rxBuf.clear();  // setLen(0): ёмкость сохраняется, realloc не нужен
  cmdState = CMD_IDLE;
}

// Снять найденное устройство, которое ещё не успели отдать в connect. После
// разрыва или паузы радио оно уже не актуально.
void bleClearPendingAdv() {
  portENTER_CRITICAL(&pendingAdvMux);
  pendingAdv = PendingAdv();
  portEXIT_CRITICAL(&pendingAdvMux);
}

// Общий путь асинхронного подключения: и по найденному advertisement, и напрямую
// к сохранённому MAC. connect(..., true) включает exchangeMTU и не блокирует UI.
static bool startConnect(const NimBLEAddress& addr, const String& addrText, uint8_t type,
                         const char* how) {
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
  obdOnConnectStart();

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
    // 24..40 = 30..50 мс, supervision timeout 200 = 2 с: клоны надёжнее
    // держат такой интервал, чем минимальный.
    client->setConnectionParams(24, 40, 0, 200);
    // Аргумент — МИЛЛИСЕКУНДЫ: слишком малое значение обрывает попытку
    // подключения почти сразу.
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

// Снимок для отрисовки. Копируем под foundMux, чтобы UI не обходил массив,
// который одновременно могут менять колбэки сканирования. Протухшие записи
// отсеиваем здесь же: если рядом никого нет, новых пакетов не будет и в
// recordFound() чистка не сработает — строки остались бы на экране навсегда.
static size_t snapshotFound(ElmScanEntry* out, size_t max) {
  if (!out || max == 0) return 0;
  portENTER_CRITICAL(&foundMux);
  pruneFoundLocked(millis());
  size_t n = foundCount < max ? foundCount : max;
  for (size_t i = 0; i < n; i++) {
    memcpy(&out[i], &found[i], sizeof(ElmScanEntry));
  }
  portEXIT_CRITICAL(&foundMux);
  return n;
}

// Информация показывается только после завершённой AT-инициализации: во время
// поиска/подключения экран продолжает выводить список найденных устройств.
static bool snapshotConnected(ElmConnectedInfo& out) {
  if (!connected || initState != INIT_DONE) return false;
  portENTER_CRITICAL(&foundMux);
  out = linked;
  portEXIT_CRITICAL(&foundMux);
  return true;
}

// Сброс DTC под тем же мьютексом, под которым UI берёт снимок. Держится в том
// же файле, что и буфер dtc: иначе мьютекс пришлось бы отдавать наружу.
void clearDtc() {
  portENTER_CRITICAL(&foundMux);
  dtc = ElmDtcInfo();
  portEXIT_CRITICAL(&foundMux);
}

// Опубликовать разобранный ответ Mode 03 для экрана диагностики.
void setDtc(const ElmDtcInfo& snap) {
  portENTER_CRITICAL(&foundMux);
  dtc = snap;
  portEXIT_CRITICAL(&foundMux);
}

// Снимок последнего ответа Mode 03. false, если запрос ещё не завершался.
static bool snapshotDtc(ElmDtcInfo& out) {
  portENTER_CRITICAL(&foundMux);
  out = dtc;
  portEXIT_CRITICAL(&foundMux);
  return out.state != ElmDtcState::Unknown;
}

}  // namespace elm

// Публичные геттеры: наружу торчит только elm327.h, поэтому тонкие обёртки
// просто переадресуют в elm::, где живут снимки под мьютексом.
size_t elm_get_found(ElmScanEntry* out, size_t max) { return elm::snapshotFound(out, max); }

bool elm_get_connected(ElmConnectedInfo& out) { return elm::snapshotConnected(out); }

bool elm_get_dtc(ElmDtcInfo& out) { return elm::snapshotDtc(out); }
