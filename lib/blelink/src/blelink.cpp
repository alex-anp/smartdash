/*
 * Канал управления с телефоном поверх собственного GATT-сервиса (библиотека).
 *
 * Модуль не зависит от приложения: радио, журнал и имя устройства приходят
 * через BleLinkHost (см. blelink_host.h). Всё остальное — сервис, характеристики,
 * реклама и кольца — живёт здесь.
 *
 * Правила:
 *  1. Публичные blelink_*() только выставляют volatile-флаги и копируют строки
 *     в кольца фиксированного размера. Сервер, характеристики, рекламу и
 *     соединение меняет исключительно linkTask на core 0.
 *  2. Колбэки NimBLE выполняются в задаче хоста: они ставят флаги и складывают
 *     байты в кольцо. Аллокаций, файлов и блокирующих вызовов внутри них нет.
 *  3. Радио принадлежит кому-то одному: перед первым BLE-вызовом модуль просит
 *     host->radioAcquire() и работает только после host->radioReady(), при
 *     выключении возвращает канал через host->radioRelease().
 *  4. GATT-сервер на устройстве один и принадлежит этому модулю: объект создаётся
 *     в blelink_init(), сервис с характеристиками добавляется туда же. Стартует
 *     сервер только когда в эфире нет ни скана, ни рекламы, ни соединения:
 *     ble_gatts_reset() на занятом радио падает в assert. Реклама тоже одна.
 *
 * Что даёт модуль:
 *  - реклама, по которой телефон находит прибор: HID appearance и имя в
 *    основном пакете, 128-битный UUID сервиса в scan response;
 *  - сервис из трёх характеристик: CMD (запись от телефона), EVT (notify или
 *    indicate телефону), STATE (чтение снимка);
 *  - кольцо принятых команд и кольцо отложенных событий — приложение читает
 *    первое и пишет во второе, формат библиотека не знает.
 */

#include "blelink.h"
#include "blelink_host.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <stdio.h>

#include <NimBLEDevice.h>
#include <atomic>

namespace {

// Хост, который приложение передаёт в blelink_init(). Без него модуль
// существует, но режим не включается: освобождать радио некому.
BleLinkHost* host = nullptr;

void alog(const char* fmt, ...) {
  if (!host) return;
  va_list args;
  va_start(args, fmt);
  host->log(fmt, args);
  va_end(args);
}

void copyText(char* dst, size_t cap, const char* src) {
  if (!dst || cap == 0) return;
  if (!src) src = "";
  strncpy(dst, src, cap - 1);
  dst[cap - 1] = '\0';
}

// ---------- Тайминги ----------
// Пауза между попытками рекламы: неудачный start() без неё повторялся бы на
// каждом такте задачи и заполнял журнал.
constexpr uint32_t LINK_ADV_GAP_MS = 500;
constexpr uint32_t LINK_SERVER_RETRY_MS = 500;
constexpr uint32_t LINK_STAT_MS = 10000;
// Проверка, что контроллер ещё знает соединение. DISCONNECT при потере питания
// телефона может и не прийти, а реклама после него поднимается только из
// разбора обрыва: без этой проверки прибор остался бы «подключённым» без линка.
constexpr uint32_t LINK_ALIVE_MS = 5000;

// Параметры связи. Таймаут надзора 6 с, а не минимальные 2 с: с коротким
// надзором линк рвётся от двух пропущенных соединений. Интервал 15–30 мс —
// под передачу фоновых кадров (сотни байт на запись).
constexpr uint16_t LINK_CONN_ITVL_MIN = 8;    // 10 мс
constexpr uint16_t LINK_CONN_ITVL_MAX = 16;   // 20 мс
constexpr uint16_t LINK_CONN_LATENCY = 0;
constexpr uint16_t LINK_CONN_SUPERVISION = 600;  // 6 с
// Ниже этого надзора линк живёт слишком мало (см. LINK_CONN_SUPERVISION), и
// параметры просятся заново.
constexpr uint16_t LINK_CONN_SUPERVISION_MIN = 400;
// Пауза между повторными просьбами о параметрах: смена параметров связи на
// контроллере — операция с риском, и чаще её не гоняют.
constexpr uint32_t LINK_PARAM_FIX_MS = 30000;
// Пауза после отказа стека в notify()/indicate(): задача просыпается раз в
// 4 мс, и повтор на каждом такте только жёг бы процессор.
constexpr uint32_t LINK_TX_RETRY_MS = 200;
// Сколько ждём подтверждения индикации. ATT-подтверждение приходит за один
// интервал связи; 3 с — заведомо больше, чем нужно, и меньше, чем телефону
// требуется, чтобы отвалиться по надзору. Без таймаута неподтверждённая
// индикация остановила бы очередь событий до конца линка.
constexpr uint32_t LINK_INDICATE_TIMEOUT_MS = 3000;

// ---------- Кольца ----------
constexpr size_t CMD_RING = 8;
constexpr size_t EVT_RING = 8;
// Кольцо чанков IMG — байтовое: каждая запись [len:2][payload]. Так мелкие
// чанки при MTU 23 (~19 байт) помещаются сотнями, а крупные (до 512 байт)
// десятками, при этом внутренняя DRAM не тратится на неиспользуемый хвост
// фиксированного слота. 8 КБ оставляет место Wi-Fi-стеку при включении точки.
constexpr size_t IMG_RING_BYTES = 8 * 1024;

SemaphoreHandle_t cmdMutex = nullptr;
// На байт больше строки: место под завершающий ноль, иначе запись ровно в
// BLELINK_TEXT_MAX символов затирала бы следующий слот кольца.
char cmdRing[CMD_RING][BLELINK_TEXT_MAX + 1];
volatile size_t cmdWrite = 0;
volatile size_t cmdRead = 0;

SemaphoreHandle_t evtMutex = nullptr;
char evtRing[EVT_RING][BLELINK_TEXT_MAX + 1];
volatile size_t evtWrite = 0;
volatile size_t evtRead = 0;

// Кольцо чанков IMG в внутренней DRAM: 8 КБ. PSRAM здесь нельзя: колбэк
// BLE-хоста пишет в кольцо асинхронно с записью во флеш из других задач, а во
// время записи во флеш кэш PSRAM выключается. Выделяется при инициализации.
// У кольца один писатель (колбэк BLE-хоста) и один читатель (UI-задача),
// поэтому байтовые индексы атомарные, без мьютекса: мьютекс с нулевым
// ожиданием в колбэке терял бы чанк при одновременном чтении из UI и обрывал
// бы приём всей сцены. Один байт остаётся пустым, чтобы отличить полное
// кольцо от пустого.
uint8_t* imgRing = nullptr;
std::atomic<size_t> imgWrite{0};
std::atomic<size_t> imgRead{0};

void imgRingPut(size_t& pos, const uint8_t* src, size_t len) {
  const size_t first = len < IMG_RING_BYTES - pos ? len : IMG_RING_BYTES - pos;
  memcpy(imgRing + pos, src, first);
  if (len > first) memcpy(imgRing, src + first, len - first);
  pos = (pos + len) % IMG_RING_BYTES;
}

void imgRingGet(size_t& pos, uint8_t* dst, size_t len) {
  const size_t first = len < IMG_RING_BYTES - pos ? len : IMG_RING_BYTES - pos;
  memcpy(dst, imgRing + pos, first);
  if (len > first) memcpy(dst + first, imgRing, len - first);
  pos = (pos + len) % IMG_RING_BYTES;
}

// Снимок состояния для чтения STATE и для blelink_get_info(): меняется из
// двух задач, поэтому под мьютексом. Счётчики отдельно — у каждого один
// писатель, и рваного 32-битного чтения на aligned-доступе не бывает.
SemaphoreHandle_t infoMutex = nullptr;
char peerAddr[24] = "";
uint8_t peerAddrType = 0;
bool peerTypeKnown = false;
char stateText[BLELINK_STATE_MAX] = "";
uint16_t peerMtu = 0;
// Момент подключения телефона: по нему считается возраст линка (uptime).
uint32_t peerSince = 0;

// Счётчики. У каждого ровно один писатель: rx* — колбэк записи, tx* — задача
// канала, txDropped — blelink_event_post() из задачи приложения, stateReads —
// колбэк чтения. 32-битное выровненное чтение на Xtensa атомарно, поэтому
// блокировка и volatile здесь не нужны: худшее — увидеть счётчик на такт позже.
uint32_t rxCount = 0;
uint32_t rxRejected = 0;
uint32_t txCount = 0;
uint32_t txDropped = 0;
uint32_t txFailLocal = 0;   // отказ стека на отправке
uint32_t txFailStatus = 0;  // отказ в статусе notify/indicate
uint32_t txTrunc = 0;
uint32_t stateReads = 0;
uint32_t imgChunks = 0;
uint32_t imgDropped = 0;

// ---------- Флаги из колбэков и публичного API ----------
volatile bool enableReq = false;
volatile bool reqAdvertise = false;
volatile bool reqDisconnect = false;

volatile bool peerUp = false;
volatile uint16_t peerUpHandle = 0xFFFF;
// Второе входящее соединение, пришедшее раньше, чем задача разобрала первое.
// Хендл один: телефон один, и третий линк (если он вообще случится) закроет
// разбор следующего такта.
volatile uint16_t extraUpHandle = 0xFFFF;

// Обрывы складываются в маленькое кольцо, а не в один флаг: за такт задачи
// (4 мс) может прийти несколько DISCONNECT — рабочий линк и закрытый нами
// лишний, — и один флаг оставил бы только последний. Заодно запоздавшее
// событие от давно закрытого линка не выглядит потерей рабочего.
constexpr size_t LOST_RING = 4;
struct LostEvent {
  uint16_t handle;
  int reason;
};
LostEvent lostRing[LOST_RING];
volatile size_t lostWrite = 0;
volatile size_t lostRead = 0;
uint32_t lostDropped = 0;  // обрывы, не влезшие в кольцо (писатель один — колбэк)
volatile uint8_t subMode = 0;  // 0 нет, 1 notify, 2 indicate, 3 обе
volatile uint16_t subConn = 0xFFFF;
volatile bool indicatePending = false;
// Строка состояния меняется из задачи приложения, а в характеристику её кладёт
// linkTask: setValue() выделяет память, и делать это в колбэке BLE-хоста нельзя.
volatile bool stateDirty = false;

// ---------- Состояние задачи (только core 0) ----------
// enabled и status читаются из задачи приложения через публичный API, поэтому
// volatile: иначе компилятор вправе закешировать их в цикле вызывающего.
volatile bool enabled = false;
bool serverReady = false;
bool advertising = false;
bool radioWaitLogged = false;
volatile LinkStatus status = LinkStatus::Off;

NimBLEServer* srv = nullptr;
NimBLEService* svc = nullptr;
NimBLECharacteristic* chrCmd = nullptr;
NimBLECharacteristic* chrEvt = nullptr;
NimBLECharacteristic* chrState = nullptr;
NimBLECharacteristic* chrImg = nullptr;

// connected читает и blelink_event_post() из задачи приложения: без volatile
// компилятор вправе закешировать значение в цикле вызывающего.
volatile bool connected = false;
uint16_t connHandle = 0xFFFF;
bool paramsAsked = false;

struct Timers {
  uint32_t adv = 0;
  uint32_t serverTry = 0;
  uint32_t stat = 0;
  uint32_t alive = 0;
  uint32_t paramFix = 0;
  uint32_t txRetry = 0;     // раньше этого момента отправку не повторяем
  uint32_t indicateAt = 0;  // момент ухода индикации, для таймаута подтверждения
  uint32_t phyCheck = 0;    // когда в следующий раз проверить PHY по RSSI
  bool phy1M = false;       // включён 1M PHY: дальнобойнее 2M при слабом сигнале
};
Timers timer;

// ---------- Колбэки стека ----------

// Входящее соединение — единственное, что нужно каналу: телефон подключается
// к прибору сам. Событие приходит и на наш собственный исходящий линк (ELM327),
// поэтому роль обязательна: иначе адаптер был бы принят за телефон.
class ServerCB : public NimBLEServerCallbacks {
 public:
  void onConnect(NimBLEServer*, NimBLEConnInfo& connInfo) override {
    if (!connInfo.isSlave()) return;
    const uint16_t h = connInfo.getConnHandle();
    // Второе входящее соединение при живом линке или при ещё не разобранном
    // первом: телефон один, второй линк закрывает задача. Здесь только
    // запоминается хендл — закрывать линк из колбэка нельзя.
    if (connected || peerUp) {
      extraUpHandle = h;
      return;
    }
    peerUpHandle = h;
    peerUp = true;
  }

  void onDisconnect(NimBLEServer*, NimBLEConnInfo& connInfo, int reason) override {
    // Обрыв исходящего линка ELM327 канала не касается: хендл проверяет задача.
    // В колбэке только копия в кольцо: разбирать и планировать рекламу здесь
    // нельзя, эта задача — BLE-хост.
    const size_t next = (lostWrite + 1) % LOST_RING;
    // Полное кольцо значит, что задача не разобрала четыре обрыва подряд: новое
    // событие отбрасывается, а не затирает непрочитанное (потеря рабочего
    // обрыва хуже, чем потеря служебного). Для этого случая есть счётчик.
    if (next == lostRead) {
      lostDropped++;
      return;
    }
    lostRing[lostWrite].handle = connInfo.getConnHandle();
    lostRing[lostWrite].reason = reason;
    lostWrite = next;
  }
};

// CMD переопределяет writeEvent, чтобы обойтись без копии значения: штатный
// NimBLECharacteristic::writeEvent делает setValue() в характеристику, а это
// realloc в задаче BLE-хоста. Команда нужна только кольцу, читать её из
// характеристики никто не станет, поэтому байты кладутся сразу в кольцо.
class CmdCharacteristic : public NimBLECharacteristic {
 public:
  CmdCharacteristic(const NimBLEUUID& uuid, uint16_t properties, uint16_t maxLen,
                    NimBLEService* service)
      : NimBLECharacteristic(uuid, properties, maxLen, service) {}

  void writeEvent(const uint8_t* val, uint16_t len, NimBLEConnInfo& connInfo) override;
};

void CmdCharacteristic::writeEvent(const uint8_t* val, uint16_t len, NimBLEConnInfo& connInfo) {
  // Сервис живёт в GATT всегда, но пока канал выключен, потребителя у кольца
  // нет: принятая команда просто заполнила бы его, а счётчик выглядел бы живым.
  // Запись с чужого линка к каналу тоже не относится.
  if (!enabled || (connected && connInfo.getConnHandle() != connHandle)) {
    rxRejected++;
    return;
  }
  // Команда — одна строка: терминал и приложения добавляют перевод строки.
  while (len > 0 && (val[len - 1] == '\n' || val[len - 1] == '\r')) len--;
  if (len == 0 || len > BLELINK_TEXT_MAX) {
    rxRejected++;
    return;
  }
  // Мьютекс берётся без ожидания: колбэк живёт в задаче BLE-хоста, и держать
  // её за кольцом нельзя. Занятое кольцо значит потерю команды целиком, а не
  // наполовину записанной строки.
  if (xSemaphoreTake(cmdMutex, 0) != pdTRUE) {
    rxRejected++;
    return;
  }
  const size_t next = (cmdWrite + 1) % CMD_RING;
  if (next == cmdRead) {
    xSemaphoreGive(cmdMutex);
    rxRejected++;
    return;
  }
  memcpy(cmdRing[cmdWrite], val, len);
  cmdRing[cmdWrite][len] = '\0';
  cmdWrite = next;
  xSemaphoreGive(cmdMutex);
  rxCount++;
}

// IMG переопределяет writeEvent по той же причине, что и CMD: байты чанка
// сразу кладутся в кольцо, без setValue()/realloc в задаче BLE-хоста.
class ImgCharacteristic : public NimBLECharacteristic {
 public:
  ImgCharacteristic(const NimBLEUUID& uuid, uint16_t properties, uint16_t maxLen,
                    NimBLEService* service)
      : NimBLECharacteristic(uuid, properties, maxLen, service) {}

  void writeEvent(const uint8_t* val, uint16_t len, NimBLEConnInfo& connInfo) override;
};

void ImgCharacteristic::writeEvent(const uint8_t* val, uint16_t len, NimBLEConnInfo& connInfo) {
  if (!enabled || (connected && connInfo.getConnHandle() != connHandle)) return;
  if (len == 0 || len > BLELINK_IMG_CHUNK_MAX) {
    imgDropped++;
    return;
  }
  if (!imgRing) {
    imgDropped++;
    return;
  }
  const size_t w = imgWrite.load(std::memory_order_relaxed);
  const size_t r = imgRead.load(std::memory_order_acquire);
  const size_t freeBytes = (r + IMG_RING_BYTES - w - 1) % IMG_RING_BYTES;
  if (freeBytes < len + 2) {
    imgDropped++;
    return;
  }
  const uint8_t hdr[2] = {(uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  size_t pos = w;
  imgRingPut(pos, hdr, sizeof(hdr));
  imgRingPut(pos, val, len);
  imgWrite.store(pos, std::memory_order_release);
  imgChunks++;
}

class EvtCB : public NimBLECharacteristicCallbacks {
 public:
  void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo& connInfo, uint16_t subValue) override {
    // Подписка лишнего линка не должна перебивать подписку рабочего: connHandle
    // не изменится, и sendEvents() навсегда увидел бы чужой хендл. До разбора
    // CONNECT (connHandle ещё пуст) подписка принимается — задача сверит хендл.
    if (connected && connInfo.getConnHandle() != connHandle) return;
    subMode = (uint8_t)subValue;
    subConn = connInfo.getConnHandle();
    // Новая подписка снимает ожидание подтверждения: прежняя индикация
    // относилась к старой конфигурации.
    indicatePending = false;
  }

  // Переопределена только форма с connInfo. Сервер зовёт обе, и переопределение
  // устаревшей формы без connInfo удвоило бы счётчик неудач.
  void onStatus(NimBLECharacteristic*, NimBLEConnInfo&, int code) override {
    // Для индикации статус приходит, когда клиент подтвердил приём (BLE_HS_EDONE)
    // или когда отправка не удалась. Любой статус снимает ожидание: стек не
    // отправит следующую индикацию, пока эта не завершена.
    indicatePending = false;
    if (code != 0 && code != BLE_HS_EDONE) txFailStatus++;
  }
};

class StateCB : public NimBLECharacteristicCallbacks {
 public:
  // Значение STATE обновляет задача канала (см. applyState()), а не этот
  // колбэк: update значения — это выделение памяти, а колбэк живёт в задаче
  // BLE-хоста, где аллокаций быть не должно. Счётчик чтений показывает, что
  // телефон действительно читает состояние.
  void onRead(NimBLECharacteristic*, NimBLEConnInfo&) override { stateReads++; }
};

ServerCB serverCB;
EvtCB evtCB;
StateCB stateCB;

// ---------- Радио и сервер ----------

// GATT-сервер стартует только на свободном радио. ble_gatts_reset() внутри
// start() при активном скане, рекламе или соединении возвращает EBUSY, и
// assert в стеке роняет прибор, поэтому состояние проверяется по стеку, а не
// по своим флагам: скан ELM после паузы мог остаться включённым.
bool radioIdleForGatt() {
  if (ble_gap_adv_active() || ble_gap_disc_active() || ble_gap_conn_active()) return false;
  for (uint16_t h = 0; h < CONFIG_BT_NIMBLE_MAX_CONNECTIONS; h++) {
    ble_gap_conn_desc desc;
    if (ble_gap_conn_find(h, &desc) == 0) return false;
  }
  return true;
}

bool ensureServer() {
  if (serverReady) return true;
  if (!srv) return false;
  NimBLEScan* scan = NimBLEDevice::getScan();
  if (scan && scan->isScanning()) scan->stop();
  if (!radioIdleForGatt()) return false;
  const uint32_t now = millis();
  if ((int32_t)(now - timer.serverTry) < (int32_t)LINK_SERVER_RETRY_MS) return false;
  timer.serverTry = now;
  serverReady = srv->start();
  alog("LINK server start=%d", serverReady ? 1 : 0);
  return serverReady;
}

void advertise() {
  const uint32_t now = millis();
  if ((int32_t)(now - timer.adv) < (int32_t)LINK_ADV_GAP_MS) return;
  if (!ensureServer()) return;
  timer.adv = now;
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  if (!adv) {
    alog("LINK adv: no advertising object");
    return;
  }
  // «Настройки → Bluetooth» на iPhone показывают не любой connectable-прибор, а
  // похожий на стандартный аксессуар: adopted-сервис и appearance. Набор как у
  // официального примера esp-idf ble_ancs: флаги, HID 0x1812,
  // appearance Generic HID и имя — 22 байта из 31. Своего HID-сервиса при этом
  // нет: iOS показывает прибор и даёт подключиться, а обмен идёт по нашему
  // сервису. Его 128-битный UUID (18 байт) уходит в scan response: в основной
  // пакет он вместе с остальным не влезает, а приложение на телефоне видит
  // scan response при активном сканировании.
  static const uint8_t kHidService[4] = {
      0x03, 0x03,  // длина AD-поля и тип: complete list of 16-bit Service UUIDs
      0x12, 0x18,  // 0x1812 Human Interface Device
  };
  NimBLEAdvertisementData data;
  data.setFlags(0x06);  // LE General Discoverable + BR/EDR not supported
  data.addData(kHidService, sizeof(kHidService));
  data.setAppearance(0x03C0);  // Generic HID
  const char* name = (host && host->deviceName()) ? host->deviceName() : "";
  if (name[0]) data.setName(name);

  NimBLEAdvertisementData resp;
  resp.setCompleteServices(NimBLEUUID(BLELINK_SERVICE_UUID));

  // Режимы фиксируются явно: без peripheral в сборке объект создаётся с
  // conn_mode=NON, и телефон не увидит прибор подключаемым.
  adv->setConnectableMode(BLE_GAP_CONN_MODE_UND);
  adv->setDiscoverableMode(BLE_GAP_DISC_MODE_GEN);
  adv->enableScanResponse(true);
  const bool okData = adv->setAdvertisementData(data);
  const bool okResp = adv->setScanResponseData(resp);
  if (!adv->start(0)) {
    alog("LINK adv start failed data=%d rsp=%d", okData ? 1 : 0, okResp ? 1 : 0);
    return;
  }
  advertising = true;
  status = LinkStatus::Advertising;
  alog("LINK adv on name=%s data=%d rsp=%d active=%d addr=%s", name[0] ? name : "-",
       okData ? 1 : 0, okResp ? 1 : 0, adv->isAdvertising() ? 1 : 0,
       NimBLEDevice::getAddress().toString().c_str());
}

// Закрытие своего линка. Событие DISCONNECT придёт асинхронно и попадёт в
// handleLinkLost(), который увидит чужой хендл и промолчит. Флаг входящего
// подключения здесь не сбрасывается: в это время телефон может подключаться
// заново, и его CONNECT уже мог лечь в peerUpHandle.
void teardown(const char* why) {
  if (srv && connHandle != 0xFFFF) srv->disconnect(connHandle, BLE_ERR_REM_USER_CONN_TERM);
  if (connHandle != 0xFFFF) alog("LINK drop: %s", why);
  connected = false;
  connHandle = 0xFFFF;
  subMode = 0;
  subConn = 0xFFFF;
  indicatePending = false;
  paramsAsked = false;
  status = LinkStatus::Advertising;
}

void handleLinkLost(int reason) {
  const bool was = connected;
  connected = false;
  connHandle = 0xFFFF;
  subMode = 0;
  subConn = 0xFFFF;
  indicatePending = false;
  paramsAsked = false;
  status = LinkStatus::Advertising;
  // Реклама снимается стеком при подключении, поэтому её надо поднять заново.
  advertising = false;
  timer.adv = 0;
  if (was) {
    char addr[24];
    if (xSemaphoreTake(infoMutex, portMAX_DELAY) == pdTRUE) {
      copyText(addr, sizeof(addr), peerAddr);
      xSemaphoreGive(infoMutex);
    } else {
      addr[0] = '\0';
    }
    alog("LINK lost reason=%d addr=%s", reason, addr[0] ? addr : "-");
  }
}

void handlePeerUp() {
  const uint16_t h = peerUpHandle;
  peerUpHandle = 0xFFFF;
  peerUp = false;
  if (!srv) return;
  ble_gap_conn_desc desc = {};
  if (ble_gap_conn_find(h, &desc) != 0) return;  // линк закрылся до разбора
  if (connected) {
    // Защита от гонки: первый линк успел разобраться раньше, чем этот флаг.
    // Такой линк — лишний, его закрывает общий разбор extraUpHandle.
    extraUpHandle = h;
    return;
  }
  connected = true;
  connHandle = h;
  paramsAsked = false;
  timer.paramFix = millis();
  // Подписка могла прийти раньше, чем задача разобрала CONNECT: iOS подписывается
  // сразу после discovery, а служба задачи просыпается раз в 4 мс. Сброс
  // подписки по любому поводу потерял бы её, и события уходили бы в никуда.
  if (subConn != h) {
    subMode = 0;
    subConn = 0xFFFF;
  }
  indicatePending = false;
  status = LinkStatus::Connected;
  timer.stat = millis();
  timer.alive = millis();
  // События, накопленные до этого линка, к нему не относятся: телефон их не
  // видел, а отправить их сейчас значит показать вчерашнюю подсказку как
  // текущую. Старое состояние хуже отсутствия события, поэтому кольцо
  // очищается, а не выливается в новый линк.
  if (xSemaphoreTake(evtMutex, portMAX_DELAY) == pdTRUE) {
    evtRead = 0;
    evtWrite = 0;
    xSemaphoreGive(evtMutex);
  }
  // На новом линке кольцо чанков фона начинается с чистого листа: недописанный
  // кадр прошлого соединения не должен склеиться с первым чанком нового.
  imgWrite.store(0, std::memory_order_release);
  imgRead.store(0, std::memory_order_release);
  const NimBLEAddress addr(desc.peer_id_addr);
  if (xSemaphoreTake(infoMutex, portMAX_DELAY) == pdTRUE) {
    copyText(peerAddr, sizeof(peerAddr), addr.toString().c_str());
    peerAddrType = addr.getType();
    peerTypeKnown = true;
    peerMtu = static_cast<uint16_t>(ble_att_mtu(h));
    peerSince = millis();
    xSemaphoreGive(infoMutex);
  }
  alog("LINK peer up addr=%s type=%u mtu=%u enc=%d bonded=%d", addr.toString().c_str(),
       (unsigned)addr.getType(), (unsigned)ble_att_mtu(h), (int)desc.sec_state.encrypted,
       (int)desc.sec_state.bonded);
}

// Отправка одного события из кольца. Событие уходит одной посылкой: строка не
// делится на части, иначе получателю пришлось бы собирать её из кусков. Лишнее
// обрезается по MTU−3, и это видно в счётчике. Из кольца событие снимается
// только после успешной отправки: отказ стека не должен терять данные молча.
void sendEvents() {
  if (!chrEvt || subMode == 0 || subConn != connHandle) return;
  const uint32_t now = millis();
  // Повтор после отказа стека с паузой: задача просыпается раз в 4 мс, и
  // безуспешный notify() на каждом такте только жёг бы процессор.
  if ((int32_t)(now - timer.txRetry) < 0) return;
  const bool useNotify = (subMode & 1) != 0;
  if (!useNotify) {
    // Индикаций в полёте может быть только одна: вторую стек не отправит, а
    // очередь начнёт копиться. Подтверждение приходит статусом, но телефон
    // мог уйти раньше — тогда ожидание снимается по таймауту, иначе события
    // перестали бы уходить до конца линка.
    if (indicatePending) {
      if ((int32_t)(now - timer.indicateAt) < (int32_t)LINK_INDICATE_TIMEOUT_MS) return;
      indicatePending = false;
      alog("LINK indicate not confirmed in %u ms", (unsigned)LINK_INDICATE_TIMEOUT_MS);
    }
  }

  char buf[BLELINK_TEXT_MAX + 2];
  size_t len = 0;
  if (xSemaphoreTake(evtMutex, portMAX_DELAY) != pdTRUE) return;
  if (evtRead != evtWrite) {
    len = strlen(evtRing[evtRead]);
    memcpy(buf, evtRing[evtRead], len);
  }
  xSemaphoreGive(evtMutex);
  if (len == 0) return;

  const uint16_t mtu = ble_att_mtu(connHandle);
  size_t limit = mtu > 3 ? static_cast<size_t>(mtu) - 3 : 20;
  if (limit > sizeof(buf) - 1) limit = sizeof(buf) - 1;
  bool truncated = false;
  if (len + 1 > limit) {
    len = limit - 1;
    truncated = true;
  }
  buf[len++] = '\n';  // перевод строки: получатель читает событие построчно

  const bool ok = useNotify
                      ? chrEvt->notify(reinterpret_cast<const uint8_t*>(buf), len, connHandle)
                      : chrEvt->indicate(reinterpret_cast<const uint8_t*>(buf), len, connHandle);
  if (!ok) {
    txFailLocal++;
    timer.txRetry = now + LINK_TX_RETRY_MS;
    return;
  }
  if (xSemaphoreTake(evtMutex, portMAX_DELAY) == pdTRUE) {
    evtRead = (evtRead + 1) % EVT_RING;
    xSemaphoreGive(evtMutex);
  }
  if (!useNotify) {
    indicatePending = true;
    timer.indicateAt = now;
  }
  txCount++;
  if (truncated) txTrunc++;
}

// Перенос строки состояния в характеристику. Вызывается только из задачи
// канала: setValue() может перевыделить буфер, а колбэк чтения живёт в задаче
// BLE-хоста. Снимок копируется под мьютексом, поэтому состояние уходит в
// характеристику целиком, без смеси двух строк.
void applyState() {
  if (!chrState || !stateDirty) return;
  // Флаг снимается до копирования: состояние, поданное во время setValue(),
  // снова поднимет его, и строка уйдёт на следующем такте. Обратный порядок
  // («сначала перенести, потом снять») терял бы такую правку.
  stateDirty = false;
  if (xSemaphoreTake(infoMutex, portMAX_DELAY) != pdTRUE) {
    stateDirty = true;
    return;
  }
  chrState->setValue(reinterpret_cast<const uint8_t*>(stateText), strlen(stateText));
  xSemaphoreGive(infoMutex);
}

void logStat() {
  char addr[24];
  uint8_t addrType = 0;
  bool typeKnown = false;
  if (xSemaphoreTake(infoMutex, portMAX_DELAY) == pdTRUE) {
    copyText(addr, sizeof(addr), peerAddr);
    addrType = peerAddrType;
    typeKnown = peerTypeKnown;
    xSemaphoreGive(infoMutex);
  } else {
    addr[0] = '\0';
  }
  alog("LINKSTAT state=%d sub=%u rx=%lu rej=%lu tx=%lu drop=%lu fail=%lu/%lu trunc=%lu reads=%lu",
       (int)status, (unsigned)subMode, (unsigned long)rxCount, (unsigned long)rxRejected,
       (unsigned long)txCount, (unsigned long)txDropped,
       (unsigned long)txFailLocal, (unsigned long)txFailStatus, (unsigned long)txTrunc,
       (unsigned long)stateReads);
  // Отдельной строкой: `lost` при живом канале означает, что обрывы приходят
  // чаще, чем задача их разбирает, и часть событий потеряна.
  if (lostDropped) alog("LINKSTAT lost dropped=%lu", (unsigned long)lostDropped);
  // Фактические параметры линка: по ним видно, принял телефон запрошенные
  // 15–30 мс, 6 с надзора, MTU и PHY или вернул свои.
  if (connected && connHandle != 0xFFFF) {
    ble_gap_conn_desc d = {};
    if (ble_gap_conn_find(connHandle, &d) == 0) {
      // Тип адреса печатается тем же полем, что и в `LINK peer up`: по одной
      // строке видно, какой из двух адресов телефона живёт в этом линке.
      char typeBuf[8] = "-";
      if (typeKnown) snprintf(typeBuf, sizeof(typeBuf), "%u", (unsigned)addrType);
      uint8_t txPhy = 0, rxPhy = 0;
      srv->getPhy(connHandle, &txPhy, &rxPhy);
      int8_t rssi = 0;
      const bool haveRssi = ble_gap_conn_rssi(connHandle, &rssi) == 0;
      alog("LINKPEER addr=%s type=%s itvl=%u lat=%u sup=%u enc=%d bonded=%d mtu=%u phy=%u/%u rssi=%d",
           addr[0] ? addr : "-", typeBuf, (unsigned)d.conn_itvl, (unsigned)d.conn_latency,
           (unsigned)d.supervision_timeout, (int)d.sec_state.encrypted,
           (int)d.sec_state.bonded, (unsigned)ble_att_mtu(connHandle),
           (unsigned)txPhy, (unsigned)rxPhy, haveRssi ? (int)rssi : 0);
    }
  }
}

void handleConnection() {
  if (connHandle == 0xFFFF) return;
  if (!paramsAsked) {
    paramsAsked = true;
    srv->updateConnParams(connHandle, LINK_CONN_ITVL_MIN, LINK_CONN_ITVL_MAX, LINK_CONN_LATENCY,
                          LINK_CONN_SUPERVISION);
    // Канал возит ещё и картинку фона: 2M PHY и DLE поднимают потолок с
    // ~10 КБ/с до десятков КБ/с. Телефон может их не поддержать — тогда
    // параметры просто остаются прежними.
    timer.phy1M = false;
    timer.phyCheck = millis() + 2000;
    srv->updatePhy(connHandle, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK, 0);
    srv->setDataLen(connHandle, 251);
  }
  if ((int32_t)(millis() - timer.alive) >= (int32_t)LINK_ALIVE_MS) {
    timer.alive = millis();
    ble_gap_conn_desc d = {};
    if (ble_gap_conn_find(connHandle, &d) != 0) {
      // Контроллер уже не знает этот линк, а DISCONNECT не пришёл. Без разбора
      // прибор остался бы без рекламы: телефон видит «Подключено», команды
      // уходят в никуда.
      alog("LINK handle %u gone without disconnect", (unsigned)connHandle);
      handleLinkLost(-1);
      return;
    }
    const uint16_t mtu = static_cast<uint16_t>(ble_att_mtu(connHandle));
    if (xSemaphoreTake(infoMutex, portMAX_DELAY) == pdTRUE) {
      peerMtu = mtu;
      xSemaphoreGive(infoMutex);
    }
  }
  // Телефон иногда возвращает свои параметры уже после нашей просьбы —
  // например, надзор 720 мс вместо 6000. С таким надзором контроллер объявляет
  // телефон потерянным после одного-двух пропущенных соединений, и линк рвётся
  // с HCI 0x08. Просьбу повторяем редко: смена параметров на контроллере —
  // операция с риском, и в цикле её гонять нельзя.
  if ((int32_t)(millis() - timer.paramFix) >= (int32_t)LINK_PARAM_FIX_MS) {
    timer.paramFix = millis();
    ble_gap_conn_desc d = {};
    if (ble_gap_conn_find(connHandle, &d) == 0 && d.supervision_timeout < LINK_CONN_SUPERVISION_MIN) {
      alog("LINK params reset by phone sup=%u, asking again", (unsigned)d.supervision_timeout);
      srv->updateConnParams(connHandle, LINK_CONN_ITVL_MIN, LINK_CONN_ITVL_MAX, LINK_CONN_LATENCY,
                            LINK_CONN_SUPERVISION);
    }
  }
  // Слабый сигнал: 2M PHY теряет чанки фоновых кадров заметно раньше 1M,
  // поэтому при плохом RSSI переключаемся на 1M, а при восстановлении —
  // обратно на 2M. Проверка раз в 5 с, чтобы не дёргать контроллер.
  if ((int32_t)(millis() - timer.phyCheck) >= 0) {
    timer.phyCheck = millis() + 2000;
    int8_t rssi = 0;
    if (ble_gap_conn_rssi(connHandle, &rssi) == 0) {
      // Гистерезис: на 1M уходим ниже -88, возвращаемся на 2M выше -78, иначе
      // на границе -85 PHY дёргался бы каждые 2 с и ронял соединение.
      const bool weak = rssi < -88 ? true : (rssi > -78 ? false : timer.phy1M);
      if (weak != timer.phy1M) {
        timer.phy1M = weak;
        const uint8_t mask = weak ? BLE_GAP_LE_PHY_1M_MASK : BLE_GAP_LE_PHY_2M_MASK;
        srv->updatePhy(connHandle, mask, mask, 0);
        alog("LINK phy -> %s rssi=%d", weak ? "1M" : "2M", (int)rssi);
      }
    }
  }
  sendEvents();
  if ((int32_t)(millis() - timer.stat) >= (int32_t)LINK_STAT_MS) {
    timer.stat = millis();
    logStat();
  }
}

// Включение и выключение режима: радио просим у хоста и до подтверждения не
// делаем ни одного BLE-вызова.
void applyEnable() {
  if (enableReq == enabled) return;
  // Без хоста освободить радио некому, а держать его молча значит остановить
  // опрос OBD. Включение в таком состоянии отменяется, выключение разрешено.
  if (enableReq && !host) {
    enableReq = false;
    return;
  }
  enabled = enableReq;
  radioWaitLogged = false;
  if (enabled) {
    timer.adv = 0;
    timer.serverTry = 0;
    timer.stat = 0;
    timer.alive = 0;
    timer.paramFix = millis();
    // Флаги колбэков могли остаться от другого линка (ELM327 или прежнего
    // соединения телефона): новый режим начинается с чистого листа, иначе первый
    // такт принял бы мёртвый хендл за входящее подключение телефона.
    peerUp = false;
    peerUpHandle = 0xFFFF;
    extraUpHandle = 0xFFFF;
    // Кольцо обрывов сбрасывается целиком: события от прежнего владельца радио
    // (ELM327 или прошлого соединения) к новому режиму не относятся.
    lostRead = 0;
    lostWrite = 0;
    subMode = 0;
    subConn = 0xFFFF;
    indicatePending = false;
    if (xSemaphoreTake(cmdMutex, portMAX_DELAY) == pdTRUE) {
      cmdRead = 0;
      cmdWrite = 0;
      xSemaphoreGive(cmdMutex);
    }
    if (xSemaphoreTake(evtMutex, portMAX_DELAY) == pdTRUE) {
      evtRead = 0;
      evtWrite = 0;
      xSemaphoreGive(evtMutex);
    }
    imgWrite.store(0, std::memory_order_release);
    imgRead.store(0, std::memory_order_release);
    host->radioAcquire();
    status = LinkStatus::WaitRadio;
    alog("LINK mode on: request radio");
  } else {
    if (advertising) {
      NimBLEDevice::stopAdvertising();
      advertising = false;
    }
    teardown("mode off");
    host->radioRelease();
    status = LinkStatus::Off;
    alog("LINK mode off: radio back to ELM");
  }
}

void loopOnce() {
  applyEnable();

  if (!enabled) {
    // Заявки, поданные при выключенном режиме, не копятся: иначе `link adv` или
    // `link drop`, набранные до включения, сработали бы сразу после `link on` и
    // оборвали первый же линк.
    reqAdvertise = false;
    reqDisconnect = false;
    return;
  }

  applyState();

  if (!host->radioReady()) {
    if (!radioWaitLogged) {
      radioWaitLogged = true;
      alog("LINK waiting: ELM still holds radio");
    }
    return;
  }

  // Запрос рекламы разбирается только после подтверждения радио: advertise()
  // поднимает GATT-сервер, а start() на занятом радио падает в assert стека.
  if (reqAdvertise) {
    reqAdvertise = false;
    timer.adv = 0;
    if (!connected) advertise();
  }

  // Обрывы, накопленные колбэком. Разбираются все за такт: рабочий линк и
  // лишний, который мы закрыли сами, приходят разными событиями, и один общий
  // флаг оставил бы только последнее. Обрыв исходящего линка ELM327 к каналу не
  // относится — сравнение по хендлу обязательно, иначе пауза радио на время
  // нашей работы выглядела бы потерей телефона. Хендл, умерший до разбора
  // CONNECT, тоже наш: телефон успел отключиться, пока задача спала.
  bool lostMine = false;
  int lostReason = 0;
  while (lostRead != lostWrite) {
    const uint16_t h = lostRing[lostRead].handle;
    const int reason = lostRing[lostRead].reason;
    lostRead = (lostRead + 1) % LOST_RING;
    // Стек мог отдать тот же номер новому линку: событие принадлежит старому, а
    // живое соединение с этим хендлом — уже другое. Без проверки прибор забыл бы
    // открытый линк и не отвечал телефону, который считает себя подключённым.
    ble_gap_conn_desc alive = {};
    if (ble_gap_conn_find(h, &alive) == 0) continue;
    // Умер линк, который ещё не успел стать рабочим: рабочий при этом жив, и его
    // состояние трогать нельзя. Сбрасывается только ожидание этого линка.
    if (peerUp && h == peerUpHandle) {
      peerUp = false;
      peerUpHandle = 0xFFFF;
      if (connected) continue;
    } else if (!connected || h != connHandle) {
      continue;
    }
    lostMine = true;
    lostReason = reason;
  }
  if (lostMine) handleLinkLost(lostReason);
  if (peerUp) handlePeerUp();

  // Лишний входящий линк закрывается здесь, а не в колбэке: закрытие — BLE-
  // вызов, а колбэк лишь запоминает хендл. Висящий второй линк показал бы в iOS
  // «Подключено», тогда как команды шли бы в первый.
  if (extraUpHandle != 0xFFFF) {
    const uint16_t h = extraUpHandle;
    extraUpHandle = 0xFFFF;
    if (h != connHandle && srv) {
      alog("LINK extra connection handle=%u (closed)", (unsigned)h);
      srv->disconnect(h);
    }
  }

  if (reqDisconnect) {
    reqDisconnect = false;
    teardown("user request");
    timer.adv = 0;
  }

  if (!connected) {
    // Стек снимает рекламу при подключении и при смене GATT. Наш флаг может
    // разойтись с эфиром, если обрыв не дошёл событием: тогда реклама не
    // поднимется никогда, и телефон перестанет видеть прибор.
    if (advertising) {
      NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
      if (!adv || !adv->isAdvertising()) {
        advertising = false;
        timer.adv = 0;
      }
    }
    if (!advertising) advertise();
  } else {
    handleConnection();
  }
}

void linkTask(void*) {
  for (;;) {
    loopOnce();
    vTaskDelay(pdMS_TO_TICKS(4));
  }
}

}  // namespace

// ---------- Публичный API ----------

void blelink_init(BleLinkHost* h) {
  host = h;
  cmdMutex = xSemaphoreCreateMutex();
  evtMutex = xSemaphoreCreateMutex();
  infoMutex = xSemaphoreCreateMutex();
  if (!imgRing) {
    imgRing = static_cast<uint8_t*>(
        heap_caps_malloc(IMG_RING_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!imgRing) alog("LINK no memory for img ring");
  }
  copyText(stateText, sizeof(stateText), "idle");

  // Уровни безопасности — глобальные для NimBLE, а не для сервиса: вызов здесь
  // единственный в прошивке, и он же задаёт политику для канала. Бондинг нужен
  // iPhone: без него iOS подключается как чужое устройство и не показывает
  // прибор в «Моих устройствах». MITM и passkey не просим — iOS спаривается по
  // Just Works и запрос показывает сам.
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  // Максимальный MTU: чанки фона-карты уходят по ~510 байт вместо 249,
  // вдвое меньше записей на кадр. Телефон может согласовать меньше.
  NimBLEDevice::setMTU(517);
  // Максимальная мощность передатчика: на расстоянии 1–2 м канал не теряет
  // чанки фоновых кадров (по умолчанию стек ставит +3 dBm).
  NimBLEDevice::setPower(9);

  srv = NimBLEDevice::createServer();
  if (!srv) {
    alog("LINK no server object");
    return;
  }
  // Колбэки сервера глобальные: их ставит владелец GATT, отвечающий за входящие
  // соединения. Объект сервера наш, состояние на устройстве одно;
  // deleteCallbacks=false — объект статический.
  srv->setCallbacks(&serverCB, false);

  svc = srv->createService(BLELINK_SERVICE_UUID);
  if (!svc) {
    alog("LINK no service");
    return;
  }
  // CMD принимает и подтверждаемую, и неподтверждаемую запись: iOS охотнее
  // пользуется write-without-response для частых команд. Характеристика
  // создаётся явно, а не через svc->createCharacteristic(): её writeEvent
  // кладёт байты сразу в кольцо.
  //
  // Предел характеристики на байт больше строки: терминал шлёт команду вместе
  // с переводом строки, и при равном пределе запись ровно в BLELINK_TEXT_MAX
  // символов отвергалась бы стеком ещё до разбора.
  chrCmd = new CmdCharacteristic(NimBLEUUID(BLELINK_CMD_UUID),
                                 NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR,
                                 BLELINK_TEXT_MAX + 1, svc);
  if (chrCmd) svc->addCharacteristic(chrCmd);
  chrEvt = svc->createCharacteristic(BLELINK_EVT_UUID,
                                     NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::INDICATE,
                                     BLELINK_TEXT_MAX + 1);
  chrState = svc->createCharacteristic(BLELINK_STATE_UUID, NIMBLE_PROPERTY::READ, BLELINK_STATE_MAX);
  chrImg = new ImgCharacteristic(NimBLEUUID(BLELINK_IMG_UUID),
                                 NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR,
                                 BLELINK_IMG_CHUNK_MAX, svc);
  if (chrImg) svc->addCharacteristic(chrImg);
  if (!chrCmd || !chrEvt || !chrState || !chrImg) {
    alog("LINK no characteristics");
    return;
  }
  chrEvt->setCallbacks(&evtCB);
  chrState->setCallbacks(&stateCB);
  chrState->setValue(reinterpret_cast<const uint8_t*>(stateText), strlen(stateText));

  // Стек 6144: в кадре умещаются строки журнала (168 байт), вызовы NimBLE,
  // буфер события и регистрация атрибутов при старте GATT-сервера. 4096 на
  // регистрации подходит к пределу, а watchpoint конца стека превращает
  // переполнение в панику.
  xTaskCreatePinnedToCore(linkTask, "blelink", 6144, nullptr, 1, nullptr, 0);
  alog("LINK init service=%s cmd=%s evt=%s state=%s img=%s", BLELINK_SERVICE_UUID,
       BLELINK_CMD_UUID, BLELINK_EVT_UUID, BLELINK_STATE_UUID, BLELINK_IMG_UUID);
}

bool blelink_is_enabled() { return enabled || enableReq; }

void blelink_set_enabled(bool on) {
  // Без хоста режим не включается: освободить радио некому, а держать его
  // молча значит остановить опрос OBD. Без GATT-сервера включать нечего:
  // реклама без сервера не поднимется, и статус навсегда остался бы «ждём
  // радио» — выключение в таком состоянии разрешено.
  if (on && (!host || !srv || !svc)) return;
  enableReq = on;
}

void blelink_start_advertise() { reqAdvertise = true; }
void blelink_disconnect() { reqDisconnect = true; }
LinkStatus blelink_status() { return status; }

bool blelink_get_info(BleLinkInfo& out) {
  memset(&out, 0, sizeof(out));
  out.status = static_cast<uint8_t>(status);
  out.connected = connected;
  out.rxCount = rxCount;
  out.rxRejected = rxRejected;
  out.txCount = txCount;
  out.txDropped = txDropped;
  out.txFailed = txFailLocal + txFailStatus;
  out.txTrunc = txTrunc;
  out.stateReads = stateReads;
  out.imgChunks = imgChunks;
  out.imgDropped = imgDropped;
  out.subMode = subMode;
  // Адрес, тип, MTU и текст состояния пишутся под тем же мьютексом: снимок
  // должен быть согласованным, а не собранным из полей разных моментов.
  bool ok = false;
  if (xSemaphoreTake(infoMutex, portMAX_DELAY) == pdTRUE) {
    copyText(out.address, sizeof(out.address), peerAddr);
    out.addrType = peerAddrType;
    out.typeKnown = peerTypeKnown;
    out.mtu = peerMtu;
    out.sinceMs = peerSince;
    copyText(out.state, sizeof(out.state), stateText);
    xSemaphoreGive(infoMutex);
    ok = true;
  }
  return ok;
}

bool blelink_event_post(const char* text) {
  if (!text || !text[0]) return false;
  // Без линка и подписки событие копить некуда: оно устареет к моменту, когда
  // телефон появится, и ложный возраст данных хуже пропуска.
  if (!connected || subMode == 0) {
    txDropped++;
    return false;
  }
  size_t len = strlen(text);
  if (len > BLELINK_TEXT_MAX) len = BLELINK_TEXT_MAX;
  if (xSemaphoreTake(evtMutex, portMAX_DELAY) != pdTRUE) {
    txDropped++;
    return false;
  }
  const size_t next = (evtWrite + 1) % EVT_RING;
  if (next == evtRead) {
    xSemaphoreGive(evtMutex);
    txDropped++;
    return false;
  }
  memcpy(evtRing[evtWrite], text, len);
  evtRing[evtWrite][len] = '\0';
  evtWrite = next;
  xSemaphoreGive(evtMutex);
  return true;
}

void blelink_state_post(const char* text) {
  if (!text) text = "";
  if (xSemaphoreTake(infoMutex, portMAX_DELAY) != pdTRUE) return;
  copyText(stateText, sizeof(stateText), text);
  xSemaphoreGive(infoMutex);
  stateDirty = true;
}

bool blelink_take_command(char* dst, size_t cap) {
  if (!dst || cap < 2) return false;
  bool got = false;
  if (xSemaphoreTake(cmdMutex, portMAX_DELAY) != pdTRUE) return false;
  if (cmdRead != cmdWrite) {
    copyText(dst, cap, cmdRing[cmdRead]);
    cmdRead = (cmdRead + 1) % CMD_RING;
    got = true;
  }
  xSemaphoreGive(cmdMutex);
  return got;
}

bool blelink_inject_command(const char* text) {
  if (!text || !text[0]) return false;
  size_t len = strlen(text);
  if (len == 0 || len > BLELINK_TEXT_MAX) return false;
  if (xSemaphoreTake(cmdMutex, portMAX_DELAY) != pdTRUE) return false;
  const size_t next = (cmdWrite + 1) % CMD_RING;
  if (next == cmdRead) {
    xSemaphoreGive(cmdMutex);
    return false;
  }
  memcpy(cmdRing[cmdWrite], text, len);
  cmdRing[cmdWrite][len] = '\0';
  cmdWrite = next;
  xSemaphoreGive(cmdMutex);
  return true;
}

bool blelink_take_img_chunk(uint8_t* dst, size_t cap, size_t* outLen) {
  if (!dst || cap < 4 || !imgRing) return false;
  const size_t r = imgRead.load(std::memory_order_relaxed);
  if (r == imgWrite.load(std::memory_order_acquire)) return false;
  size_t pos = r;
  uint8_t hdr[2] = {0, 0};
  imgRingGet(pos, hdr, sizeof(hdr));
  const size_t len = (size_t)hdr[0] | ((size_t)hdr[1] << 8);
  bool got = false;
  if (len > 0 && len <= BLELINK_IMG_CHUNK_MAX) {
    if (len <= cap) {
      imgRingGet(pos, dst, len);
      if (outLen) *outLen = len;
      got = true;
    } else {
      pos = (pos + len) % IMG_RING_BYTES;
    }
  }
  imgRead.store(pos, std::memory_order_release);
  return got;
}
