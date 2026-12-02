/*
 * ANCS — приём уведомлений iPhone поверх NimBLE.
 *
 * Это этап P0 (spike) плюс каркас транспорта для P1: экрана и парсера здесь ещё
 * нет, задача модуля — честно показать в /elm.log, что происходит с радио и что
 * отдаёт iPhone.
 *
 * Правила те же, что у src/elm327.cpp:
 *  1. Публичные ancs_*() только выставляют volatile-флаги и копируют цель в
 *     фиксированные буферы. Клиента, GATT-объекты, кольца и таблицы уведомлений
 *     меняет исключительно ancs_loop() в задаче на core 0.
 *  2. Колбэки NimBLE выполняются в задаче хоста: они ставят флаги и складывают
 *     байты в кольца фиксированного размера. Внутри них нельзя аллоцировать
 *     String, писать в LittleFS (storage_log берёт мьютекс) и трогать клиента.
 *  3. Радио принадлежит кому-то одному. Перед первым своим BLE-вызовом модуль
 *     просит elm_set_paused(true) и работает только после elm_is_paused(); при
 *     выключении возвращает канал адаптеру.
 *
 * Что должен показать этот этап (risk-гейт из docs/NAV_DEV.md):
 *  - появляется ли прибор в Settings -> Bluetooth iPhone и принимает ли iOS
 *    спаривание (реклама — HID-сервис + appearance + solicitation ANCS,
 *    см. startAdvertise());
 *  - подключается ли iPhone сам и видны ли на входящем линке три
 *    характеристики ANCS (прибор — peripheral и одновременно GATT-клиент);
 *  - приходят ли атрибуты title/subtitle/message и в каком порядке байт лежит
 *    UID — порядок определяется по первому ответу сам;
 *  - публикует ли Яндекс Карты пошаговщину в фоне.
 *
 * Управление по USB Serial: 'nav on|adv|scan|phone|connect <MAC>|info|dump|dismiss|off'.
 */

#include "ancs.h"

#include <Arduino.h>

#include "config.h"
#include "elm327.h"
#include "storage.h"

#include <NimBLEDevice.h>

namespace {

// ---------- Протокольные константы ----------
// Три характеристики взяты из src/ancs_ble_client.cpp библиотеки
// Smartphone-Companions/ESP32-ANCS-Notifications. UUID сервиса в рекламе iPhone
// отличается от UUID сервиса по спецификации ANCS, поэтому поиск телефона идёт по
// рекламе, а discovery — по характеристикам. Константы хранятся в компактном
// виде (без дефисов, заглавные) — так их сравнивают uuidCompact().
constexpr const char* UUID_ADV_SVC = "7905F431B5CE4E99A40F4B1E122D00D0";
constexpr const char* UUID_NOTIF_SRC = "9FBF120D630142D98C5825E699A21DBD";
constexpr const char* UUID_CTRL_POINT = "69D1D8F345E149A898219BBDFDAAD9D9";
constexpr const char* UUID_DATA_SRC = "22EAC6E924D64BB5BE44B36ACE7C7BFB";

constexpr uint8_t CMD_GET_NOTE_ATTRS = 0;
constexpr uint8_t CMD_GET_APP_ATTRS = 1;
constexpr uint8_t CMD_PERFORM_ACTION = 2;

constexpr uint8_t ATTR_APP = 0;
constexpr uint8_t ATTR_TITLE = 1;
constexpr uint8_t ATTR_SUBTITLE = 2;
constexpr uint8_t ATTR_MESSAGE = 3;

constexpr uint8_t GOT_APP = 1;
constexpr uint8_t GOT_TITLE = 2;
constexpr uint8_t GOT_SUB = 4;
constexpr uint8_t GOT_MSG = 8;
constexpr uint8_t GOT_ALL = GOT_APP | GOT_TITLE | GOT_SUB | GOT_MSG;

constexpr uint8_t EVENT_REMOVED = 2;
constexpr uint8_t ACTION_HIDE = 0;

// ---------- Тайминги и размеры ----------
constexpr uint32_t ANCS_SCAN_MS = 5000;
constexpr uint32_t ANCS_CONNECT_TIMEOUT_MS = 9000;
constexpr uint32_t ANCS_ATTR_TIMEOUT_MS = 1500;  // ждём атрибуты после запроса
constexpr uint32_t ANCS_SCAN_GAP_MS = 7000;      // пауза между неудачными сканами
constexpr uint32_t ANCS_STAT_MS = 10000;
constexpr size_t ANCS_MAX_FOUND = 6;
// При подключении iPhone присылает всплеск: pre-existing уведомления, счётчики
// категорий, иногда десяток событий за секунду. 8 слотов вместо 4: на 4 живой
// телефон (2026-12-02) вытеснял слоты до того, как приходили ответы NAVD, —
// «NAVD no-slot» и потерянные тексты.
constexpr size_t ANCS_MAX_PENDING = 8;
constexpr size_t ANCS_MAX_NOTES = 99;
constexpr size_t ANCS_NS_RING = 16;   // событий Notification Source
constexpr size_t ANCS_DS_RING = 16;   // чанков Data Source
constexpr size_t ANCS_DS_MAX = 180;   // MTU у iPhone 185..247, плюс служебные байты
constexpr uint16_t ANCS_ATTR_LEN = 255;  // сколько просим у title/subtitle/message
constexpr uint8_t ANCS_CMD_LOG_MAX = 10;  // сколько команд Control Point пишем в журнал

// ---------- Состояние ----------
volatile bool enabled = false;
volatile bool enableReq = false;
volatile AncsStatus status = AncsStatus::Off;
volatile bool autoConn = true;  // найденный телефон с ANCS подключаем сразу

volatile bool reqAdvertise = false;
volatile bool reqScan = false;
volatile bool reqConnect = false;
volatile bool reqSaved = false;
volatile bool reqDisconnect = false;
volatile bool reqDismiss = false;
volatile bool reqInfo = false;
volatile bool reqDump = false;
volatile bool scanRunning = false;
volatile bool scanDone = false;

// Симуляция уведомления: UI кладёт тексты, ancs_loop() публикует его тем же
// путём, что и живое (publish() с записью в /nav.log).
volatile bool simNoteReq = false;
struct {
  char app[64];
  char title[128];
  char subtitle[128];
  char message[256];
} simNote;

// Цель подключения. Копируется под stateMux, как targetAddr в elm327.cpp.
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
char targetAddr[24] = "";
bool targetRandom = false;

// Байты событий Notification Source: кольцо между задачей хоста и ancs_loop().
portMUX_TYPE nsMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t nsRing[ANCS_NS_RING][8];
volatile size_t nsWrite = 0;
volatile size_t nsRead = 0;

portMUX_TYPE dsMux = portMUX_INITIALIZER_UNLOCKED;
struct DsChunk {
  uint16_t len;
  uint8_t data[ANCS_DS_MAX];
};
DsChunk dsRing[ANCS_DS_RING];
volatile size_t dsWrite = 0;
volatile size_t dsRead = 0;

AncsScanEntry found[ANCS_MAX_FOUND];
size_t foundCount = 0;
size_t ancsFound = 0;
AncsPhoneInfo linked = {};
bool linkedValid = false;
AncsNote notes[ANCS_MAX_NOTES];
size_t noteHead = 0;     // следующая позиция записи
size_t noteCount = 0;    // сколько слотов занято

volatile uint32_t nsTotal = 0;
volatile uint32_t dsTotal = 0;
uint32_t nsDropped = 0;
uint32_t dsDropped = 0;
uint32_t cmdSent = 0;
uint32_t noteTotal = 0;
uint32_t simNoteSeq = 1;  // UID для симулированных уведомлений
uint8_t cmdLogged = 0;
uint32_t lastStatMs = 0;
uint32_t lastScanMs = 0;
uint32_t lastAdvMs = 0;
uint32_t lastServerTryMs = 0;
uint32_t lastSecurityMs = 0;
bool radioWaitLogged = false;

// Порядок байт UID. Спецификация ANCS говорит little-endian, референс читает
// Notification Source старшим байтом вперёд. Сначала шлём UID ровно теми байтами,
// что пришли; если атрибутов нет — пробуем обратный порядок. Ответ попадает в
// журнал одной строкой ANCS UID order=...
bool uidFlip = false;
bool uidOrderKnown = false;

// Объекты GATT принадлежат только ancsTask.
NimBLEClient* cli = nullptr;
NimBLERemoteCharacteristic* chrNotif = nullptr;
NimBLERemoteCharacteristic* chrControl = nullptr;
NimBLERemoteCharacteristic* chrData = nullptr;
bool advertising = false;
bool connected = false;
bool connecting = false;
bool gattSubscribed = false;  // подписки ANCS подняты, можно читать уведомления
uint32_t gattRetryAt = 0;     // когда снова пробовать discovery/subscribe
uint32_t connectStartedAt = 0;
bool nameRead = false;  // Device Name (0x2A00) с телефона уже прочитан

// GATT-сервер нужен только ради NimBLEServer::getClient(): он отдаёт клиента
// поверх уже установленного входящего соединения, и по нему мы делаем discovery
// ANCS на телефоне. Сам сервисов не содержит — ATT-таблица из GAP/GATT.
NimBLEServer* srv = nullptr;
bool serverReady = false;
bool cliFromServer = false;  // cli получен из srv->getClient(), а не createClient()

// Обрыв разбирает ancs_loop(), колбэк только фиксирует факт.
volatile bool linkLost = false;
volatile int linkLostReason = 0;
volatile bool linkFailed = false;
volatile int linkFailedReason = 0;

// iOS подключается к нам сам: именно этот путь штатный (прибор — peripheral и
// одновременно GATT-клиент ANCS). Реклама с HID-сервисом, appearance и
// solicitation ANCS делает его видимым в Settings → Bluetooth, оттуда
// пользователь и запускает подключение.
volatile bool peerUp = false;
volatile bool peerDown = false;
volatile uint16_t peerConn = 0xFFFF;
char peerAddr[24] = "";
uint8_t peerAddrType = BLE_ADDR_PUBLIC;
bool gapHooked = false;

struct Pending {
  bool used = false;
  uint8_t uidRaw[4] = {};  // байты UID ровно как пришли в Notification Source
  uint32_t uidKey = 0;     // то же число для журнала (старший байт первым)
  uint32_t atMs = 0;
  uint8_t event = 0;
  uint8_t category = 0;
  uint8_t count = 0;
  uint8_t flags = 0;
  uint8_t got = 0;
  bool requested = false;
  uint32_t requestedAt = 0;
  uint8_t attempts = 0;
  size_t appLen = 0;
  size_t titleLen = 0;
  size_t subLen = 0;
  size_t msgLen = 0;
  // Атрибуты ограничены запросом ANCS_ATTR_LEN байт, локальные буферы взяты
  // с запасом на них: message — основной текст навигационной подсказки.
  char app[64] = "";
  char title[128] = "";
  char subtitle[128] = "";
  char message[256] = "";
};
Pending pend[ANCS_MAX_PENDING];

// enum class требует квалификации, а в setStatus() короче читается имя состояния.
using AncsStatus::Advertising;
using AncsStatus::Connecting;
using AncsStatus::Linked;
using AncsStatus::Scanning;

void setStatus(AncsStatus s) { status = s; }

// ---------- Мелкие утилиты ----------

// NimBLE печатает 128-битные UUID в своей форме; сравниваем компактный вид без
// дефисов и регистра, чтобы не зависеть от формата строки.
bool uuidIs(const NimBLEUUID& u, const char* compact) {
  String s = u.toString().c_str();
  s.toUpperCase();
  s.replace("-", "");
  s.replace("0X", "");
  return s == String(compact);
}

String uuidCompact(const NimBLEUUID& u) {
  String s = u.toString().c_str();
  s.toUpperCase();
  s.replace("-", "");
  s.replace("0X", "");
  return s;
}

uint32_t uidOf(const uint8_t* p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

void copyText(char* dst, size_t cap, const char* src) {
  snprintf(dst, cap, "%s", src ? src : "");
}

// Четыре байта UID для команды Control Point: как пришли, либо наоборот — по
// глобальному флагу, который выставляется по первому же совпадению в Data Source.
void putUid(uint8_t* dst, const Pending& p) {
  if (!uidFlip) {
    dst[0] = p.uidRaw[0];
    dst[1] = p.uidRaw[1];
    dst[2] = p.uidRaw[2];
    dst[3] = p.uidRaw[3];
  } else {
    dst[0] = p.uidRaw[3];
    dst[1] = p.uidRaw[2];
    dst[2] = p.uidRaw[1];
    dst[3] = p.uidRaw[0];
  }
}

Pending* allocPending() {
  for (size_t i = 0; i < ANCS_MAX_PENDING; i++) {
    if (!pend[i].used) return &pend[i];
  }
  // Места нет: вытесняем самый старый слот.
  Pending* oldest = &pend[0];
  for (size_t i = 1; i < ANCS_MAX_PENDING; i++) {
    if ((int32_t)(pend[i].atMs - oldest->atMs) < 0) oldest = &pend[i];
  }
  *oldest = Pending();
  return oldest;
}

// Слот по байтам UID из Data Source. *order: 0 — как прислали, 1 — реверсом.
Pending* findPending(const uint8_t* uid4, int* order) {
  for (size_t i = 0; i < ANCS_MAX_PENDING; i++) {
    if (!pend[i].used) continue;
    if (memcmp(uid4, pend[i].uidRaw, 4) == 0) {
      if (order) *order = 0;
      return &pend[i];
    }
    const uint8_t rev[4] = {pend[i].uidRaw[3], pend[i].uidRaw[2], pend[i].uidRaw[1],
                            pend[i].uidRaw[0]};
    if (memcmp(uid4, rev, 4) == 0) {
      if (order) *order = 1;
      return &pend[i];
    }
  }
  return nullptr;
}

// Текст уведомления идёт в журнал отдельными строками: storage_log() обрезает
// строку на 168 байтах, а app+title+subtitle+message в одну не помещаются.
void logNote(const Pending& p) {
  storage_log("ANCS NOTE uid=%lu ev=%u cat=%u cnt=%u flags=%02X got=%02X complete=%d",
              (unsigned long)p.uidKey, (unsigned)p.event, (unsigned)p.category,
              (unsigned)p.count, (unsigned)p.flags, (unsigned)p.got,
              (p.got & GOT_ALL) == GOT_ALL ? 1 : 0);
  if (p.app[0]) storage_log("ANCS APP uid=%lu %s", (unsigned long)p.uidKey, p.app);
  if (p.title[0]) storage_log("ANCS TTL uid=%lu %s", (unsigned long)p.uidKey, p.title);
  if (p.subtitle[0]) storage_log("ANCS SUB uid=%lu %s", (unsigned long)p.uidKey, p.subtitle);
  if (p.message[0]) storage_log("ANCS MSG uid=%lu %s", (unsigned long)p.uidKey, p.message);
}

// --- Запись собранного уведомления в /nav.log -------------------------------
// Датасет для парсера манёвров (P4). Одна строка на уведомление, по порядку
// появления: uid, событие, категория, флаги и все тексты полями key=значение.
// Байты, ломающие построчный формат (переводы строк, '|'), заменяются
// пробелом; '=' внутри текста не трогаем. Пока фильтра нет (этап P4): пишется
// всё, журнал не должен уезжать с устройства до включения cfg_nav_apps
// (AP по умолчанию выключен, выгрузка ручная).

void navEscaped(char* dst, size_t cap, const char* src) {
  size_t j = 0;
  if (src) {
    for (size_t i = 0; src[i] && j + 1 < cap; i++) {
      const char ch = src[i];
      dst[j++] = (ch == '\r' || ch == '\n' || ch == '\t' || ch == '|') ? ' ' : ch;
    }
  }
  dst[j] = '\0';
}

// Добавить к строке поле " key=<экранированный текст>|". При нехватке места
// вписывает сколько влезает и ставит '+' на месте последнего символа строки:
// обрезанное поле видно сразу, а не превращается в потерянное.
void navField(char* line, size_t cap, size_t& used, bool& truncated,
              const char* key, const char* val) {
  if (truncated || used + 2 >= cap) {
    truncated = true;
    return;
  }
  // Экранированный текст не длиннее исходного (замены по одному байту).
  char esc[260];  // самый длинный атрибут — message, 256 байт
  navEscaped(esc, sizeof(esc), val);
  const int need = snprintf(line + used, cap - used, " %s=%s|", key, esc);
  if (need <= 0) {
    truncated = true;
    return;
  }
  if (used + (size_t)need < cap) {
    used += (size_t)need;  // поле поместилось целиком
  } else {
    used = cap - 2;        // строку обрезали по границе буфера
    line[used] = '+';      // маркер обрезки вместо последнего символа
    line[used + 1] = '\0';
    truncated = true;
  }
}

// Одна строка NAVD в /nav.log. Буфер 512 байт: maneuver-тексты короткие, но
// полный message (до 256 байт) плюс app/title/sub помещается целиком;
// сверх того обрезается с маркером '+', а не теряется. Буфер оправдан:
// стек ancsTask поднят до 6144, а storage_nav_log() принимает до 512 байт.
void navLogNote(const Pending& p) {
  char line[512];
  size_t used = (size_t)snprintf(line, sizeof(line),
                                 "NAVD uid=%lu ev=%u cat=%u cnt=%u flags=%02X",
                                 (unsigned long)p.uidKey, (unsigned)p.event,
                                 (unsigned)p.category, (unsigned)p.count,
                                 (unsigned)p.flags);
  bool truncated = false;
  navField(line, sizeof(line), used, truncated, "app", p.app);
  navField(line, sizeof(line), used, truncated, "title", p.title);
  navField(line, sizeof(line), used, truncated, "sub", p.subtitle);
  navField(line, sizeof(line), used, truncated, "msg", p.message);
  storage_nav_log("%s", line);
}

void publish(const Pending& p) {
  AncsNote n = {};
  n.uid = p.uidKey;
  n.atMs = p.atMs;
  n.event = p.event;
  n.category = p.category;
  n.count = p.count;
  n.flags = p.flags;
  n.complete = (p.got & GOT_ALL) == GOT_ALL;
  copyText(n.app, sizeof(n.app), p.app);
  copyText(n.title, sizeof(n.title), p.title);
  copyText(n.subtitle, sizeof(n.subtitle), p.subtitle);
  copyText(n.message, sizeof(n.message), p.message);
  logNote(p);
  navLogNote(p);
  portENTER_CRITICAL(&stateMux);
  notes[noteHead] = n;
  noteHead = (noteHead + 1) % ANCS_MAX_NOTES;
  if (noteCount < ANCS_MAX_NOTES) noteCount++;
  noteTotal++;
  portEXIT_CRITICAL(&stateMux);
}

// UTF-8 из iPhone кладётся как есть; перевод строк и кавычки заменяем, чтобы
// журнал оставался построчным.
void appendText(char* dst, size_t cap, size_t& len, const uint8_t* src, size_t n) {
  size_t i = 0;
  while (i < n && len + 1 < cap) {
    const uint8_t ch = src[i++];
    dst[len++] = (ch == '\r' || ch == '\n' || ch == '"') ? ' ' : (char)ch;
  }
  dst[len] = '\0';
}

void appendAttr(Pending& p, uint8_t attr, const uint8_t* data, size_t len) {
  switch (attr) {
    case ATTR_APP:
      appendText(p.app, sizeof(p.app), p.appLen, data, len);
      p.got |= GOT_APP;
      break;
    case ATTR_TITLE:
      appendText(p.title, sizeof(p.title), p.titleLen, data, len);
      p.got |= GOT_TITLE;
      break;
    case ATTR_SUBTITLE:
      appendText(p.subtitle, sizeof(p.subtitle), p.subLen, data, len);
      p.got |= GOT_SUB;
      break;
    case ATTR_MESSAGE:
      appendText(p.message, sizeof(p.message), p.msgLen, data, len);
      p.got |= GOT_MSG;
      break;
    default:
      // MessageSize/Date/метки действий в слот не пишутся — для спайка важны
      // первые четыре атрибута.
      break;
  }
}

// ---------- Колбэки NimBLE (выполняются в задаче хоста) ----------

void notifCB(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  if (len < 8) return;
  portENTER_CRITICAL(&nsMux);
  const size_t next = (nsWrite + 1) % ANCS_NS_RING;
  if (next != nsRead) {
    memcpy(nsRing[nsWrite], data, 8);
    nsWrite = next;
    nsTotal++;
  } else {
    nsDropped++;
  }
  portEXIT_CRITICAL(&nsMux);
}

void dataCB(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  if (!len) return;
  portENTER_CRITICAL(&dsMux);
  const size_t next = (dsWrite + 1) % ANCS_DS_RING;
  if (next != dsRead) {
    DsChunk& c = dsRing[dsWrite];
    c.len = len > ANCS_DS_MAX ? ANCS_DS_MAX : (uint16_t)len;
    memcpy(c.data, data, c.len);
    dsWrite = next;
    dsTotal++;
  } else {
    dsDropped++;
  }
  portEXIT_CRITICAL(&dsMux);
}

bool advertisesAncs(const NimBLEAdvertisedDevice* d) {
  if (!d->haveServiceUUID()) return false;
  for (int i = 0; i < d->getServiceUUIDCount(); i++) {
    if (uuidIs(d->getServiceUUID(i), UUID_ADV_SVC)) return true;
  }
  return false;
}

// Список всегда отсортирован по убыванию RSSI — как у ELM, чтобы ближайшие
// телефоны были первыми.
void recordFound(const NimBLEAdvertisedDevice* d, bool ancs) {
  const String addr = String(d->getAddress().toString().c_str());
  if (!addr.length()) return;
  std::string name = d->haveName() ? d->getName() : "";
  if (name.empty()) name = "<unknown>";

  portENTER_CRITICAL(&stateMux);
  int idx = -1;
  for (size_t i = 0; i < foundCount; i++) {
    if (strcmp(found[i].address, addr.c_str()) == 0) {
      idx = (int)i;
      break;
    }
  }
  if (idx < 0) {
    if (foundCount < ANCS_MAX_FOUND) {
      idx = (int)foundCount++;
    } else {
      int weakest = 0;
      for (size_t i = 1; i < foundCount; i++) {
        if (found[i].rssi < found[weakest].rssi) weakest = (int)i;
      }
      idx = weakest;
    }
  }
  copyText(found[idx].address, sizeof(found[idx].address), addr.c_str());
  copyText(found[idx].name, sizeof(found[idx].name), name.c_str());
  found[idx].rssi = d->getRSSI();
  found[idx].ancs = ancs;
  if (ancs) ancsFound++;

  while (idx > 0 && found[idx].rssi > found[idx - 1].rssi) {
    const AncsScanEntry tmp = found[idx - 1];
    found[idx - 1] = found[idx];
    found[idx] = tmp;
    idx--;
  }
  while (idx + 1 < (int)foundCount && found[idx].rssi < found[idx + 1].rssi) {
    const AncsScanEntry tmp = found[idx + 1];
    found[idx + 1] = found[idx];
    found[idx] = tmp;
    idx++;
  }
  portEXIT_CRITICAL(&stateMux);
}

class AncsScanCB : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* d) override {
    const bool ancs = advertisesAncs(d);
    recordFound(d, ancs);
    if (!ancs || !autoConn || connecting || connected) return;
    // Само подключение делает ancs_loop(): connect() блокируется, а адрес и тип
    // нужно успеть скопировать, пока устройство живёт внутри onResult().
    portENTER_CRITICAL(&stateMux);
    copyText(targetAddr, sizeof(targetAddr), d->getAddress().toString().c_str());
    targetRandom = d->getAddress().getType() == BLE_ADDR_RANDOM;
    portEXIT_CRITICAL(&stateMux);
    NimBLEDevice::getScan()->stop();
    reqConnect = true;
  }

  void onScanEnd(const NimBLEScanResults&, int) override {
    scanRunning = false;
    scanDone = true;
  }
};
AncsScanCB ancsScanCB;

class AncsClientCB : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient*) override { SD_LOGln("[ANCS] link up"); }
  void onConnectFail(NimBLEClient*, int reason) override {
    SD_LOG("[ANCS] connect fail %d\n", reason);
    linkFailed = true;
    linkFailedReason = reason;
  }
  void onDisconnect(NimBLEClient*, int reason) override {
    SD_LOG("[ANCS] link down %d\n", reason);
    linkLost = true;
    linkLostReason = reason;
  }
};
AncsClientCB ancsClientCB;

// ---------- Работа с GATT (только ancsTask) ----------

// После обрыва слоты с незапрошенными атрибутами бесполезны: уведомление
// придёт заново уже в другой сессии, а старый UID только займёт место.
void clearPending() {
  for (size_t i = 0; i < ANCS_MAX_PENDING; i++) pend[i] = Pending();
}

void clearGatt() {
  chrNotif = nullptr;
  chrControl = nullptr;
  chrData = nullptr;
}

void teardownLink(const char* why) {
  if (cli) {
    if (cli->isConnected()) {
      cli->disconnect();
    } else if (!cliFromServer && connecting) {
      cli->cancelConnect();
    }
    // Клиента, созданного NimBLEServer::getClient(), здесь не удаляем: разбор
    // DISCONNECT идёт в задаче хоста, и deleteClient() из ancsTask оставил бы
    // в её стеке висячий указатель. Следующий getClient() переиспользует объект.
  }
  cli = nullptr;
  cliFromServer = false;
  connected = false;
  connecting = false;
  gattSubscribed = false;
  nameRead = false;
  peerConn = 0xFFFF;
  clearGatt();
  clearPending();
  portENTER_CRITICAL(&stateMux);
  linkedValid = false;
  portEXIT_CRITICAL(&stateMux);
  if (why) storage_log("ANCS link off: %s", why);
}

// Полный discovery таблицы GATT телефона: без него не понять, что именно отдал
// iPhone. В журнал пишутся только характеристики с notify/write, не больше
// двенадцати на сервис — строки дорогие.
bool pickAncsChars(NimBLEClient* c) {
  bool hasNs = false, hasCp = false, hasDs = false;
  for (auto* svc : c->getServices(true)) {
    const String su = uuidCompact(svc->getUUID());
    size_t logged = 0;
    for (auto* ch : svc->getCharacteristics(true)) {
      const String u = uuidCompact(ch->getUUID());
      const bool n = ch->canNotify() || ch->canIndicate();
      const bool w = ch->canWrite() || ch->canWriteNoResponse();
      if (u == UUID_NOTIF_SRC) chrNotif = ch, hasNs = true;
      if (u == UUID_CTRL_POINT) chrControl = ch, hasCp = true;
      if (u == UUID_DATA_SRC) chrData = ch, hasDs = true;
      if ((n || w) && logged < 12) {
        storage_log("GATT %s/%s n=%d w=%d", su.c_str(), u.c_str(), n ? 1 : 0, w ? 1 : 0);
        logged++;
      }
    }
  }
  storage_log("ANCS CHARS ns=%d cp=%d ds=%d", hasNs ? 1 : 0, hasCp ? 1 : 0, hasDs ? 1 : 0);
  return hasNs && hasCp && hasDs;
}

bool subscribeAll() {
  bool ok = true;
  if (chrNotif && !chrNotif->subscribe(chrNotif->canNotify(), notifCB, true)) ok = false;
  if (chrData && !chrData->subscribe(chrData->canNotify(), dataCB, true)) ok = false;
  storage_log("ANCS SUB ns=%d ds=%d ok=%d", chrNotif ? 1 : 0, chrData ? 1 : 0, ok ? 1 : 0);
  return ok;
}

bool writeCp(const uint8_t* bytes, size_t len, const char* what, uint8_t tag) {
  if (!chrControl) return false;
  if (cmdLogged < ANCS_CMD_LOG_MAX) {
    cmdLogged++;
    storage_log("ANCS CMD %s tag=%u %02X %02X %02X %02X %02X %02X %02X", what, (unsigned)tag,
                bytes[0], len > 1 ? bytes[1] : 0, len > 2 ? bytes[2] : 0,
                len > 3 ? bytes[3] : 0, len > 4 ? bytes[4] : 0, len > 5 ? bytes[5] : 0,
                len > 6 ? bytes[6] : 0);
  }
  const bool ok = chrControl->writeValue(bytes, len, true);
  if (!ok) {
    storage_log("ANCS CMD %s write fail", what);
    // Подписки могли подняться раньше спаривания, и тогда Control Point
    // отвечает Insufficient Authentication на каждую запись. Единственный
    // правильный момент для security request — прямо здесь: pumpGatt() после
    // SUBSCRIBED больше не зовётся, и без этого запроса attr-конвейер стоит
    // «вечно write fail» (видно на живом iPhone 2026-12-02: NAVS идут, а
    // ответы NAVD приходят только на ранее запрошенные атрибуты чужих UID).
    const uint32_t now = millis();
    if (peerConn != 0xFFFF && (int32_t)(now - lastSecurityMs) >= 5000) {
      lastSecurityMs = now;
      const bool sec = NimBLEDevice::startSecurity(peerConn);
      storage_log("ANCS security=%d handle=%u (write fail)", sec ? 1 : 0,
                  (unsigned)peerConn);
    }
  }
  cmdSent++;
  return ok;
}

// Запрашиваем четыре атрибута уведомления. Для title/subtitle/message
// спецификация требует двухбайтовую максимальную длину после id атрибута.
void requestAttrs(Pending& p) {
  const uint8_t attrs[] = {ATTR_APP, ATTR_TITLE, ATTR_SUBTITLE, ATTR_MESSAGE};
  for (uint8_t a : attrs) {
    uint8_t buf[8];
    size_t n = 0;
    buf[n++] = CMD_GET_NOTE_ATTRS;
    putUid(buf + n, p);
    n += 4;
    buf[n++] = a;
    if (a != ATTR_APP) {
      buf[n++] = (uint8_t)(ANCS_ATTR_LEN & 0xFF);
      buf[n++] = (uint8_t)((ANCS_ATTR_LEN >> 8) & 0xFF);
    }
    writeCp(buf, n, "getattr", a);
  }
  p.requested = true;
  p.requestedAt = millis();
  p.attempts++;
}

void performAction(const Pending& p, uint8_t action) {
  uint8_t buf[6];
  buf[0] = CMD_PERFORM_ACTION;
  putUid(buf + 1, p);
  buf[5] = action;
  writeCp(buf, sizeof(buf), action == ACTION_HIDE ? "hide" : "action", action);
}

// ---------- Шаги режима ----------

void resetCaptures() {
  portENTER_CRITICAL(&nsMux);
  nsRead = nsWrite = 0;
  portEXIT_CRITICAL(&nsMux);
  portENTER_CRITICAL(&dsMux);
  dsRead = dsWrite = 0;
  portEXIT_CRITICAL(&dsMux);
  portENTER_CRITICAL(&stateMux);
  noteHead = 0;
  noteCount = 0;
  foundCount = 0;
  ancsFound = 0;
  portEXIT_CRITICAL(&stateMux);
  for (size_t i = 0; i < ANCS_MAX_PENDING; i++) pend[i] = Pending();
  // Счётчики тоже с нуля: строка ANCSSTAT должна описывать текущий заход, а не
  // накопленное с загрузки.
  nsTotal = dsTotal = 0;
  nsDropped = dsDropped = cmdSent = noteTotal = 0;
}

// Входящее подключение iPhone к нашей рекламе — штатный путь ANCS: прибор
// остаётся peripheral, но GATT-клиентом выступает он же. Адрес и conn_handle
// нужны в ancs_loop(), поэтому слушатель GAP только копирует их и поднимает
// флаг. Разбор соединения и security — в ancsTask.
int gapEvent(ble_gap_event* event, void*) {
  if (!enabled || !event) return 0;
  switch (event->type) {
    case BLE_GAP_EVENT_CONNECT: {
      if (event->connect.status != 0 || connecting || connected) break;
      // Событие приносит только conn_handle, адрес берём из описания соединения.
      ble_gap_conn_desc desc = {};
      if (ble_gap_conn_find(event->connect.conn_handle, &desc) != 0) break;
      const NimBLEAddress peer(desc.peer_id_addr);
      copyText(peerAddr, sizeof(peerAddr), peer.toString().c_str());
      peerAddrType = peer.getType();
      peerConn = event->connect.conn_handle;
      peerUp = true;
      break;
    }
    case BLE_GAP_EVENT_DISCONNECT:
      if (connected) {
        // Обрыв входящего соединения (штатный путь) и созданного нами клиента
        // (поиск по рекламе) приходит сюда одинаково.
        linkLostReason = event->disconnect.reason;
        linkLost = true;
      } else if (!connecting) {
        peerDown = true;
      }
      break;
    default:
      break;
  }
  return 0;
}

bool hookGap() {
  if (gapHooked) return true;
  gapHooked = NimBLEDevice::setCustomGapHandler(&gapEvent, nullptr);
  storage_log("ANCS gap listener=%d", gapHooked ? 1 : 0);
  return gapHooked;
}

// GATT-сервер надо поднять до первой рекламы. NimBLEAdvertising::start() при
// наличии сервера зовёт NimBLEServer::start() -> resetGATT() -> ble_svc_gap_init();
// внутри ble_gatts_reset()/ble_gatts_start() первым делом проверяется
// ble_gatts_mutable(): при активном скане, рекламе, connect или живом соединении
// они возвращают EBUSY, и SYSINIT_PANIC_ASSERT в ble_svc_gap_init() роняет стек.
// Поэтому состояние проверяем по самому стеку, а не только по своим флагам:
// скан от ELM cleanupLink() не останавливает, а disconnect() завершается
// асинхронно.
bool radioIdleForGatt() {
  if (ble_gap_adv_active() || ble_gap_disc_active() || ble_gap_conn_active()) return false;
  for (uint16_t h = 0; h < CONFIG_BT_NIMBLE_MAX_CONNECTIONS; h++) {
    ble_gap_conn_desc desc;
    if (ble_gap_conn_find(h, &desc) == 0) return false;  // есть живое соединение
  }
  return true;
}

bool ensureServer() {
  if (serverReady) return true;
  if (!srv || connecting || connected) return false;
  // Скан ELM мог остаться активным: тогда его надо снять, иначе сервер не
  // стартует никогда.
  NimBLEScan* scan = NimBLEDevice::getScan();
  if (!scanRunning && scan && scan->isScanning()) scan->stop();
  if (!radioIdleForGatt()) return false;
  const uint32_t now = millis();
  if ((int32_t)(now - lastServerTryMs) < 500) return false;
  lastServerTryMs = now;
  serverReady = srv->start();
  storage_log("ANCS server start=%d", serverReady ? 1 : 0);
  return serverReady;
}

void startAdvertise() {
  const uint32_t now = millis();
  // Без ограничения ветка «не подключены» звала бы это каждые 4 мс, а неудачный
  // adv->start() заполнил бы журнал строками.
  if ((int32_t)(now - lastAdvMs) < (int32_t)ANCS_SCAN_GAP_MS) return;
  hookGap();
  // Пока сервер не поднялся (например, ELM ещё не отпустил скан), паузу не
  // отсчитываем: иначе первая реклама уехала бы на 7 с вперёд.
  if (!ensureServer()) return;
  lastAdvMs = now;
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  if (!adv) {
    storage_log("ANCS adv: no advertising object");
    return;
  }
  // «Настройки → Bluetooth» на iPhone показывают не любой connectable-прибор, а
  // только похожий на стандартный аксессуар: у него в рекламе есть adopted-сервис
  // и appearance. Одного ANCS-solicitation (AD 0x15) Settings не хватает —
  // проверено на железе: пакет уходил в эфир (active=1), а телефон молчал.
  // Поэтому в основной пакет идут флаги, 16-битный HID (0x1812), appearance
  // GENERIC_HID (0x03C0) и имя: 3 + 4 + 4 + 11 = 22 байта из 31. Ровно тот же
  // набор использует официальный пример esp-idf ble_ancs; он тоже ничего не
  // реализует поверх HID, iOS просто показывает прибор и даёт подключиться.
  //
  // ANCS-solicitation (18 байт) остаётся в scan response: для Settings он не
  // нужен, но это метка ANCS для активного сканирования и диагностики.
  static const uint8_t kHidService[4] = {
      0x03, 0x03,  // длина AD-поля и тип: complete list of 16-bit Service UUIDs
      0x12, 0x18,  // 0x1812 Human Interface Device
  };
  static const uint8_t kAncsSolicit[18] = {
      0x11,              // длина AD-поля: type + 16 байт UUID
      0x15,              // 128-bit Service Solicitation
      0xD0, 0x00, 0x2D, 0x12, 0x1E, 0x4B, 0x0F, 0xA4,  // 7905F431-B5CE-4E99-
      0x99, 0x4E, 0xCE, 0xB5, 0x31, 0xF4, 0x05, 0x79,  // A40F-4B1E122D00D0 LE
  };
  NimBLEAdvertisementData data;
  data.setFlags(0x06);  // LE General Discoverable + BR/EDR not supported
  data.addData(kHidService, sizeof(kHidService));
  data.setAppearance(0x03C0);  // Generic HID
  data.setName("SmartDash");
  NimBLEAdvertisementData resp;
  resp.addData(kAncsSolicit, sizeof(kAncsSolicit));
  // Явно фиксируем режимы: если в сборке выключен peripheral, NimBLEAdvertising
  // создаётся с conn_mode=NON, и iPhone не увидит устройство как подключаемое.
  adv->setConnectableMode(BLE_GAP_CONN_MODE_UND);
  adv->setDiscoverableMode(BLE_GAP_DISC_MODE_GEN);
  adv->enableScanResponse(true);
  const bool okData = adv->setAdvertisementData(data);
  const bool okResp = adv->setScanResponseData(resp);
  if (!adv->start(0)) {
    storage_log("ANCS adv start failed data=%d rsp=%d", okData ? 1 : 0, okResp ? 1 : 0);
    return;
  }
  advertising = true;
  setStatus(AncsStatus::Advertising);
  // Диагностика: без неё не видно, дошёл ли пакет до контроллера и идёт ли он
  // в эфир; isAdvertising() читает ble_gap_adv_active() напрямую.
  char hex[80];
  char rspHex[80];
  size_t hn = 0;
  size_t rn = 0;
  for (uint8_t b : data.getPayload()) {
    if (hn + 3 >= sizeof(hex)) break;
    snprintf(hex + hn, sizeof(hex) - hn, "%02X", b);
    hn += 2;
  }
  hex[hn] = 0;
  for (uint8_t b : resp.getPayload()) {
    if (rn + 3 >= sizeof(rspHex)) break;
    snprintf(rspHex + rn, sizeof(rspHex) - rn, "%02X", b);
    rn += 2;
  }
  rspHex[rn] = 0;
  storage_log("ANCS adv on name=SmartDash data=%d rsp=%d adv=%u rsp=%u active=%d addr=%s hex=%s rsphex=%s",
              okData ? 1 : 0, okResp ? 1 : 0,
              (unsigned)data.getPayload().size(), (unsigned)resp.getPayload().size(),
              adv->isAdvertising() ? 1 : 0,
              NimBLEDevice::getAddress().toString().c_str(), hex, rspHex);
}

void startScan(const char* why) {
  const uint32_t now = millis();
  if (scanRunning || (int32_t)(now - lastScanMs) < (int32_t)ANCS_SCAN_GAP_MS) return;
  lastScanMs = now;
  NimBLEScan* scan = NimBLEDevice::getScan();
  // ELM мог оставить запущенный скан: освобождаем объект до того, как ставим
  // свои колбэки, иначе start() вернёт BLE_HS_EBUSY.
  scan->stop();
  // Объект сканирования на устройстве один: ELM вернёт свои колбэки при снятии
  // паузы (useOwnScan в elm327.cpp), здесь забираем его себе.
  scan->setScanCallbacks(&ancsScanCB, false);
  scan->setActiveScan(true);
  scan->setInterval(45);
  scan->setWindow(15);
  portENTER_CRITICAL(&stateMux);
  foundCount = 0;
  ancsFound = 0;
  portEXIT_CRITICAL(&stateMux);
  if (!scan->start(ANCS_SCAN_MS, false)) {
    storage_log("ANCS scan busy (%s)", why);
    return;
  }
  scanRunning = true;
  setStatus(Scanning);
  storage_log("ANCS scan start (%s)", why);
}

bool connectTo(const char* addr, bool random, const char* why) {
  if (!addr || !addr[0]) {
    storage_log("ANCS connect: no target (%s)", why);
    return false;
  }
  if (connecting) {
    storage_log("ANCS connect: attempt in flight");
    return false;
  }
  const NimBLEAddress target(addr, random ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC);
  cli = NimBLEDevice::getClientByPeerAddress(target);
  if (!cli) cli = NimBLEDevice::getDisconnectedClient();
  if (!cli) {
    if (NimBLEDevice::getCreatedClientCount() >= NIMBLE_MAX_CONNECTIONS) {
      storage_log("ANCS connect: no free client");
      return false;
    }
    cli = NimBLEDevice::createClient();
    cli->setClientCallbacks(&ancsClientCB, false);
    cli->setConnectionParams(24, 40, 0, 200);
    cli->setConnectTimeout(ANCS_CONNECT_TIMEOUT_MS);
  }
  cliFromServer = false;
  connecting = true;
  gattSubscribed = false;
  nameRead = false;
  clearGatt();
  connectStartedAt = millis();
  setStatus(Connecting);
  storage_log("ANCS connect addr=%s type=%d (%s)", addr, (int)(random ? 1 : 0), why);
  if (!cli->connect(target, true, true, true)) {
    connecting = false;
    storage_log("ANCS connect rejected by NimBLE addr=%s", addr);
    setStatus(Advertising);
    return false;
  }
  return true;
}

void finishConnect() {
  char addr[24];
  portENTER_CRITICAL(&stateMux);
  copyText(addr, sizeof(addr), targetAddr);
  portEXIT_CRITICAL(&stateMux);

  connecting = false;
  connected = true;
  gattSubscribed = false;
  gattRetryAt = 0;
  peerConn = cli->getConnHandle();
  const uint16_t mtu = cli->getMTU();
  storage_log("ANCS link up addr=%s mtu=%u via=%s", addr, (unsigned)mtu,
              cliFromServer ? "iphone" : "scan");
  if (advertising) {
    NimBLEDevice::stopAdvertising();
    advertising = false;
  }
  setStatus(Connecting);
}

// Подписки поднялись: с этого момента приходят Notification Source и Data Source.
void markLinked(const char* addr, bool rnd, uint16_t mtu) {
  portENTER_CRITICAL(&stateMux);
  copyText(linked.address, sizeof(linked.address), addr);
  // Имя уже прочитано из 0x2A00 или сохранено в NVS — не затираем его
  // <unknown>: markLinked() вызывается повторно при переподписке.
  if (!nameRead) {
    const String saved = storage_get_last_phone_name();
    copyText(linked.name, sizeof(linked.name),
             saved.length() ? saved.c_str() : "<unknown>");
  }
  for (size_t i = 0; i < foundCount; i++) {
    if (strcmp(found[i].address, addr) == 0 && !nameRead) {
      copyText(linked.name, sizeof(linked.name), found[i].name);
      linked.rssi = found[i].rssi;
      break;
    }
  }
  linked.mtu = mtu;
  linked.sinceMs = millis();
  linked.addrType = rnd ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC;
  linked.typeKnown = true;
  linkedValid = true;
  portEXIT_CRITICAL(&stateMux);

  setStatus(Linked);
  storage_log("ANCS SUBSCRIBED name=%s addr=%s", linked.name, addr);
  const String name = String(linked.name);
  if (name != "<unknown>" && name.length()) storage_save_last_phone_name(name);
  storage_save_last_phone(String(addr));
  storage_save_last_phone_type(rnd ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC);
}

// Имя телефона iPhone в рекламе не шлёт, поэтому на входящем линке его берём
// из Device Name (0x2A00) сервиса Generic Access — после спаривания чтение
// разрешено. Блокирующий read допустим: ancsTask, единожды за соединение.
void readPeerName() {
  if (nameRead || !cli || !connected) return;
  NimBLERemoteService* gap = cli->getService(NimBLEUUID((uint16_t)0x1800));
  if (gap) {
    NimBLERemoteCharacteristic* chr = gap->getCharacteristic(NimBLEUUID((uint16_t)0x2A00));
    if (chr) {
      const NimBLEAttValue v = chr->readValue();
      if (v.length() > 0 && v.length() < sizeof(((AncsPhoneInfo*)0)->name)) {
        char nm[40];
        copyText(nm, sizeof(nm), v.c_str());
        portENTER_CRITICAL(&stateMux);
        copyText(linked.name, sizeof(linked.name), nm);
        portEXIT_CRITICAL(&stateMux);
        storage_log("ANCS PHONE NAME name=%s", nm);
        storage_save_last_phone_name(String(nm));
        nameRead = true;  // прочитали — запоминаем на всё соединение
      }
    }
  }
}

// Discovery и подписки повторяются, пока не получится. Причина отказа — штатная:
// все характеристики ANCS требуют шифрования, и iPhone отвечает на ATT-запрос
// Insufficient Authentication. По ANCS spec спаривание нельзя начинать заранее:
// сначала отказ ATT, потом security request. После подтверждения на телефоне
// (и разрешения уведомлений) повтор проходит.
void requestSecurity(uint32_t now) {
  if (peerConn == 0xFFFF) return;
  if ((int32_t)(now - lastSecurityMs) < 5000) return;  // не спамить pairing
  lastSecurityMs = now;
  const bool ok = NimBLEDevice::startSecurity(peerConn);
  storage_log("ANCS security=%d handle=%u", ok ? 1 : 0, (unsigned)peerConn);
}

void pumpGatt() {
  if (gattSubscribed || !cli || !connected) return;
  const uint32_t now = millis();
  if ((int32_t)(now - gattRetryAt) < 0) return;
  gattRetryAt = now + 2000;

  if (!chrNotif || !chrControl || !chrData) {
    if (!pickAncsChars(cli)) {
      storage_log("ANCS pump: ANCS нет, security request");
      requestSecurity(now);
      return;
    }
  }
  if (subscribeAll()) {
    gattSubscribed = true;
    char addr[24];
    bool rnd = false;
    portENTER_CRITICAL(&stateMux);
    copyText(addr, sizeof(addr), targetAddr);
    rnd = targetRandom;
    portEXIT_CRITICAL(&stateMux);
    markLinked(addr, rnd, cli->getMTU());
    return;
  }
  storage_log("ANCS pump: subscribe fail, security request");
  requestSecurity(now);
}

void handleLinkLost() {
  linkLost = false;
  storage_log("ANCS link lost reason=%d", linkLostReason);
  connected = false;
  connecting = false;
  gattSubscribed = false;
  nameRead = false;
  clearGatt();
  clearPending();
  // Ни srv->deleteClient(), ни delete cli: объект клиента сервера живёт до
  // следующего getClient(), иначе задача хоста может ещё держать его указатель.
  cli = nullptr;
  cliFromServer = false;
  peerConn = 0xFFFF;
  portENTER_CRITICAL(&stateMux);
  linkedValid = false;
  portEXIT_CRITICAL(&stateMux);
  lastAdvMs = 0;  // рекламу для повторного подключения поднимаем сразу
  setStatus(Advertising);
}

void handlePeerUp() {
  peerUp = false;
  portENTER_CRITICAL(&stateMux);
  copyText(targetAddr, sizeof(targetAddr), peerAddr);
  targetRandom = peerAddrType == BLE_ADDR_RANDOM;
  portEXIT_CRITICAL(&stateMux);
  storage_log("ANCS peer connected addr=%s type=%d", peerAddr, (int)peerAddrType);
  if (!autoConn || connected || connecting) return;
  if (!srv) {
    storage_log("ANCS peer: no server");
    return;
  }
  const uint16_t handle = peerConn;
  // Клиент поверх уже установленного соединения: GAP-роль у нас peripheral
  // (iPhone подключился сам), но GATT-клиент — мы, и ANCS-сервис на телефоне
  // виден именно на этом линке. connectTo() здесь не нужен и вреден: телефон
  // сейчас не рекламируется как подключаемый peripheral.
  cli = srv->getClient(handle);
  if (!cli) {
    storage_log("ANCS peer: getClient failed");
    return;
  }
  cliFromServer = true;
  connecting = true;
  connectStartedAt = millis();
  gattSubscribed = false;
  gattRetryAt = 0;
  nameRead = false;  // у каждого нового линка имя читается заново
  clearGatt();
  // Скан и реклама больше не нужны: линк уже есть, а активный скан забрал бы
  // окна у соединения.
  NimBLEDevice::getScan()->stop();
  scanRunning = false;
  setStatus(Connecting);
  storage_log("ANCS using incoming link handle=%u", (unsigned)handle);
}

void drainNs() {
  uint8_t ev[8];
  for (;;) {
    portENTER_CRITICAL(&nsMux);
    if (nsRead == nsWrite) {
      portEXIT_CRITICAL(&nsMux);
      break;
    }
    memcpy(ev, nsRing[nsRead], 8);
    nsRead = (nsRead + 1) % ANCS_NS_RING;
    portEXIT_CRITICAL(&nsMux);

    const uint8_t* uid4 = ev + 4;
    storage_log("NAVS raw=%02X %02X %02X %02X %02X %02X %02X %02X", (unsigned)ev[0],
                (unsigned)ev[1], (unsigned)ev[2], (unsigned)ev[3], (unsigned)ev[4], (unsigned)ev[5],
                (unsigned)ev[6], (unsigned)ev[7]);
    // Событие в /nav.log — в момент прихода, а не в момент сбора атрибутов:
    // для датасета важен именно интервал между уведомлениями (как часто
    // приложение обновляет расстояние до манёвра). UID — тот же ключ, что в
    // NAVD-строке (старший байт первым).
    storage_nav_log("NAVS uid=%lu ev=%u cat=%u cnt=%u flags=%02X",
                    (unsigned long)uidOf(uid4), (unsigned)ev[1], (unsigned)ev[2],
                    (unsigned)ev[3], (unsigned)ev[0]);

    int order = 0;
    Pending* p = findPending(uid4, &order);
    if (ev[1] == EVENT_REMOVED) {
      if (p) {
        storage_log("NAVS removed uid=%lu", (unsigned long)p->uidKey);
        publish(*p);
        p->used = false;
      }
      continue;
    }
    if (!p) {
      p = allocPending();
      p->used = true;
      memcpy(p->uidRaw, uid4, 4);
      p->uidKey = uidOf(uid4);
      p->atMs = millis();
    }
    p->event = ev[1];
    p->category = ev[2];
    p->count = ev[3];
    p->flags = ev[0];
    if (!p->requested) requestAttrs(*p);
  }
}

void drainDs() {
  DsChunk c;
  for (;;) {
    portENTER_CRITICAL(&dsMux);
    if (dsRead == dsWrite) {
      portEXIT_CRITICAL(&dsMux);
      break;
    }
    c = dsRing[dsRead];
    dsRead = (dsRead + 1) % ANCS_DS_RING;
    portEXIT_CRITICAL(&dsMux);

    if (c.len < 8) {
      storage_log("ANCS DS short len=%u", (unsigned)c.len);
      continue;
    }
    const uint16_t declared = (uint16_t)c.data[6] | ((uint16_t)c.data[7] << 8);
    int order = 0;
    Pending* p = findPending(c.data + 1, &order);
    if (!p) {
      storage_log("NAVD uid=%lu attr=%u len=%u no-slot", (unsigned long)uidOf(c.data + 1),
                  (unsigned)c.data[5], (unsigned)declared);
      continue;
    }
    if (!uidOrderKnown) {
      uidOrderKnown = true;
      uidFlip = order == 1;
      storage_log("ANCS UID order=%s", order == 1 ? "reversed" : "as-sent");
    }
    storage_log("NAVD uid=%lu attr=%u len=%u real=%u", (unsigned long)p->uidKey,
                (unsigned)c.data[5], (unsigned)declared, (unsigned)(c.len - 8));
    appendAttr(*p, c.data[5], c.data + 8, c.len - 8);
    if ((p->got & GOT_ALL) == GOT_ALL) {
      publish(*p);
      p->used = false;
    }
  }
}

// Если от одного уведомления атрибуты не пришли ни разу, пробуем обратный
// порядок байт UID. Это и есть ответ на главный вопрос спайка, и он получается
// автоматически, без перепрошивки.
void checkPendingTimeouts() {
  const uint32_t now = millis();
  for (size_t i = 0; i < ANCS_MAX_PENDING; i++) {
    Pending& p = pend[i];
    if (!p.used || !p.requested) continue;
    if ((int32_t)(now - p.requestedAt) < (int32_t)ANCS_ATTR_TIMEOUT_MS) continue;
    if ((p.got & GOT_ALL) == GOT_ALL) {
      publish(p);
      p.used = false;
      continue;
    }
    if (!uidOrderKnown && !uidFlip && p.attempts == 1) {
      uidFlip = true;
      p.requested = false;
      storage_log("ANCS UID order flipped (try reversed bytes)");
      requestAttrs(p);
      continue;
    }
    // Первая попытка могла попасть в окно подъёма спаривания: writeValue в
    // Control Point возвращает fail до security, ответы не приходят. Две
    // повторные попытки с интервалом таймаута закрывают это окно — на живом
    // iPhone (2026-12-02) один таймаут публиковал пустую заметку, хотя
    // pairing поднимался на 1-2 с позже.
    if (p.attempts < 3) {
      p.requested = false;
      storage_log("ANCS ATTR retry uid=%lu got=%02X attempts=%u",
                  (unsigned long)p.uidKey, (unsigned)p.got, (unsigned)p.attempts);
      requestAttrs(p);
      continue;
    }
    storage_log("ANCS ATTR timeout uid=%lu got=%02X attempts=%u", (unsigned long)p.uidKey,
                (unsigned)p.got, (unsigned)p.attempts);
    publish(p);
    p.used = false;
  }
}

void printInfo() {
  char addr[24];
  char name[40];
  bool hasLink = false;
  uint16_t mtu = 0;
  size_t n = 0;
  AncsScanEntry list[ANCS_MAX_FOUND];
  portENTER_CRITICAL(&stateMux);
  hasLink = linkedValid;
  copyText(addr, sizeof(addr), linked.address);
  copyText(name, sizeof(name), linked.name);
  mtu = linked.mtu;
  n = foundCount < ANCS_MAX_FOUND ? foundCount : ANCS_MAX_FOUND;
  for (size_t i = 0; i < n; i++) list[i] = found[i];
  portEXIT_CRITICAL(&stateMux);

  Serial.printf("ANCS: state=%d on=%d linked=%d sub=%d conn=%d adv=%d scan=%d auto=%d uid=%s\r\n",
                (int)status, (int)enabled, (int)connected, (int)gattSubscribed, (int)connecting,
                (int)advertising, (int)scanRunning, (int)autoConn,
                uidFlip ? "reversed" : "as-sent");
  Serial.printf("     ns=%lu ds=%lu drop=%lu/%lu cmd=%lu notes=%lu radioPaused=%d\r\n",
                (unsigned long)nsTotal, (unsigned long)dsTotal, (unsigned long)nsDropped,
                (unsigned long)dsDropped, (unsigned long)cmdSent, (unsigned long)noteTotal,
                (int)elm_is_paused());
  if (hasLink) {
    Serial.printf("  phone: %s  %s  mtu=%u  %lu s\r\n", name, addr, (unsigned)mtu,
                  (unsigned long)((millis() - linked.sinceMs) / 1000));
  }
  for (size_t i = 0; i < n; i++) {
    Serial.printf("  %-22s %-20s rssi=%d ancs=%d\r\n", list[i].name, list[i].address,
                  (int)list[i].rssi, list[i].ancs ? 1 : 0);
  }
}

// Выгрузка собирается в локальную копию по одному уведомлению: Serial.printf
// через USB CDC блокируется на сотни миллисекунд, и держать под мьютексом
// прерывания столько нельзя.
void printNotes() {
  size_t total = 0;
  size_t head = 0;
  portENTER_CRITICAL(&stateMux);
  total = noteCount;
  head = noteHead;
  portEXIT_CRITICAL(&stateMux);
  Serial.printf("ANCS notes: %u\r\n", (unsigned)total);
  for (size_t i = 0; i < total; i++) {
    AncsNote n = {};
    portENTER_CRITICAL(&stateMux);
    const size_t idx = (head - total + i + ANCS_MAX_NOTES * 2) % ANCS_MAX_NOTES;
    memcpy(&n, &notes[idx], sizeof(AncsNote));
    portEXIT_CRITICAL(&stateMux);
    Serial.printf("  uid=%lu ev=%u cat=%u cnt=%u flags=%02X %s\r\n", (unsigned long)n.uid,
                  (unsigned)n.event, (unsigned)n.category, (unsigned)n.count, (unsigned)n.flags,
                  n.complete ? "" : "(partial)");
    Serial.printf("    app=%s\r\n    title=%s\r\n    sub=%s\r\n    msg=%s\r\n", n.app, n.title,
                  n.subtitle, n.message);
  }
}

// Итоги скана пишутся в журнал из ancs_loop(): колбэк хост-задачи не имеет права
// трогать LittleFS.
void logFoundMatches() {
  scanDone = false;
  size_t n = 0;
  AncsScanEntry list[ANCS_MAX_FOUND];
  portENTER_CRITICAL(&stateMux);
  n = foundCount < ANCS_MAX_FOUND ? foundCount : ANCS_MAX_FOUND;
  for (size_t i = 0; i < n; i++) list[i] = found[i];
  portEXIT_CRITICAL(&stateMux);
  size_t ancs = 0;
  for (size_t i = 0; i < n; i++) {
    if (!list[i].ancs) continue;
    ancs++;
    if (ancs <= 3) storage_log("ANCS MATCH %s %s rssi=%d", list[i].name, list[i].address,
                               (int)list[i].rssi);
  }
  // %zu в newlib-nano не поддержан, поэтому размер приводим к unsigned int.
  storage_log("ANCS SCAN end seen=%u ancs=%u", (unsigned)n, (unsigned)ancs);
}

void ancs_loop_once() {
  // Включение и выключение режима. Радио просим у elmTask: пока она не
  // подтвердила паузу, NimBLE-вызовов отсюда нет.
  if (enableReq != enabled) {
    enabled = enableReq;
    radioWaitLogged = false;
    if (enabled) {
      resetCaptures();
      cmdLogged = 0;
      uidFlip = false;
      uidOrderKnown = false;
      lastAdvMs = 0;
      lastScanMs = 0;
      lastStatMs = 0;
      elm_set_paused(true);
      setStatus(AncsStatus::WaitRadio);
      storage_log("ANCS mode on: request radio from ELM");
    } else {
      if (advertising) {
        NimBLEDevice::stopAdvertising();
        advertising = false;
      }
      if (scanRunning) {
        NimBLEDevice::getScan()->stop();
        scanRunning = false;
      }
      teardownLink(nullptr);
      // Найденные телефоны тоже сбрасываем: иначе `nav info` при выключенном
      // режиме показывает старый список, будто скан ещё жив.
      portENTER_CRITICAL(&stateMux);
      foundCount = 0;
      ancsFound = 0;
      portEXIT_CRITICAL(&stateMux);
      elm_set_paused(false);
      setStatus(AncsStatus::Off);
      storage_log("ANCS mode off: radio back to ELM");
    }
  }

  // Диагностика работает и при выключенном режиме: именно она показывает, что радио
  // держит ELM и почему ANCS бездействует. Печать идёт из BLE-задачи, поэтому на
  // время вывода `nav dump` обмен с телефоном встаёт — цикл UI это не задевает.
  if (reqInfo) {
    reqInfo = false;
    printInfo();
  }

  if (reqDump) {
    reqDump = false;
    printNotes();
  }

  // Симуляция уведомления (нужно для проверки экрана Nav и /nav.log без
  // телефона, этап P3). Идёт тем же конвейером, что и живой ANCS: publish()
  // пишет /elm.log, /nav.log и буфер экрана Nav, поэтому симуляция проверяет
  // всё сразу. Работает при включённом режиме — как живой путь.
  if (simNoteReq) {
    simNoteReq = false;
    Pending p = {};
    p.used = true;
    p.atMs = millis();
    p.uidKey = simNoteSeq++;
    p.event = 0;    // added
    p.category = 0; // Other
    p.got = GOT_ALL;
    portENTER_CRITICAL(&stateMux);
    copyText(p.app, sizeof(p.app), simNote.app);
    copyText(p.title, sizeof(p.title), simNote.title);
    copyText(p.subtitle, sizeof(p.subtitle), simNote.subtitle);
    copyText(p.message, sizeof(p.message), simNote.message);
    portEXIT_CRITICAL(&stateMux);
    storage_nav_log("NAVS uid=%lu ev=%u cat=%u cnt=%u flags=%02X sim=1",
                    (unsigned long)p.uidKey, 0u, 0u, 0u, 0u);
    publish(p);
  }

  if (!enabled) return;

  if (!elm_is_paused()) {
    if (!radioWaitLogged) {
      radioWaitLogged = true;
      storage_log("ANCS waiting: ELM still holds radio");
    }
    return;
  }

  if (linkLost) handleLinkLost();

  if (scanDone) logFoundMatches();

  if (linkFailed) {
    linkFailed = false;
    storage_log("ANCS connect failed reason=%d", linkFailedReason);
    connecting = false;
    setStatus(Advertising);
  }

  if (peerUp) handlePeerUp();
  if (peerDown) {
    peerDown = false;
    storage_log("ANCS peer closed (iOS disconnected our server)");
  }

  if (reqAdvertise) {
    reqAdvertise = false;
    lastAdvMs = 0;  // явная просьба выполняется сразу, мимо паузы между попытками
    startAdvertise();
  }

  if (reqScan) {
    reqScan = false;
    lastScanMs = 0;  // ручной запуск идёт без паузы после предыдущего скана
    startScan("request");
  }

  if (reqSaved) {
    reqSaved = false;
    const String saved = storage_get_last_phone();
    const int type = storage_get_last_phone_type();
    if (saved.length()) {
      portENTER_CRITICAL(&stateMux);
      copyText(targetAddr, sizeof(targetAddr), saved.c_str());
      targetRandom = type == 1;
      portEXIT_CRITICAL(&stateMux);
      connectTo(saved.c_str(), type == 1, "saved");
    } else {
      storage_log("ANCS no saved phone");
    }
  }

  if (reqConnect) {
    reqConnect = false;
    char addr[24];
    bool rnd = false;
    portENTER_CRITICAL(&stateMux);
    copyText(addr, sizeof(addr), targetAddr);
    rnd = targetRandom;
    portEXIT_CRITICAL(&stateMux);
    connectTo(addr, rnd, "request");
  }

  if (reqDisconnect) {
    reqDisconnect = false;
    teardownLink("user request");
    setStatus(Advertising);
  }

  if (reqDismiss) {
    reqDismiss = false;
    for (size_t i = 0; i < ANCS_MAX_PENDING; i++) {
      if (pend[i].used) performAction(pend[i], ACTION_HIDE);
    }
    storage_log("ANCS hide sent");
  }

  // Асинхронное подключение: завершение и таймаут разбираем здесь, а не в
  // колбэке хоста.
  if (connecting && cli) {
    if (cli->isConnected()) {
      finishConnect();
    } else if (millis() - connectStartedAt > ANCS_CONNECT_TIMEOUT_MS) {
      cli->cancelConnect();
      connecting = false;
      storage_log("ANCS connect timeout");
      setStatus(Advertising);
    }
  }

  if (!connected && !connecting) {
    // Основной путь — реклама с ANCS-solicitation: по ней iPhone показывает
    // прибор в Settings → Bluetooth, и пользователь запускает подключение сам.
    // Скан рядом не запускаем: он отбирает у рекламы окна и мешает телефону
    // заметить прибор. Диагностический список телефонов — только по 'nav scan'.
    if (ensureServer()) {
      if (!advertising) startAdvertise();
    }
  }

  if (connected) {
    readPeerName();
    pumpGatt();
    if (gattSubscribed) {
      drainNs();
      drainDs();
      checkPendingTimeouts();
    }
  }

  if (millis() - lastStatMs >= ANCS_STAT_MS) {
    lastStatMs = millis();
    storage_log("ANCSSTAT state=%d ns=%lu ds=%lu drop=%lu/%lu cmd=%lu notes=%lu uid=%s",
                (int)status, (unsigned long)nsTotal, (unsigned long)dsTotal,
                (unsigned long)nsDropped, (unsigned long)dsDropped, (unsigned long)cmdSent,
                (unsigned long)noteTotal, uidFlip ? "reversed" : "as-sent");
  }
}

void ancsTask(void*) {
  for (;;) {
    ancs_loop_once();
    vTaskDelay(pdMS_TO_TICKS(4));
  }
}

}  // namespace

// ---------- Публичный API ----------

void ancs_init() {
  // Настраивается после NimBLEDevice::init() в elm_init(). iPhone требует
  // бондинга; MITM и passkey не нужны — iOS спаривается по Just Works и сам
  // показывает запрос на разрешение уведомлений.
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  storage_log("ANCS roles peripheral=%d central=%d",
              (int)CONFIG_BT_NIMBLE_ROLE_PERIPHERAL, (int)CONFIG_BT_NIMBLE_ROLE_CENTRAL);

  // Сервер создаётся сразу (пока не идёт ни скан, ни реклама), но стартует
  // позже, из ancs_loop(). Если его не создать, iPhone подключиться сможет, но
  // взять клиента поверх входящего линка будет не у кого, а ANCS-клиентом надо
  // быть именно на этом линке.
  srv = NimBLEDevice::createServer();
  storage_log("ANCS server obj=%d", srv ? 1 : 0);

  // Стек 6144, как у elmTask: конвейер уведомления держит Pending (~600 байт) +
  // AncsNote (~590) + буферы строк журналов (line[256] + esc[260] в navLogNote,
  // полные буферы storage_log/nav_log), и на 4096 это переполняло стек
  // (Double exception в _WindowOverflow8, проверено симуляцией 2026-12-02).
  xTaskCreatePinnedToCore(ancsTask, "ancs", 6144, nullptr, 1, nullptr, 0);
}

bool ancs_is_enabled() { return enabled; }
void ancs_set_enabled(bool on) { enableReq = on; }
void ancs_start_advertise() { reqAdvertise = true; }
void ancs_start_scan() { reqScan = true; }
void ancs_connect_saved() { reqSaved = true; }
void ancs_disconnect() { reqDisconnect = true; }
void ancs_dismiss() { reqDismiss = true; }
void ancs_request_info() { reqInfo = true; }
void ancs_request_dump() { reqDump = true; }
void ancs_set_auto_connect(bool on) { autoConn = on; }
bool ancs_auto_connect() { return autoConn; }
AncsStatus ancs_status() { return status; }

void ancs_connect(const String& addr) {
  char copy[24];
  copyText(copy, sizeof(copy), addr.c_str());
  portENTER_CRITICAL(&stateMux);
  copyText(targetAddr, sizeof(targetAddr), copy);
  portEXIT_CRITICAL(&stateMux);
  reqConnect = true;
}

size_t ancs_get_found(AncsScanEntry* out, size_t max) {
  if (!out || max == 0) return 0;
  portENTER_CRITICAL(&stateMux);
  size_t n = foundCount < max ? foundCount : max;
  for (size_t i = 0; i < n; i++) memcpy(&out[i], &found[i], sizeof(AncsScanEntry));
  portEXIT_CRITICAL(&stateMux);
  return n;
}

bool ancs_get_connected(AncsPhoneInfo& out) {
  portENTER_CRITICAL(&stateMux);
  const bool valid = linkedValid;
  if (valid) out = linked;
  portEXIT_CRITICAL(&stateMux);
  return valid;
}

size_t ancs_get_notes(AncsNote* out, size_t max) {
  if (!out || max == 0) return 0;
  portENTER_CRITICAL(&stateMux);
  size_t n = noteCount < max ? noteCount : max;
  for (size_t i = 0; i < n; i++) {
    const size_t idx = (noteHead - n + i + ANCS_MAX_NOTES * 2) % ANCS_MAX_NOTES;
    memcpy(&out[i], &notes[idx], sizeof(AncsNote));
  }
  portEXIT_CRITICAL(&stateMux);
  return n;
}

// Одно сообщение по позиции от конца: 0 — самое свежее. Нужна потому, что
// буфер вырос до 99 записей и целиком в стек UI-задачи уже не помещается.
bool ancs_get_note(AncsNote& out, size_t posFromEnd) {
  portENTER_CRITICAL(&stateMux);
  if (posFromEnd >= noteCount) {
    portEXIT_CRITICAL(&stateMux);
    return false;
  }
  const size_t idx = (noteHead + ANCS_MAX_NOTES - 1 - posFromEnd) % ANCS_MAX_NOTES;
  memcpy(&out, &notes[idx], sizeof(AncsNote));
  portEXIT_CRITICAL(&stateMux);
  return true;
}

// Симуляция одного уведомления без телефона: 'nav note app=... title=... msg=...'
// (этап P3, проверка экрана Nav и /nav.log). Вызывается из UI-задачи, поэтому
// копирование в буфер симуляции идёт под stateMux: ancs_loop() читает его в
// BLE-задаче, и без критической секции тексты могли бы зачитаться наполовину
// записанными. Очередь однолитровая: пока ancs_loop() не разобрал предыдущее,
// новое отвергается.
bool ancs_sim_note(const char* app, const char* title, const char* msg) {
  portENTER_CRITICAL(&stateMux);
  if (simNoteReq) {
    portEXIT_CRITICAL(&stateMux);
    return false;  // предыдущее ещё не разобрано
  }
  copyText(simNote.app, sizeof(simNote.app), app ? app : "");
  copyText(simNote.title, sizeof(simNote.title), title ? title : "");
  copyText(simNote.message, sizeof(simNote.message), msg ? msg : "");
  simNote.subtitle[0] = '\0';
  simNoteReq = true;
  portEXIT_CRITICAL(&stateMux);
  return true;
}

size_t ancs_found_count() {
  portENTER_CRITICAL(&stateMux);
  const size_t n = foundCount;
  portEXIT_CRITICAL(&stateMux);
  return n;
}

size_t ancs_note_count() {
  portENTER_CRITICAL(&stateMux);
  const size_t n = noteCount;
  portEXIT_CRITICAL(&stateMux);
  return n;
}

// 'nav <команда>' из потока USB Serial. Разбирается в UI-задаче, поэтому только
// флаги и копирование адреса.
bool ancs_handle_line(const char* line) {
  if (!line) return false;
  while (*line == ' ') line++;
  if (strncmp(line, "nav", 3) != 0) return false;
  const char* arg = line + 3;
  while (*arg == ' ' || *arg == '\t') arg++;

  if (*arg == '\0' || strcmp(arg, "help") == 0) {
    Serial.println("nav on|off | adv | scan | phone | connect <MAC> [r] | info | dump | dismiss | "
                   "note app=<s> title=<s> msg=<s> | notelog [all] | noteclear | auto <0|1>");
    return true;
  }
  if (strcmp(arg, "on") == 0) {
    ancs_set_enabled(true);
    Serial.println("ANCS: mode on (waiting for radio)");
    return true;
  }
  if (strcmp(arg, "off") == 0) {
    ancs_set_enabled(false);
    Serial.println("ANCS: mode off, radio back to ELM");
    return true;
  }
  if (strcmp(arg, "adv") == 0) {
    ancs_start_advertise();
    Serial.println("ANCS: advertising requested");
    return true;
  }
  if (strcmp(arg, "scan") == 0) {
    ancs_start_scan();
    Serial.println("ANCS: scan requested");
    return true;
  }
  if (strcmp(arg, "phone") == 0) {
    ancs_connect_saved();
    Serial.println("ANCS: connect to saved phone requested");
    return true;
  }
  if (strcmp(arg, "info") == 0) {
    ancs_request_info();
    return true;
  }
  if (strcmp(arg, "dump") == 0) {
    ancs_request_dump();
    return true;
  }
  if (strncmp(arg, "notelog", 7) == 0) {
    const char* rest = arg + 7;
    while (*rest == ' ' || *rest == '\t') rest++;
    storage_dump_nav_log_serial(strcmp(rest, "all") == 0);
    return true;
  }
  if (strcmp(arg, "noteclear") == 0) {
    storage_clear_nav_log();
    Serial.println("ANCS: nav log cleared");
    return true;
  }
  if (strcmp(arg, "dismiss") == 0) {
    ancs_dismiss();
    return true;
  }
  if (strncmp(arg, "auto", 4) == 0) {
    const char* v = arg + 4;
    while (*v == ' ' || *v == '\t') v++;
    ancs_set_auto_connect(*v != '0');
    Serial.printf("ANCS: auto connect %d\r\n", ancs_auto_connect() ? 1 : 0);
    return true;
  }
  if (strncmp(arg, "connect", 7) == 0) {
    const char* mac = arg + 7;
    while (*mac == ' ' || *mac == '\t') mac++;
    char clean[24];
    size_t j = 0;
    for (size_t i = 0; mac[i] && j + 1 < sizeof(clean); i++) {
      if (mac[i] == ' ' || mac[i] == '\t') break;
      clean[j++] = (char)toupper((unsigned char)mac[i]);
    }
    clean[j] = '\0';
    const bool rnd = j > 0 && (clean[j - 1] == 'R');
    if (rnd) clean[j - 1] = '\0';
    if (strlen(clean) < 12) {
      Serial.println("usage: nav connect AA:BB:CC:DD:EE:FF [r]   (r = random address)");
      return true;
    }
    ancs_connect(String(clean));
    Serial.printf("ANCS: connect %s type=%s\r\n", clean, rnd ? "random" : "public");
    return true;
  }
  // Симуляция уведомления без телефона: проверка экрана Nav и /nav.log.
  // Формат: nav note app=<str> title=<str> msg=<str>, значения в двойных
  // кавычках допускают пробелы: nav note app="Yandex Maps" msg="Через 200 м ...".
  if (strncmp(arg, "note", 4) == 0 && (arg[4] == '\0' || arg[4] == ' ' || arg[4] == '\t')) {
    const char* p = arg + 4;
    char app[64] = "";
    char title[128] = "";
    char msg[256] = "";
    bool ok = true;
    while (*p) {
      while (*p == ' ' || *p == '\t') p++;
      if (!*p) break;
      const char* eq = strchr(p, '=');
      if (!eq) { ok = false; break; }
      const size_t klen = (size_t)(eq - p);
      const char* key = p;
      const char* v = eq + 1;
      char val[256];
      if (*v == '"') {
        const char* end = strchr(v + 1, '"');
        if (!end) { ok = false; break; }
        const size_t vlen = (size_t)(end - v - 1);
        if (vlen >= sizeof(val)) { ok = false; break; }
        memcpy(val, v + 1, vlen);
        val[vlen] = '\0';
        p = end + 1;
      } else {
        const char* end = v;
        while (*end && *end != ' ' && *end != '\t') end++;
        const size_t vlen = (size_t)(end - v);
        if (vlen >= sizeof(val)) { ok = false; break; }
        memcpy(val, v, vlen);
        val[vlen] = '\0';
        p = end;
      }
      if (klen == 3 && strncmp(key, "app", 3) == 0) {
        snprintf(app, sizeof(app), "%s", val);
      } else if (klen == 5 && strncmp(key, "title", 5) == 0) {
        snprintf(title, sizeof(title), "%s", val);
      } else if (klen == 3 && strncmp(key, "msg", 3) == 0) {
        snprintf(msg, sizeof(msg), "%s", val);
      } else {
        ok = false;
        break;
      }
    }
    if (!ok || (!app[0] && !title[0] && !msg[0])) {
      Serial.println("usage: nav note app=<str> title=<str> msg=<str>  (values may be \"quoted\")");
      return true;
    }
    if (!ancs_sim_note(app, title, msg)) {
      Serial.println("ANCS: previous note not consumed yet");
    } else {
      Serial.println("ANCS: note queued");
    }
    return true;
  }
  Serial.println("Unknown nav command. Type 'nav help'.");
  return true;
}
