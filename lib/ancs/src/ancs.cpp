/*
 * ANCS — приём уведомлений iPhone поверх NimBLE (библиотека).
 *
 * Модуль не зависит от приложения: радио, журналы, NVS и консоль приходят
 * через AncsHost (см. ancs_host.h). Всё остальное — протокол ANCS, GATT,
 * реклама и кольцо уведомлений — живёт здесь.
 *
 * Правила:
 *  1. Публичные ancs_*() только выставляют volatile-флаги и копируют цель в
 *     фиксированные буферы. Клиента, GATT-объекты, кольца и таблицы уведомлений
 *     меняет исключительно ancs_loop() в задаче на core 0.
 *  2. Колбэки NimBLE выполняются в задаче хоста: они ставят флаги и складывают
 *     байты в кольца фиксированного размера. Внутри них нельзя аллоцировать
 *     String, писать в файловую систему и трогать клиента.
 *  3. Радио принадлежит кому-то одному. Перед первым своим BLE-вызовом модуль
 *     просит host->radioAcquire() и работает только после host->radioReady();
 *     при выключении возвращает канал через host->radioRelease().
 *
 * Что даёт модуль:
 *  - реклама HID + ANCS solicitation, по которой iPhone видит прибор
 *    (Settings -> Bluetooth) и сам подключается к нему;
 *  - на входящем линке прибор остаётся peripheral и одновременно GATT-клиентом
 *    ANCS: discovery трёх характеристик, security, подписки;
 *  - разбор Notification Source и Data Source, сборка title/subtitle/message
 *    кусками, автоопределение порядка байт UID;
 *  - кольцо активных уведомлений (AncsNote): Added/Modified обновляют запись
 *    на месте, Removed гасит её, новый линк очищает кольцо. Кольцо живёт в
 *    PSRAM; без неё режим не включается, и приложение работает как обычно.
 *
 * Управление — публичным API (ancs_set_enabled(), ancs_start_advertise(),
 * ancs_connect(), ancs_request_info(), ...): разбор команд консоли и формат
 * прикладных протоколов — на стороне приложения. Диагностика библиотеки
 * печатается в host->console(), журнал идёт через host->log().
 */

#include "ancs.h"
#include "ancs_host.h"

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <NimBLEDevice.h>
#include <esp_heap_caps.h>

namespace {

// Хост, который приложение передаёт в ancs_init(). Библиотека без него
// работает в вырожденном режиме: радио никто не освобождает, журналы молчат.
AncsHost* host = nullptr;

// Обёртки над хостом: вызывающий код библиотеки пишет через них, а не через
// конкретные функции приложения, поэтому модуль от него не зависит.
void alog(const char* fmt, ...) {
  if (!host) return;
  va_list args;
  va_start(args, fmt);
  host->log(fmt, args);
  va_end(args);
}

void console(const char* fmt, ...) {
  if (!host) return;
  va_list args;
  va_start(args, fmt);
  host->console(fmt, args);
  va_end(args);
}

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
// «Предыдущего атрибута нет»: хвост без заголовка дописывать некуда.
constexpr uint8_t ATTR_NONE = 0xFF;

constexpr uint8_t GOT_APP = 1;
constexpr uint8_t GOT_TITLE = 2;
constexpr uint8_t GOT_SUB = 4;
constexpr uint8_t GOT_MSG = 8;
constexpr uint8_t GOT_ALL = GOT_APP | GOT_TITLE | GOT_SUB | GOT_MSG;

constexpr uint8_t EVENT_ADDED = 0;
constexpr uint8_t EVENT_MODIFIED = 1;
constexpr uint8_t EVENT_REMOVED = 2;
constexpr uint8_t ACTION_HIDE = 0;

// Байты события Notification Source по ANCS spec:
//   [0] eventID (0 added, 1 modified, 2 removed)
//   [1] eventFlags (bit0 silent, bit1 important, bit2 pre-existing, bit3/4 labels)
//   [2] categoryID
//   [3] categoryCount
//   [4..7] notificationUID, little-endian
// Порядок [0]/[1] перепутать легко: iPhone присылает события вида
// 00 15 04 … — это eventID=0 (Added) и flags=0x15, а не наоборот. При
// перепутанных полях flags всегда 00, а EVENT_REMOVED не встречается ни
// разу: удаления не обрабатываются вовсе.
constexpr size_t NS_EVENT_ID = 0;
constexpr size_t NS_EVENT_FLAGS = 1;
constexpr size_t NS_CATEGORY = 2;
constexpr size_t NS_COUNT = 3;
constexpr size_t NS_UID = 4;

// ---------- Тайминги и размеры ----------
constexpr uint32_t ANCS_SCAN_MS = 5000;
constexpr uint32_t ANCS_CONNECT_TIMEOUT_MS = 9000;
constexpr uint32_t ANCS_ATTR_TIMEOUT_MS = 1500;  // ждём атрибуты после запроса
constexpr uint32_t ANCS_SCAN_GAP_MS = 7000;      // пауза между неудачными сканами
constexpr uint32_t ANCS_STAT_MS = 10000;
constexpr size_t ANCS_MAX_FOUND = 6;
// Параметры связи. Таймаут надзора (supervision timeout) 600 = 6 с, а не 200 =
// 2 с (минимум по спецификации): с двухсекундным линк рвётся с HCI 0x08
// (reason=520, supervision timeout) через 1.5–2.5 минуты, потому что двух
// секунд тишины хватает, чтобы контроллер объявил телефон потерянным. Шесть
// секунд переживают пропущенные соединения и переключение задач, не мешая
// обнаружить реальный уход телефона.
constexpr uint16_t ANCS_CONN_INTERVAL_MIN = 24;   // 30 мс
constexpr uint16_t ANCS_CONN_INTERVAL_MAX = 40;   // 50 мс
constexpr uint16_t ANCS_CONN_LATENCY = 0;         // без пропуска соединений
constexpr uint16_t ANCS_CONN_SUPERVISION = 600;   // 6 с
// iOS иногда перебивает параметры своими: в журнале после этого видно
// `ANCSLINK itvl=24 lat=0 sup=72`, то есть 720 мс надзора вместо 6 с. При
// таком надзоре контроллер объявляет телефон потерянным после одного-двух
// пропущенных соединений, и линк рвётся с HCI 0x08 (`reason=520`) — ровно то,
// что видели через 1.5–2.5 минуты после подключения. Запрос параметров один раз
// в finishConnect() не помогает: телефон возвращает свои уже после него.
// Поэтому раз в ANCS_STAT_MS (строка ANCSLINK) сверяем фактические параметры и,
// если надзор просел ниже ANCS_CONN_SUPERVISION_MIN, просим 40/600 заново.
// Порог 400 (4 с), а не 600: 2-секундный надзор от iOS работоспособен, и
// дёргать его запросами незачем — лечим именно 720 мс, из-за которых рвётся.
constexpr uint16_t ANCS_CONN_SUPERVISION_MIN = 400;
// Как часто повторяем просьбу, если телефон продолжает настаивать на своём.
// 30 с — компромисс: одна HCI-команда не мешает обмену, но и не превращается
// в собственный трафик, который сам может стать причиной таймаута.
constexpr uint32_t ANCS_PARAM_FIX_MS = 30000;
// Сколько ждём после входящего линка, прежде чем просить 600. Звонок с просьбой
// в первые полсекунды жизни линка — это смена параметров связи на ещё не
// доказавшем жизнеспособность соединении: именно эта процедура способна уронить
// контроллер (`INT_WDT`, `ll_connection_update_ind_handler_hack`), а на коротких
// входящих линках она попадает в то же окно, где они и умирают. Поэтому сначала
// даём линку подняться и подписаться, а сверку делает reassertConnParams().
constexpr uint32_t ANCS_PARAM_LINK_GRACE_MS = 5000;
// Повторное подключение после обрыва. Телефон подключается к прибору и сам, но
// iOS делает это неохотно: после серии неудачных попыток перестаёт, и прибор
// остаётся в рекламе навсегда, пока не тапнуть SmartDash в настройках Bluetooth.
// При этом линк, который прибор поднимает САМ, живёт на порядок дольше
// входящего. Поэтому после обрыва зовём connectTo() к сохранённому адресу сами,
// а реклама остаётся вторым путём.
constexpr uint32_t ANCS_RECONNECT_DELAY_MS = 700;   // пауза перед первой попыткой
constexpr uint32_t ANCS_RECONNECT_GAP_MS = 4000;    // пауза между попытками
constexpr uint32_t ANCS_RECONNECT_CYCLE_MS = 30000; // пауза после серии неудач
constexpr uint8_t ANCS_RECONNECT_TRIES = 3;         // попыток в одной серии
// Линк, проживший меньше этого, считается «трепыханием»: если такие идут
// подряд, автопереподключение начинает мешать самому себе (connect → обрыв →
// connect). Тогда пауза растёт до ANCS_RECONNECT_CYCLE_MS, а не остаётся 700 мс.
constexpr uint32_t ANCS_SHORT_LINK_MS = 5000;
constexpr uint8_t ANCS_SHORT_LINK_LIMIT = 2;
// Сколько ждём discovery+подписку на уже поднятом линке. Если линк есть, а
// ANCS-характеристик нет и security не поднимается, устройство считает себя
// подключённым, пока телефон уже показывает «Не подключено». Дольше ждать
// бессмысленно: либо спаривание так и не разрешили, либо это чужой/битый линк.
constexpr uint32_t ANCS_GATT_DEADLINE_MS = 20000;
// Проверка живости линка, когда данных нет. BLE не требует трафика для
// поддержания соединения — его держит контроллер пустыми пакетами, — но наш
// стек может продолжать считать линк живым после того, как iOS его уже
// закрыл (ровно то, что видит пользователь: на приборе PHONE ON, в телефоне
// «Не подключено»). Раз в 15 с сверяем состояние с контроллером.
constexpr uint32_t ANCS_ALIVE_CHECK_MS = 15000;
// Ожидание всплеска шторки после подписки. iOS при подписке на Notification
// Source отдаёт уже висящие уведомления (pre-existing), но не гарантирует
// этого: на свежем спаривании вместо всплеска бывает только чистка старых UID
// (`Removed` по незнакомым), и экран остаётся пустым, хотя в шторке телефона
// записи есть. Лечится повторной подпиской: снятие и установка CCCD заставляет
// iOS прислать состав шторки заново. Ждём чуть больше, чем нужно одному
// всплеску на 16 слотов (~0.1 с на запрос атрибутов, но pairing может
// задержать первый ответ на секунды).
constexpr uint32_t ANCS_REPLAY_WAIT_MS = 3000;
// Сколько раз за линк пробуем переподписку. Двух хватает: если и после второй
// iOS молчит, дело не в CCCD (шторка правда пуста или запрещена в настройках).
constexpr uint8_t ANCS_REPLAY_TRIES = 2;
// При подключении iPhone присылает всплеск: pre-existing уведомления, счётчики
// категорий, иногда десяток событий за секунду. Слотов должно быть не меньше
// такой пачки, иначе ответы приходят позже вытеснения и тексты теряются
// (`no-slot`). 16 слотов, как событий в кольце: ~470 байт на слот, выделяются
// в PSRAM.
constexpr size_t ANCS_MAX_PENDING = 16;
// Ёмкость кольца уведомлений задаёт приложение (ancs_set_capacity()): это
// политика хранения, а не протокол. 0 — ещё не задана. После ancs_init()
// менять нельзя: буферы уже выделены под это число.
size_t noteCapacity = 0;
bool capacityLocked = false;
// 128, а не 16: при подключении iOS присылает всю шторку одним залпом (до
// ~40 событий в секунду), а пока задача занята записями в Control Point,
// маленькое кольцо переполняется и уведомления не доходят до разбора. 8 байт
// на запись, 128 слотов = 1 КБ статической RAM — с запасом к типичной ёмкости
// кольца уведомлений.
constexpr size_t ANCS_NS_RING = 128;  // событий Notification Source
constexpr size_t ANCS_DS_RING = 16;   // чанков Data Source
constexpr size_t ANCS_DS_MAX = 256;   // один notify при MTU 247 + служебные 8 байт
// Максимальная длина префикса фильтра кольца в байтах, без завершающего нуля
// (ancs_set_note_filter()). С запасом к любому префиксу формата приложения:
// фильтр сравнивается побайтно, и длиннее строку держать незачем.
constexpr size_t ANCS_NOTE_FILTER_MAX = 16;

constexpr uint16_t ANCS_ATTR_LEN = 255;  // сколько просим у title/subtitle/message
// Хвост короче одного UTF-8 символа не придёт никогда: iPhone объявляет длину
// ровно запрошенную (255), но отдаёт значение, обрезанное по границе символа.
// Для русских многобайтовых букв остаётся 1–2 байта, которых не будет, потому
// что 255-й байт попал в середину символа. Без допуска запись висит в
// `attrLeft`, уходит в retry и публикуется как `partial`. Остаток не длиннее
// одного многобайтового символа считаем завершением.
constexpr uint16_t ANCS_ATTR_TAIL_SLACK = 3;
constexpr uint8_t ANCS_CMD_LOG_MAX = 10;  // сколько команд Control Point пишем в журнал

// ---------- Состояние ----------
volatile bool enabled = false;
volatile bool enableReq = false;
volatile AncsStatus status = AncsStatus::Off;
volatile bool autoConn = true;  // найденный телефон с ANCS подключаем сразу

// Просьбы из UI-задачи и USB Serial к ancs_loop(). Каждая — «сделай один раз,
// когда освободится радио»; ancs_loop() снимает флаг сам. Отдельная структура,
// чтобы весь набор флагов межзадачного интерфейса был в одном месте.
struct AncsRequests {
  volatile bool advertise = false;
  volatile bool scan = false;
  volatile bool connect = false;
  volatile bool saved = false;
  volatile bool disconnect = false;
  volatile bool dismiss = false;
  volatile bool info = false;
  volatile bool dump = false;
  volatile bool scanRunning = false;
  volatile bool scanDone = false;
};
AncsRequests req;

// Уведомление, поданное приложением: оно кладёт тексты, ancs_loop() публикует
// его тем же путём, что и живое (applyNote()). Про команды консоли библиотека
// не знает: их разбирает приложение и зовёт ancs_inject_note().
volatile bool injectReq = false;
struct {
  uint32_t uid;     // 0 — новое уведомление, иначе событие по известному UID
  uint8_t event;    // 0 added (по умолчанию), 1 modified, 2 removed
  char app[64];
  char title[128];
  char subtitle[128];
  char message[256];
} injectNote;

// Цель подключения. Копируется под stateMutex.
// Таблицы и записи ANCS заметно больше DashData, поэтому здесь тоже мьютекс:
// копирование AncsNote/списка скана не должно отключать прерывания на BLE-ядре.
SemaphoreHandle_t stateMutex = nullptr;
char targetAddr[24] = "";
bool targetRandom = false;

// Байты событий Notification Source: кольцо между задачей хоста и ancs_loop().
SemaphoreHandle_t nsMutex = nullptr;
uint8_t nsRing[ANCS_NS_RING][8];
volatile size_t nsWrite = 0;
volatile size_t nsRead = 0;

SemaphoreHandle_t dsMutex = nullptr;
struct DsChunk {
  uint16_t len;
  uint8_t data[ANCS_DS_MAX];
};
DsChunk dsRing[ANCS_DS_RING];
volatile size_t dsWrite = 0;
volatile size_t dsRead = 0;

inline void lockState() {
  if (stateMutex) xSemaphoreTake(stateMutex, portMAX_DELAY);
}
inline void unlockState() {
  if (stateMutex) xSemaphoreGive(stateMutex);
}
inline void lockNs() {
  if (nsMutex) xSemaphoreTake(nsMutex, portMAX_DELAY);
}
inline void unlockNs() {
  if (nsMutex) xSemaphoreGive(nsMutex);
}
inline void lockDs() {
  if (dsMutex) xSemaphoreTake(dsMutex, portMAX_DELAY);
}
inline void unlockDs() {
  if (dsMutex) xSemaphoreGive(dsMutex);
}

AncsScanEntry found[ANCS_MAX_FOUND];
size_t foundCount = 0;
AncsPhoneInfo linked = {};
bool linkedValid = false;
// Кольцо записей шторки: запись живёт до вытеснения новой. Активные и
// погашенные лежат вместе, наружу отдаются только активные (см. AncsNote).
//
// Массив лежит в PSRAM (см. ancs_init()): запись весит ~470 байт, и при
// ёмкости в сотню штук это половина всей статической DRAM приложения, а
// обращений к нему мало (одна запись на публикацию, одна на кадр экрана) и они
// короткие, так что скорость PSRAM здесь не важна. Указатель, а не массив: внутренняя DRAM
// остаётся под кучи задач и WiFi/lwIP.
AncsNote* notes = nullptr;
size_t noteHead = 0;     // следующая позиция записи
size_t noteCount = 0;    // сколько слотов занято (включая погашенные)
size_t noteActive = 0;   // сколько из них висит в шторке
volatile uint32_t notesVersion = 0;  // для перерисовки UI без опроса текстов
// Индекс активных записей, отсортированный по номеру прихода события (seq).
// Кольцо пополняется в порядке готовности атрибутов, а шторка телефона
// упорядочена по времени появления уведомления, поэтому без сортировки записи
// встают не на своё место. Индекс пересобирается лениво, по изменению
// notesVersion.
size_t* noteOrder = nullptr;
uint32_t noteOrderVersion = 0xFFFFFFFF;

// Фильтр кольца по началу тела уведомления (см. ancs_set_note_filter()).
// Пустая строка — хранить всё, что прислала шторка. iOS отдаёт события по всей
// шторке, серверного фильтра в ANCS нет, поэтому состав кольца задаёт приемник.
char noteFilter[ANCS_NOTE_FILTER_MAX + 1] = "";

volatile uint32_t nsTotal = 0;
volatile uint32_t dsTotal = 0;
uint32_t nsDropped = 0;
uint32_t dsDropped = 0;
uint32_t cmdSent = 0;
uint32_t noteTotal = 0;
// Сколько раз событие пришло по УЖЕ известному UID (обновление на месте) и
// сколько раз при этом на экран ушло прежнее тело, потому что новый текст не
// доехал. Без этих двух счётчиков «экран не обновляется» не отличить от
// «обновлений не было вовсе»: iOS может обновлять запись как `Modified`
// (EventID=1), так и повторным `Added` по тому же UID.
//
// Считаются события по кольцу целиком, а не только по записям, прошедшим
// фильтр: обновление чужого уведомления тоже приходит и тоже требует запроса
// атрибутов. Поэтому `upd` растёт и тогда, когда кольцо подсказки не меняется,
// а `stale` при этом остаётся нулём — тело чужой записи просто отбрасывается
// фильтром в applyNote().
uint32_t noteUpdates = 0;
uint32_t noteStaleBody = 0;
// Сквозной номер события Notification Source: порядок в шторке телефона.
// Отдельно от noteTotal (счётчик опубликованных), потому что слот может
// обновиться повторным Added по тому же UID — порядок при этом не меняется.
uint32_t noteSeq = 0;
uint32_t injectSeq = 1;  // UID для уведомлений, поданных приложением
uint8_t cmdLogged = 0;
// Таймстемпы пауз между повторными попытками. Все принадлежат ancs_loop() и
// сбрасываются в 0, когда действие нужно выполнить немедленно; сгруппированы,
// чтобы не искать по файлу, какие из них меняет ручная команда, а какие — таймер.
struct AncsTimers {
  uint32_t stat = 0;
  uint32_t scan = 0;
  uint32_t adv = 0;
  uint32_t serverTry = 0;
  uint32_t security = 0;
  uint32_t aliveCheck = 0;
  uint32_t replay = 0;   // когда ждать всплеска шторки после подписки
  uint32_t paramFix = 0; // когда в следующий раз сверять параметры связи
  uint32_t reconnectAt = 0;    // когда следующая попытка переподключения
  uint8_t reconnectTries = 0;  // сколько попыток уже сделано в этой серии
  bool snap200 = false;        // снимок параметров через 200 мс после линка
  bool snap1000 = false;       // и через 1 с: строка ANCSLINK раз в 10 с их не ловит
  uint8_t backoff = 0;         // ступень затухания серий переподключений
};
AncsTimers timer;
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
// Повторная подписка, если iOS не прислал всплеск шторки: сколько раз уже
// пробовали на этом линке и не пора ли снимать CCCD.
uint8_t replayTries = 0;
uint32_t nsAtSubscribe = 0;   // nsTotal на момент подписки: был ли всплеск
uint32_t connectStartedAt = 0;
uint32_t linkUpAt = 0;         // когда линк поднялся: дедлайн discovery считается от него
uint32_t lastAliveOkMs = 0;    // последний осмысленный признак живого линка
bool nameRead = false;  // Device Name (0x2A00) с телефона уже прочитан

// GATT-сервер нужен только ради NimBLEServer::getClient(): он отдаёт клиента
// поверх уже установленного входящего соединения, и по нему мы делаем discovery
// ANCS на телефоне. Сам сервисов не содержит — ATT-таблица из GAP/GATT.
NimBLEServer* srv = nullptr;
bool serverReady = false;
bool cliFromServer = false;  // cli получен из srv->getClient(), а не createClient()
// «Хотим вернуть связь сами»: поднимается обрывом, снимается успешным линком,
// ручным Disconnect и выключением режима. Нужен, чтобы авто-переподключение не
// спорило с пользователем и не дозванивалось после явного отключения.
bool reconnectWanted = false;
// Запрет авто-переподключения до следующего явного подключения. Снять
// reconnectWanted мало: если Disconnect нажат, пока наша исходящая попытка ещё
// в полёте, teardownLink() её отменяет, и отмена приходит колбэком
// onConnectFail/onDisconnect уже после того, как ветка Disconnect погасила
// желание. Разбор такого эха снова поднял бы reconnectWanted и прибор
// дозвонился бы против воли пользователя. Поэтому запрет живёт до connectTo(),
// входящего линка или включения режима.
bool reconnectBlocked = false;
// Сколько кряду линков прожило меньше ANCS_SHORT_LINK_MS. Сбрасывается длинным
// линком и снимается вместе с reconnectWanted.
uint8_t shortLinks = 0;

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
// Хендл «лишнего» входящего линка, который мы закрыли сами. Его DISCONNECT не
// должен выглядеть потерей рабочего соединения. Сравнение идёт по хендлу
// рабочего линка (`cli->getConnHandle()`), поэтому запись живёт только до
// первого разбора: у стека хендл уникален среди активных соединений, а
// переиспользование номера после закрытия отсекается сверкой с рабочим.
uint16_t extraConn = 0xFFFF;
char peerAddr[24] = "";
uint8_t peerAddrType = BLE_ADDR_PUBLIC;
bool gapHooked = false;

struct Pending {
  bool used = false;
  // Порядковый номер события Notification Source: по нему сортируется экран.
  // Считать порядком публикации нельзя — атрибуты собираются с разной
  // задержкой, и запись с коротким текстом обгоняла соседнюю с длинным.
  uint32_t seq = 0;
  uint8_t uidRaw[4] = {};  // байты UID ровно как пришли в Notification Source
  uint32_t uidKey = 0;     // то же число для журнала (старший байт первым)
  uint32_t atMs = 0;
  uint8_t event = 0;
  uint8_t category = 0;
  uint8_t count = 0;
  uint8_t flags = 0;
  uint8_t got = 0;
  // Атрибут, который собирался последним: продолжение длинного значения
  // приходит отдельной нотификацией без заголовка, и дописывать его нужно
  // именно сюда. ATTR_NONE — предыдущий атрибут не сохраняем (например
  // MessageSize), тогда хвост просто пропускается.
  uint8_t lastAttr = ATTR_NONE;
  // Сколько байт объявленной длины ещё не пришло. Значение усекается по MTU,
  // и остаток приходит следующим notify без заголовка — без этого счётчика
  // его байты были бы прочитаны как новый блок с мусорными длинами.
  uint16_t attrLeft = 0;
  // Сколько раз таймаут продлевался в ожидании продолжения. Без счётчика слот
  // с потерянным продолжением висел бы вечно и держал место в пуле.
  uint8_t attrWaits = 0;
  bool requested = false;
  // По этому UID пришло обновление (Added/Modified) уже после того, как запрос
  // в Control Point ушёл. Ответ на этот запрос — тело ДО обновления. Он всё
  // равно публикуется (это та же запись в кольце, экран не мигает), но слот
  // после публикации не освобождается, а сразу перечитывает тело
  // (finishPending()). Пропустить публикацию ради «только свежего» нельзя:
  // отправитель вправе обновлять чаще, чем проходит один запрос, и тогда
  // прибор не опубликовал бы ничего.
  bool refresh = false;
  // Хотя бы одна запись в Control Point прошла. Если нет — таймаут вызван
  // окном спаривания, а не порядком байт UID: переворачивать его нельзя.
  bool wroteOk = false;
  // Запись подана приложением (ancs_inject_note()), а не получена от iPhone.
  // Фильтр кольца её не трогает: диагностика должна уметь положить в кольцо
  // любое тело, иначе проверка экрана зависела бы от настроенного префикса.
  bool injected = false;
  uint32_t requestedAt = 0;
  uint8_t attempts = 0;
  size_t appLen = 0;
  size_t titleLen = 0;
  size_t subLen = 0;
  size_t msgLen = 0;
  // Атрибуты ограничены запросом ANCS_ATTR_LEN байт, локальные буферы взяты
  // с запасом на них: message — самый длинный атрибут уведомления.
  char app[64] = "";
  char title[128] = "";
  char subtitle[128] = "";
  char message[256] = "";
};

// Явное обнуление слота. `Pending()` и `Pending p = {}` по стандарту тоже
// обнуляют все поля, но здесь это критично для char-буферов и не должно
// зависеть от флагов сборки/оптимизации. Все поля Pending — тривиальные типы;
// если появится String или объект с конструктором, memset использовать нельзя.
// lastAttr выставляется отдельно: ноль — это ATTR_APP, а не ATTR_NONE.
void resetPending(Pending& p) {
  memset(&p, 0, sizeof(p));
  p.lastAttr = ATTR_NONE;
}

// Слоты сборки атрибутов. Тоже в PSRAM и по той же причине: 16 слотов по
// ~470 байт. Слот читается и пишется короткими фрагментами (appendText,
// copyText), а не потоком, поэтому задержка PSRAM не влияет на приём notify.
Pending* pend = nullptr;

// Есть ли память под кольца. Проверяется в ancs_init() и перед включением
// режима: без PSRAM-массивов конвейер уведомлений работать не может.
bool ancs_available() { return notes != nullptr && noteOrder != nullptr && pend != nullptr; }

// Слот, который прямо сейчас ждёт продолжения значения (attrLeft > 0). Data
// Source присылает продолжение без UID, и привязать его можно только к
// последнему запрошенному слоту: iOS отвечает по одному уведомлению за раз.
Pending* dsContSlot = nullptr;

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

// Освобождение транспортного слота (определение ниже): обнуляет его целиком, а
// не только `used`, иначе в слоте остаётся готовый ответ прошлого уведомления.
void releasePending(Pending& p);
// Публикация записи в кольцо (определение ниже).
void applyNote(const Pending& p);
void finishPending(Pending& p);

Pending* allocPending() {
  for (size_t i = 0; i < ANCS_MAX_PENDING; i++) {
    if (pend[i].used) continue;
    // Слот обнуляется при выдаче, а не только при вытеснении: после публикации
    // в нём остаются got=GOT_ALL, requested=true и текст прошлого уведомления,
    // и новое событие получило бы их как готовый ответ — на экран ушло бы
    // старое сообщение под новым UID без запроса атрибутов.
    if (dsContSlot == &pend[i]) dsContSlot = nullptr;
    resetPending(pend[i]);
    return &pend[i];
  }
  // Места нет: вытесняем самый старый слот.
  Pending* oldest = &pend[0];
  for (size_t i = 1; i < ANCS_MAX_PENDING; i++) {
    if ((int32_t)(pend[i].atMs - oldest->atMs) < 0) oldest = &pend[i];
  }
  if (dsContSlot == oldest) dsContSlot = nullptr;
  resetPending(*oldest);
  return oldest;
}

// Полное освобождение: слот должен стать таким же, как при загрузке. Если
// сбросить только `used = false`, опубликованный слот сохраняет `got=GOT_ALL`,
// `requested=true` и весь текст. Новое событие берёт такой слот в
// allocPending(), пропускает запрос атрибутов (`requested == true`) и
// публикуется как complete — на экране оказывается ПРЕДЫДУЩЕЕ сообщение.
void releasePending(Pending& p) {
  if (dsContSlot == &p) dsContSlot = nullptr;
  resetPending(p);
}

// Начать сбор атрибутов заново, сохранив личность слота (UID, seq, atMs).
//
// Зачем это нужно. iOS обновляет уведомление на месте двумя способами: `Added`
// по тому же UID или `Modified`. В обоих случаях новое тело приходит только по
// запросу в Control Point — само событие Notification Source текста не несёт.
// Поэтому слот, уже получивший `requested=true`, обязан отреагировать на
// обновление новым запросом: иначе `checkPendingTimeouts()` опубликует запись с
// прежним телом (got уже GOT_ALL), и экран покажет устаревшую подсказку.
//
// Сбрасываются именно собранные значения и состояние запроса, а `used`,
// `uidRaw`, `uidKey`, `seq`, `atMs` остаются: запись в кольце обновится на
// месте (applyNote() ищет слот по UID), порядок шторки не поедет, а `seq`
// по-прежнему не даст экрану принять старую запись за свежую.
void restartAttrs(Pending& p) {
  if (dsContSlot == &p) dsContSlot = nullptr;
  p.got = 0;
  p.lastAttr = ATTR_NONE;
  p.attrLeft = 0;
  p.attrWaits = 0;
  p.requested = false;
  p.refresh = false;
  p.wroteOk = false;
  p.requestedAt = 0;
  p.attempts = 0;
  p.appLen = 0;
  p.titleLen = 0;
  p.subLen = 0;
  p.msgLen = 0;
  p.app[0] = '\0';
  p.title[0] = '\0';
  p.subtitle[0] = '\0';
  p.message[0] = '\0';
}

// Слот собран: опубликовать запись в кольцо и освободить транспортный слот.
//
// Если за время сборки по тому же UID успело прийти обновление, собранное тело
// может быть уже старым. Такое тело всё равно публикуется: в кольце лежит та же
// запись, и повторный текст ничего не меняет на экране. Затем слот не
// освобождается, а начинает новый круг — иначе при частых обновлениях прибор
// мог бы вообще никогда не опубликовать запись. Пропускать публикацию ради
// «только свежего тела» нельзя: отправитель вправе обновлять уведомление чаще,
// чем успевает пройти один запрос атрибутов.
void finishPending(Pending& p) {
  const bool refresh = p.refresh;
  applyNote(p);
  if (refresh) {
    alog("ANCS refresh uid=%lu (update during attrs)", (unsigned long)p.uidKey);
    restartAttrs(p);  // снимает refresh; слот досылает requestMissingAttrs()
    return;
  }
  releasePending(p);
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

// Диагностика собранного уведомления — без самих текстов. Текст уведомления
// (в том числе личные сообщения) на карту не пишется вообще: журнал нужен,
// чтобы отличить «атрибуты не дошли» от «дошли, но пакет битый», а для этого
// достаточно длин. Полные строки видны только в дампе host->console().
void logNote(const Pending& p) {
  alog("ANCS NOTE uid=%lu ev=%u cat=%u cnt=%u flags=%02X got=%02X complete=%d "
       "len=%u/%u/%u/%u",
       (unsigned long)p.uidKey, (unsigned)p.event, (unsigned)p.category,
       (unsigned)p.count, (unsigned)p.flags, (unsigned)p.got,
       (p.got & GOT_ALL) == GOT_ALL ? 1 : 0, (unsigned)strlen(p.app),
       (unsigned)strlen(p.title), (unsigned)strlen(p.subtitle),
       (unsigned)strlen(p.message));
}

// Слот активной записи с этим UID или nullptr. Поиск идёт от свежих к старым:
// уведомление, обновлённое приложением, находится за один шаг.
AncsNote* findNoteLocked(uint32_t uid) {
  for (size_t k = 0; k < noteCount; k++) {
    const size_t idx = (noteHead + noteCapacity - 1 - k) % noteCapacity;
    if (notes[idx].active && notes[idx].uid == uid) return &notes[idx];
  }
  return nullptr;
}

// Точка входа всего конвейера: новое уведомление, его обновление или удаление.
// Кольцо хранит состояние шторки, а не историю, поэтому:
//  - Added с известным UID — это обновление текста на месте (Яндекс Карты так
//    повторяют подсказку с уменьшившимся расстоянием), а не новая запись;
//  - Modified без записи добавляет её: после реконнекта iOS мог прислать
//    изменение раньше, чем pre-existing Added;
//  - Removed гасит запись по UID и не пишет дубль в кольцо.
// Тексты уведомлений на карту не пишутся: в журнал уходят только счётчики и
// длины, полный набор виден в дампе host->console().
void applyNote(const Pending& p) {
  AncsNote n = {};
  n.uid = p.uidKey;
  n.atMs = p.atMs;
  n.seq = p.seq;
  n.event = p.event;
  n.category = p.category;
  n.count = p.count;
  n.flags = p.flags;
  n.active = p.event != EVENT_REMOVED;
  n.complete = (p.got & GOT_ALL) == GOT_ALL;
  copyText(n.app, sizeof(n.app), p.app);
  copyText(n.title, sizeof(n.title), p.title);
  copyText(n.message, sizeof(n.message), p.message);
  logNote(p);

  lockState();
  AncsNote* slot = findNoteLocked(p.uidKey);
  // Фильтр по началу тела: в кольце остаются только те уведомления, которые
  // нужны приемнику, и чужие записи шторки не вытесняют её из маленького кольца.
  //
  // Фильтр отсекает только НОВЫЕ записи. Уже принятую он не трогает даже при
  // несовпадении: иначе обновление, сменившее тело, оставило бы в кольце прежний
  // текст, и подсказка залипла бы (экран ищет запись по префиксу и нашёл бы
  // устаревшую). Такая запись просто обновится и перестанет находиться.
  //
  // Пустое тело — это ещё не ответ: в него мог не доехать message (таймаут
  // Control Point), и по нему нельзя судить, чужое уведомление или своё.
  // Такую запись кладём в кольцо как раньше: обновление по тому же UID найдёт
  // её на месте и пройдёт мимо фильтра, а Removed по UID погасит. Если отбросить
  // её здесь, Removed попадёт в «неизвестный UID» и старая подсказка останется
  // на экране.
  //
  // Removed сюда не попадает намеренно: событие удаления тела не несёт, а
  // запись по UID гасить всё равно нужно — иначе подсказка залипла бы на
  // экране до конца поездки (навигатор закрывает уведомление при остановке).
  const bool bodyKnown = n.message[0] || n.complete;
  if (!slot && bodyKnown && noteFilter[0] && !p.injected &&
      p.event != EVENT_REMOVED &&
      strncmp(n.message, noteFilter, strlen(noteFilter)) != 0) {
    unlockState();
    return;
  }
  if (slot) {
    // Свежие атрибуты могли не дойти (таймаут Control Point) — не затираем
    // уже собранный текст пустыми строками. Для Removed это тоже верно: у
    // события удаления атрибутов нет, а текст записи нужен экрану.
    const bool keep = !n.complete && slot->event != EVENT_REMOVED;
    const uint32_t firstAt = slot->atMs;
    if (keep) {
      if (!n.app[0]) copyText(n.app, sizeof(n.app), slot->app);
      if (!n.title[0]) copyText(n.title, sizeof(n.title), slot->title);
      if (!n.message[0]) {
        // Тело не пришло: на экран уйдёт ПРЕЖНИЙ текст. Именно эта строка и
        // отличает «обновление доехало» от «прибор молча оставил старое»: без
        // неё оба случая выглядят одинаково. Removed сюда не попадает — у него
        // нет своих атрибутов, и текст берётся штатно.
        alog("ANCS keep uid=%lu body (no new message, complete=%d)",
                    (unsigned long)n.uid, (int)slot->complete);
        noteStaleBody++;
        copyText(n.message, sizeof(n.message), slot->message);
      }
      if (n.count == 0) n.count = slot->count;
    }
    const bool wasActive = slot->active;
    n.atMs = firstAt;  // позиция в списке не прыгает от обновления текста
    // Порядок тоже не должен меняться: повторный Added по тому же UID — это
    // обновление текста на месте, а не новое уведомление в шторке.
    n.seq = slot->seq;
    // Прежний `complete` переносится намеренно, и это безопасно только потому,
    // что тело обновления перечитывается заново (`restartAttrs()`) с чистых
    // буферов: частичный ответ здесь означает «часть полей не дошла», и
    // недостающие берутся из прежней записи выше. Без перечитывания этот OR
    // скрывал бы, что текст остался старым.
    n.complete = slot->complete || n.complete;
    *slot = n;
    if (wasActive && !n.active) {
      noteActive--;
    } else if (!wasActive && n.active) {
      noteActive++;
    }
  } else if (n.active) {
    // Кольцо заполнено до предела: сначала переиспользуем погашенный слот,
    // чтобы череда Added→Removed по одним и тем же UID не вытесняла живые
    // записи. Если погашенных нет — освобождаем самый старый активный.
    AncsNote* reuse = nullptr;
    if (noteCount == noteCapacity) {
      for (size_t k = noteCount; k > 0; k--) {
        const size_t idx = (noteHead + noteCapacity - k) % noteCapacity;
        if (!notes[idx].active) {
          reuse = &notes[idx];
          break;
        }
      }
    }
    if (reuse) {
      *reuse = n;
    } else {
      if (noteCount == noteCapacity && notes[noteHead].active) noteActive--;
      notes[noteHead] = n;
      noteHead = (noteHead + 1) % noteCapacity;
      if (noteCount < noteCapacity) noteCount++;
    }
    noteActive++;
  }
  // Removed по UID, которого мы не знаем, в кольцо не попадает: на экране его
  // и не было. В журнале при этом остаются обе строки — `NAVS raw` из drainNs()
  // и `ANCS NOTE` из logNote() выше: по ним видно, что событие дошло и было
  // отброшено, а не потерялось.
  // Версию тогда не трогаем: с фильтром таких событий большинство (чужие
  // уведомления шторки), и каждый рост версии заставлял бы экран заново
  // пересобирать подсказку и перерисовываться без единого изменения.
  if (!slot && !n.active) {
    unlockState();
    return;
  }
  noteTotal++;
  notesVersion++;
  unlockState();
}

// Новый линк: iOS заново присылает pre-existing, то есть актуальный состав
// шторки. Старые записи гасим, чтобы на экране не оставались фантомы
// уведомлений, закрытых в телефоне за время, пока прибор был отключён.
void resetNotesForLink() {
  lockState();
  noteHead = 0;
  noteCount = 0;
  noteActive = 0;
  notesVersion++;
  unlockState();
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

// final=false — пришла только часть значения (блок урезан MTU, продолжение
// будет следующим notify). Флаг GOT_* в этом случае НЕ ставится: иначе
// applyNote() решит, что все атрибуты собраны, освободит слот, а продолжение
// придёт «в никуда» (`NAVD ... no-slot`) и текст останется обрезанным.
void appendAttr(Pending& p, uint8_t attr, const uint8_t* data, size_t len, bool final = true) {
  switch (attr) {
    case ATTR_APP:
      appendText(p.app, sizeof(p.app), p.appLen, data, len);
      if (final) p.got |= GOT_APP;
      break;
    case ATTR_TITLE:
      appendText(p.title, sizeof(p.title), p.titleLen, data, len);
      if (final) p.got |= GOT_TITLE;
      break;
    case ATTR_SUBTITLE:
      appendText(p.subtitle, sizeof(p.subtitle), p.subLen, data, len);
      if (final) p.got |= GOT_SUB;
      break;
    case ATTR_MESSAGE:
      appendText(p.message, sizeof(p.message), p.msgLen, data, len);
      if (final) p.got |= GOT_MSG;
      break;
    default:
      // MessageSize/Date/метки действий в слот не пишутся — для спайка важны
      // первые четыре атрибута. lastAttr в этом случае сбрасывается: хвост
      // такого атрибута дописывать некуда, и приклеивать его к предыдущему
      // тексту нельзя.
      p.lastAttr = ATTR_NONE;
      return;
  }
  // Ставится и для final=false: именно этот атрибут будет продолжен следующей
  // нотификацией. При установке только для final у усечённого по MTU message
  // (attr=3) lastAttr оставался от предыдущего subtitle (attr=2), и остаток
  // текста дописывался в subtitle — конец сообщения оказывался в поле
  // подзаголовка.
  p.lastAttr = attr;
}

// ---------- Колбэки NimBLE (выполняются в задаче хоста) ----------

void notifCB(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  if (len < 8) return;
  lockNs();
  const size_t next = (nsWrite + 1) % ANCS_NS_RING;
  if (next != nsRead) {
    memcpy(nsRing[nsWrite], data, 8);
    nsWrite = next;
    nsTotal++;
  } else {
    nsDropped++;
  }
  unlockNs();
}

void dataCB(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  if (!len) return;
  lockDs();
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
  unlockDs();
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
  // Имя приходит отдельным пакетом scan response. Пустой advertisement не должен
  // стирать уже известное имя — иначе строка мигает между именем и `<unknown>`.
  std::string name = d->haveName() ? d->getName() : "";

  lockState();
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
    copyText(found[idx].name, sizeof(found[idx].name),
             name.empty() ? "<unknown>" : name.c_str());
  } else if (!name.empty()) {
    copyText(found[idx].name, sizeof(found[idx].name), name.c_str());
  }
  copyText(found[idx].address, sizeof(found[idx].address), addr.c_str());
  found[idx].rssi = d->getRSSI();
  found[idx].ancs = ancs;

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
  unlockState();
}

class AncsScanCB : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* d) override {
    const bool ancs = advertisesAncs(d);
    recordFound(d, ancs);
    if (!ancs || !autoConn || connecting || connected) return;
    // Само подключение делает ancs_loop(): connect() блокируется, а адрес и тип
    // нужно успеть скопировать, пока устройство живёт внутри onResult().
    lockState();
    copyText(targetAddr, sizeof(targetAddr), d->getAddress().toString().c_str());
    targetRandom = d->getAddress().getType() == BLE_ADDR_RANDOM;
    unlockState();
    NimBLEDevice::getScan()->stop();
    req.connect = true;
  }

  void onScanEnd(const NimBLEScanResults&, int) override {
    req.scanRunning = false;
    req.scanDone = true;
  }
};
AncsScanCB ancsScanCB;

class AncsClientCB : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient*) override { alog("[ANCS] link up"); }
  void onConnectFail(NimBLEClient*, int reason) override {
    alog("[ANCS] connect fail %d", reason);
    linkFailed = true;
    linkFailedReason = reason;
  }
  void onDisconnect(NimBLEClient*, int reason) override {
    alog("[ANCS] link down %d", reason);
    linkLost = true;
    linkLostReason = reason;
  }
};
AncsClientCB ancsClientCB;

// ---------- Работа с GATT (только ancsTask) ----------

// После обрыва слоты с незапрошенными атрибутами бесполезны: уведомление
// придёт заново уже в другой сессии, а старый UID только займёт место.
void clearPending() {
  for (size_t i = 0; i < ANCS_MAX_PENDING; i++) resetPending(pend[i]);
  dsContSlot = nullptr;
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
  timer.aliveCheck = 0;
  // Повтор подписки живёт ровно один линк: на новом счётчики и ожидание с нуля.
  replayTries = 0;
  timer.replay = 0;
  peerConn = 0xFFFF;
  clearGatt();
  clearPending();
  lockState();
  linkedValid = false;
  unlockState();
  if (why) alog("ANCS link off: %s", why);
}

// Полный discovery таблицы GATT телефона: без него не понять, что именно отдал
// iPhone. В журнал пишутся только характеристики с notify/write, не больше
// двенадцати на сервис — строки дорогие.
bool pickAncsChars(NimBLEClient* c) {
  bool hasNs = false, hasCp = false, hasDs = false;
  // getServices(true) возвращает пустой вектор и при «ANCS нет», и при
  // оборванном discovery, а код ошибки кладёт в m_lastErr. Без него в журнале
  // нельзя отличить «у телефона нет сервисов» от «линк умер посреди discovery»
  // (ровно это и было видно на коротких входящих линках: CHARS ns=0 и обрыв
  // через 20 мс, при этом getServices вернул 0 сервисов).
  const auto svcs = c->getServices(true);
  const int discErr = c->getLastError();
  if (svcs.empty()) {
    alog("ANCS discovery empty: services=%u err=%d", (unsigned)svcs.size(), discErr);
  }
  for (auto* svc : svcs) {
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
        alog("GATT %s/%s n=%d w=%d", su.c_str(), u.c_str(), n ? 1 : 0, w ? 1 : 0);
        logged++;
      }
    }
  }
  alog("ANCS CHARS ns=%d cp=%d ds=%d", hasNs ? 1 : 0, hasCp ? 1 : 0, hasDs ? 1 : 0);
  return hasNs && hasCp && hasDs;
}

// Порядок подписок важен: Data Source поднимается ПЕРВЫМ. Всплеск шторки iOS
// начинает отдавать сразу после записи CCCD в Notification Source, а ответы на
// запрос атрибутов идут через Data Source. При обратном порядке первые события
// приходят раньше, чем готов приёмник ответов, и часть текстов теряется
// (`Added` без `NAVD`). Apple этот порядок не требует, но укладывается в него.
bool subscribeAll() {
  bool ok = true;
  if (chrData && !chrData->subscribe(chrData->canNotify(), dataCB, true)) ok = false;
  if (chrNotif && !chrNotif->subscribe(chrNotif->canNotify(), notifCB, true)) ok = false;
  alog("ANCS SUB ns=%d ds=%d ok=%d", chrNotif ? 1 : 0, chrData ? 1 : 0, ok ? 1 : 0);
  return ok;
}

// Повторная подписка на Notification Source: снять CCCD и поставить заново.
// iOS не гарантирует всплеск pre-existing при подписке — на свежем спаривании
// он иногда отдаёт только `Removed` по UID прошлой сессии, и экран остаётся
// пустым при непустой шторке телефона. Снятие и установка CCCD заставляет iOS
// прислать состав шторки заново. Дубли не страшны: applyNote() обновляет запись
// по UID на месте, а не добавляет вторую.
bool resubscribeNotif() {
  if (!chrNotif) return false;
  // unsubscribe() обнуляет и колбэк, и CCCD, поэтому порядок именно такой:
  // сначала снять подписку, потом поставить заново. Внутри setNotify() колбэк
  // возвращается ДО записи CCCD, так что всплеск, который iOS пришлёт сразу
  // после записи, уже будет кому принять.
  chrNotif->unsubscribe(true);
  const bool ok = chrNotif->subscribe(chrNotif->canNotify(), notifCB, true);
  alog("ANCS replay: resubscribe ns ok=%d", ok ? 1 : 0);
  return ok;
}

// Всплеска не было — переподписываемся, но не больше ANCS_REPLAY_TRIES раз за
// линк: если iOS не хочет отдавать шторку, цикл снятия/установки CCCD будет
// только дёргать телефон без пользы.
void checkReplay() {
  const uint32_t now = millis();
  if ((int32_t)(now - timer.replay) < 0) return;
  // Всплеск пришёл (любое событие Notification Source) — больше ничего не
  // делаем: pre-existing уже разобраны, повтор только задвоил бы запросы.
  if (nsTotal != nsAtSubscribe) return;
  if (replayTries >= ANCS_REPLAY_TRIES) return;
  replayTries++;
  alog("ANCS replay %u/%u: no burst after subscribe, resubscribing",
              (unsigned)replayTries, (unsigned)ANCS_REPLAY_TRIES);
  // Переподписка блокирующая, и всплеск может прийти прямо во время неё.
  // Поэтому `nsAtSubscribe` не трогаем: событие, пришедшее в этом окне,
  // следующей проверкой будет засчитано как всплеск. Срок тоже отсчитываем от
  // завершения записи CCCD, иначе он истечёт мгновенно.
  resubscribeNotif();
  timer.replay = millis() + ANCS_REPLAY_WAIT_MS;
}

bool writeCp(const uint8_t* bytes, size_t len, const char* what, uint8_t tag) {
  if (!chrControl) return false;
  if (cmdLogged < ANCS_CMD_LOG_MAX) {
    cmdLogged++;
    alog("ANCS CMD %s tag=%u %02X %02X %02X %02X %02X %02X %02X", what, (unsigned)tag,
                bytes[0], len > 1 ? bytes[1] : 0, len > 2 ? bytes[2] : 0,
                len > 3 ? bytes[3] : 0, len > 4 ? bytes[4] : 0, len > 5 ? bytes[5] : 0,
                len > 6 ? bytes[6] : 0);
  }
  const bool ok = chrControl->writeValue(bytes, len, true);
  if (!ok) {
    alog("ANCS CMD %s write fail", what);
    // Подписки могли подняться раньше спаривания, и тогда Control Point
    // отвечает Insufficient Authentication на каждую запись. Единственный
    // правильный момент для security request — прямо здесь: pumpGatt() после
    // SUBSCRIBED больше не зовётся, и без этого запроса attr-конвейер стоит
    // «вечно write fail»: события идут, а ответы приходят только на ранее
    // запрошенные атрибуты чужих UID.
    const uint32_t now = millis();
    if (peerConn != 0xFFFF && (int32_t)(now - timer.security) >= 5000) {
      timer.security = now;
      int rc = 0;
      const bool sec = NimBLEDevice::startSecurity(peerConn, &rc);
      alog("ANCS security=%d handle=%u rc=%d (write fail)", sec ? 1 : 0,
                  (unsigned)peerConn, rc);
    }
  }
  cmdSent++;
  return ok;
}

// Запрашиваем четыре атрибута уведомления ОДНОЙ командой Control Point.
// ANCS разрешает перечислить несколько attributeID в одном
// GetNotificationAttributes, и это важно не для красоты: каждая запись в CP
// блокирует задачу на ~100-150 мс (видно по интервалам `ANCS CMD` в журнале).
// Четыре отдельные записи дают ~0.5 с на уведомление, за это время кольцо
// Notification Source переполняется и часть pre-existing не доходит до разбора.
//
// Повтор (retry) не просит уже полученное: appendAttr() дописывает чанки в тот
// же буфер, и повторный ответ даёт склейку вида
// «com.LazadaSEA.Lazadacom.LazadaSEA.Lazada».
void requestAttrs(Pending& p) {
  // Новый цикл запросов: факт успешной записи нужен для решения о перевороте
  // UID, накопленное значение предыдущего цикла не подходит. Заодно снимается
  // `refresh`: запрос ниже и есть перечитывание тела после обновления.
  p.wroteOk = false;
  p.refresh = false;
  // Продолжение, пришедшее от предыдущего цикла, не должно попасть в новый:
  // буферы ниже обнуляются, значит и «последний атрибут» теряет смысл.
  p.lastAttr = ATTR_NONE;
  p.attrLeft = 0;
  uint8_t buf[24];
  size_t n = 0;
  buf[n++] = CMD_GET_NOTE_ATTRS;
  putUid(buf + n, p);
  n += 4;

  struct Req {
    uint8_t attr;
    uint8_t flag;
    char* dst;
    size_t* len;
  };
  Req reqs[] = {
      {ATTR_APP, GOT_APP, p.app, &p.appLen},
      {ATTR_TITLE, GOT_TITLE, p.title, &p.titleLen},
      {ATTR_SUBTITLE, GOT_SUB, p.subtitle, &p.subLen},
      {ATTR_MESSAGE, GOT_MSG, p.message, &p.msgLen},
  };
  uint8_t attrCount = 0;
  for (const Req& r : reqs) {
    if (p.got & r.flag) continue;  // уже собрано — второй раз не просим
    r.dst[0] = '\0';               // оборванный ответ не должен склеиться
    *r.len = 0;
    buf[n++] = r.attr;
    if (r.attr != ATTR_APP) {
      buf[n++] = (uint8_t)(ANCS_ATTR_LEN & 0xFF);
      buf[n++] = (uint8_t)((ANCS_ATTR_LEN >> 8) & 0xFF);
    }
    attrCount++;
  }
  if (attrCount) {
    if (writeCp(buf, n, "getattr", attrCount)) p.wroteOk = true;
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
  lockNs();
  nsRead = nsWrite = 0;
  unlockNs();
  lockDs();
  dsRead = dsWrite = 0;
  unlockDs();
  lockState();
  noteHead = 0;
  noteCount = 0;
  noteActive = 0;
  notesVersion++;
  foundCount = 0;
  unlockState();
  for (size_t i = 0; i < ANCS_MAX_PENDING; i++) resetPending(pend[i]);
  // Счётчики тоже с нуля: строка ANCSSTAT должна описывать текущий заход, а не
  // накопленное с загрузки.
  nsTotal = dsTotal = 0;
  nsDropped = dsDropped = cmdSent = noteTotal = 0;
  noteUpdates = noteStaleBody = 0;
}

// Входящее подключение iPhone к нашей рекламе — штатный путь ANCS: прибор
// остаётся peripheral, но GATT-клиентом выступает он же. Адрес и conn_handle
// нужны в ancs_loop(), поэтому слушатель GAP только копирует их и поднимает
// флаг. Разбор соединения и security — в ancsTask.
int gapEvent(ble_gap_event* event, void*) {
  if (!enabled || !event) return 0;
  switch (event->type) {
    case BLE_GAP_EVENT_CONNECT: {
      // `connecting` здесь не повод отбрасывать событие: пока мы звоним
      // сохранённому телефону, он может подключиться к нашей рекламе первым, и
      // это заведомо лучший линк, чем входящий. Если событие потерять, прибор
      // продолжит звонить в уже подключённый телефон до таймаута, а линк
      // останется неразобранным. Попытку отменяет handlePeerUp(), увидев этот
      // флаг.
      //
      // Роль обязательна: событие приходит и на наше собственное исходящее
      // соединение (role=master), а его разбирает NimBLEClient. Без проверки
      // роли handlePeerUp() принял бы свой же линк за входящий.
      if (event->connect.status != 0) break;
      // Событие приносит только conn_handle, адрес берём из описания соединения.
      ble_gap_conn_desc desc = {};
      if (ble_gap_conn_find(event->connect.conn_handle, &desc) != 0) break;
      if (desc.role != BLE_GAP_ROLE_SLAVE) break;
      // `peerUp` в условии — второй CONNECT, пришедший раньше, чем ancs_loop()
      // успел разобрать первый. Без него новая пара перезаписала бы peerConn, а
      // предыдущий линк остался бы висеть: iOS показал бы «Подключено», данные
      // шли бы в никуда, и обрыв этого линка никто бы не разобрал.
      if (connected || peerUp) {
        // Второе входящее соединение при живом линке не нужно: прибор держит
        // один линк с телефоном. Оставлять его висеть нельзя — iOS показал бы
        // «Подключено», а данные шли бы через первый линк, и обрыв одного из
        // двух разбирался бы как обрыв всего канала. Хендл запоминаем: событие
        // DISCONNECT от закрытого лишним линком придёт сюда же, и без этой
        // пометки оно выглядело бы как потеря рабочего соединения.
        alog("ANCS peer: extra link, closing handle=%u", (unsigned)event->connect.conn_handle);
        extraConn = event->connect.conn_handle;
        ble_gap_terminate(event->connect.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        break;
      }
      // Новая пара принята — пометка о «лишнем» линке к ней не относится.
      // Без сброса номер закрытого лишнего соединения мог бы совпасть с её
      // хендлом: если эта пара умрёт до подписки (connected ещё false, значит
      // `mine` пуст), DISCONNECT выглядел бы «чужим» и был бы отброшен вместе
      // с автодозвоном. Событие закрытия лишнего линка приходит раньше нового
      // CONNECT, поэтому сброс здесь ничего не теряет.
      extraConn = 0xFFFF;
      const NimBLEAddress peer(desc.peer_id_addr);
      copyText(peerAddr, sizeof(peerAddr), peer.toString().c_str());
      peerAddrType = peer.getType();
      peerConn = event->connect.conn_handle;
      peerUp = true;
      break;
    }
    case BLE_GAP_EVENT_DISCONNECT: {
      const uint16_t h = event->disconnect.conn.conn_handle;
      // Рабочий линк — тот, что держит объект клиента. Всё остальное (лишнее
      // входящее, которое мы закрыли сами, чужое соединение) к каналу ANCS не
      // относится. Сравнение по хендлу, а не по таймеру: хендл активного
      // соединения уникален, а запоздавшее событие от закрытого лишнего линка
      // иначе попало бы в разбор и зря уронило рабочий канал.
      const uint16_t mine = (cli && connected) ? cli->getConnHandle() : 0xFFFF;
      // Первое условие — лишний линк, который мы сами закрыли. Проверка `h !=
      // mine` обязательна: номера хендлов переиспользуются, и после закрытия
      // лишнего тот же номер может достаться рабочему соединению — без неё
      // настоящий обрыв рабочего канала выглядел бы как «чужой».
      const bool extra = extraConn != 0xFFFF && h == extraConn && h != mine;
      if (extra || (mine != 0xFFFF && h != mine)) {
        if (h == extraConn) extraConn = 0xFFFF;
        alog("ANCS stray disconnect handle=%u reason=%d (ignored)", (unsigned)h,
             event->disconnect.reason);
        break;
      }
      if (connected) {
        // Обрыв входящего соединения (штатный путь) и созданного нами клиента
        // (поиск по рекламе) приходит сюда одинаково.
        linkLostReason = event->disconnect.reason;
        linkLost = true;
      }
      else if (peerUp && h == peerConn) {
        // Входящий линк закрылся раньше, чем ancs_loop() успел его разобрать:
        // CONNECT и DISCONNECT попали в одну пачку событий. Без этой ветки
        // handlePeerUp() вызвал бы srv->getClient() по уже мёртвому хендлу,
        // получил nullptr и оставил прибор в рекламе без автодозвона.
        peerUp = false;
        linkLostReason = event->disconnect.reason;
        linkLost = true;
      }
      else if (connecting && cliFromServer && h == peerConn) {
        // Входящий линк умер, не дожив до подписки. Эту ветку нельзя пропускать:
        // `connected` ещё false, значит первая ветка мимо, а вторая
        // (`!connecting`) тоже мимо. `pumpGatt()` в это время не работает (он
        // требует `connected`), поэтому дедлайн discovery не срабатывает, а
        // таймаут connect() просто возвращает рекламу без автодозвона — прибор
        // висит в рекламе до ручного тапа в настройках телефона. Разбираем как
        // обычный обрыв: handleLinkLost() сбросит состояние и запланирует
        // переподключение.
        linkLostReason = event->disconnect.reason;
        linkLost = true;
      }
      else if (!connecting) {
        peerDown = true;
      }
      break;
    }
    default:
      break;
  }
  return 0;
}

bool hookGap() {
  if (gapHooked) return true;
  gapHooked = NimBLEDevice::setCustomGapHandler(&gapEvent, nullptr);
  alog("ANCS gap listener=%d", gapHooked ? 1 : 0);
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
  if (!req.scanRunning && scan && scan->isScanning()) scan->stop();
  if (!radioIdleForGatt()) return false;
  const uint32_t now = millis();
  if ((int32_t)(now - timer.serverTry) < 500) return false;
  timer.serverTry = now;
  serverReady = srv->start();
  alog("ANCS server start=%d", serverReady ? 1 : 0);
  return serverReady;
}

void startAdvertise() {
  const uint32_t now = millis();
  // Без ограничения ветка «не подключены» звала бы это каждые 4 мс, а неудачный
  // adv->start() заполнил бы журнал строками.
  if ((int32_t)(now - timer.adv) < (int32_t)ANCS_SCAN_GAP_MS) return;
  hookGap();
  // Пока сервер не поднялся (например, ELM ещё не отпустил скан), паузу не
  // отсчитываем: иначе первая реклама уехала бы на 7 с вперёд.
  if (!ensureServer()) return;
  timer.adv = now;
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  if (!adv) {
    alog("ANCS adv: no advertising object");
    return;
  }
  // «Настройки → Bluetooth» на iPhone показывают не любой connectable-прибор, а
  // только похожий на стандартный аксессуар: у него в рекламе есть adopted-сервис
  // и appearance. Одного ANCS-solicitation (AD 0x15) Settings не хватает:
  // пакет уходит в эфир (active=1), а телефон не реагирует.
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
  const char* advName = host && host->deviceName() ? host->deviceName() : "";
  if (advName[0]) data.setName(advName);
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
    alog("ANCS adv start failed data=%d rsp=%d", okData ? 1 : 0, okResp ? 1 : 0);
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
  alog("ANCS adv on name=%s data=%d rsp=%d adv=%u rsp=%u active=%d addr=%s hex=%s rsphex=%s",
              advName[0] ? advName : "-", okData ? 1 : 0, okResp ? 1 : 0,
              (unsigned)data.getPayload().size(), (unsigned)resp.getPayload().size(),
              adv->isAdvertising() ? 1 : 0,
              NimBLEDevice::getAddress().toString().c_str(), hex, rspHex);
}

void startScan(const char* why) {
  const uint32_t now = millis();
  if (req.scanRunning || (int32_t)(now - timer.scan) < (int32_t)ANCS_SCAN_GAP_MS) return;
  timer.scan = now;
  NimBLEScan* scan = NimBLEDevice::getScan();
  // ELM мог оставить запущенный скан: освобождаем объект до того, как ставим
  // свои колбэки, иначе start() вернёт BLE_HS_EBUSY.
  scan->stop();
  // Объект сканирования на устройстве один. Хост обязан вернуть свои колбэки
  // при radioRelease() (см. AncsHost); здесь забираем объект себе.
  scan->setScanCallbacks(&ancsScanCB, true);  // true = дубликаты нужны (фильтр выключен)
  scan->setActiveScan(true);
  // Имя в рекламе почти всегда приходит отдельным пакетом scan response, поэтому
  // окно равно интервалу, а ответ ждём меньше длительности скана. Те же параметры
  // ставит useOwnScan() в src/elm_ble.cpp — объект сканирования один на устройство.
  scan->setInterval(45);
  scan->setWindow(45);
  scan->setScanResponseTimeout(1500);
  lockState();
  foundCount = 0;
  unlockState();
  if (!scan->start(ANCS_SCAN_MS, false)) {
    alog("ANCS scan busy (%s)", why);
    return;
  }
  req.scanRunning = true;
  setStatus(Scanning);
  alog("ANCS scan start (%s)", why);
}

bool connectTo(const char* addr, bool random, const char* why) {
  if (!addr || !addr[0]) {
    alog("ANCS connect: no target (%s)", why);
    return false;
  }
  if (connecting) {
    alog("ANCS connect: attempt in flight");
    return false;
  }
  const NimBLEAddress target(addr, random ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC);
  cli = NimBLEDevice::getClientByPeerAddress(target);
  if (!cli) cli = NimBLEDevice::getDisconnectedClient();
  if (!cli) {
    if (NimBLEDevice::getCreatedClientCount() >= NIMBLE_MAX_CONNECTIONS) {
      alog("ANCS connect: no free client");
      return false;
    }
    cli = NimBLEDevice::createClient();
    cli->setClientCallbacks(&ancsClientCB, false);
    cli->setConnectionParams(ANCS_CONN_INTERVAL_MIN, ANCS_CONN_INTERVAL_MAX, ANCS_CONN_LATENCY,
                             ANCS_CONN_SUPERVISION);
    cli->setConnectTimeout(ANCS_CONNECT_TIMEOUT_MS);
  }
  cliFromServer = false;
  connecting = true;
  reconnectBlocked = false;  // явное подключение снимает запрет
  gattSubscribed = false;
  nameRead = false;
  replayTries = 0;
  timer.replay = 0;
  extraConn = 0xFFFF;  // пометка от прошлого линка к этому соединению не относится
  clearGatt();
  // Колбэки принадлежат тому, кто создал объект клиента. Объект переиспользуется
  // разными модулями (getDisconnectedClient()), поэтому если он достался нам от
  // хоста, его onDisconnect указывает в чужой код — в журнале это выглядело как
  // `GATT onDisconnect reason=520` вместо разбора ANCS, а `linkLost` не
  // поднимался вовсе. Ставим свои колбэки на КАЖДОМ подключении и тем самым
  // гарантируем, что обрыв разберёт ancs_loop(), а не чужая задача.
  cli->setClientCallbacks(&ancsClientCB, false);
  connectStartedAt = millis();
  setStatus(Connecting);
  alog("ANCS connect addr=%s type=%d (%s)", addr, (int)(random ? 1 : 0), why);
  if (!cli->connect(target, true, true, true)) {
    connecting = false;
    alog("ANCS connect rejected by NimBLE addr=%s", addr);
    setStatus(Advertising);
    return false;
  }
  return true;
}

void finishConnect() {
  char addr[24];
  lockState();
  copyText(addr, sizeof(addr), targetAddr);
  unlockState();

  connecting = false;
  connected = true;
  gattSubscribed = false;
  gattRetryAt = 0;
  linkUpAt = millis();
  timer.snap200 = false;
  timer.snap1000 = false;
  lastAliveOkMs = linkUpAt;
  peerConn = cli->getConnHandle();
  // Параметры связи просим на КАЖДОМ линке, а не только при createClient():
  // входящее соединение от iPhone поднимает стек со своими умолчаниями, и
  // 2-секундный таймаут надзора был ровно причиной разрывов `reason=520`.
  // Для линка, где мы central, это то же самое обновление параметров.
  //
  // На входящем линке просьбу откладываем: смена параметров на соединении,
  // которому ещё нет и секунды, — это та же процедура, что один раз уронила
  // контроллер (`INT_WDT` в `ll_connection_update_ind_handler_hack`), и ровно
  // в это окно попадают короткие входящие линки. Сверку сделает
  // reassertConnParams() через ANCS_PARAM_LINK_GRACE_MS.
  if (cliFromServer) {
    timer.paramFix = millis() + ANCS_PARAM_LINK_GRACE_MS;
  } else {
    cli->updateConnParams(ANCS_CONN_INTERVAL_MIN, ANCS_CONN_INTERVAL_MAX, ANCS_CONN_LATENCY,
                          ANCS_CONN_SUPERVISION);
    // Первую сверку параметров откладываем на один такт ANCSSTAT (10 с), а не на
    // полные 30: телефон применяет свои значения через несколько секунд, и ждать
    // полминуты с надзором 720 мс — это как раз окно, в котором линк и рвётся.
    timer.paramFix = millis() + ANCS_STAT_MS;
  }
  // Линк поднялся — серия переподключений больше не нужна.
  timer.reconnectTries = 0;
  timer.backoff = 0;
  reconnectWanted = false;
  // MTU: getMTU() сразу после link up возвращает 23, потому что обмен MTU ещё
  // идёт; через секунду в журнале уже видны ответы по 245 байт. Поэтому здесь
  // не зовём exchangeMTU() (стек делает это сам, а повторный вызов только
  // добавляет блокировку), и не считаем 23 проблемой — значение в строке
  // «link up» означает «на момент подписки», а не предел.
  const uint16_t mtu = cli->getMTU();
  alog("ANCS link up addr=%s mtu=%u via=%s", addr, (unsigned)mtu,
              cliFromServer ? "iphone" : "scan");
  if (advertising) {
    NimBLEDevice::stopAdvertising();
    advertising = false;
  }
  setStatus(Connecting);
}

// Подписки поднялись: с этого момента приходят Notification Source и Data Source.
void markLinked(const char* addr, bool rnd, uint16_t mtu) {
  // Чтение NVS и String делаем до мьютекса: callback скана в задаче хоста не
  // должен ждать, пока диск/NVS отдаст сохранённое имя телефона.
  String saved;
  if (!nameRead) saved = host->lastPhoneName();

  lockState();
  copyText(linked.address, sizeof(linked.address), addr);
  // Имя уже прочитано из 0x2A00 или сохранено в NVS — не затираем его
  // <unknown>: markLinked() вызывается повторно при переподписке.
  if (!nameRead) {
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
  unlockState();

  setStatus(Linked);
  alog("ANCS SUBSCRIBED name=%s addr=%s", linked.name, addr);
  const String name = String(linked.name);
  if (name != "<unknown>" && name.length()) host->saveLastPhoneName(name);
  host->saveLastPhone(String(addr));
  host->saveLastPhoneType(rnd ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC);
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
        lockState();
        copyText(linked.name, sizeof(linked.name), nm);
        unlockState();
        alog("ANCS PHONE NAME name=%s", nm);
        host->saveLastPhoneName(String(nm));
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
  if ((int32_t)(now - timer.security) < 5000) return;  // не спамить pairing
  timer.security = now;
  // Код возврата нужен: `security=0` сам по себе не говорит, почему отказ.
  // Частые значения: 2 (BLE_HS_ENOENT — неизвестный handle), 6 (EAGAIN —
  // процедура уже идёт), 12 (ENOTCONN — линк уже мёртв, а мы этого не знали).
  // Именно ENOTCONN в журнале означает «залипшее» состояние: прибор считает
  // себя подключённым, телефон — нет.
  int rc = 0;
  const bool ok = NimBLEDevice::startSecurity(peerConn, &rc);
  alog("ANCS security=%d handle=%u rc=%d", ok ? 1 : 0, (unsigned)peerConn, rc);
}

// Планирование переподключения после обрыва, произошедшего по нашей
// инициативе. Нужна отдельно от handleLinkLost(): teardownLink() закрывает линк
// сами (дедлайн discovery, провал проверки живости), и на такое событие
// DISCONNECT приходит уже с connected == false, то есть в ветку peerDown, а не
// в разбор обрыва. Без этого прибор после первого же «мёртвого» линка просто
// оставался в рекламе — то самое поведение, из-за которого связь возвращал
// только ручной тап в настройках телефона.
void planReconnectAfterDrop() {
  // Выключенный режим сам решает, что показывать: звать эту функцию из ветки
  // выключения (teardownLink там тоже идёт) нельзя, иначе статус вернулся бы в
  // Advertising и экран показал бы «идёт реклама» при выключенном ANCS.
  if (!enabled) return;
  // Линк закрыт по просьбе пользователя: рекламу поднимет основной цикл, а
  // дозвон запрещён — здесь делать нечего.
  if (reconnectBlocked) {
    setStatus(Advertising);
    return;
  }
  const uint32_t life = millis() - linkUpAt;
  if (life < ANCS_SHORT_LINK_MS && shortLinks < 255) shortLinks++;
  else if (life >= ANCS_SHORT_LINK_MS) shortLinks = 0;

  reconnectWanted = true;
  timer.reconnectTries = 0;
  timer.reconnectAt = millis() + (shortLinks > ANCS_SHORT_LINK_LIMIT
                                      ? ANCS_RECONNECT_CYCLE_MS
                                      : ANCS_RECONNECT_DELAY_MS);
  if (shortLinks > ANCS_SHORT_LINK_LIMIT) {
    alog("ANCS reconnect: %u short links, backing off", (unsigned)shortLinks);
  }
  setStatus(Advertising);
}

void pumpGatt() {
  if (gattSubscribed || !cli || !connected) return;
  const uint32_t now = millis();
  // Линк поднялся, но ANCS-характеристик нет дольше дедлайна: это не «подождать
  // ещё», а мёртвый линк. Устройство показывает PHONE ON с `CHARS ns=0 cp=0
  // ds=0` и `security=0`, пока телефон уже считает его отключённым. Рвём сами и
  // уходим на переподключение — иначе состояние не лечится без перезагрузки.
  if ((int32_t)(now - linkUpAt) > (int32_t)ANCS_GATT_DEADLINE_MS) {
    alog("ANCS gatt deadline: no ANCS chars in %lu ms, dropping link",
                (unsigned long)(now - linkUpAt));
    teardownLink("gatt deadline");
    planReconnectAfterDrop();
    return;
  }
  if ((int32_t)(now - gattRetryAt) < 0) return;
  gattRetryAt = now + 2000;

  if (!chrNotif || !chrControl || !chrData) {
    if (!pickAncsChars(cli)) {
      alog("ANCS pump: ANCS нет, security request");
      requestSecurity(now);
      return;
    }
  }
  // Базовый счётчик событий снимается ДО записи CCCD: iOS начинает отдавать
  // всплеск ещё во время синхронной записи, в задаче хоста. Если запомнить
  // `nsTotal` после subscribeAll(), эти события попадут в базовую величину, и
  // checkReplay() решит, что всплеска не было, а лишняя переподписка заблокирует
  // задачу на секунды.
  const uint32_t nsBefore = nsTotal;
  if (subscribeAll()) {
    gattSubscribed = true;
    lastAliveOkMs = now;
    // Ждём всплеск шторки. Если за ANCS_REPLAY_WAIT_MS не придёт ни одного
    // события, iOS либо считает шторку пустой, либо не стал её повторять —
    // тогда переподпишемся (см. checkReplay()).
    //
    // Отсчёт идёт от ЗАВЕРШЕНИЯ подписки, а не от входа в pumpGatt(): запись
    // CCCD синхронная и на живом линке занимает секунды, поэтому срок,
    // отсчитанный от `now`, истекал бы раньше, чем телефон пришлёт всплеск, и
    // переподписка срабатывала бы на исправном линке.
    replayTries = 0;
    nsAtSubscribe = nsBefore;
    timer.replay = millis() + ANCS_REPLAY_WAIT_MS;
    char addr[24];
    bool rnd = false;
    lockState();
    copyText(addr, sizeof(addr), targetAddr);
    rnd = targetRandom;
    unlockState();
    markLinked(addr, rnd, cli->getMTU());
    return;
  }
  alog("ANCS pump: subscribe fail, security request");
  requestSecurity(now);
}

// «Пинг» соединения. BLE не требует трафика для поддержания линка: его держит
// контроллер пустыми пакетами, и отдельный heartbeat по ANCS не нужен. Проблема
// в другом — наш стек может продолжать считать линк живым после того, как iOS
// его закрыл (пользователь видит PHONE ON на приборе и «Не подключено» в
// телефоне). Поэтому раз в ANCS_ALIVE_CHECK_MS сверяем наше представление с
// контроллером: есть ли соединение по этому handle и отвечает ли телефон на
// запрос. Стоит это одного HCI-запроса, зато «залипшее» состояние видно сразу,
// а не через supervision timeout.
void checkLinkAlive() {
  const uint32_t now = millis();
  if ((int32_t)(now - timer.aliveCheck) < (int32_t)ANCS_ALIVE_CHECK_MS) return;
  timer.aliveCheck = now;
  // Проверяем только полностью рабочий линк. До подписки discovery ещё идёт, и
  // отсутствие сервиса GAP — норма (getService() вернёт nullptr на первом такте
  // после connect), а не признак обрыва. За это время за состоянием следит
  // дедлайн в pumpGatt().
  if (!cli || !connected || !gattSubscribed) return;

  const uint16_t handle = cli->getConnHandle();
  // Наш объект клиента мог разойтись с реальным состоянием стека: сверяемся с
  // NimBLE, а не только со своим флагом.
  if (!cli->isConnected()) {
    alog("ANCS alive: client not connected, dropping link");
    teardownLink("alive");
    planReconnectAfterDrop();
    return;
  }
  // Соединение есть по флагу клиента, но контроллер мог его уже не знать.
  ble_gap_conn_desc desc = {};
  if (ble_gap_conn_find(handle, &desc) != 0) {
    alog("ANCS alive: conn handle %u unknown to stack, dropping link", (unsigned)handle);
    teardownLink("alive");
    planReconnectAfterDrop();
    return;
  }
  // Флаги не заменяют запрос в эфир. ble_gap_conn_rssi() — HCI-команда
  // контроллеру по конкретному handle: если линк мёртв, она вернёт ненулевой
  // код, причём сразу, а не через supervision timeout. В отличие от чтения
  // Device Name (0x2A00), она не требует шифрования и потому не может сама
  // стать причиной ложного обрыва: отказ ATT из-за security выглядел бы как
  // «линк мёртв», и мы рвали бы рабочий линк каждые 15 с.
  int8_t rssi = 0;
  const int rc = ble_gap_conn_rssi(handle, &rssi);
  if (rc != 0) {
    alog("ANCS alive: rssi query failed rc=%d, dropping link", rc);
    teardownLink("alive rssi");
    planReconnectAfterDrop();
    return;
  }
  lastAliveOkMs = now;
}

// Телефон может вернуть свои параметры связи уже после нашего запроса в
// finishConnect(): в журнале это `ANCSLINK itvl=24 lat=0 sup=72`. Надзор 720 мс
// означает, что один-два пропущенных соединения объявляют телефон потерянным, и
// линк рвётся с reason=520. Лечим не «дёрганьем на каждый такт», а редкой
// повторной просьбой: один запрос раз в ANCS_PARAM_FIX_MS.
void reassertConnParams() {
  if (!cli || !connected) return;
  const uint32_t now = millis();
  if ((int32_t)(now - timer.paramFix) < 0) return;

  ble_gap_conn_desc d = {};
  if (ble_gap_conn_find(cli->getConnHandle(), &d) != 0) {
    // Состояние стека не подтвердилось — повторим на следующем такте ANCSSTAT.
    timer.paramFix = now + ANCS_STAT_MS;
    return;
  }
  // Параметры в порядке: следующая сверка — через обычный интервал.
  if (d.supervision_timeout >= ANCS_CONN_SUPERVISION_MIN) {
    timer.paramFix = now + ANCS_PARAM_FIX_MS;
    return;
  }

  alog("ANCS params reset by phone: itvl=%u lat=%u sup=%u, asking 40/600 again",
       (unsigned)d.conn_itvl, (unsigned)d.conn_latency,
       (unsigned)d.supervision_timeout);
  // Как периферия (iPhone подключился сам) это L2CAP-запрос контроллеру телефона,
  // а не HCI у себя, поэтому отказ возможен и его надо видеть: иначе «не помогло»
  // не отличить от «не попросили».
  const bool ok = cli->updateConnParams(ANCS_CONN_INTERVAL_MIN, ANCS_CONN_INTERVAL_MAX,
                                        ANCS_CONN_LATENCY, ANCS_CONN_SUPERVISION);
  if (!ok) alog("ANCS params request rejected rc=%d", cli->getLastError());
  // Следующая сверка — через ANCS_PARAM_FIX_MS в любом случае. Чаще просить
  // нельзя: смена параметров связи — процедура контроллера, которая один раз
  // уже уронила прибор (`INT_WDT` в `ll_connection_update_ind_handler_hack`),
  // а надзор 720 мс на пару секунд не смертелен (2 пропущенных соединения).
  timer.paramFix = now + ANCS_PARAM_FIX_MS;
}

// Самостоятельное переподключение после обрыва. iPhone подключается к прибору и
// сам, но после нескольких неудачных попыток перестаёт, и прибор остаётся в
// рекламе до ручного тапа в настройках Bluetooth. Своего линка это не заменяет,
// а дополняет: connectTo() в роли central не конфликтует с рекламой, поэтому
// оба пути работают одновременно и выигрывает тот, кто успел первым.
//
// Серия ограничена: ANCS_RECONNECT_TRIES попыток с паузой ANCS_RECONNECT_GAP_MS,
// затем длинная пауза. Без ограничения прибор превратился бы в генератор
// connect-запросов, которые мешают телефону заметить рекламу.
//
// `reconnectWanted` — «хотим вернуть связь сами». Его поднимает обрыв и снимает
// успешный линк, ручное отключение или выключение режима. Отдельный флаг нужен,
// потому что по одному `connected == false` не отличить «линк потеряли» от
// «пользователь сам нажал Disconnect»: во втором случае дозваниваться нельзя.

// Снимок фактических параметров связи в первые секунды жизни линка. Строка
// ANCSLINK пишется раз в 10 с, а короткие входящие линки живут 1–2 с: их
// параметры (надзор, шифрование) в журнале не видны ни разу, и нельзя понять,
// душит их короткий надзор или телефон отваливается сам. Два снимка (200 мс и
// 1 с) стоят две строки на входящий линк — только для них, у своих линков
// параметры и так видны в ANCSLINK.
void snapLinkParams(const char* when) {
  if (!cli) return;
  ble_gap_conn_desc d = {};
  if (ble_gap_conn_find(cli->getConnHandle(), &d) != 0) {
    alog("ANCSLINK@%s no conn", when);
    return;
  }
  alog("ANCSLINK@%s itvl=%u lat=%u sup=%u enc=%d bonded=%d mtu=%u", when,
       (unsigned)d.conn_itvl, (unsigned)d.conn_latency, (unsigned)d.supervision_timeout,
       (int)d.sec_state.encrypted, (int)d.sec_state.bonded, (unsigned)cli->getMTU());
}

void planReconnect() {
  if (!reconnectWanted || reconnectBlocked || !enabled || connected || connecting) return;
  const uint32_t now = millis();
  if ((int32_t)(now - timer.reconnectAt) < 0) return;
  if (timer.reconnectTries >= ANCS_RECONNECT_TRIES) {
    timer.reconnectTries = 0;
    // Каждая пустая серия удлиняет паузу: 30 → 60 → 120 → 240 с (максимум 5 мин).
    // Реклама всё это время в эфире, так что телефон по-прежнему может
    // подключиться сам; просто мы перестаём звонить в пустоту с одной частотой.
    if (timer.backoff < 3) timer.backoff++;
    const uint32_t pause = ANCS_RECONNECT_CYCLE_MS << timer.backoff;
    timer.reconnectAt = now + pause;
    alog("ANCS reconnect: series done, next in %lu ms", (unsigned long)pause);
    return;
  }
  const String saved = host->lastPhone();
  if (!saved.length()) {
    // Звонить некуда: гасим желание, иначе каждая итерация цикла читала бы NVS
    // (lastPhone() идёт в Preferences) по тысяче раз в секунду.
    reconnectWanted = false;
    return;
  }
  const int type = host->lastPhoneType();
  if (type != 0 && type != 1) {
    // Тип адреса неизвестен — подключаться наугад нельзя, остаётся реклама.
    reconnectWanted = false;
    return;
  }
  timer.reconnectTries++;
  timer.reconnectAt = now + ANCS_RECONNECT_GAP_MS;
  alog("ANCS reconnect %u/%u to saved phone", (unsigned)timer.reconnectTries,
              (unsigned)ANCS_RECONNECT_TRIES);
  connectTo(saved.c_str(), type == 1, "reconnect");
}

void handleLinkLost() {
  linkLost = false;
  alog("ANCS link lost reason=%d", linkLostReason);
  connected = false;
  connecting = false;
  gattSubscribed = false;
  nameRead = false;
  timer.aliveCheck = 0;
  timer.paramFix = 0;
  replayTries = 0;
  timer.replay = 0;
  clearGatt();
  clearPending();
  // Ни srv->deleteClient(), ни delete cli: объект клиента сервера живёт до
  // следующего getClient(), иначе задача хоста может ещё держать его указатель.
  cli = nullptr;
  cliFromServer = false;
  peerConn = 0xFFFF;
  // «Лишний» линк живёт вместе с рабочим: после обрыва его пометка не должна
  // глушить DISCONNECT уже следующего соединения (хендлы переиспользуются).
  extraConn = 0xFFFF;
  timer.snap200 = false;
  timer.snap1000 = false;
  lockState();
  linkedValid = false;
  unlockState();
  // Новый линк начнёт с pre-existing, то есть с актуальной шторки: старое
  // состояние гасим сразу, ещё до подписки, чтобы на экране не висели
  // уведомления, закрытые в телефоне за время офлайна.
  resetNotesForLink();
  timer.adv = 0;  // рекламу для повторного подключения поднимаем сразу
  // Сами тоже пробуем подключиться: iOS после серии неудачных входящих попыток
  // перестаёт подключаться и прибор висел бы в рекламе до ручного тапа в
  // настройках телефона. Свой линк живёт заметно дольше входящего.
  // Линк, закрытый по просьбе пользователя, сюда тоже приходит этим же событием
  // (асинхронно от teardownLink()), но дозваниваться тогда нельзя — это
  // проверяет planReconnectAfterDrop() по reconnectBlocked.
  planReconnectAfterDrop();
}

void handlePeerUp() {
  peerUp = false;
  lockState();
  copyText(targetAddr, sizeof(targetAddr), peerAddr);
  targetRandom = peerAddrType == BLE_ADDR_RANDOM;
  unlockState();
  alog("ANCS peer connected addr=%s type=%d", peerAddr, (int)peerAddrType);

  // Нашу исходящую попытку снимаем ДО всех проверок ниже. Если телефон успел
  // подключиться к нам сам, звонок ему больше не нужен, а незакрытая попытка
  // опасна: её CONNECT придёт со статусом ошибки уже после того, как мы начали
  // discovery по входящему линку, и разбор в ancs_loop_once() принял бы её за
  // отказ входящего соединения. Объект клиента переиспользуется, поэтому отмена
  // безопасна: событие отменённой попытки до разбора не доходит.
  if (connecting && !cliFromServer) {
    alog("ANCS peer: cancel outgoing connect");
    if (cli && !cli->isConnected()) cli->cancelConnect();
    connecting = false;
    // Отмена может сама поднять onConnectFail с кодом ошибки. Признак относится
    // к попытке, которую мы только что сняли, а не к входящему линку, поэтому
    // гасим его здесь, а не ждём, пока ветка linkFailed увидит чужие поля.
    linkFailed = false;
  }

  if (!autoConn || connected) return;
  if (!srv) {
    alog("ANCS peer: no server");
    return;
  }
  const uint16_t handle = peerConn;
  reconnectBlocked = false;  // телефон подключился сам — запрет больше не нужен
  // Клиент поверх уже установленного соединения: GAP-роль у нас peripheral
  // (iPhone подключился сам), но GATT-клиент — мы, и ANCS-сервис на телефоне
  // виден именно на этом линке. connectTo() здесь не нужен и вреден: телефон
  // сейчас не рекламируется как подключаемый peripheral.
  cli = srv->getClient(handle);
  if (!cli) {
    alog("ANCS peer: getClient failed");
    return;
  }
  cliFromServer = true;
  connecting = true;
  connectStartedAt = millis();
  // «Лишний» линк от прошлой сессии не имеет отношения к этому соединению:
  // номера хендлов переиспользуются, и старая запись могла бы поглотить
  // DISCONNECT уже рабочего канала.
  extraConn = 0xFFFF;
  // Дедлайн discovery считается от подъёма линка, а не от connect(): у
  // входящего соединения (iPhone подключился сам) никакого connect() не было, и
  // без этого поле осталось бы от прошлой сессии.
  linkUpAt = connectStartedAt;
  timer.snap200 = false;
  timer.snap1000 = false;
  gattSubscribed = false;
  gattRetryAt = 0;
  nameRead = false;  // у каждого нового линка имя читается заново
  replayTries = 0;
  timer.replay = 0;
  clearGatt();
  // Скан и реклама больше не нужны: линк уже есть, а активный скан забрал бы
  // окна у соединения.
  NimBLEDevice::getScan()->stop();
  req.scanRunning = false;
  setStatus(Connecting);
  alog("ANCS using incoming link handle=%u", (unsigned)handle);
}

// Сколько новых слотов за один вызов drainNs() запрашиваем у Control Point.
// Каждая запись блокирует задачу на ~100-150 мс, а ответы Data Source в это
// время копятся в своём кольце. Два запроса за такт дают drainDs() шанс
// выгрести ответы между ними; удаления при этом обрабатываются все — они
// ничего не пишут в Control Point.
constexpr size_t ANCS_NS_REQ_PER_DRAIN = 2;

// Есть ли свободный слот под новое уведомление. При всплеске pre-existing
// слотов может не хватить на всех: тогда событие остаётся в кольце до
// следующего такта, а не вытесняет чужой недособранный слот через
// allocPending().
bool hasFreePending() {
  for (size_t i = 0; i < ANCS_MAX_PENDING; i++) {
    if (!pend[i].used) return true;
  }
  return false;
}

void drainNs() {
  uint8_t ev[8];
  size_t requests = 0;
  for (;;) {
    lockNs();
    if (nsRead == nsWrite) {
      unlockNs();
      break;
    }
    // Только заглядываем: вынимаем событие из кольца ниже, когда точно
    // известно, что его есть куда положить.
    memcpy(ev, nsRing[nsRead], 8);
    unlockNs();

    const uint8_t* uid4 = ev + NS_UID;
    const uint8_t eventId = ev[NS_EVENT_ID];
    const uint8_t eventFlags = ev[NS_EVENT_FLAGS];
    const uint8_t category = ev[NS_CATEGORY];
    const uint8_t categoryCount = ev[NS_COUNT];
    // Новому уведомлению нужен свободный слот: без него allocPending() вытеснит
    // самый старый недочитанный. Лучше подождать такт — drainDs() к тому
    // времени опубликует готовые записи и освободит место.
    if (eventId != EVENT_REMOVED && !findPending(uid4, nullptr) && !hasFreePending()) break;

    lockNs();
    nsRead = (nsRead + 1) % ANCS_NS_RING;
    unlockNs();

    alog("NAVS raw=%02X %02X %02X %02X %02X %02X %02X %02X", (unsigned)ev[0],
                (unsigned)ev[1], (unsigned)ev[2], (unsigned)ev[3], (unsigned)ev[4], (unsigned)ev[5],
                (unsigned)ev[6], (unsigned)ev[7]);

    int order = 0;
    Pending* p = findPending(uid4, &order);
    if (eventId == EVENT_REMOVED) {
      // Удаление разбирается по UID: запись гасится, а не дописывается в
      // кольцо. Транспортного слота к этому моменту обычно уже нет — он
      // освобождается сразу после сборки атрибутов.
      if (p) {
        alog("NAVS removed uid=%lu", (unsigned long)p->uidKey);
        p->event = EVENT_REMOVED;
        p->flags = eventFlags;
        applyNote(*p);
        releasePending(*p);
      } else {
        Pending gone;
        resetPending(gone);
        gone.uidKey = uidOf(uid4);
        gone.event = EVENT_REMOVED;
        gone.category = category;
        gone.count = categoryCount;
        gone.flags = eventFlags;
        gone.atMs = millis();
        gone.seq = ++noteSeq;
        applyNote(gone);
      }
      continue;
    }
    if (!p) {
      p = allocPending();
      p->used = true;
      memcpy(p->uidRaw, uid4, 4);
      p->uidKey = uidOf(uid4);
      p->atMs = millis();
      p->seq = ++noteSeq;
    } else {
      // Обновление уведомления, тело которого уже собирается или уже собрано:
      // iOS присылает Modified (а на практике — повторный Added) по тому же UID,
      // и новый текст приходит ТОЛЬКО в ответ на новый запрос в Control Point.
      // Само событие Notification Source тела не несёт.
      //
      // Здесь нельзя оставлять «атрибуты уже запрошены, второй раз не просим»:
      // слот с `requested == true` держится не доли секунды, потому что при
      // недоборе атрибутов таймаут продлевается трижды (`ANCS_ATTR_TIMEOUT_MS` =
      // 1.5 с), то есть до ~4.5 с. Всё это время обновления по этому UID
      // игнорировались бы, а затем `keep` в applyNote() подставил бы прежний
      // текст — на экране осталась бы первая подсказка.
      alog("NAVS update uid=%lu ev=%u requested=%d (re-read attrs)",
                  (unsigned long)p->uidKey, (unsigned)eventId, (int)p->requested);
      noteUpdates++;
      if (!p->requested) {
        // Запроса в пути нет: собранное относится к прежнему телу, начинаем с
        // чистых буферов. `requestAttrs()` ниже отправит запрос сразу.
        restartAttrs(*p);
      } else {
        // Запрос уже ушёл — его ответ несёт тело ДО обновления. Публиковать его
        // как окончательное нельзя, поэтому слот помечается `refresh`:
        // finishPending() опубликует запись (она уже есть в кольце, экран не
        // мигает) и сразу перечитает тело. Флаг снимает requestAttrs().
        p->refresh = true;
      }
    }
    p->event = eventId;
    p->category = category;
    p->count = categoryCount;
    p->flags = eventFlags;
    // Атрибуты запрашиваем сразу, одним пакетом на все четыре. Если лимит
    // запросов на такт исчерпан, слот остаётся с requested=false — его досылает
    // requestMissingAttrs(), поэтому continue здесь безопасен.
    if (!p->requested && requests < ANCS_NS_REQ_PER_DRAIN) {
      requestAttrs(*p);
      requests++;
    }
  }
}

// Data Source присылает не «один атрибут на нотификацию», а поток блоков
//
//   [attrID][len16 LE][данные ровно len байт]
//
// и в одном notify их обычно несколько: на всё уведомление приходит один
// ответ, где подряд лежат app, title, subtitle и message, например `real=90` =
// app(21) + заголовок(3)+title(38) + заголовок(3)+sub(0) + заголовок(3)+msg(22).
// Разбор одного блока без цикла принимает attrID из середины payload и
// сваливает в поле остаток заголовков (`app=com.apple.mobilephone\x01&`), а
// title/sub/message остаются пустыми. Поэтому здесь цикл по блокам.
//
// Продолжение длинного значения приходит отдельной нотификацией БЕЗ заголовка
// и без номера атрибута: его нужно дописать в буфер того атрибута, который
// собирался последним. Иначе такие байты читаются как новый заголовок с
// мусорными длинами (`NAVD ... attr=209 len=53378 no-slot` в журнале).
void drainDs() {
  DsChunk c;
  for (;;) {
    lockDs();
    if (dsRead == dsWrite) {
      unlockDs();
      break;
    }
    c = dsRing[dsRead];
    dsRead = (dsRead + 1) % ANCS_DS_RING;
    unlockDs();

    // Data Source: [0] commandID, [1..4] UID, дальше — блоки атрибутов.
    constexpr size_t DS_HDR = 5;
    if (c.len < 2) {
      alog("ANCS DS short len=%u", (unsigned)c.len);
      continue;
    }

    // Продолжение длинного значения iOS присылает отдельным notify БЕЗ UID:
    // в нём лишь commandID и данные (ни UID, ни attrID). В старом журнале
    // байты 1..4 такого пакета читались как UID и превращались в
    // `uid=3514880190 attr=209 len=53378 no-slot` — это были буквы 'ро',
    // 'http', '06. '.
    //
    // Порядок разбора: сначала точное совпадение UID со слотом, который НЕ
    // ждёт продолжения (это обычный ответ). Так реальный ответ не может быть
    // съеден ожидающим слотом. Только если UID ни с чем не совпал — считаем
    // пакет продолжением.
    Pending* p = nullptr;
    int order = 0;
    if (c.len >= DS_HDR) {
      Pending* hit = findPending(c.data + 1, &order);
      if (hit && hit->attrLeft == 0) p = hit;
    }
    Pending* cont = nullptr;
    if (!p) {
      cont = dsContSlot;
      if (!cont || !cont->used || cont->attrLeft == 0) {
        cont = nullptr;
        for (size_t i = 0; i < ANCS_MAX_PENDING; i++) {
          if (pend[i].used && pend[i].attrLeft > 0) {
            cont = &pend[i];
            break;
          }
        }
      }
    }
    if (cont) {
      // Продолжение — это ЧИСТЫЕ данные: ни commandID, ни UID, ни attrID.
      // Весь пакет идёт в значение: вычитание единицы съедало первый байт, и в
      // тексте пропадала буква, а недобор `left=1` не закрывался никогда.
      const size_t take = c.len;
      const size_t used = take < cont->attrLeft ? take : cont->attrLeft;
      cont->attrLeft -= (uint16_t)used;
      // Хвост 1–3 байта не придёт никогда (граница UTF-8): считаем значение
      // завершённым, иначе слот уходит в retry и публикуется как partial.
      if (cont->attrLeft <= ANCS_ATTR_TAIL_SLACK && cont->attrLeft > 0) cont->attrLeft = 0;
      if (cont->lastAttr != ATTR_NONE) {
        appendAttr(*cont, cont->lastAttr, c.data, used, cont->attrLeft == 0);
      }
      alog("NAVD cont uid=%lu n=%u left=%u", (unsigned long)cont->uidKey, (unsigned)used,
                  (unsigned)cont->attrLeft);
      if ((cont->got & GOT_ALL) == GOT_ALL) {
        finishPending(*cont);
      }
      continue;
    }

    if (!p) {
      alog("ANCS DS skip len=%u (no slot)", (unsigned)c.len);
      continue;
    }

    // Порядок байт UID выясняется по первому же совпадению со слотом, и это
    // надёжный признак: такой слот завели по байтам из Notification Source.
    // Таймаут без единой успешной записи в Control Point о порядке ничего не
    // говорит — переворот по нему даёт ложный `order=reversed` и публикует
    // пустые заметки, см. checkPendingTimeouts().
    if (!uidOrderKnown) {
      uidOrderKnown = true;
      uidFlip = order == 1;
      alog("ANCS UID order=%s", order == 1 ? "reversed" : "as-sent");
    }

    size_t pos = DS_HDR;
    // Хвост предыдущего notify, если он оборвался на середине значения.
    if (p->attrLeft > 0) {
      size_t take = c.len - pos;
      if (take > p->attrLeft) take = p->attrLeft;
      p->attrLeft -= (uint16_t)take;
      if (p->attrLeft <= ANCS_ATTR_TAIL_SLACK && p->attrLeft > 0) p->attrLeft = 0;
      if (p->lastAttr != ATTR_NONE) {
        appendAttr(*p, p->lastAttr, c.data + pos, take, p->attrLeft == 0);
      }
      pos += take;
      alog("NAVD cont uid=%lu n=%u left=%u", (unsigned long)p->uidKey, (unsigned)take,
                  (unsigned)p->attrLeft);
    }
    while (pos < c.len) {
      // Меньше трёх байт — заголовок блока не помещается, это хвост значения.
      if (pos + 3 > c.len) {
        if (p->lastAttr != ATTR_NONE) {
          appendAttr(*p, p->lastAttr, c.data + pos, c.len - pos, false);
        }
        break;
      }
      const uint8_t attrId = c.data[pos];
      const uint16_t declared = (uint16_t)c.data[pos + 1] | ((uint16_t)c.data[pos + 2] << 8);
      pos += 3;
      // Защита от мусорного заголовка: больше запрошенного вернуться не может.
      if (declared > ANCS_ATTR_LEN + 64) {
        alog("ANCS DS badlen uid=%lu attr=%u len=%u", (unsigned long)p->uidKey,
                    (unsigned)attrId, (unsigned)declared);
        break;
      }
      // Блок может быть урезан MTU: берём сколько есть, остальное придёт
      // отдельной нотификацией-продолжением без UID.
      size_t avail = declared;
      bool truncated = false;
      if (pos + avail > c.len) {
        avail = c.len - pos;
        truncated = true;
      }
      alog("NAVD uid=%lu attr=%u len=%u real=%u", (unsigned long)p->uidKey,
                  (unsigned)attrId, (unsigned)declared, (unsigned)avail);
      // Остаток в 1–3 байта не придёт: iOS объявляет длину запроса, но текст
      // обрезает по границе UTF-8 (см. ANCS_ATTR_TAIL_SLACK). Такие байты уже
      // не значимы, а ожидание их держало запись в partial.
      if (truncated && declared - avail <= ANCS_ATTR_TAIL_SLACK) truncated = false;
      appendAttr(*p, attrId, c.data + pos, avail, !truncated);
      pos += avail;
      p->attrLeft = truncated ? (uint16_t)(declared - avail) : 0;
      if (truncated) {
        // Продолжение придёт без UID: запоминаем, кому оно адресовано.
        dsContSlot = p;
        break;
      }
    }
    if ((p->got & GOT_ALL) == GOT_ALL) {
      finishPending(*p);
    }
  }
}

// Досылает запросы для слотов, которые drainNs() не успел обработать из-за
// лимита ANCS_NS_REQ_PER_DRAIN. Без этого событие вынуто из кольца, но
// атрибуты у него никто не запросил — заметка теряется насовсем.
void requestMissingAttrs() {
  size_t sent = 0;
  for (size_t i = 0; i < ANCS_MAX_PENDING && sent < ANCS_NS_REQ_PER_DRAIN; i++) {
    Pending& p = pend[i];
    if (!p.used || p.requested) continue;
    requestAttrs(p);
    sent++;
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
      finishPending(p);
      continue;
    }
    // Значение ещё дособирается по частям (attrLeft > 0): таймаут тут не
    // означает потерю, продолжение просто идёт следующим notify. Ждём его
    // один лишний интервал, но не бесконечно: слот с потерянным продолжением
    // иначе держал бы место в пуле и блокировал всплеск pre-existing.
    if (p.attrLeft > 0 && p.attrWaits == 0) {
      p.attrWaits = 1;
      p.requestedAt = now;
      continue;
    }
    if (p.attrLeft > 0) {
      alog("ANCS ATTR partial uid=%lu left=%u", (unsigned long)p.uidKey,
                  (unsigned)p.attrLeft);
      p.attrLeft = 0;
    }
    // Обновление пришло, пока запрос был в пути, а ответ так и не пришёл:
    // собранное относится к прежнему телу. Круг начинается с чистых буферов —
    // «дособрать недостающее» здесь склеило бы старое и новое поля.
    //
    // Публикуем ровно как finishPending(): в кольце лежит та же запись, экран не
    // мигает, а прибор ни при каком темпе обновлений не остаётся без публикации.
    // Остаточный риск: если iOS ответит на прежний запрос уже после таймаута,
    // ответ ляжет в перезапущенный слот и опубликует прежнее тело ещё раз. Это не
    // залипание — следующий Modified по тому же UID снова заведёт слот. Не
    // отвечать на запрос вовсе хуже: обновление потерялось бы насовсем.
    if (p.refresh) {
      alog("ANCS ATTR refresh uid=%lu got=%02X attempts=%u", (unsigned long)p.uidKey,
                  (unsigned)p.got, (unsigned)p.attempts);
      applyNote(p);
      restartAttrs(p);   // снимает refresh и обнуляет счётчик попыток
      requestAttrs(p);   // тело перечитывается сразу, а не на следующем такте
      continue;
    }
    // Переворот порядка байт UID — только если Control Point принял запись.
    // Если все записи упали (окно спаривания, `write fail`), таймаут говорит
    // о security, а не о порядке: перевернув UID здесь, устройство навсегда
    // уходит в ложный `order=reversed` и публикует пустые заметки.
    if (!uidOrderKnown && !uidFlip && p.attempts == 1 && p.wroteOk) {
      uidFlip = true;
      p.requested = false;
      alog("ANCS UID order flipped (try reversed bytes)");
      requestAttrs(p);
      continue;
    }
    // Первая попытка могла попасть в окно подъёма спаривания: writeValue в
    // Control Point возвращает fail до security, ответы не приходят. Две
    // повторные попытки с интервалом таймаута закрывают это окно: без них
    // первый таймаут публикует пустую заметку, хотя pairing поднимается на
    // 1-2 с позже.
    if (p.attempts < 3) {
      p.requested = false;
      alog("ANCS ATTR retry uid=%lu got=%02X attempts=%u",
                  (unsigned long)p.uidKey, (unsigned)p.got, (unsigned)p.attempts);
      requestAttrs(p);
      continue;
    }
    alog("ANCS ATTR timeout uid=%lu got=%02X attempts=%u", (unsigned long)p.uidKey,
                (unsigned)p.got, (unsigned)p.attempts);
    applyNote(p);
    releasePending(p);
  }
}

void printInfo() {
  char addr[24];
  char name[40];
  bool hasLink = false;
  uint16_t mtu = 0;
  size_t n = 0;
  AncsScanEntry list[ANCS_MAX_FOUND];
  lockState();
  hasLink = linkedValid;
  copyText(addr, sizeof(addr), linked.address);
  copyText(name, sizeof(name), linked.name);
  mtu = linked.mtu;
  n = foundCount < ANCS_MAX_FOUND ? foundCount : ANCS_MAX_FOUND;
  for (size_t i = 0; i < n; i++) list[i] = found[i];
  unlockState();

  console("ANCS: state=%d on=%d linked=%d sub=%d conn=%d adv=%d scan=%d auto=%d uid=%s\r\n",
                (int)status, (int)enabled, (int)connected, (int)gattSubscribed, (int)connecting,
                (int)advertising, (int)req.scanRunning, (int)autoConn,
                uidFlip ? "reversed" : "as-sent");
  console("     ns=%lu ds=%lu drop=%lu/%lu cmd=%lu notes=%lu radioPaused=%d\r\n",
                (unsigned long)nsTotal, (unsigned long)dsTotal, (unsigned long)nsDropped,
                (unsigned long)dsDropped, (unsigned long)cmdSent, (unsigned long)noteTotal,
                (int)host->radioReady());
  if (hasLink) {
    console("  phone: %s  %s  mtu=%u  %lu s\r\n", name, addr, (unsigned)mtu,
                  (unsigned long)((millis() - linked.sinceMs) / 1000));
  }
  for (size_t i = 0; i < n; i++) {
    console("  %-22s %-20s rssi=%d ancs=%d\r\n", list[i].name, list[i].address,
                  (int)list[i].rssi, list[i].ancs ? 1 : 0);
  }
}

// Пересобрать индекс активных записей по порядку прихода событий.
// Вызывается под stateMutex. Сортировка вставками: активных записей не больше
// noteCapacity (кольцо маленькое, задаётся приложением), а изменения приходят
// пачками, так что O(n²) дешевле отдельного qsort с компаратором.
void rebuildOrderLocked() {
  if (noteOrderVersion == notesVersion) return;
  noteOrderVersion = notesVersion;
  size_t n = 0;
  if (!noteCapacity) {
    noteActive = 0;
    return;
  }
  for (size_t k = 0; k < noteCount; k++) {
    const size_t idx = (noteHead + noteCapacity - noteCount + k) % noteCapacity;
    if (!notes[idx].active) continue;
    const uint32_t seq = notes[idx].seq;
    size_t j = n;
    while (j > 0 && notes[noteOrder[j - 1]].seq > seq) {
      noteOrder[j] = noteOrder[j - 1];
      j--;
    }
    noteOrder[j] = idx;
    n++;
  }
  // noteActive мог разойтись с индексом только при ошибке в учёте погашенных;
  // приравниваем, чтобы выдача не читала мусор за концом массива.
  noteActive = n;
}

// Выгрузка собирается в локальную копию по одному уведомлению: host->console()
// может блокироваться на сотни миллисекунд, и держать stateMutex столько
// нельзя — BLE-задача всё это время ждала бы публикации заметок.
void printNotes() {
  // Без PSRAM-кольца печатать нечего: режим не запускался, массив не выделен.
  if (!notes) {
    console("ANCS notes: buffer unavailable\r\n");
    return;
  }
  size_t total = 0;
  size_t active = 0;
  lockState();
  total = noteCount;
  active = noteActive;
  unlockState();
  // В кольце лежат все разобранные записи, прошедшие фильтр приемника, а на
  // экране — только активные: погашенные печатаются отдельной строкой-счётчиком,
  // чтобы дамп объяснял разницу.
  console("ANCS notes: %u (%u active)\r\n", (unsigned)total, (unsigned)active);
  // Порядок печати — как на экране: по номеру прихода события, а не в порядке
  // готовности атрибутов, в котором записи лежат в кольце.
  //
  // Копия — одна запись за шаг и под мьютексом: AncsNote весит
  // ~470 байт, и копировать всё кольцо в стек ancsTask (6 КБ) нельзя.
  const size_t ordered = [&] {
    lockState();
    rebuildOrderLocked();
    const size_t n = noteActive;
    unlockState();
    return n;
  }();
  for (size_t i = 0; i < ordered; i++) {
    AncsNote n = {};
    lockState();
    if (i < noteActive) memcpy(&n, &notes[noteOrder[i]], sizeof(AncsNote));
    unlockState();
    console("  uid=%lu ev=%u cat=%u cnt=%u flags=%02X %s%s\r\n", (unsigned long)n.uid,
                  (unsigned)n.event, (unsigned)n.category, (unsigned)n.count, (unsigned)n.flags,
                  n.complete ? "" : "(partial) ", n.active ? "" : "(closed)");
    console("    app=%s\r\n    title=%s\r\n    msg=%s\r\n", n.app, n.title,
                  n.message);
  }
  if (total > active) console("  + %u closed (not on screen)\r\n", (unsigned)(total - active));
}

// Итоги скана пишутся в журнал из ancs_loop(): колбэк хост-задачи не имеет права
// трогать диск.
void logFoundMatches() {
  req.scanDone = false;
  size_t n = 0;
  AncsScanEntry list[ANCS_MAX_FOUND];
  lockState();
  n = foundCount < ANCS_MAX_FOUND ? foundCount : ANCS_MAX_FOUND;
  for (size_t i = 0; i < n; i++) list[i] = found[i];
  unlockState();
  size_t ancs = 0;
  for (size_t i = 0; i < n; i++) {
    if (!list[i].ancs) continue;
    ancs++;
    if (ancs <= 3) alog("ANCS MATCH %s %s rssi=%d", list[i].name, list[i].address,
                               (int)list[i].rssi);
  }
  // %zu в newlib-nano не поддержан, поэтому размер приводим к unsigned int.
  alog("ANCS SCAN end seen=%u ancs=%u", (unsigned)n, (unsigned)ancs);
}

void ancs_loop_once() {
  // Включение и выключение режима. Радио просим у elmTask: пока она не
  // подтвердила паузу, NimBLE-вызовов отсюда нет.
  if (enableReq != enabled) {
    // Страховка: без PSRAM-колец конвейер уведомлений не запускается. Обычный
    // путь сюда не доходит — ancs_set_enabled() уже отказывает, — но запрос
    // включения приходит и мимо него, этим же флагом.
    if (enableReq && !ancs_available()) enableReq = false;
    enabled = enableReq;
    radioWaitLogged = false;
    if (enabled) {
      resetCaptures();
      cmdLogged = 0;
      uidFlip = false;
      uidOrderKnown = false;
      timer.adv = 0;
      timer.scan = 0;
      timer.stat = 0;
      // Переподключение начинается с чистого листа: иначе после выключения и
      // включения режима остались бы пауза затухания от прошлой сессии.
      reconnectWanted = false;
      reconnectBlocked = false;
      timer.reconnectTries = 0;
      timer.reconnectAt = 0;
      timer.backoff = 0;
      shortLinks = 0;
      host->radioAcquire();
      setStatus(AncsStatus::WaitRadio);
      alog("ANCS mode on: request radio from ELM");
    } else {
      if (advertising) {
        NimBLEDevice::stopAdvertising();
        advertising = false;
      }
      if (req.scanRunning) {
        NimBLEDevice::getScan()->stop();
        req.scanRunning = false;
      }
      teardownLink(nullptr);
      // Режим выключен — дозваниваться некуда и незачем. Запрет снимаем: он
      // относится к ручному Disconnect, а не к выключению режима, и после
      // повторного включения режима прибор должен снова уметь звонить.
      reconnectWanted = false;
      reconnectBlocked = false;
      timer.reconnectTries = 0;
      shortLinks = 0;
      // Найденные телефоны тоже сбрасываем: иначе диагностика при выключенном
      // режиме показывает старый список, будто скан ещё жив.
      lockState();
      foundCount = 0;
      unlockState();
      host->radioRelease();
      setStatus(AncsStatus::Off);
      alog("ANCS mode off: radio back to ELM");
    }
  }

  // Диагностика работает и при выключенном режиме: именно она показывает, что радио
  // держит ELM и почему ANCS бездействует. Печать идёт из BLE-задачи, поэтому на
  // время вывода обмен с телефоном встаёт — цикл UI это не задевает.
  if (req.info) {
    req.info = false;
    printInfo();
  }

  if (req.dump) {
    req.dump = false;
    printNotes();
  }

  // Уведомление, поданное приложением через ancs_inject_note(): без телефона
  // проверяются экран и кольцо. Идёт тем же конвейером, что и живой ANCS:
  // applyNote() пишет журнал и кольцо записей, поэтому проверяется всё сразу.
  // Разбора команд консоли здесь нет — им занимается приложение.
  if (injectReq) {
    injectReq = false;
    // Без PSRAM-памяти уведомление не публикуется: applyNote() пишет в кольцо,
    // которого нет. Флаг уже снят, чтобы запрос не повторялся вечно.
    if (!ancs_available()) {
      alog("ANCS inject skipped: no PSRAM storage");
    } else {
      Pending p;
      resetPending(p);
      p.used = true;
      p.atMs = millis();
      lockState();
      // injectNote.uid != 0 — событие по известному UID (так проверяются update
      // и remove); иначе новый UID, как у живого Added.
      p.uidKey = injectNote.uid ? injectNote.uid : injectSeq++;
      p.seq = ++noteSeq;
      p.event = injectNote.event;
      p.category = 0; // Other
      p.got = GOT_ALL;
      p.injected = true;
      copyText(p.app, sizeof(p.app), injectNote.app);
      copyText(p.title, sizeof(p.title), injectNote.title);
      copyText(p.subtitle, sizeof(p.subtitle), injectNote.subtitle);
      copyText(p.message, sizeof(p.message), injectNote.message);
      unlockState();
      applyNote(p);
    }
  }

  if (!enabled) return;

  if (!host->radioReady()) {
    if (!radioWaitLogged) {
      radioWaitLogged = true;
      alog("ANCS waiting: ELM still holds radio");
    }
    return;
  }

  if (linkLost) handleLinkLost();

  if (req.scanDone) logFoundMatches();

  if (linkFailed) {
    linkFailed = false;
    // Неудача нашей исходящей попытки не должна сбрасывать состояние входящего
    // линка: если телефон подключился к нам сам, handlePeerUp() отменил
    // connect(), и его CONNECT со статусом ошибки приходит уже после того, как
    // начался discovery по входящему соединению.
    if (cliFromServer) {
      alog("ANCS connect failed reason=%d (incoming link, ignored)", linkFailedReason);
    } else {
      alog("ANCS connect failed reason=%d", linkFailedReason);
      connecting = false;
      setStatus(Advertising);
    }
  }

  if (peerUp) handlePeerUp();
  if (peerDown) {
    peerDown = false;
    alog("ANCS peer closed (iOS disconnected our server)");
  }

  if (req.advertise) {
    req.advertise = false;
    timer.adv = 0;  // явная просьба выполняется сразу, мимо паузы между попытками
    startAdvertise();
  }

  if (req.scan) {
    req.scan = false;
    timer.scan = 0;  // ручной запуск идёт без паузы после предыдущего скана
    startScan("request");
  }

  if (req.saved) {
    req.saved = false;
    const String saved = host->lastPhone();
    const int type = host->lastPhoneType();
    if (saved.length()) {
      lockState();
      copyText(targetAddr, sizeof(targetAddr), saved.c_str());
      targetRandom = type == 1;
      unlockState();
      connectTo(saved.c_str(), type == 1, "saved");
    } else {
      alog("ANCS no saved phone");
    }
  }

  if (req.connect) {
    req.connect = false;
    char addr[24];
    bool rnd = false;
    lockState();
    copyText(addr, sizeof(addr), targetAddr);
    rnd = targetRandom;
    unlockState();
    connectTo(addr, rnd, "request");
  }

  if (req.disconnect) {
    req.disconnect = false;
    teardownLink("user request");
    // Отключение пользователем — это и есть «при следующем подключении iOS
    // пришлёт актуальную шторку»: старое состояние на экране гасим, иначе оно
    // висело бы до следующего обрыва, которого может не быть (Disconnect сам
    // линк уже закрыл, handleLinkLost() для него не сработает). Авто-
    // переподключение снимаем: пользователь попросил отключиться, и дозваниваться
    // до телефона против его воли нельзя.
    reconnectWanted = false;
    reconnectBlocked = true;
    timer.reconnectTries = 0;
    shortLinks = 0;
    resetNotesForLink();
    setStatus(Advertising);
  }

  if (req.dismiss) {
    req.dismiss = false;
    for (size_t i = 0; i < ANCS_MAX_PENDING; i++) {
      if (pend[i].used) performAction(pend[i], ACTION_HIDE);
    }
    alog("ANCS hide sent");
  }

  // Асинхронное подключение: завершение и таймаут разбираем здесь, а не в
  // колбэке хоста.
  if (connecting && cli) {
    if (cli->isConnected()) {
      finishConnect();
    } else if (millis() - connectStartedAt > ANCS_CONNECT_TIMEOUT_MS) {
      cli->cancelConnect();
      connecting = false;
      alog("ANCS connect timeout");
      setStatus(Advertising);
    }
  }

  if (!connected && !connecting) {
    // Основной путь — реклама с ANCS-solicitation: по ней iPhone показывает
    // прибор в Settings → Bluetooth, и пользователь запускает подключение сам.
    // Скан рядом не запускаем: он отбирает у рекламы окна и мешает телефону
    // заметить прибор. Диагностический список телефонов — только явным запросом.
    if (ensureServer()) {
      if (!advertising) startAdvertise();
    }
    // Второй путь — подключиться самим. Реклама при этом не снимается:
    // connect в роли central с ней не конфликтует, и если телефон отзовётся на
    // рекламу первым, planReconnect() увидит connected и промолчит.
    planReconnect();
  }

  if (connected) {
    checkLinkAlive();
    reassertConnParams();
    // Снимки параметров на первых секундах входящего линка (см. snapLinkParams).
    if (cliFromServer && (!timer.snap200 || !timer.snap1000)) {
      const uint32_t age = millis() - linkUpAt;
      if (!timer.snap200 && age >= 200) {
        timer.snap200 = true;
        snapLinkParams("200ms");
      }
      if (!timer.snap1000 && age >= 1000) {
        timer.snap1000 = true;
        snapLinkParams("1s");
      }
    }
    readPeerName();
    pumpGatt();
    if (gattSubscribed) {
      drainNs();
      drainDs();
      // Сначала разбираем ответы (drainDs выше), потом досылаем запросы по
      // событиям, которые drainNs() не успел обработать из-за лимита.
      requestMissingAttrs();
      checkPendingTimeouts();
      // Проверка всплеска — после разбора: событие могло прийти в этом такте.
      checkReplay();
    }
  }

  if (millis() - timer.stat >= ANCS_STAT_MS) {
    timer.stat = millis();
    alog("ANCSSTAT state=%d ns=%lu ds=%lu drop=%lu/%lu cmd=%lu notes=%lu upd=%lu stale=%lu uid=%s",
                (int)status, (unsigned long)nsTotal, (unsigned long)dsTotal,
                (unsigned long)nsDropped, (unsigned long)dsDropped, (unsigned long)cmdSent,
                (unsigned long)noteTotal, (unsigned long)noteUpdates,
                (unsigned long)noteStaleBody, uidFlip ? "reversed" : "as-sent");
    // Фактические параметры линка, а не запрошенные. Без этой строки нельзя
    // отличить «insecurity не дал обновить параметры» от «обновил, но телефон
    // вернул свои»: reason=520 означает истёкший supervision timeout, и важно
    // видеть, какой он в эфире на самом деле.
    if (connected && cli) {
      ble_gap_conn_desc d = {};
      if (ble_gap_conn_find(cli->getConnHandle(), &d) == 0) {
        alog("ANCSLINK itvl=%u lat=%u sup=%u enc=%d bonded=%d mtu=%u", (unsigned)d.conn_itvl,
                    (unsigned)d.conn_latency, (unsigned)d.supervision_timeout,
                    (int)d.sec_state.encrypted, (int)d.sec_state.bonded,
                    (unsigned)cli->getMTU());
      }
    }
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

void ancs_set_capacity(size_t notes) {
  // Только до инициализации: буферы уже выделены под прежнее число.
  if (!capacityLocked) noteCapacity = notes;
}

void ancs_set_note_filter(const char* prefix) {
  // Тоже только до инициализации: фильтр — часть политики хранения кольца, а
  // менять её на ходу значило бы оставить в кольце записи, не проходящие новый
  // префикс, и они вытесняли бы нужные до первого переподключения.
  // Блокировка не нужна: BLE-задачи ещё нет, кольцо никто не читает.
  if (capacityLocked) return;
  copyText(noteFilter, sizeof(noteFilter), prefix ? prefix : "");
}

void ancs_init(AncsHost* h) {
  host = h;
  capacityLocked = true;
  // Мьютексы создаются до первой задачи/колбэка: обычный portMUX отключал бы
  // прерывания на всё время копирования AncsNote и списков скана.
  stateMutex = xSemaphoreCreateMutex();
  nsMutex = xSemaphoreCreateMutex();
  dsMutex = xSemaphoreCreateMutex();

  // Большие кольца — в PSRAM: кольцо уведомлений (~470 Б на запись) и слоты
  // сборки (16 × ~470 Б) вместе это десятки КБ, то есть заметная часть
  // статической DRAM. Без PSRAM приложение остаётся работоспособным: режим
  // просто не включится, ELM и UI не зависят от этих массивов.
  if (noteCapacity) {
    notes = static_cast<AncsNote*>(
        heap_caps_calloc(noteCapacity, sizeof(AncsNote), MALLOC_CAP_SPIRAM));
    noteOrder = static_cast<size_t*>(
        heap_caps_calloc(noteCapacity, sizeof(size_t), MALLOC_CAP_SPIRAM));
  }
  pend = static_cast<Pending*>(
      heap_caps_calloc(ANCS_MAX_PENDING, sizeof(Pending), MALLOC_CAP_SPIRAM));
  alog("ANCS mem notes=%d order=%d pend=%d (%u+%u+%u B PSRAM)", notes ? 1 : 0,
              noteOrder ? 1 : 0, pend ? 1 : 0, (unsigned)(noteCapacity * sizeof(AncsNote)),
              (unsigned)(noteCapacity * sizeof(size_t)),
              (unsigned)(ANCS_MAX_PENDING * sizeof(Pending)));
  if (!notes || !noteOrder || !pend) {
    // Свободим то, что успело выделиться: режим без массивов не работает, а
    // половинчатое состояние хуже явного отказа.
    if (notes) { heap_caps_free(notes); notes = nullptr; }
    if (noteOrder) { heap_caps_free(noteOrder); noteOrder = nullptr; }
    if (pend) { heap_caps_free(pend); pend = nullptr; }
    enabled = false;
    enableReq = false;
    setStatus(AncsStatus::Off);
  }

  // Настраивается после NimBLEDevice::init() в elm_init(). iPhone требует
  // бондинга; MITM и passkey не нужны — iOS спаривается по Just Works и сам
  // показывает запрос на разрешение уведомлений.
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  alog("ANCS roles peripheral=%d central=%d",
              (int)CONFIG_BT_NIMBLE_ROLE_PERIPHERAL, (int)CONFIG_BT_NIMBLE_ROLE_CENTRAL);

  // Сервер создаётся сразу (пока не идёт ни скан, ни реклама), но стартует
  // позже, из ancs_loop(). Если его не создать, iPhone подключиться сможет, но
  // взять клиента поверх входящего линка будет не у кого, а ANCS-клиентом надо
  // быть именно на этом линке.
  srv = NimBLEDevice::createServer();
  alog("ANCS server obj=%d", srv ? 1 : 0);

  // Стек 6144: конвейер уведомления держит Pending (~470 байт) + AncsNote
  // (~470) плюс полные буферы строк журнала хоста. На 4096 это переполняет
  // стек.
  xTaskCreatePinnedToCore(ancsTask, "ancs", 6144, nullptr, 1, nullptr, 0);
}

bool ancs_is_enabled() { return enabled && ancs_available(); }
void ancs_set_enabled(bool on) {
  // Без PSRAM-массивов режим не включается: ancs_loop() не смог бы хранить ни
  // слоты сборки, ни кольцо записей. Выключение всегда разрешено.
  if (on && !ancs_available()) return;
  enableReq = on;
}
void ancs_start_advertise() { req.advertise = true; }
void ancs_start_scan() { req.scan = true; }
void ancs_connect_saved() { req.saved = true; }
void ancs_disconnect() { req.disconnect = true; }
void ancs_dismiss() { req.dismiss = true; }
void ancs_request_info() { req.info = true; }
void ancs_request_dump() { req.dump = true; }
void ancs_set_auto_connect(bool on) { autoConn = on; }
bool ancs_auto_connect() { return autoConn; }
AncsStatus ancs_status() { return status; }

void ancs_connect(const String& addr) {
  char copy[24];
  copyText(copy, sizeof(copy), addr.c_str());
  lockState();
  copyText(targetAddr, sizeof(targetAddr), copy);
  unlockState();
  req.connect = true;
}

bool ancs_get_connected(AncsPhoneInfo& out) {
  lockState();
  const bool valid = linkedValid;
  if (valid) out = linked;
  unlockState();
  return valid;
}

// Одно сообщение по позиции от конца: 0 — самое свежее. Нужна потому, что
// кольцо целиком в стек задачи приложения уже не помещается.
// Позиция считается только по активным записям, чтобы экран не «проваливался»
// в удалённые уведомления.
bool ancs_get_note(AncsNote& out, size_t posFromEnd) {
  if (!notes || !noteOrder) return false;
  lockState();
  rebuildOrderLocked();
  bool foundNote = false;
  if (posFromEnd < noteActive) {
    memcpy(&out, &notes[noteOrder[noteActive - 1 - posFromEnd]], sizeof(AncsNote));
    foundNote = true;
  }
  unlockState();
  return foundNote;
}

// Самая свежая активная запись, тело которой начинается с bodyPrefix.
//
// Это запрос к кольцу, а не знание о конкретном приложении: библиотека не
// разбирает тело, её просят «дай последнее уведомление с таким началом».
// Нужен он потому, что приложение (свой разбор пакета) держит состояние
// отдельно от кольца и должно находить свою запись, не копируя весь
// список уведомлений в свою задачу на каждое событие шторки.
bool ancs_find_note(const char* bodyPrefix, AncsNote& out) {
  if (!notes || !noteOrder || !bodyPrefix || !bodyPrefix[0]) return false;
  const size_t plen = strlen(bodyPrefix);
  bool found = false;
  lockState();
  rebuildOrderLocked();
  // От свежих к старым: обновившееся уведомление приложения обычно последнее.
  // Индекс noteOrder содержит только активные записи (погашенные Removed в него
  // не попадают), поэтому закрытая запись здесь не найдётся.
  for (size_t k = noteActive; k > 0; k--) {
    const AncsNote& n = notes[noteOrder[k - 1]];
    if (strncmp(n.message, bodyPrefix, plen) != 0) continue;
    memcpy(&out, &n, sizeof(AncsNote));
    found = true;
    break;
  }
  unlockState();
  return found;
}

// Подача уведомления без телефона: вызывается из задачи приложения, поэтому
// копирование в буфер запроса идёт под stateMutex: ancs_loop() читает его в
// BLE-задаче, и без блокировки тексты могли бы зачитаться наполовину
// записанными. Очередь однолитровая: пока ancs_loop() не разобрал предыдущее,
// новое отвергается. ev 1 — modified (текст обновился на месте), ev 2 —
// removed (убрали из шторки); uid 0 с ev 0 — новое уведомление.
bool ancs_inject_note(uint32_t uid, uint8_t ev, const char* app, const char* title,
                      const char* msg) {
  lockState();
  if (injectReq) {
    unlockState();
    return false;  // предыдущее ещё не разобрано
  }
  injectNote.uid = uid;
  injectNote.event = ev;
  copyText(injectNote.app, sizeof(injectNote.app), app ? app : "");
  copyText(injectNote.title, sizeof(injectNote.title), title ? title : "");
  copyText(injectNote.message, sizeof(injectNote.message), msg ? msg : "");
  injectNote.subtitle[0] = '\0';
  injectReq = true;
  unlockState();
  return true;
}

size_t ancs_found_count() {
  lockState();
  const size_t n = foundCount;
  unlockState();
  return n;
}

size_t ancs_note_count() {
  lockState();
  const size_t n = noteActive;
  unlockState();
  return n;
}

uint32_t ancs_notes_version() {
  // Без мьютекса: notesVersion — volatile uint32_t, пишется только под ним, а
  // читается из чужой задачи на каждом такте UI (разбор подсказки). Брать мьютекс
  // BLE-ядра ради одного 32-битного чтения значило бы ставить UI в очередь к
  // ancsTask по тысяче раз в секунду. Оторванное значение здесь безопасно:
  // хуже, чем «перерисую на такт позже», не бывает.
  return notesVersion;
}
