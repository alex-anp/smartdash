/*
 * Драйвер ELM327 по BLE: автомат и планирование.
 *
 * Вся работа с радио идёт в отдельной задаче FreeRTOS на core 0, поэтому цикл
 * UI/web на core 1 никогда не ждёт сканирования и подключения:
 *
 *  - Публичные elm_*() только копируют запрос и выставляют volatile-флаги;
 *    разбирает их elm_loop() в задаче elmTask.
 *  - elm_loop() владеет порядком действий: пауза/возврат радио, подключение,
 *    AT-инициализация, смена профиля опроса, опрос OBD и план повторов.
 *  - AT-команды идут через неблокирующий автомат транспорта (elm_ble.cpp):
 *    отправить -> ждать '>' или таймаута -> разобрать.
 *  - Разбор ответов и профили опроса живут в elm_obd.cpp; здесь остаётся
 *    только выбор момента, когда их позвать.
 *
 * Снимок VehicleSample публикует elm_obd.cpp через vehicle_publish(): UI сам
 * выполняет отрисовку и никогда не обращается к BLE-объектам напрямую.
 */
#include "elm_internal.h"

#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "config.h"
#include "perf.h"
#include "storage.h"

namespace elm {

namespace {

// Тайминги планирования. Сканирование короткое, чтобы отклик ощущался быстрым;
// таймауты команд запасные, поскольку дешёвые клоны ELM могут делать паузу перед
// ответом. Для ATZ и 0100 в handleInit() задан ещё больший таймаут.
constexpr uint32_t CONNECT_TIMEOUT_MS = 6000;
constexpr uint32_t STEADY_MS = 300000;  // 5 мин быстрых повторов после старта/потери связи
constexpr uint32_t PAUSE_MIN = 2000;    // Быстрый повтор в окне STEADY_MS
constexpr uint32_t PAUSE_MAX = 60000;   // Долгая стоянка: 2→4→8→…→60 с
constexpr uint32_t POLLSTAT_MS = 5000;  // Период строки о реальной скорости опроса

uint32_t retryAt = 0;               // когда можно делать следующую попытку
uint32_t reconnectGap = PAUSE_MIN;  // текущая пауза между неудачными попытками
uint32_t steadyUntil = 0;           // до этого момента повторяем часто
bool directConnectNext = false;     // следующая попытка — прямой connect к сохранённому MAC
bool requestDirectConnect = false;  // запрос к рабочей задаче (аналог requestScanStart)
volatile ElmStatus status = ElmStatus::Idle;
volatile bool profileSwitch = false;  // запрос смены профиля из UI-задачи
volatile bool profileRace = false;    // новое значение профиля, применяем в elmTask
volatile bool profileDiag = false;    // новое значение diag-профиля
// Запрос «забыть вывод о расходе»: команда `fuel reset` (USB Serial) чистит
// запись в NVS, но fuelPoll живёт в elm_obd.cpp и уже равен FUEL_OFF. Без этого
// флага сброс начинал действовать только после переподключения адаптера.
volatile bool fuelPollResetReq = false;

// Пауза радио для телефона (канал `lib/blelink`):
// elm_set_paused() только пишет запрос, освобождением занимается elm_loop().
// Пока радио на паузе, здесь не создаются клиенты, не планируются повторы и не
// трогается объект сканирования — его владельцем становится телефон.
volatile bool radioPaused = false;
volatile bool radioPauseReq = false;

// Придержать скан, пока поднята точка доступа WEB. В отличие от паузы радио
// под телефоном, линк и опрос OBD продолжаются: останавливается только поиск в эфире.
// Активный скан с окном 100% делит единственное радио с Wi-Fi, и телефон видит
// AP через десятки секунд вместо секунд.
volatile bool scanHeld = false;
volatile bool scanHoldReq = false;

uint32_t pollStatAt = 0;  // когда последний раз писали POLLSTAT

// Запрос на сброс соединения.
volatile bool requestDisconnect = false;

// Если сохранённый MAC не отвечает (например, дешёвый адаптер сменил случайный
// адрес), после нескольких неудач возвращаемся к поиску любого совместимого ELM.
uint8_t targetFailCount = 0;

}  // namespace

// --- Состояние, которое видят транспорт и разбор OBD ---

// Состояние AT-инициализации нужно уже в колбэке onDisconnect(): при потере
// связи сбрасываем его здесь, чтобы handleInit() не застрял в INIT_WAIT.
volatile int initState = INIT_IDLE;

// Обрыв по нашей инициативе: onDisconnect не должен считать такой разрыв
// неудачей сохранённого MAC.
volatile bool intentionalDisconnect = false;

// Профиль опроса. Меняет только elm_loop(), когда адаптер свободен; UI
// выставляет profile* выше и не ждёт применения.
volatile bool raceMode = false;
volatile bool diagMode = false;

void setStatus(ElmStatus s) { status = s; }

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

namespace {

// Конечный автомат инициализации. Избегает блокирующего ожидания после GATT-подключения:
// за такт отправляется следующая команда или забирается предыдущий ответ.
enum InitPhase { INIT_AT, INIT_PROTO, INIT_PID };
InitPhase initPhase = INIT_AT;
int initIdx = 0;

// ATZ — сброс; отключаем эхо, переводы строк, пробелы и заголовки.
const char* initCmds[] = {"ATZ", "ATE0", "ATL0", "ATS0", "ATH0"};
constexpr int INIT_N = sizeof(initCmds) / sizeof(initCmds[0]);

// Порядок протоколов: сначала CAN (быстрее и поддерживается адаптером по
// описанию), затем KWP. ATSP7 — ISO 15765-4 CAN, 29-битный ID, 500 кбит/с;
// ATSP6 — тот же ISO 15765-4, но 11-битный ID: на мотоциклах Honda OBD чаще
// именно он, и без него CAN-ветка на 29-битном варианте могла бы не найти ЭБУ.
// ATSP5/ATSP4 — ISO 14230-4 KWP (fast/slow init) на случай K-линии; ATSP0 —
// автоопределение последним шансом. ATSP0 у дешёвых клонов ELM327 может искать
// протокол дольше, чем ждёт прошивка, поэтому явные варианты идут раньше.
// Индексы этой таблицы — значения ProtoId из elm_internal.h.
const char* protoCmds[] = {"ATSP7", "ATSP6", "ATSP5", "ATSP4", "ATSP0"};
constexpr uint32_t protoPidTimeout[] = {6000, 6000, 6000, 6000, 8000};
constexpr int PROTO_N = PROTO_COUNT;

// Индекс протокола в порядке перебора. Рабочий протокол прошлого запуска
// (NVS `last_elm_proto`) пробуется первым: иначе CAN-адаптер на KWP-машине
// каждую загрузку тратил бы секунды на заведомо неудачный ATSP7.
uint8_t protoOrder[PROTO_N] = {PROTO_CAN29, PROTO_CAN11, PROTO_KWP_FAST,
                               PROTO_KWP_SLOW, PROTO_AUTO};
uint8_t protoIdx = 0;  // позиция в protoOrder

// Человекочитаемое название протокола для экрана подключённого ELM.
const char* protoLabel(int idx) {
  if (idx == PROTO_CAN29) return "CAN 29/500 (ATSP7)";
  if (idx == PROTO_CAN11) return "CAN 11/500 (ATSP6)";
  if (idx == PROTO_KWP_FAST) return "KWP fast (ATSP5)";
  if (idx == PROTO_KWP_SLOW) return "KWP slow (ATSP4)";
  return "Auto (ATSP0)";
}

// Протокол, который пробуется сейчас: позиция в порядке перебора -> индекс
// в protoCmds/protoLabel.
int curProto() { return protoOrder[protoIdx]; }

// Порядок перебора: рабочий протокол прошлого запуска (NVS `last_elm_proto`)
// идёт первым, остальные — в обычном порядке 0..PROTO_N-1. Иначе CAN-адаптер
// на машине с KWP каждую загрузку тратил бы секунды на заведомо неудачный ATSP7.
void buildProtoOrder() {
  const int saved = storage_get_last_elm_proto();
  uint8_t n = 0;
  if (saved >= 0 && saved < PROTO_N) protoOrder[n++] = (uint8_t)saved;
  for (uint8_t i = 0; i < PROTO_N; i++) {
    if ((int)i == saved) continue;
    protoOrder[n++] = i;
  }
  protoIdx = 0;
}

void startInit() {
  initState = INIT_SEND;
  initPhase = INIT_AT;
  initIdx = 0;
  buildProtoOrder();
  obdOnInitStart(pendingAddr);
  cmdState = CMD_IDLE;
  setStatus(ElmStatus::Initializing);
  storage_log("INIT start addr=%s proto=%s", pendingAddr.c_str(),
              protoCmds[curProto()]);
  if (!useMultiPid) storage_log("PROFILE legacy (saved) addr=%s", pendingAddr.c_str());
}

// Продвинуть автомат AT-инициализации на один шаг. Ошибка на любом протоколе
// не обрывает поиск сразу: перебираются ATSP7 -> ATSP6 -> ATSP5 -> ATSP4 ->
// ATSP0 (рабочий протокол прошлого запуска идёт первым, см. buildProtoOrder).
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
        cmd = protoCmds[curProto()];
        tmo = 1500;
        break;
      case INIT_PID:
        cmd = "0100";
        tmo = protoPidTimeout[curProto()];
        break;
    }
    if (sendCmdAsync(cmd, tmo)) initState = INIT_WAIT;
    else initState = INIT_FAIL;
    return;
  }

  if (!readCmdResult(cmdResp)) return;
  const char* sent = initPhase == INIT_AT ? initCmds[initIdx]
                     : initPhase == INIT_PROTO ? protoCmds[curProto()]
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
      storage_log("PROTO %s rejected", protoCmds[curProto()]);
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
    activeProto = (uint8_t)curProto();  // формат ответов следующих запросов
    obdOnInitDone();
    // Сохраняем только подтверждённый адаптер и тип его адреса — он нужен
    // для прямого reconnect без сканирования после перезагрузки.
    storage_save_last_elm(pendingAddr);
    storage_save_last_elm_type(pendingAddrType);
    // Рабочий протокол запоминается, чтобы следующая загрузка начинала с него,
    // а не тратила секунды на перебор заведомо неподходящих вариантов.
    storage_save_last_elm_proto(curProto());
    // Данные для экрана active-соединения: протокол выбран после 0100, имя и
    // адрес уже запомнены на этапе подключения.
    String nameToSave;
    portENTER_CRITICAL(&foundMux);
    if (!linked.address[0]) {
      snprintf(linked.address, sizeof(linked.address), "%s", pendingAddr.c_str());
    }
    snprintf(linked.proto, sizeof(linked.proto), "%s", protoLabel(curProto()));
    if (!linked.name[0]) snprintf(linked.name, sizeof(linked.name), "<unknown>");
    linked.sinceMs = millis();
    nameToSave = linked.name;
    portEXIT_CRITICAL(&foundMux);
    if (nameToSave.length() && nameToSave != "<unknown>") storage_save_last_elm_name(nameToSave);
    setStatus(ElmStatus::Connected);
    pushData(dash);
    SD_LOG("[ELM] init done, proto %s\n", protoCmds[curProto()]);
    storage_log("INIT done proto=%s addr=%s", protoCmds[curProto()], pendingAddr.c_str());
    return;
  }

  storage_log("PROTO %s no PID in 0100 -> next", protoCmds[curProto()]);
  if (++protoIdx >= PROTO_N) {
    initState = INIT_FAIL;
    return;
  }
  initPhase = INIT_PROTO;
  initState = INIT_SEND;
}

}  // namespace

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

void elmTask(void*);

void initDriver() {
  // Имя NimBLE видят другие телефоны; низкая мощность передатчика экономит ток
  // и уменьшает помехи другим приборам рядом.
  NimBLEDevice::init("SmartDash");
  NimBLEDevice::setPower(9);
  setStatus(ElmStatus::Idle);
  clearFound();
  useOwnScan();
  // Геометрия скана нужна счётчику радио: при окне, равном интервалу, сессия
  // скана держит эфир целиком, и в строке RADIO airscan равно scan.
  perf_radio_scan_window(SCAN_WINDOW_MS, SCAN_INTERVAL_MS);

  // Вся работа с BLE вынесена с ядра UI: вызовы сканирования и подключения
  // блокируются на сотни миллисекунд и заморозили бы тач и анимацию.
  xTaskCreatePinnedToCore(elmTask, "elm", 6144, nullptr, 1, nullptr, 0);
}

// Публичный запрос: только флаги и копия цели. Все радио-вызовы и сброс
// разделяемого состояния делает elm_loop() на своей задаче.

// Поставить рабочей задаче перезапуск линка через сканирование. Прямое
// подключение на следующем шаге отменяется: цель уже выбрана.
void queueScan() {
  targetFailCount = 0;
  setStatus(ElmStatus::Scanning);
  requestDisconnect = true;
  requestScanStart = true;
  requestDirectConnect = false;
  directConnectNext = false;
  needScanRestart = false;
}

void requestScan() {
  char logged[24];
  getTarget(logged, sizeof(logged));
  clearTarget();
  storage_log("SCAN start target=%s", logged[0] ? logged : "any");
  // Явный запуск поиска отвечает на вопрос «что слышно сейчас». Без сброса
  // прежние строки живут до FOUND_TTL_MS, и после тапа Scan на экране остаётся
  // RSSI уже ушедшего устройства. Фоновые перезапуски скана список не трогают,
  // иначе имена мигали бы на каждом рестарте.
  clearFound();
  queueScan();
  SD_LOGln("[ELM] scan start");
}

// Стартовый путь: сначала подключаемся к сохранённому MAC напрямую, без 4-секундного
// сканирования. При неудаче рабочая задача сама перейдёт к сканированию.
void requestConnectSaved(const String& addr) {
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
void requestConnect(const String& addr) {
  setTarget(addr);
  queueScan();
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

  if (diagMode != prevDiag) obdOnDiagChanged(diagMode);

  if (wasPolling) {
    bleResetCommand();  // reserve делает sendCmdAsync перед первой командой профиля
    obdOnProfileChanged();
  }
  storage_log("PROFILE race=%d diag=%d", raceMode ? 1 : 0, diagMode ? 1 : 0);
}

// Сброс текущего соединения и автомата команд. Выполняется только в elm_loop():
// работа с NimBLE из UI-задачи блокировала бы тач.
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
  retryAt = 0;
  reconnectGap = PAUSE_MIN;
  steadyUntil = millis() + STEADY_MS;
  clearFound();
  bleClearPendingAdv();
  obdOnLinkReset(diagMode);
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
  obdOnLinkLost();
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
  // одни, поэтому канал с телефоном получает их только после того, как здесь
  // всё сброшено.
  if (radioPauseReq != radioPaused) {
    const bool toPause = radioPauseReq;
    radioPaused = toPause;
    if (toPause) {
      // Активное асинхронное подключение cleanupLink() не прерывает: он знает
      // только о состоявшемся соединении.
      if (connecting && client && !client->isConnected()) client->cancelConnect();
      cleanupLink();
      setStatus(ElmStatus::Idle);
      storage_log("ELM radio -> phone (paused)");
    } else {
      storage_log("ELM radio <- phone (resumed)");
      const String saved = storage_get_last_elm();
      if (saved.length()) {
        requestConnectSaved(saved);
      } else {
        // Адаптер никогда не подключался: ищем, как при первой загрузке.
        requestScan();
      }
    }
  }

  // На паузе здесь не создаются клиенты, не планируются повторы и не трогается
  // сканер — им владеет телефон. Флаги запросов сохраняются и разбираются после
  // снятия паузы.
  if (radioPaused) return;

  // Точка доступа поднята: гасим скан на время, пока она нужна. Линк не рвём —
  // если адаптер уже подключён, опрос OBD продолжается без изменений.
  if (scanHoldReq != scanHeld) {
    scanHeld = scanHoldReq;
    if (scanHeld) {
      storage_log("SCAN hold: WEB AP up");
      // Объект сканирования один на устройство; пока WEB нужна точка, поиск
      // останавливаем, а не ставим на паузу с окном: любое сканирование делит
      // радио с Wi-Fi.
      NimBLEDevice::getScan()->stop();
      needScanRestart = false;
    } else {
      storage_log("SCAN hold off: WEB AP down");
      if (!isConnected()) {
        retryAt = millis();
        needScanRestart = true;
      }
    }
  }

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

  // Завершение скана без совпадения обрабатывается здесь, а не в колбэке
  // NimBLE: retryAt/reconnectGap должен писать один владелец.
  if (scanEndedNoMatch) {
    scanEndedNoMatch = false;
    storage_log("SCAN end: no match");
    scheduleRetry(false, false);
  }

  if (requestScanStart) {
    requestScanStart = false;
    // Пока WEB держит точку доступа, эфир не сканируем: запрос откладываем, а не
    // теряем, иначе после снятия удержания поиск не возобновился бы.
    if (scanHeld) {
      needScanRestart = true;
    } else {
      // Этот вызов может блокироваться на сотни миллисекунд; он выполняется только
      // в BLE-задаче, поэтому цикл UI/тача его не дожидается.
      // Во время активной попытки подключения NimBLE вернёт BLE_HS_EBUSY, и тогда
      // запрос скана оставляем на потом: иначе поиск глох бы до ручного тапа «Scan».
      useOwnScan();
      if (connecting || !NimBLEDevice::getScan()->start(SCAN_TIME_MS, false)) {
        needScanRestart = true;
      }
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

  // `fuel reset`: начинаем перебор 015E → 0110 → 0104 заново, не дожидаясь
  // переподключения. Флаг читается здесь, чтобы fuelPoll менялся только в
  // elmTask — как и все поля плана опроса.
  if (fuelPollResetReq) {
    fuelPollResetReq = false;
    obdOnFuelPollReset();
  }

  if (connected) obdPoll();

  // Уровень сигнала живого линка. Функция сразу выходит, если экран ELM Monitor
  // не открыт (rssiWatch), чтобы не занимать HCI-очередь на такте опроса OBD.
  if (connected) refreshLinkRssi();

  if (connected && initState == INIT_DONE && millis() - pollStatAt >= POLLSTAT_MS) {
    pollStatAt = millis();
    obdPollStatReport();
  }

  if (needScanRestart && !scanHeld && !connected && !connecting && !doConnect &&
      !requestDirectConnect) {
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
    // Состояния радио знает только эта задача: скан идёт, если объект сканера
    // активен, линк — если GATT поднят (инициализация здесь ни при чём: эфир
    // занят уже с момента соединения). На паузе сканер принадлежит телефону,
    // поэтому его скан нашему не приписываем — он попадает в счётчик phone.
    const bool scanning = !radioPaused && NimBLEDevice::getScan()->isScanning();
    perf_radio(micros(), scanning, connected, radioPaused);
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// «Подключено» означает и поднятое GATT-соединение, и завершённую AT-инициализацию; тогда начинается опрос OBD.
bool isConnected() { return connected && initState == INIT_DONE; }

// Переход в режим замера и обратно. Публичная функция только выставляет флаг:
// сам сброс автомата команд и очистка rxBuf делаются в elmTask, когда
// предыдущий ответ дочитан. Так первый запрос нового профиля не уходит поверх
// занятого адаптера и не провоцирует разгон адаптивной паузы.
void setRaceMode(bool enabled) {
  if (profileSwitch ? profileRace == enabled : raceMode == enabled) return;
  profileRace = enabled;
  profileSwitch = true;
}

// Диагностический профиль включает редкий запрос DTC поверх обычного опроса.
// Как и race-режим, только выставляет флаг для elmTask.
void setDiagMode(bool enabled) {
  if (profileSwitch ? profileDiag == enabled : diagMode == enabled) return;
  profileDiag = enabled;
  profileSwitch = true;
}

// Сброс перебора PID расхода: только заявка, применяет elm_loop().
void requestFuelPollReset() { fuelPollResetReq = true; }

// Отпустить/вернуть радио. Здесь только заявка: освобождение клиента, сброс
// плана повторов и переподключение делает elm_loop() на core 0.
void setPaused(bool paused) { radioPauseReq = paused; }

bool isPaused() { return radioPaused; }

// Придержать скан, пока поднята точка доступа WEB: линк и опрос не трогаем,
// останавливаем только поиск в эфире. Заявка, как и у паузы.
void setScanHold(bool hold) { scanHoldReq = hold; }

ElmStatus getStatus() { return status; }

}  // namespace elm

// --- Публичный фасад (include/elm327.h) ---
// Только копия запроса и volatile-флаги; вся работа с радио — в elm::elm_loop()
// на core 0 (задача elmTask).

void elm_init() { elm::initDriver(); }

void elm_start_scan() { elm::requestScan(); }

void elm_connect_saved(const String& addr) { elm::requestConnectSaved(addr); }

void elm_connect(const String& addr) { elm::requestConnect(addr); }

bool elm_is_connected() { return elm::isConnected(); }

void elm_set_race_mode(bool enabled) { elm::setRaceMode(enabled); }

// Уровень сигнала живого линка нужен только на экране ELM Monitor: там он и
// опрашивается, чтобы не занимать HCI-очередь на такте опроса OBD.
void elm_set_rssi_watch(bool enabled) { elm::setRssiWatch(enabled); }

void elm_set_diag_mode(bool enabled) { elm::setDiagMode(enabled); }

// `fuel reset`: заново перебрать PID расхода (015E → 0110 → 0104), не дожидаясь
// переподключения. Как и остальные elm_*(), только выставляет флаг.
void elm_reset_fuel_poll() { elm::requestFuelPollReset(); }

void elm_set_paused(bool paused) { elm::setPaused(paused); }

bool elm_is_paused() { return elm::isPaused(); }

// Пока поднята точка доступа, поиск адаптера приостановлен: активный скан
// занимает радио и Wi-Fi почти не пробивается к телефону.
void elm_set_scan_hold(bool hold) { elm::setScanHold(hold); }

ElmStatus elm_status() { return elm::getStatus(); }
