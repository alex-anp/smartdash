#ifndef ELM_INTERNAL_H
#define ELM_INTERNAL_H

// Внутренний контракт модулей драйвера ELM327. Наружу (в остальную прошивку)
// торчит только include/elm327.h, всё, что объявлено здесь, нужно трём файлам
// драйвера между собой:
//
//   elm_ble.cpp — транспорт: скан, подключение, GATT, кольцо ответов, команды;
//   elm_obd.cpp — данные: разбор PID/DTC, профили опроса, снимок для UI;
//   elm327.cpp  — автомат: AT-инициализация, пауза радио, план повторов, задача.
//
// Всё живёт в одной задаче elmTask на core 0 (колбэки NimBLE только ставят
// флаги), поэтому общее состояние объявлено здесь как extern, а не спрятано за
// аксессорами: лишний вызов на горячем пути опроса ничего не даёт.

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>

#include "elm327.h"
#include "ui.h"

// Тайминги и размеры, общие для транспорта и автомата.
constexpr uint32_t SCAN_TIME_MS = 4000;
constexpr uint32_t CMD_TIMEOUT_MS = 1200;

// Сколько запись живёт в списке найденных без новых пакетов. Список не
// очищается между сессиями скана (иначе имена мигали бы на каждом рестарте),
// поэтому протухшие записи надо убирать по времени: иначе устройство, ушедшее
// из эфира, навсегда занимает строку и вытесняет то, что реально рядом.
//
// Порог обязан быть больше максимальной паузы между попытками скана, иначе
// список пустеет между ними: в установившемся режиме elm327.cpp откладывает
// рестарт на PAUSE_MAX (60 с), а сам скан идёт SCAN_TIME_MS (4 с).
constexpr uint32_t FOUND_TTL_MS = 90000;

// Параметры поиска рассчитаны на обычное BLE-устройство, а не только на адаптер.
// Имя (Complete/Shortened Local Name) почти никогда не лежит в основном пакете:
// 31 байт уже занят UUID/производителем, поэтому имя приходит отдельным пакетом
// scan response в ответ на наш scan request. Чтобы его не потерять, окно скана
// равно интервалу (слушаем непрерывно, пока идёт поиск) и ответ на scan request
// ждём меньше, чем длится сам скан: дефолт NimBLE — 10.24 с, то есть больше
// SCAN_TIME_MS, и к концу скана устройство отдавалось без имени.
constexpr uint16_t SCAN_INTERVAL_MS = 45;
constexpr uint16_t SCAN_WINDOW_MS = 45;  // = интервалу: активный скан без «глухих» пауз
constexpr uint32_t SCAN_RSP_TIMEOUT_MS = 1500;
// Как часто переспрашивать RSSI активного линка у контроллера. Экран ELM
// перерисовывается раз в 600 мс, чаще опрашивать смысла нет.
constexpr uint32_t RSSI_POLL_MS = 1000;
constexpr size_t RX_RING_SIZE = 512;  // кольцо ответов адаптера
constexpr size_t MAX_FOUND = 6;       // слотов списка: по одному на видимую строку

enum InitState { INIT_IDLE, INIT_SEND, INIT_WAIT, INIT_DONE, INIT_FAIL };
enum CmdState { CMD_IDLE, CMD_WAIT };

// Всё, что нужно сразу трём файлам драйвера, лежит в namespace elm: наружу он не
// виден, а глобальные имена вроде client/connected/found не мешают остальной
// прошивке. Публичный фасад elm_*() (include/elm327.h) — тонкие обёртки в конце
// elm327.cpp и elm_ble.cpp.
namespace elm {

// --- Состояние транспорта (elm_ble.cpp) ---
extern NimBLEClient* client;
extern NimBLERemoteCharacteristic* chrWrite;
extern NimBLERemoteCharacteristic* chrNotify;

extern volatile bool connected;
extern volatile bool connecting;
extern volatile bool doConnect;
extern volatile bool needScanRestart;
extern volatile bool requestScanStart;
extern uint32_t connectStartedAt;

extern String pendingAddr;       // адрес текущей попытки, при успехе — в NVS
extern uint8_t pendingAddrType;  // тип адреса текущей попытки
extern uint8_t targetType;       // тип адреса сохранённого адаптера
extern bool targetTypeKnown;     // false = старая запись NVS без типа

// Колбэки NimBLE работают в задаче хоста и только выставляют эти флаги.
extern volatile bool linkLost;
extern volatile bool linkLostWasConnected;
extern volatile int linkLostReason;
extern volatile bool connectFailed;
extern volatile int connectFailErr;
extern volatile bool scanEndedNoMatch;

// Снимок активного соединения и мьютекс: linked/proto заполняет автомат после
// 0100, поэтому они видны и за пределами транспорта. Массив найденных устройств
// и снимок DTC наружу не выходят — их читают только обёртки elm_get_*().
extern ElmConnectedInfo linked;
extern portMUX_TYPE foundMux;

// Кольцо ответов: notifyCB() пишет байты, elmTask собирает их в rxBuf.
extern String rxBuf;
extern String cmdResp;     // результат readCmdResult()
extern String cmdPending;  // команда, ответ на которую сейчас ждём
extern CmdState cmdState;
extern uint32_t cmdSentAt;   // millis() отправки текущей команды
extern uint32_t cmdTimeout;  // её таймаут

// --- Состояние автомата (elm327.cpp) ---
extern volatile int initState;
extern volatile bool raceMode;  // экран замера: только обороты и скорость
extern volatile bool diagMode;  // экран диагностики: обычный опрос + DTC
extern volatile bool intentionalDisconnect;  // onDisconnect не должен считать это неудачей MAC

// --- Состояние разбора OBD (elm_obd.cpp) ---
extern DashData dash;     // снимок для UI, собирается в elmTask
extern bool useMultiPid;  // 010C0D даёт обороты и скорость за один ответ
// Протокол, на котором сейчас идёт опрос (индекс в таблице protoCmds
// elm327.cpp). От него зависит разбор Mode 03 (у CAN есть байт-счётчик кодов)
// и кэш multi-PID.
enum ProtoId : uint8_t {
  PROTO_CAN29 = 0,   // ISO 15765-4, 29-bit ID, 500 kbaud (ATSP7)
  PROTO_CAN11 = 1,   // ISO 15765-4, 11-bit ID, 500 kbaud (ATSP6)
  PROTO_KWP_FAST = 2,  // ISO 14230-4 KWP, fast init (ATSP5)
  PROTO_KWP_SLOW = 3,  // ISO 14230-4 KWP, slow init (ATSP4)
  PROTO_AUTO = 4,      // автоопределение (ATSP0)
  PROTO_COUNT = 5
};

extern uint8_t activeProto;

// CAN-протоколы (ATSP7/ATSP6): формат ответа Mode 03 отличается от KWP тем,
// что после 43 идёт байт с числом кодов. Индексы — из ProtoId.
inline bool isCanProto(int idx) { return idx == PROTO_CAN29 || idx == PROTO_CAN11; }

// Планирование повторов: автомат владеет планом, транспорт только читает флаги.
void setStatus(ElmStatus s);
void noteTargetFailure();
void scheduleRetry(bool immediate, bool directNext);

// --- Контракт транспорта ---
void clearFound();
void getTarget(char* out, size_t len);
void setTarget(const String& addr);
void clearTarget();
void useOwnScan();

// Выбор пары write/notify-характеристик и обмен AT-командами.
bool pickChars(NimBLEClient* c);
bool sendCmdAsync(const char* cmd, uint32_t timeoutMs = CMD_TIMEOUT_MS);
bool readCmdResult(String& resp);
void resetRxRing();
void bleResetCommand();     // отбросить недособранный ответ и текущую команду
void bleClearPendingAdv();  // снять найденное устройство, ещё не отданное в connect

bool connectToAdv();
bool connectToSavedAddr();

// Снимок DTC хранится рядом со снимком найденных устройств: один мьютекс,
// одна точка публикации. Пишет опрос (elm_obd.cpp), читают обёртки elm_get_*().
void clearDtc();
void setDtc(const ElmDtcInfo& snap);

// --- Контракт разбора OBD ---
bool respHasError(const String& s);
bool respHasPid(const String& s);
void pushData(const DashData& d, bool fromCmd = false);

// Хуки автомата в состояние опроса: сбросы при инициализации, смене профиля и
// обрыве связи. Держат поля опроса внутри elm_obd.cpp.
void obdOnInitStart(const String& addr);
void obdOnInitDone();
void obdOnConnectStart();
void obdOnDiagChanged(bool diag);
// Команда `fuel reset`: вернуть перебор PID расхода к началу (015E → 0110 →
// 0104). Вызывается только из elmTask, как и остальные obdOn*().
void obdOnFuelPollReset();
void obdOnProfileChanged();
void obdOnLinkReset(bool diag);
void obdOnLinkLost();
void obdPoll();
void obdPollStatReport();

// --- Транспорт (elm_ble.cpp) ---
// Уровень сигнала активного линка запрашивается у контроллера только пока открыт
// экран ELM Monitor: HCI-команда уходит в контроллер, и на такте опроса OBD она
// лишняя. Без этого запроса при подключении по сохранённому MAC (advertisement
// не принимался) экран показывает «RSSI --». Флаг ставит UI-задача
// (drawScreenFrame/switchScreen), читает elmTask — как diagMode.
extern volatile bool rssiWatch;
void setRssiWatch(bool enabled);
void refreshLinkRssi();

// --- Точки входа автомата (elm327.cpp), вызываются публичными обёртками ---
void initDriver();
void requestScan();
void requestConnectSaved(const String& addr);
void requestConnect(const String& addr);
bool isConnected();
void setRaceMode(bool enabled);
void setDiagMode(bool enabled);
void requestFuelPollReset();
void setPaused(bool paused);
bool isPaused();
ElmStatus getStatus();

// Транспорт зовёт её после успешного GATT discovery и выбора характеристик:
// дальше автомат сам ведёт AT-инициализацию (см. handleInit).
void finishConnect();

}  // namespace elm

#endif
