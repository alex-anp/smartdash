# ancs — Apple Notification Center Service для ESP32 + NimBLE

Библиотека для ESP32-S3 (Arduino) на NimBLE 2.x: прибор рекламируется как
HID-аксессуар, iPhone сам подключается к нему, а библиотека забирает шторку
уведомлений через ANCS и держит её кольцом активных записей.

Выросла из модуля SmartDash (`src/ancs.cpp` → `lib/ancs`), проверена на живом
iPhone и на плате. Всё, что зависит от приложения (радио, журналы, NVS,
консоль), вынесено в интерфейс `AncsHost`.

## Возможности

- Реклама HID (`0x1812`) + appearance `0x03C0` + 128-битный ANCS solicitation —
  прибор виден в «Настройки → Bluetooth» iPhone.
- Входящий линк: прибор остаётся peripheral и одновременно GATT-клиентом ANCS
  (через `NimBLEServer::getClient()`), discovery трёх характеристик, security,
  подписки.
- Notification Source и Data Source: события Added/Modified/Removed, сборка
  title/subtitle/message кусками (значение > MTU приходит несколькими notify),
  автоопределение порядка байт UID.
- Кольцо активных уведомлений в PSRAM: Added/Modified обновляют запись на
  месте, Removed гасит, новый линк очищает кольцо. До 99 записей.
- Проверка живости линка и дедлайн discovery против «PHONE ON, но в телефоне
  „Не подключено“».
- Симуляция уведомлений без телефона (`ancs_sim_note` / `ancs_sim_event`).

## Подключение

`library.json` уже объявляет зависимость `h2zero/NimBLE-Arduino ^2.1.0`.
PlatformIO подхватит библиотеку из `lib/ancs` автоматически.

```cpp
#include "ancs.h"
#include "ancs_host.h"

class MyHost : public AncsHost { /* ... */ };

MyHost host;

void setup() {
  NimBLEDevice::init("MyDevice");   // обязательно до ancs_init()
  ancs_init(&host);                 // создаёт BLE-задачу на core 0
  ancs_set_enabled(true);           // просит радио у хоста
}
```

`NimBLEDevice::init()` вызывает приложение: второй раз инициализировать стек
нельзя. Порядок как у любого другого BLE-модуля в проекте.

## AncsHost

| Метод | Назначение |
|---|---|
| `radioAcquire()` / `radioRelease()` | отдать/вернуть канал; библиотека не делает BLE-вызовов, пока не получит подтверждение |
| `radioReady()` | канал действительно свободен |
| `log(fmt, va_list)` | постоянный журнал (в SmartDash — `/elm.log`) |
| `noteLog(fmt, va_list)` | журнал уведомлений (в SmartDash — `/nav.log`) |
| `console(fmt, va_list)` | диагностика `ancs_request_info()` / `ancs_request_dump()` |
| `deviceName()` | имя в рекламе |
| `dumpNoteLog(bool)` / `clearNoteLog()` | команды `nav notelog` / `nav noteclear` |
| `lastPhone*()` / `saveLastPhone*()` | последний телефон в NVS |

Все методы с реализацией по умолчанию — no-op, кроме радио: без хоста режим
не включится, но объекты и задача создаются.

## Публичный API

```cpp
void ancs_init(AncsHost* host);
void ancs_set_enabled(bool on);
void ancs_start_advertise();
void ancs_start_scan();
void ancs_connect(const String& addr);
void ancs_connect_saved();
void ancs_disconnect();
void ancs_dismiss();

AncsStatus ancs_status();
bool ancs_get_connected(AncsPhoneInfo& out);
size_t ancs_get_found(AncsScanEntry* out, size_t max);
size_t ancs_get_notes(AncsNote* out, size_t max);
bool ancs_get_note(AncsNote& out, size_t posFromEnd);
bool ancs_note_pos(uint32_t uid, size_t& posFromEnd);
size_t ancs_note_count();
size_t ancs_found_count();
uint32_t ancs_notes_version();

bool ancs_request_info();   // -> host->console()
bool ancs_request_dump();
bool ancs_handle_line(const char* line);  // CLI приложения
```

Правило то же, что у ELM-модуля SmartDash: публичные функции только выставляют
флаги, вся работа с NimBLE — в задаче на core 0. `ancs_notes_version()`
меняется на любое добавление/обновление/удаление — по нему перерисовывается
экран.

## Грабли, проверенные на живом iPhone

Их стоит знать до правок — каждая стоила отладки на железе.

- **Сервер создаётся рано, стартует поздно.** `NimBLEAdvertising::start()`
  вызывает `NimBLEServer::start()` → `resetGATT()` → `ble_svc_gap_init()`;
  при активном скане/рекламе/соединении `ble_gatts_reset()` возвращает `EBUSY`
  и стек падает в assert. Поэтому сервер создаётся в `ancs_init()`, а
  `ensureServer()` стартует его только когда по данным стека нет ни скана, ни
  рекламы, ни соединения.
- **supervision timeout 600 (6 с), а не 200 (2 с)** на каждом линке, включая
  входящий от iPhone: со 2 с линк рвался через 1.5–2.5 минуты с `reason=520`.
- **Колбэки клиента переставляются на каждом подключении**: объект клиента
  переиспользуется, чужие колбэки уводили обрыв мимо `ancs_loop()`.
- **Реклама:** adopted HID-сервис + appearance нужны в основном пакете,
  solicitation ANCS — в scan response. Одного solicitation iOS не хватает.
  `addServiceUUID()` принимает только дефисную форму UUID.
- **Полный GATT discovery обязателен**, fallback-характеристики не работают.
- **Порядок байт UID** определяется по первому ответу; при пустом NAVD команда
  уходит реверсом, результат — `ANCS UID order=...`.
- **Атрибуты приходят частями:** значение 255 байт при MTU 247 приходит
  несколькими notify без заголовка; продолжение привязывается к последнему
  запрошенному слоту. Хвост короче одного UTF-8 символа считается завершением
  (`ANCS_ATTR_TAIL_SLACK`).
- **Порядок на экране — по номеру события**, а не по порядку публикации:
  атрибуты собираются с разной задержкой, и короткое уведомление обгоняло
  длинное.
- **pre-existing** при подключении приходит залпом; кольцо событий и слоты
  сборки должны быть больше пачки (в SmartDash — 128 и 16).
- **EventID и flags легко перепутать**: на живом iPhone события приходили
  `00 15 04 …` — это eventID=0, flags=0x15, а не наоборот. При перепутанных
  полях flags всегда 0 и Removed не встречается.

## Ограничения

- ESP32-S3: Bluetooth Classic нет, только BLE.
- Нужен PSRAM: кольца уведомлений (~70 КБ) выделяются через
  `heap_caps_calloc(..., MALLOC_CAP_SPIRAM)`; без PSRAM режим не включается,
  остальное приложение продолжает работать.
- Один объект `NimBLEScan` и один кастомный GAP-обработчик на устройство:
  на время работы библиотека забирает их себе, хост обязан вернуть свои при
  `radioRelease()`.
