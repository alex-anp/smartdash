# ancs — Apple Notification Center Service для ESP32 + NimBLE

Библиотека для ESP32-S3 (Arduino, NimBLE 2.x). Прибор рекламируется как
HID-аксессуар, iPhone сам подключается к нему, а библиотека получает шторку
уведомлений через ANCS и хранит её кольцом активных записей.

Всё, что зависит от приложения — арбитраж радио, журналы, хранение адреса
телефона, консоль — вынесено в интерфейс `AncsHost`.

## Возможности

- Реклама HID (`0x1812`) + appearance `0x03C0` + 128-битный ANCS solicitation:
  прибор виден в «Настройки → Bluetooth» iPhone.
- Входящее подключение: прибор остаётся peripheral и одновременно GATT-клиентом
  ANCS, сам находит характеристики, поднимает security и подписки.
- Notification Source и Data Source: события Added / Modified / Removed, сборка
  title / subtitle / message из нескольких уведомлений GATT, автоопределение
  порядка байт UID.
- Кольцо активных уведомлений в PSRAM, размер задаёт приложение: Added и
  Modified обновляют запись на месте, Removed гасит её, новое подключение
  очищает кольцо.
- Контроль живости линка и дедлайн обнаружения характеристик.
- Симуляция уведомлений без телефона: `ancs_sim_note()` / `ancs_sim_event()`.

## Подключение

`library.json` объявляет зависимость `h2zero/NimBLE-Arduino ^2.1.0`.
При размещении в `lib/ancs` PlatformIO подхватывает библиотеку автоматически.

```cpp
#include "ancs.h"
#include "ancs_host.h"

class MyHost : public AncsHost { /* ... */ };

MyHost host;

void setup() {
  NimBLEDevice::init("MyDevice");   // стек должен быть поднят до ancs_init()
  ancs_set_capacity(64);            // глубина кольца уведомлений
  ancs_init(&host);                 // создаёт BLE-задачу на core 0
  ancs_set_enabled(true);           // просит радио у хоста
}
```

`NimBLEDevice::init()` вызывает приложение: повторная инициализация стека
невозможна, поэтому `ancs_init()` должен идти после неё. Хост обязан жить всё
время работы библиотеки.

## AncsHost

| Метод | Назначение |
|---|---|
| `radioAcquire()` / `radioRelease()` | забрать и вернуть канал; библиотека не делает BLE-вызовов, пока не получит подтверждение |
| `radioReady()` | канал действительно свободен |
| `log(fmt, va_list)` | постоянный журнал библиотеки |
| `noteLog(fmt, va_list)` | журнал собранных уведомлений |
| `console(fmt, va_list)` | вывод `ancs_request_info()` и `ancs_request_dump()` |
| `deviceName()` | имя устройства в рекламе; пустая строка — имя не меняется |
| `dumpNoteLog(bool all)` / `clearNoteLog()` | выгрузка и очистка журнала уведомлений |
| `lastPhone*()` / `saveLastPhone*()` | адрес, тип адреса и имя последнего телефона |

Методы журналов, консоли, журнала уведомлений и хранения телефона имеют
реализацию по умолчанию (no-op), поэтому их можно не переопределять. Обязательны
только методы радио: без хоста режим не включится, хотя объекты и задача
создаются.

## Публичный API

```cpp
void ancs_set_capacity(size_t notes);
size_t ancs_capacity();

void ancs_init(AncsHost* host);
bool ancs_is_enabled();
void ancs_set_enabled(bool on);

void ancs_start_advertise();
void ancs_start_scan();
void ancs_connect(const String& addr);
void ancs_connect_saved();
void ancs_disconnect();
void ancs_dismiss();

void ancs_set_auto_connect(bool on);
bool ancs_auto_connect();

AncsStatus ancs_status();
bool ancs_get_connected(AncsPhoneInfo& out);
size_t ancs_get_found(AncsScanEntry* out, size_t max);
size_t ancs_found_count();

size_t ancs_get_notes(AncsNote* out, size_t max);
bool ancs_get_note(AncsNote& out, size_t posFromEnd);
bool ancs_note_pos(uint32_t uid, size_t& posFromEnd);
size_t ancs_note_count();
uint32_t ancs_notes_version();

void ancs_request_info();   // вывод в host->console()
void ancs_request_dump();
bool ancs_handle_line(const char* line);   // CLI приложения
```

Публичные функции только выставляют флаги и копируют входные данные; вся работа
с NimBLE идёт в задаче на core 0. `ancs_notes_version()` меняется при любом
добавлении, обновлении или удалении записи — по нему удобно перерисовывать
список.

### Статусы

| `AncsStatus` | Значение |
|---|---|
| `Off` | режим выключен, радио не используется |
| `WaitRadio` | ожидание, пока хост освободит канал |
| `Advertising` | идёт реклама для подключения с iPhone |
| `Scanning` | поиск телефонов с ANCS в рекламе |
| `Connecting` | подключение отправлено |
| `Linked` | характеристики ANCS найдены, подписки активны |

### Кольцо уведомлений

Размер кольца задаётся `ancs_set_capacity()` до `ancs_init()`; `ancs_capacity()`
возвращает текущее значение. Всё, что не поместилось в кольцо, вытесняет самые
старые записи.

`AncsNote` — состояние уведомления в шторке телефона, а не строка истории.
Повторное Added или Modified с тем же `uid` обновляет запись, Removed помечает
её неактивной. Функции чтения отдают только активные записи; позиция `0` —
самое свежее уведомление. Порядок определяется номером события Notification
Source, поэтому запись не меняет позицию при обновлении текста.

### Команды CLI

`ancs_handle_line()` разбирает строку на предмет команд `nav ...` и возвращает
`true`, если строка распознана. Поддерживаются:

```
nav on|off
nav adv              реклама для подключения с iPhone
nav scan             поиск телефонов с ANCS
nav phone            подключиться к сохранённому телефону
nav connect <MAC> [r]
nav dismiss
nav auto <0|1>
nav info
nav dump
nav notelog [all]
nav noteclear
nav note [uid=<n> ev=<0|1|2>] app=<s> title=<s> msg=<s>
```

`nav notelog` и `nav noteclear` уходят в хост через `dumpNoteLog()` и
`clearNoteLog()`. `nav note` без `uid` публикует новое уведомление, с `uid` —
событие по известному: `ev=1` обновляет текст, `ev=2` удаляет из шторки.

## Модель потоков

- Задача библиотеки закреплена на core 0 и работает по флагам.
- Колбэки NimBLE выполняются в задаче стека: они только выставляют флаги и
  складывают байты в кольца фиксированного размера. Внутри колбэков нет аллокаций
  и обращений к файловой системе.
- Радио принадлежит одному владельцу. Библиотека не делает BLE-вызовов, пока
  `radioReady()` не вернёт `true`, и возвращает канал через `radioRelease()`.
- На время работы библиотека владеет глобальным объектом сканирования и
  кастомным GAP-обработчиком: хост обязан вернуть свои при `radioRelease()`.

## Ограничения

- ESP32-S3: Bluetooth Classic отсутствует, поддерживается только BLE.
- Требуется PSRAM: кольца уведомлений (~70 КБ) выделяются в SPIRAM. Без PSRAM
  режим не включается; остальное приложение продолжает работать.
- Глубина кольца уведомлений задаётся приложением через `ancs_set_capacity()`
  (по умолчанию не задана — режим не включается). Слотов сборки атрибутов — 16,
  локальные буферы: app 64, title 128, message 256 байт. Длина каждого атрибута
  ограничена запросом в 255 байт, iPhone больше не отдаёт. Память: примерно
  470 байт на запись кольца, кольцо и индекс порядка выделяются в PSRAM.
