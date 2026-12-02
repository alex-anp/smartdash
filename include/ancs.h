#ifndef ANCS_H
#define ANCS_H

#include <Arduino.h>

// Транспорт ANCS (Apple Notification Center Service) — этап P0 плюс каркас P1.
//
// Режим выключен, пока его не включит пользователь командой 'nav on' по USB
// Serial: радио держит ELM327, штатная работа прибора не меняется. Публичные
// ancs_*() только выставляют volatile-флаги и копируют цель — все операции над
// NimBLE и разбор уведомлений делает ancs_loop() в своей задаче на core 0
// (см. src/ancs.cpp), как в elm327.cpp.
enum class AncsStatus {
  Off,          // режим выключен, радио не используется
  WaitRadio,    // ждём, пока elmTask отпустит сканер и клиента
  Advertising,  // реклама для спаривания с iPhone
  Scanning,     // поиск телефонов с ANCS в рекламе
  Connecting,   // подключение отправлено, ждём ответа
  Linked        // ANCS-характеристики найдены, подписки подняты
};

// Строка списка найденных телефонов: копируется под мьютексом снимком, как
// ElmScanEntry. Экран Phone Monitor появится на этапе P2, сейчас список читается
// командой 'nav scan' + 'nav info'.
struct AncsScanEntry {
  char address[24];  // BLE MAC вида "AA:BB:CC:DD:EE:FF"
  char name[40];     // широковещательное имя или "<unknown>"
  int8_t rssi;
  bool ancs;         // в рекламе был UUID ANCS-сервиса
};

// Данные активного подключения к телефону.
struct AncsPhoneInfo {
  char name[40];
  char address[24];
  int8_t rssi;
  uint8_t addrType;   // BLE_ADDR_PUBLIC / BLE_ADDR_RANDOM
  bool typeKnown;
  uint16_t mtu;
  uint32_t sinceMs;   // millis() момента, когда подписки подняты
};

// Одно собранное уведомление. Тексты оставляются как пришли (UTF-8 из iPhone):
// экран и парсер разбираются с ними сами, на этапе P4. Хранится до 99 записей
// (кольцевой буфер в src/ancs.cpp, ANCS_MAX_NOTES), новые вытесняют старые.
struct AncsNote {
  uint32_t uid;
  uint32_t atMs;
  uint8_t event;    // 0 added, 1 modified, 2 removed
  uint8_t category; // categoryID из Notification Source
  uint8_t count;    // categoryCount
  uint8_t flags;    // bit0 silent, bit1 important, bit2 pre-existing
  bool complete;    // пришли все запрошенные атрибуты
  char app[64];
  char title[128];
  char subtitle[128];
  char message[256];
};

void ancs_init();                  // запустить BLE-задачу NimBLE уже поднят в elm_init()
bool ancs_is_enabled();
void ancs_set_enabled(bool on);    // 'nav on' / 'nav off'
void ancs_start_advertise();       // 'nav adv' — реклама для спаривания с iPhone
void ancs_start_scan();            // 'nav scan' — поиск телефонов с ANCS
void ancs_connect(const String& addr);
void ancs_connect_saved();         // 'nav phone' — подключиться к сохранённому телефону
void ancs_disconnect();
void ancs_dismiss();               // PerformNotificationAction на все известные UID
void ancs_request_info();          // 'nav info' — состояние в USB Serial
void ancs_request_dump();          // 'nav dump' — выписать собранные уведомления
void ancs_set_auto_connect(bool on);  // подключать ли найденный телефон без тапа
bool ancs_auto_connect();
// Симуляция одного уведомления без телефона: 'nav note app=... title=... msg=...'
// (этап P3, проверка экрана Nav и /nav.log). Очередь однолитровая: пока
// ancs_loop() не разобрал предыдущее, новое отвергается.
bool ancs_sim_note(const char* app, const char* title, const char* msg);

AncsStatus ancs_status();
size_t ancs_get_found(AncsScanEntry* out, size_t max);
bool ancs_get_connected(AncsPhoneInfo& out);
size_t ancs_get_notes(AncsNote* out, size_t max);
// Одно сообщение по позиции от конца: 0 — самое свежее. Буфер держит до 99
// записей, и листание экраном Nav читает его по одному, а не копией целиком.
bool ancs_get_note(AncsNote& out, size_t posFromEnd);
// Дешёвые счётчики для UI: экран перерисовывает список при изменении, а не
// каждый такт.
size_t ancs_found_count();
size_t ancs_note_count();

// Команды 'nav ...' приходят из того же потока USB Serial, что 'log' и 'sim'.
// Возвращает true, если строка наша — обычный разбор её тогда пропускает.
bool ancs_handle_line(const char* line);

#endif
