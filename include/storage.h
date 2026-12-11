#ifndef STORAGE_H
#define STORAGE_H

#include <Arduino.h>
#include <Preferences.h>
#include <stdarg.h>

// Тонкая обёртка над Arduino Preferences (NVS) и microSD.
// В NVS лежит адрес последнего успешного ELM и счётчик загрузок;
// журналы и CSV заездов пишутся на внешнюю карту (SDMMC) и живут между поездками.
// Без карты прибор работает, но ничего не пишет: все функции журналов и заездов
// молча возвращаются, пока карта не появится.
void storage_init();
// Раз в такт loop(): забрать результат фонового монтирования карты, заметить
// пропажу и запустить следующую попытку по таймеру.
void storage_loop();
// Карта смонтирована и доступна на запись.
bool storage_sd_ready();
// Короткая подпись состояния карты для About/веба: «32 GB» или «NO CARD».
String storage_sd_label();
String storage_get_last_elm();
void storage_save_last_elm(const String &addr);
// Тип BLE-адреса: -1 = не сохранён, 0 = public, 1 = random.
int storage_get_last_elm_type();
void storage_save_last_elm_type(uint8_t type);
// Имя успешно подключённого адаптера: нужно для экрана информации о ELM после
// перезагрузки, когда подключение идёт прямо по сохранённому MAC без сканирования.
String storage_get_last_elm_name();
void storage_save_last_elm_name(const String &name);

// Телефон, к которому ANCS подключался успешнее всего. Ключи — зеркало
// last_elm*: адрес, тип адреса и имя для окна Phone Monitor после перезагрузки.
String storage_get_last_phone();
void storage_save_last_phone(const String& addr);
int storage_get_last_phone_type();
void storage_save_last_phone_type(uint8_t type);
String storage_get_last_phone_name();
void storage_save_last_phone_name(const String& name);

// Адаптер, для которого подтверждено, что 010C0D не поддерживается. После
// отката на раздельные PID он сохраняется, чтобы следующая загрузка не тратила
// несколько секунд на повторное зондирование multi-PID.
String storage_get_no_multi_elm();
void storage_save_no_multi_elm(const String &addr);
// Протокол, на котором выяснилось отсутствие `010C0D`: запись о multi-PID
// действительна только для него (на CAN формат ответов другой). -1 = записи
// нет, её не применяем — дешевле один раз перепроверить.
int storage_get_no_multi_proto();
void storage_save_no_multi_proto(uint8_t idx);

// Адаптер и протокол, для которых подтверждено отсутствие и 015E, и 0110. После
// первого перебора прибор запоминает это и сразу отдаёт пятый медленный слот
// нагрузке 0104 (вход модели расхода). Иначе каждое подключение заново тратит
// ~30 с на пробы 015E/0110, и всё это время расход считается по скоростной
// ступени, хотя нагрузка доступна сразу.
String storage_get_fuel_no_pid_elm();
void storage_save_fuel_no_pid_elm(const String &addr);
// Протокол, на котором это выяснено (запись действительна только для него).
// -1 = записи нет.
int storage_get_fuel_no_pid_proto();
void storage_save_fuel_no_pid_proto(uint8_t idx);

// Рабочий протокол ELM (индекс в таблице драйвера), -1 = ещё не определён.
// Следующая загрузка начинает перебор с него: CAN первым по умолчанию, но
// машина на KWP не должна каждую загрузку ждать неудачного ATSP7.
int storage_get_last_elm_proto();
void storage_save_last_elm_proto(uint8_t idx);

// Последний и лучший замер разгона. Формат строки задаёт dragrace.cpp:
// "target,total_cs,cs0|cs1|...". Лучший результат хранится отдельно для
// каждой цели (60/80/100).
void storage_save_drag_last(const String& line);
String storage_get_drag_best(uint16_t target);
void storage_save_drag_best(uint16_t target, const String& line);

// Одна строка: "b<boot> t<секунды>.<мс> <сообщение>".
// Вызов только форматирует строку и кладёт её в очередь: файл на карте пишет
// отдельная loggerTask (core 0, приоритет 0). Никаких ожиданий диска и
// мьютексов из задачи-источника; при переполнении очереди строка отбрасывается.
void storage_log(const char* fmt, ...);
// То же для обёрток с va_list (мост к библиотеке ANCS).
void storage_log_v(const char* fmt, va_list args);
// Сколько строк отброшено из-за переполнения очереди (для строки PERF).
uint32_t storage_log_dropped();

// Включение записи журналов. Выключенный канал не пишет новые строки и сразу
// закрывает свой файл (данные не теряются — они уже на карте); чтение, очистка
// и ротация остаются рабочими. Флаги приходят из настроек, поэтому состояние
// переживает перезагрузку. CSV заездов от них не зависит.
void storage_set_log_flags(bool elm, bool nav);

// Чтение журнала порциями: prev + current без лишней копии в памяти.
size_t storage_log_size();
size_t storage_read_log(char* buf, size_t len, size_t offset);
// Запретить ротацию на время выгрузки журнала, чтобы границы файлов не сдвинулись.
void storage_hold_log_rotation(bool hold);
// Сдвинуть начало хвоста к началу полной строки.
size_t storage_log_tail_start(size_t tailBytes);
void storage_clear_log();

// Журнал навигации: поток уведомлений ANCS пишется в отдельный файл /nav.log
// (+ /nav.prev.log при 512 КБ). Свой мьютекс и дескриптор: запись одного
// журнала не ждёт другого.
void storage_nav_log(const char* fmt, ...);
void storage_nav_log_v(const char* fmt, va_list args);
size_t storage_nav_log_size();
size_t storage_read_nav_log(char* buf, size_t len, size_t offset);
void storage_hold_nav_rotation(bool hold);
size_t storage_nav_log_tail_start(size_t tailBytes);
void storage_clear_nav_log();

// Подробные данные заезда: по одному CSV-файлу на заезд в каталоге /drag
// на карте. Имя вида "0001_t60_b52.csv" кодирует номер, цель и номер загрузки.
void storage_drag_begin(uint16_t target, uint32_t startMs);
void storage_drag_sample(uint32_t tMs, uint32_t txMs, uint32_t rxMs,
                         int rpm, int speed, const char* event);
void storage_drag_finish(uint32_t totalCs, const char* splits,
                         bool aborted, const char* reason);
// Отменить незавершённый заезд: закрыть и удалить его CSV (например, по сбросу
// замера двойным тапом). Ничего не делает, если файл уже закрыт.
void storage_drag_reset();

// Доступ к файлам заездов. Веб один раз получает список имён и дальше работает
// по имени, чтобы не перечислять каталог на каждый чанк или строку таблицы.
size_t storage_drag_count();
String storage_drag_name(size_t index);  // index 0 — самый старый
size_t storage_drag_size_named(const String& name);
size_t storage_drag_read_named(const String& name, char* buf, size_t len, size_t offset);
// Максимальная скорость заезда и время её достижения от первого сэмпла.
// Возвращает false, если файла нет или в нём нет сэмплов движения.
bool storage_drag_peak_named(const String& name, int* maxSpeedKmh, uint32_t* elapsedMs);
void storage_drag_remove(const String& name);  // удалить один заезд по имени файла
void storage_drag_clear();

// Вывод через USB Serial: "log" (хвост) и "log all" (весь файл).
void storage_dump_log_serial(bool all);
// То же для журнала навигации: 'nav notelog' / 'nav notelog all'.
void storage_dump_nav_log_serial(bool all);
// Состояние карты и листинг файлов — команда `sd`. Живёт здесь, потому что
// нужны внутренние флаги mount и открытые дескрипторы журналов.
void storage_dump_sd_state();

#endif
