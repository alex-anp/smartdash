#ifndef ANCS_HOST_H
#define ANCS_HOST_H

#include <Arduino.h>
#include <stdarg.h>

// Хост, которому библиотека отдаёт всё, что зависит от приложения:
// арбитраж радио (NimBLE на устройстве один), журналы, NVS и консоль.
//
// Библиотека не знает, кто ещё использует радио и где лежат файлы: она просит
// освободить канал, пишет строки через log()/noteLog() и хранит адрес телефона
// через saveLastPhone()/lastPhone().
//
// Все методы вызываются из разных задач:
//  - radioAcquire/radioRelease/radioReady — из ancsTask (core 0) и из
//    UI-задачи через публичный API;
//  - log()/noteLog() — только из ancsTask;
//  - save*/last*Phone* — из ancsTask;
//  - console() — из ancsTask (по команде 'nav info'/'nav dump').
// Реализация обязана быть потокобезопасной там, где это нужно её хранилищу.
class AncsHost {
 public:
  virtual ~AncsHost() = default;

  // Радио. acquire() — «останови свои BLE-операции и подтверди, когда
  // освободишь канал», release() — «канал свободен». radioReady() возвращает
  // true, когда канал действительно свободен: библиотека не делает ни одного
  // BLE-вызова, пока не получит подтверждение.
  virtual void radioAcquire() = 0;
  virtual void radioRelease() = 0;
  virtual bool radioReady() = 0;

  // Постоянный журнал библиотеки и отдельный журнал собранных уведомлений.
  // По умолчанию — no-op: библиотека работоспособна и без журналов.
  virtual void log(const char* fmt, va_list args) { (void)fmt; (void)args; }
  virtual void noteLog(const char* fmt, va_list args) { (void)fmt; (void)args; }

  // Вывод диагностики (ancs_request_info(), ancs_request_dump()). Приложение
  // само решает, куда его отправить.
  virtual void console(const char* fmt, va_list args) { (void)fmt; (void)args; }

  // Имя в рекламе (видно в Settings -> Bluetooth iPhone). Пустая строка —
  // имя не ставится, остаётся то, что уже задано стеком.
  virtual const char* deviceName() { return ""; }

  // Команды 'nav notelog' / 'nav noteclear': выгрузка и очистка журнала
  // уведомлений. Файлом владеет приложение, поэтому библиотека только просит.
  virtual void dumpNoteLog(bool all) { (void)all; }
  virtual void clearNoteLog() {}

  // Последний успешно подключённый телефон: адрес, тип адреса и имя.
  virtual String lastPhone() { return String(); }
  virtual int lastPhoneType() { return 0; }
  virtual String lastPhoneName() { return String(); }
  virtual void saveLastPhone(const String& addr) { (void)addr; }
  virtual void saveLastPhoneType(uint8_t type) { (void)type; }
  virtual void saveLastPhoneName(const String& name) { (void)name; }
};

#endif  // ANCS_HOST_H
