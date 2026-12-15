#ifndef BLELINK_HOST_H
#define BLELINK_HOST_H

#include <Arduino.h>
#include <stdarg.h>

// Хост, которому библиотека канала отдаёт всё, что зависит от приложения:
// арбитраж радио (NimBLE на устройстве один), журнал и имя в рекламе.
//
// Библиотека не знает, кто ещё пользуется радио и куда пишется журнал: она
// просит канал через radioAcquire() и работает только после radioReady().
//
// Методы вызываются из задачи канала (core 0) и из UI-задачи через публичный
// API. Хост обязан жить всё время работы библиотеки.
class BleLinkHost {
 public:
  virtual ~BleLinkHost() = default;

  // Радио. acquire() — «останови свои BLE-операции и подтверди, когда
  // освободишь канал», release() — «канал свободен». radioReady() возвращает
  // true, когда канал действительно свободен: библиотека не делает ни одного
  // BLE-вызова, пока не получит подтверждение.
  virtual void radioAcquire() = 0;
  virtual void radioRelease() = 0;
  virtual bool radioReady() = 0;

  // Постоянный журнал библиотеки. По умолчанию — no-op.
  virtual void log(const char* fmt, va_list args) {
    (void)fmt;
    (void)args;
  }

  // Имя в рекламе (видно в настройках Bluetooth телефона). Пустая строка —
  // имя не ставится, остаётся то, что уже задано стеком.
  virtual const char* deviceName() { return ""; }
};

#endif  // BLELINK_HOST_H
