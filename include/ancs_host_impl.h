#ifndef ANCS_HOST_IMPL_H
#define ANCS_HOST_IMPL_H

#include "ancs_host.h"

// Реализация AncsHost для SmartDash: радио у ELM327, журналы в LittleFS,
// адрес телефона в NVS. Живёт всё время работы прошивки.
class AncsHostImpl : public AncsHost {
 public:
  void radioAcquire() override;
  void radioRelease() override;
  bool radioReady() override;

  void log(const char* fmt, va_list args) override;
  void noteLog(const char* fmt, va_list args) override;
  void console(const char* fmt, va_list args) override;

  const char* deviceName() override;

  void dumpNoteLog(bool all) override;
  void clearNoteLog() override;

  String lastPhone() override;
  int lastPhoneType() override;
  String lastPhoneName() override;
  void saveLastPhone(const String& addr) override;
  void saveLastPhoneType(uint8_t type) override;
  void saveLastPhoneName(const String& name) override;
};

#endif  // ANCS_HOST_IMPL_H
