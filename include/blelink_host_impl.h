#ifndef BLELINK_HOST_IMPL_H
#define BLELINK_HOST_IMPL_H

#include "blelink_host.h"

// Реализация BleLinkHost для SmartDash: радио у ELM327, журнал на microSD.
// Живёт всё время работы прошивки.
class BleLinkHostImpl : public BleLinkHost {
 public:
  void radioAcquire() override;
  void radioRelease() override;
  bool radioReady() override;

  void log(const char* fmt, va_list args) override;

  const char* deviceName() override;
};

#endif  // BLELINK_HOST_IMPL_H
