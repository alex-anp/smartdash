/*
 * Мост между библиотекой канала (lib/blelink) и проектом SmartDash.
 *
 * Всё, что библиотека не должна знать сама, собрано здесь: арбитраж радио с
 * ELM327, журнал /elm.log и имя устройства в рекламе.
 */

#include "blelink_host_impl.h"

#include <Arduino.h>

#include "config.h"
#include "elm327.h"
#include "storage.h"
#include "web.h"

void BleLinkHostImpl::radioAcquire() {
#if SMARTDASH_FEATURE_ELM
  elm_set_paused(true);
#endif
}
void BleLinkHostImpl::radioRelease() {
#if SMARTDASH_FEATURE_ELM
  // Если точка доступа уже запрошена или поднята, пауза остаётся за WEB.
  if (!web_is_enabled() && !web_is_busy() && !web_is_requested())
    elm_set_paused(false);
#endif
}
// Пока поднимается или уже поднята точка доступа, канал ждёт: радио у Wi-Fi.
// В сборке без ELM драйвер адаптера не запущен, и пауза радио не требуется.
bool BleLinkHostImpl::radioReady() {
#if SMARTDASH_FEATURE_ELM
  return elm_is_paused() && !web_is_enabled() && !web_is_busy() && !web_is_requested();
#else
  return !web_is_enabled() && !web_is_busy() && !web_is_requested();
#endif
}

void BleLinkHostImpl::log(const char* fmt, va_list args) { storage_log_v(fmt, args); }

const char* BleLinkHostImpl::deviceName() { return "SmartDash"; }
