/*
 * Мост между библиотекой ANCS (lib/ancs) и проектом SmartDash.
 *
 * Всё, что библиотека не должна знать сама, собрано здесь: арбитраж радио с
 * ELM327, журналы /elm.log и /nav.log, NVS с адресом телефона, консоль USB
 * Serial и имя устройства в рекламе.
 */

#include "ancs_host_impl.h"

#include <Arduino.h>

#include "config.h"
#include "elm327.h"
#include "storage.h"

void AncsHostImpl::radioAcquire() { elm_set_paused(true); }
void AncsHostImpl::radioRelease() { elm_set_paused(false); }
bool AncsHostImpl::radioReady() { return elm_is_paused(); }

void AncsHostImpl::log(const char* fmt, va_list args) { storage_log_v(fmt, args); }
void AncsHostImpl::noteLog(const char* fmt, va_list args) { storage_nav_log_v(fmt, args); }

void AncsHostImpl::console(const char* fmt, va_list args) {
  char line[256];
  vsnprintf(line, sizeof(line), fmt, args);
  Serial.print(line);
}

const char* AncsHostImpl::deviceName() { return "SmartDash"; }

void AncsHostImpl::dumpNoteLog(bool all) { storage_dump_nav_log_serial(all); }
void AncsHostImpl::clearNoteLog() { storage_clear_nav_log(); }

String AncsHostImpl::lastPhone() { return storage_get_last_phone(); }
int AncsHostImpl::lastPhoneType() { return storage_get_last_phone_type(); }
String AncsHostImpl::lastPhoneName() { return storage_get_last_phone_name(); }
void AncsHostImpl::saveLastPhone(const String& addr) { storage_save_last_phone(addr); }
void AncsHostImpl::saveLastPhoneType(uint8_t type) { storage_save_last_phone_type(type); }
void AncsHostImpl::saveLastPhoneName(const String& name) { storage_save_last_phone_name(name); }
