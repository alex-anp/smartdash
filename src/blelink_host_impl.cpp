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

void BleLinkHostImpl::radioAcquire() { elm_set_paused(true); }
void BleLinkHostImpl::radioRelease() { elm_set_paused(false); }
bool BleLinkHostImpl::radioReady() { return elm_is_paused(); }

void BleLinkHostImpl::log(const char* fmt, va_list args) { storage_log_v(fmt, args); }

const char* BleLinkHostImpl::deviceName() { return "SmartDash"; }
