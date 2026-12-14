/*
 * USB Serial: команды `nav ...` — режим ANCS, его диагностика и подача
 * уведомления без телефона.
 *
 * Разбор живёт здесь, а не в lib/ancs: библиотеке незачем знать ни про USB
 * Serial прибора, ни про то, что глагол включения режима у неё называется
 * `nav`. Она даёт публичный API, а слова выбирает приложение.
 *
 * Всё здесь исполняется в UI-задаче (serial_cli_loop()). Библиотека принимает
 * только флаги и копии строк, BLE-работу делает ancs_loop() в своей задаче на
 * core 0, поэтому блокировать тач эти команды не могут.
 */
#include "ancs_cli.h"

#include <Arduino.h>

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ancs.h"

namespace {

// Помощник печати: те же строки, что библиотека печатает в host->console(),
// только здесь их пишет сама консоль прибора. Шире буфера не нужно: команда
// `nav connect` печатает только адрес, а весь текст уведомления уходит в
// ancs_inject_note(), которое путь через консоль не проходит.
void console(const char* fmt, ...) {
  char line[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);
  Serial.print(line);
}

void copyText(char* dst, size_t cap, const char* src) {
  if (!dst || cap == 0) return;
  if (!src) src = "";
  strncpy(dst, src, cap - 1);
  dst[cap - 1] = '\0';
}

// Разбор строки `nav note`: пары ключ=значение, значения можно брать в
// двойные кавычки (кириллица в UTF-8 и пробелы внутри текста).
//
// Формат:
//   nav note [uid=<n> ev=<0|1|2>] app=<s> title=<s> msg=<s>
//
// Без uid — новое уведомление (Added, свой UID); с uid — событие по
// известному: ev=1 обновляет текст на месте, ev=2 убирает из шторки.
// Так проверяется, что экран ведёт себя как кэш активных уведомлений, а не
// как журнал.
void handleNote(const char* args) {
  const char* p = args;
  char app[64] = "";
  char title[128] = "";
  char msg[256] = "";
  uint32_t uid = 0;
  uint8_t ev = 0;
  bool ok = true;
  while (*p) {
    while (*p == ' ' || *p == '\t') p++;
    if (!*p) break;
    const char* eq = strchr(p, '=');
    if (!eq) { ok = false; break; }
    const size_t klen = (size_t)(eq - p);
    const char* key = p;
    const char* v = eq + 1;
    char val[256];
    if (*v == '"') {
      const char* end = strchr(v + 1, '"');
      if (!end) { ok = false; break; }
      const size_t vlen = (size_t)(end - v - 1);
      if (vlen >= sizeof(val)) { ok = false; break; }
      memcpy(val, v + 1, vlen);
      val[vlen] = '\0';
      p = end + 1;
    } else {
      const char* end = v;
      while (*end && *end != ' ' && *end != '\t') end++;
      const size_t vlen = (size_t)(end - v);
      if (vlen >= sizeof(val)) { ok = false; break; }
      memcpy(val, v, vlen);
      val[vlen] = '\0';
      p = end;
    }
    if (klen == 3 && strncmp(key, "app", 3) == 0) {
      copyText(app, sizeof(app), val);
    } else if (klen == 5 && strncmp(key, "title", 5) == 0) {
      copyText(title, sizeof(title), val);
    } else if (klen == 3 && strncmp(key, "msg", 3) == 0) {
      copyText(msg, sizeof(msg), val);
    } else if (klen == 3 && strncmp(key, "uid", 3) == 0) {
      uid = (uint32_t)strtoul(val, nullptr, 10);
    } else if (klen == 2 && strncmp(key, "ev", 2) == 0) {
      ev = (uint8_t)strtoul(val, nullptr, 10);
    } else {
      ok = false;
      break;
    }
  }
  // Текст нужен только для Added/Modified: без него в шторку нечего класть.
  // `Removed` (ev=2) адресуется одним UID — именно так навигатор (и скрипты)
  // гасит уведомление, и требовать app/title/msg здесь значило бы отвечать
  // «usage» на самую короткую и самую частую форму команды.
  if (ok && ev == 2 && uid == 0) ok = false;
  if (!ok || (ev != 2 && !app[0] && !title[0] && !msg[0])) {
    console("%s\r\n", "usage: nav note [uid=<n> ev=<0|1|2>] app=<str> title=<str> msg=<str>");
    return;
  }
  if (!ancs_inject_note(uid, ev, app, title, msg)) {
    console("%s\r\n", "ANCS: previous note not consumed yet");
  } else {
    console("%s\r\n", "ANCS: note queued");
  }
}

}  // namespace

// 'nav <команда>' — разбор в задаче приложения: библиотеке уходят только
// вызовы её публичного API.
bool ancs_cli_handle_line(const char* line) {
  if (!line) return false;
  while (*line == ' ') line++;
  if (strncmp(line, "nav", 3) != 0) return false;
  const char* arg = line + 3;
  while (*arg == ' ' || *arg == '\t') arg++;

  if (*arg == '\0' || strcmp(arg, "help") == 0) {
    console("nav on|off | adv | scan | phone | connect <MAC> [r] | info | dump | dismiss | "
            "note [uid=<n> ev=<0|1|2>] app=<s> title=<s> msg=<s> | auto <0|1>\r\n");
    return true;
  }
  if (strcmp(arg, "on") == 0) {
    ancs_set_enabled(true);
    console("%s\r\n", "ANCS: mode on (waiting for radio)");
    return true;
  }
  if (strcmp(arg, "off") == 0) {
    ancs_set_enabled(false);
    console("%s\r\n", "ANCS: mode off, radio back to ELM");
    return true;
  }
  if (strcmp(arg, "adv") == 0) {
    ancs_start_advertise();
    console("%s\r\n", "ANCS: advertising requested");
    return true;
  }
  if (strcmp(arg, "scan") == 0) {
    ancs_start_scan();
    console("%s\r\n", "ANCS: scan requested");
    return true;
  }
  if (strcmp(arg, "phone") == 0) {
    ancs_connect_saved();
    console("%s\r\n", "ANCS: connect to saved phone requested");
    return true;
  }
  if (strcmp(arg, "info") == 0) {
    ancs_request_info();
    return true;
  }
  if (strcmp(arg, "dump") == 0) {
    ancs_request_dump();
    return true;
  }
  if (strcmp(arg, "dismiss") == 0) {
    ancs_dismiss();
    return true;
  }
  if (strncmp(arg, "auto", 4) == 0) {
    const char* v = arg + 4;
    while (*v == ' ' || *v == '\t') v++;
    ancs_set_auto_connect(*v != '0');
    console("ANCS: auto connect %d\r\n", ancs_auto_connect() ? 1 : 0);
    return true;
  }
  if (strncmp(arg, "connect", 7) == 0) {
    const char* mac = arg + 7;
    while (*mac == ' ' || *mac == '\t') mac++;
    char clean[24];
    size_t j = 0;
    for (size_t i = 0; mac[i] && j + 1 < sizeof(clean); i++) {
      if (mac[i] == ' ' || mac[i] == '\t') break;
      clean[j++] = (char)toupper((unsigned char)mac[i]);
    }
    clean[j] = '\0';
    const bool rnd = j > 0 && (clean[j - 1] == 'R');
    if (rnd) clean[j - 1] = '\0';
    if (strlen(clean) < 12) {
      console("%s\r\n", "usage: nav connect AA:BB:CC:DD:EE:FF [r]   (r = random address)");
      return true;
    }
    ancs_connect(String(clean));
    console("ANCS: connect %s type=%s\r\n", clean, rnd ? "random" : "public");
    return true;
  }
  // Симуляция уведомления без телефона: проверка экрана Nav и кольца.
  if (strncmp(arg, "note", 4) == 0 && (arg[4] == '\0' || arg[4] == ' ' || arg[4] == '\t')) {
    handleNote(arg + 4);
    return true;
  }
  console("%s\r\n", "Unknown nav command. Type 'nav help'.");
  return true;
}
