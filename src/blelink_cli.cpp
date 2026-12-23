/*
 * USB Serial: команды `link ...` — канал управления с телефоном (собственный
 * GATT-сервис), его диагностика и подача события без телефона.
 *
 * Разбор живёт здесь, а не в lib/blelink: библиотеке незачем знать ни про USB
 * Serial прибора, ни про то, что глагол включения канала у неё называется
 * `link`. Она даёт публичный API, а слова выбирает приложение.
 *
 * Всё здесь исполняется в UI-задаче (serial_cli_loop()). Библиотека принимает
 * только флаги и копии строк, BLE-работу делает linkTask на core 0, поэтому
 * блокировать тач эти команды не могут.
 */
#include "blelink_cli.h"

#include <Arduino.h>

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "blelink.h"
#include "link_cmds.h"
#include "web.h"

namespace {

void console(const char* fmt, ...) {
  char line[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);
  Serial.print(line);
}

static bool wordPrefix(const char* s, const char* word) {
  const size_t n = strlen(word);
  if (strncmp(s, word, n) != 0) return false;
  const char next = s[n];
  return next == '\0' || next == ' ' || next == '\t';
}

const char* statusName(uint8_t status) {
  switch (static_cast<LinkStatus>(status)) {
    case LinkStatus::Off: return "off";
    case LinkStatus::WaitRadio: return "wait-radio";
    case LinkStatus::Advertising: return "advertising";
    case LinkStatus::Connected: return "connected";
  }
  return "?";
}

const char* subName(uint8_t sub) {
  switch (sub) {
    case 0: return "none";
    case 1: return "notify";
    case 2: return "indicate";
    case 3: return "notify+indicate";
  }
  return "?";
}

void printInfo() {
  BleLinkInfo info;
  blelink_get_info(info);
  console("LINK state=%s connected=%d addr=%s%s mtu=%u sub=%s\r\n", statusName(info.status),
          info.connected ? 1 : 0, info.address[0] ? info.address : "-",
          info.typeKnown ? (info.addrType == 1 ? " (random)" : " (public)") : "", info.mtu,
          subName(info.subMode));
  console("LINK rx=%lu rej=%lu | tx=%lu drop=%lu fail=%lu trunc=%lu | reads=%lu\r\n",
          (unsigned long)info.rxCount, (unsigned long)info.rxRejected, (unsigned long)info.txCount,
          (unsigned long)info.txDropped, (unsigned long)info.txFailed, (unsigned long)info.txTrunc,
          (unsigned long)info.stateReads);
  console("LINK img chunks=%lu dropped=%lu\r\n",
          (unsigned long)info.imgChunks, (unsigned long)info.imgDropped);
  console("LINK state text: %s\r\n", info.state[0] ? info.state : "-");
  // Принятые команды печатает drainCommands(), куда `link info` заходит сразу
  // после этого: текстов на карте нет вовсе, поэтому консоль — единственное
  // место, где строку телефона вообще видно.
}

// Ручной опрос кольца команд для консоли. В обычной работе кольцо разбирает
// link_cmds_poll() в такте UI; здесь команда забирается и разбирается сразу,
// чтобы `link info` показал дошедшее без задержки на такт UI.
void drainCommands() {
  char cmd[BLELINK_TEXT_MAX + 1];
  const uint32_t now = millis();
  while (blelink_take_command(cmd, sizeof(cmd))) {
    console("LINK cmd: %s -> %s\r\n", cmd, link_cmds_handle(cmd, now));
  }
}

}  // namespace

bool blelink_cli_handle_line(const char* line) {
  if (!line) return false;
  while (*line == ' ') line++;
  if (!wordPrefix(line, "link")) return false;
  const char* arg = line + 4;
  while (*arg == ' ' || *arg == '\t') arg++;

  if (*arg == '\0' || strcmp(arg, "help") == 0) {
    console("link on|off | adv | info | drop | note <text> | cmd <text> | state <text>\r\n");
    return true;
  }
  if (strcmp(arg, "on") == 0) {
    web_set_enabled(false);
    blelink_set_enabled(true);
    console("%s\r\n", "LINK: mode on (waiting for radio)");
    return true;
  }
  if (strcmp(arg, "off") == 0) {
    blelink_set_enabled(false);
    console("%s\r\n", "LINK: mode off, radio back to ELM");
    return true;
  }
  if (strcmp(arg, "adv") == 0) {
    blelink_start_advertise();
    console("%s\r\n", "LINK: advertising requested");
    return true;
  }
  if (strcmp(arg, "drop") == 0) {
    blelink_disconnect();
    console("%s\r\n", "LINK: disconnect requested");
    return true;
  }
  if (strcmp(arg, "info") == 0) {
    printInfo();
    drainCommands();
    return true;
  }
  if (wordPrefix(arg, "note")) {
    const char* text = arg + 4;
    while (*text == ' ' || *text == '\t') text++;
    // Событие телефону: так проверяется канал без приложения — строка уходит
    // подписчику EVT, и её видно в консоли телефона.
    if (blelink_event_post(text)) {
      console("%s\r\n", "LINK: event queued");
    } else {
      console("%s\r\n", "LINK: event dropped (no link or no subscription)");
    }
    return true;
  }
  if (wordPrefix(arg, "state")) {
    const char* text = arg + 5;
    while (*text == ' ' || *text == '\t') text++;
    blelink_state_post(text);
    console("LINK: state now \"%s\"\r\n", text);
    return true;
  }
  if (wordPrefix(arg, "cmd")) {
    const char* text = arg + 3;
    while (*text == ' ' || *text == '\t') text++;
    if (!blelink_inject_command(text)) {
      console("%s\r\n", "LINK: command rejected (empty or ring full)");
      return true;
    }
    // Команда подаётся в то же кольцо, что и живая запись, и разбирается тем же
    // кодом: так канал проверяется целиком без телефона.
    drainCommands();
    return true;
  }

  console("%s\r\n", "usage: link on|off | adv | info | drop | note <text> | cmd <text> | state <text>");
  return true;
}
