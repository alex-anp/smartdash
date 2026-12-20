/*
 * Разбор команд, принятых по каналу с телефоном.
 *
 * Библиотека канала (lib/blelink) возит строки и формат не разбирает: одна
 * запись в CMD — одна команда. Что команда означает, решает приложение, и это
 * место — единственный потребитель кольца команд.
 *
 * Всё исполняется в UI-задаче: кольцо отдаёт строку копией под своим
 * мьютексом, а подсказка навигатора живёт в той же задаче (src/nav.cpp), так
 * что синхронизации между ними не нужно.
 */

#include "link_cmds.h"

#include <string.h>

#include "blelink.h"
#include "nav.h"
#include "nav_bg.h"
#include "nav_map.h"
#include "storage.h"

namespace {

// Начинается ли строка с префикса пакета навигатора. Проверка по префиксу, а
// не по равенству: за ним идут поля манёвра и чисел.
bool hasNavPrefix(const char* cmd) {
  return strncmp(cmd, NAV_BODY_PREFIX, strlen(NAV_BODY_PREFIX)) == 0;
}

// Команда начала кадра фона-карты: `IMG <id> <w> <h> <bytes> <crc32>`.
bool hasImgPrefix(const char* cmd) {
  return strlen(cmd) >= 4 &&
         (cmd[0] == 'I' || cmd[0] == 'i') &&
         (cmd[1] == 'M' || cmd[1] == 'm') &&
         (cmd[2] == 'G' || cmd[2] == 'g') &&
         cmd[3] == ' ';
}

// Команда начала векторной сцены навигации: `SCN <id> <bytes> <crc32>`.
bool hasScenePrefix(const char* cmd) {
  return strlen(cmd) >= 4 &&
         (cmd[0] == 'S' || cmd[0] == 's') &&
         (cmd[1] == 'C' || cmd[1] == 'c') &&
         (cmd[2] == 'N' || cmd[2] == 'n') &&
         cmd[3] == ' ';
}

// Команда фоновых улиц векторной карты: `BG <id> <bytes> <crc32>`.
bool hasBgPrefix(const char* cmd) {
  return strlen(cmd) >= 3 &&
         (cmd[0] == 'B' || cmd[0] == 'b') &&
         (cmd[1] == 'G' || cmd[1] == 'g') &&
         cmd[2] == ' ';
}

// Команда контуров зданий векторной карты: `BD <id> <bytes> <crc32>`.
bool hasBdPrefix(const char* cmd) {
  return strlen(cmd) >= 3 &&
         (cmd[0] == 'B' || cmd[0] == 'b') &&
         (cmd[1] == 'D' || cmd[1] == 'd') &&
         cmd[2] == ' ';
}

// Команда «улицы и здания одним сообщением»: `BX <id> <bytes> <crc32>`.
bool hasBxPrefix(const char* cmd) {
  return strlen(cmd) >= 3 &&
         (cmd[0] == 'B' || cmd[0] == 'b') &&
         (cmd[1] == 'X' || cmd[1] == 'x') &&
         cmd[2] == ' ';
}

// Команда позы для векторной карты: `PS <latE7> <lonE7> <heading10> <speed10>`.
bool hasPosePrefix(const char* cmd) {
  return strlen(cmd) >= 3 &&
         (cmd[0] == 'P' || cmd[0] == 'p') &&
         (cmd[1] == 'S' || cmd[1] == 's') &&
         cmd[2] == ' ';
}

}  // namespace

const char* link_cmds_handle(const char* cmd, uint32_t now) {
  if (!cmd || !cmd[0]) return "empty";
  if (hasNavPrefix(cmd)) {
    // Разбор мог отбросить пакет (битый формат) — в журнале это NAVX bad, и
    // консоль должна сказать то же самое, иначе `link cmd` выглядит успешнее,
    // чем есть.
    return nav_apply_packet(cmd, now) ? "nav packet" : "nav bad";
  }
  // Конец маршрута — сравнение целиком: по префиксу нельзя, лишний хвост
  // означал бы другую команду.
  if (strcmp(cmd, NAV_END_COMMAND) == 0) {
    nav_end("phone");
    nav_bg_clear("nav end");
    nav_map_clear("nav end");
    return "nav end";
  }
  if (hasImgPrefix(cmd)) {
    return nav_bg_apply_command(cmd, now) ? "img start" : "img bad";
  }
  if (hasScenePrefix(cmd)) {
    return nav_map_apply_command(cmd, now) ? "scene start" : "scene bad";
  }
  if (hasBgPrefix(cmd)) {
    return nav_map_apply_command(cmd, now) ? "bg start" : "bg bad";
  }
  if (hasBdPrefix(cmd)) {
    return nav_map_apply_command(cmd, now) ? "bd start" : "bd bad";
  }
  if (hasBxPrefix(cmd)) {
    return nav_map_apply_command(cmd, now) ? "bx start" : "bx bad";
  }
  if (hasPosePrefix(cmd)) {
    return nav_map_apply_pose(cmd) ? "pose" : "pose bad";
  }
  // Неизвестная команда видна в журнале только длиной: канал открыт
  // приложению, и писать чужие строки на карту целиком нельзя.
  storage_log("LINK cmd unknown len=%u", (unsigned)strlen(cmd));
  return "unknown";
}

void link_cmds_poll() {
  char cmd[BLELINK_TEXT_MAX + 1];
  const uint32_t now = millis();
  while (blelink_take_command(cmd, sizeof(cmd))) link_cmds_handle(cmd, now);
}
