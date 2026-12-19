/*
 * Подсказка навигатора ScooterNav поверх канала с телефоном.
 *
 * Пакет `NV|` приходит командой по каналу (lib/blelink): приложение пишет
 * строку в характеристику CMD, а разбор команд UI-задачи (src/link_cmds.cpp)
 * передаёт её сюда. Библиотека канала формат пакета не разбирает — она только
 * возит строки, а договор с навигатором живёт здесь.
 *
 * Поток односторонний:
 *   UI-задача: link_cmds_poll() -> nav_apply_packet() -> guide
 *
 * Читает и пишет guide только UI-задача, поэтому мьютекс не нужен: кольцо
 * команд отдаёт копию строки под своим мьютексом, а здесь копия живёт в одном
 * потоке.
 */

#include "nav.h"

#include <string.h>

#include "blelink.h"
#include "nav_bg.h"
#include "nav_map.h"
#include "storage.h"

namespace {

NavGuidance guide = {};
uint32_t guideVersion = 0;

// Состояние канала в прошлом такте: nav_track() гасит подсказку на переходе
// «был → пропал», а не всё время, пока линка нет.
bool wasOn = false;
bool wasLinked = false;

// Код манёвра для журнала: та же строка, что в пакете.
const char* maneuverCode(NavManeuver m) {
  switch (m) {
    case NavManeuver::Right: return "R";
    case NavManeuver::Left: return "L";
    case NavManeuver::Straight: return "S";
    case NavManeuver::Uturn: return "U";
    case NavManeuver::Arrive: return "A";
    case NavManeuver::SlightRight: return "SR";
    case NavManeuver::SlightLeft: return "SL";
    case NavManeuver::KeepRight: return "KR";
    case NavManeuver::KeepLeft: return "KL";
    case NavManeuver::ExitRight: return "ER";
    case NavManeuver::ExitLeft: return "EL";
    case NavManeuver::Exit: return "EX";
    case NavManeuver::Merge: return "MG";
    case NavManeuver::Roundabout: return "RB";
  }
  return "?";
}

// Сравнение всех видимых полей: пакет с теми же числами не должен считаться
// обновлением.
bool sameGuidance(const NavGuidance& a, const NavGuidance& b) {
  return a.valid == b.valid && a.maneuver == b.maneuver && a.dist_m == b.dist_m &&
         a.speed_kmh == b.speed_kmh && a.progress == b.progress &&
         a.remain_m == b.remain_m;
}

// Подсказка погасла: конец маршрута, выключение канала или потеря линка.
// Возраст тут же перестаёт иметь значение — экран видит valid=false и не ждёт
// порога устаревания.
void clearGuidance(const char* why) {
  if (!guide.valid) return;
  storage_log("NAVX cleared (%s)", why);
  guide = {};
  guideVersion++;
}

}  // namespace

const char* nav_maneuver_code(NavManeuver maneuver) { return maneuverCode(maneuver); }

bool nav_parse_packet(const char* msg, NavGuidance& out) {
  const size_t plen = strlen(NAV_BODY_PREFIX);
  if (!msg || strncmp(msg, NAV_BODY_PREFIX, plen) != 0) return false;
  const char* p = msg + plen;

  // Манёвр — один символ (R, L, S, U, A) или два (SR, SL, KR, KL, ER, EL,
  // EX, MG, RB). Двухсимвольные коды нужны, чтобы не терять разницу между
  // поворотом и съездом/разворотом на круговом движении.
  NavManeuver m;
  size_t codeLen;
  switch (p[0]) {
    case 'R':
      if (p[1] == 'B') { m = NavManeuver::Roundabout; codeLen = 2; }
      else { m = NavManeuver::Right; codeLen = 1; }
      break;
    case 'L': m = NavManeuver::Left; codeLen = 1; break;
    case 'S':
      if (p[1] == 'R') { m = NavManeuver::SlightRight; codeLen = 2; }
      else if (p[1] == 'L') { m = NavManeuver::SlightLeft; codeLen = 2; }
      else { m = NavManeuver::Straight; codeLen = 1; }
      break;
    case 'U': m = NavManeuver::Uturn; codeLen = 1; break;
    case 'A': m = NavManeuver::Arrive; codeLen = 1; break;
    case 'K':
      if (p[1] == 'R') { m = NavManeuver::KeepRight; codeLen = 2; }
      else if (p[1] == 'L') { m = NavManeuver::KeepLeft; codeLen = 2; }
      else return false;
      break;
    case 'E':
      if (p[1] == 'R') { m = NavManeuver::ExitRight; codeLen = 2; }
      else if (p[1] == 'L') { m = NavManeuver::ExitLeft; codeLen = 2; }
      else if (p[1] == 'X') { m = NavManeuver::Exit; codeLen = 2; }
      else return false;
      break;
    case 'M':
      if (p[1] == 'G') { m = NavManeuver::Merge; codeLen = 2; }
      else return false;
      break;
    default:
      return false;
  }
  if (p[codeLen] != '|') return false;
  p += codeLen + 1;

  // Четыре числа через '|', последнее — до конца строки.
  uint32_t field[4] = {};
  for (int i = 0; i < 4; i++) {
    if (*p < '0' || *p > '9') return false;
    uint32_t n = 0;
    while (*p >= '0' && *p <= '9') {
      n = n * 10 + (uint32_t)(*p - '0');
      if (n > 999999u) return false;  // шесть цифр — уже не расстояние
      p++;
    }
    field[i] = n;
    if (i < 3) {
      if (*p != '|') return false;
      p++;
    } else {
      // Хвост должен быть пустым. Переводы строк и пробелы в конце — это шум
      // доставки, а не поле пакета, поэтому их срезаем; всё остальное — битый
      // пакет.
      while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
      if (*p != '\0') return false;
    }
  }

  out.valid = true;
  out.maneuver = m;
  out.dist_m = field[0];
  out.speed_kmh = (uint16_t)(field[1] > 999u ? 999u : field[1]);
  out.progress = (uint8_t)(field[2] > 100u ? 100u : field[2]);
  out.remain_m = field[3];
  return true;
}

bool nav_apply_packet(const char* msg, uint32_t now) {
  NavGuidance g = {};
  if (!nav_parse_packet(msg, g)) {
    // Префикс есть, а формат не сошёлся: подсказку не трогаем (прежний манёвр
    // лучше выдуманного), но отмечаем в журнале — иначе «экран не обновился»
    // не отличить от «пакет не дошёл». Саму строку не печатаем: тело пакета
    // на карту не попадает.
    storage_log("NAVX bad len=%u", (unsigned)strlen(msg));
    return false;
  }

  g.atMs = now;
  // Тот же пакет повторно — не «освежаем» возраст: иначе устаревшая подсказка
  // вечно выглядела бы живой, а на светофоре навигатор молчит при живом
  // маршруте.
  if (sameGuidance(guide, g)) {
    g.atMs = guide.atMs;
  } else {
    guideVersion++;
    // Разбор пакета — в /elm.log: по этой строке видно, что дошло с телефона и
    // как это понял прибор.
    storage_log("NAVX maneuver=%s dist_m=%lu speed=%u progress=%u remain_m=%lu",
                maneuverCode(g.maneuver), (unsigned long)g.dist_m, (unsigned)g.speed_kmh,
                (unsigned)g.progress, (unsigned long)g.remain_m);
  }
  guide = g;
  return true;
}

void nav_end(const char* why) { clearGuidance(why); }

void nav_track() {
  // Гасится только переход: подсказка живёт до тех пор, пока не пропал канал
  // или линк, а не пока их нет. Иначе пакет, принятый без телефона (консоль
  // `link cmd`, сценарий tools/sim_nav.py), гасился бы в том же такте
  // следом за разбором, и экран проверялся бы только с живым приложением.
  const bool on = blelink_is_enabled();
  BleLinkInfo info;
  const bool linked = on && blelink_get_info(info) && info.connected;
  if (wasOn && !on) {
    clearGuidance("link off");
    nav_bg_clear("link off");
    nav_map_clear("link off");
  } else if (wasLinked && !linked) {
    // Обрыв линка тоже гасит подсказку сразу: после переподключения состояние
    // навигации неизвестно, а приложение пришлёт новый пакет само.
    clearGuidance("link lost");
    nav_bg_clear("link lost");
    nav_map_clear("link lost");
  }
  wasOn = on;
  wasLinked = linked;
}

bool nav_get(NavGuidance& out) {
  const bool valid = guide.valid;
  if (valid) out = guide;
  return valid;
}

uint32_t nav_version() { return guideVersion; }
