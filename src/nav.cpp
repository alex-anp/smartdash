/*
 * Подсказка навигатора ScooterNav поверх уведомлений ANCS.
 *
 * Библиотека lib/ancs знает только про линк с телефоном и шторку: она не имеет
 * права знать, что приложение договорилось с конкретным навигатором о формате
 * тела уведомления. Поэтому разбор пакета `NV|` и хранение разобранной подсказки
 * живут здесь, а источником служит кольцо уведомлений ANCS.
 *
 * Поток односторонний и без своей очереди:
 *   ancsTask (core 0): applyNote() -> кольцо + notesVersion
 *   UI-задача (core 1): nav_track() -> nav_parse_packet() -> guide
 *
 * Читает и пишет guide только UI-задача, поэтому мьютекс не нужен: кольцо
 * отдаёт копию записи под своим мьютексом, а здесь копия живёт в одном потоке.
 */

#include "nav.h"

#include <string.h>

#include "ancs.h"
#include "storage.h"

namespace {

NavGuidance guide = {};
uint32_t guideVersion = 0;
// Версия кольца, на которой подсказка собрана. Разбор идёт только при её смене:
// notesVersion растёт на любое событие шторки (добавление, обновление текста,
// удаление, новый линк), а это и есть единственный повод пересмотреть подсказку.
uint32_t seenNotesVersion = 0xFFFFFFFF;
// Буфер записи под кольцо. Не на стеке: AncsNote весит ~480 байт (app+title+
// message), а nav_track() живёт в задаче loop() с её 8 КБ и вызывается каждый
// такт рядом с отрисовкой кадра. Копия одна и та же — читает и пишет её только
// UI-задача, как и всё состояние подсказки.
AncsNote noteBuf = {};
// Номер события (seq) самой свежей подсказки, показанной в этой сессии.
// Кандидат с меньшим seq не поднимается никогда.
//
// Зачем это нужно. Кольцо ANCS хранит только те записи шторки, что проходят
// фильтр приемника (во второй NV|-записи бывают следы прошлых маршрутов), а
// навигатор штатно использует один UID и обновляет запись на месте. Но если в
// шторке завелась вторая NV|-запись (перезапуск навигатора, второй экземпляр),
// то после Removed свежей find_note() вернёт более старую, и на экране молча
// появился бы манёвр, который навигатор уже отменил.
//
// Сравнение именно по seq, а не по atMs: seq — порядковый номер события
// Notification Source, он монотонно растёт и не зависит от переполнения
// millis(). Пара записей, заведённых в одну миллисекунду (пачка pre-existing
// приходит залпом), по времени неразличима, а по seq — всегда.
uint32_t shownSeq = 0;

// Кандидат уже отработал: он появился в шторке раньше той подсказки, которую
// экран показывал последней.
bool guidanceStale(uint32_t seq) {
  return shownSeq && seq < shownSeq;
}

// Буква манёвра для журнала: та же, что в пакете.
char maneuverChar(NavManeuver m) {
  switch (m) {
    case NavManeuver::Right: return 'R';
    case NavManeuver::Left: return 'L';
    case NavManeuver::Straight: return 'S';
    case NavManeuver::Uturn: return 'U';
    case NavManeuver::Arrive: return 'A';
  }
  return '?';
}

// Сравнение всех видимых полей, включая UID: пакет от того же уведомления с
// теми же числами не должен считаться обновлением.
bool sameGuidance(const NavGuidance& a, const NavGuidance& b) {
  return a.valid == b.valid && a.maneuver == b.maneuver && a.dist_m == b.dist_m &&
         a.speed_kmh == b.speed_kmh && a.progress == b.progress &&
         a.remain_m == b.remain_m && a.uid == b.uid;
}

// Подсказка погасла: навигатор убрал уведомление (Removed), кольцо очищено новым
// линком или режим ANCS выключен. Возраст тут же перестаёт иметь значение —
// экран видит valid=false и не ждёт NAV_STALE_MS. Порог shownSeq при этом не
// трогается: он помнит самый свежий показанный пакет и не даёт вернуть на экран
// более старую запись из шторки.
void clearGuidance(const char* why) {
  if (!guide.valid) return;
  storage_log("NAVX cleared uid=%lu (%s)", (unsigned long)guide.uid, why);
  guide = {};
  guideVersion++;
}

}  // namespace

bool nav_parse_packet(const char* msg, NavGuidance& out) {
  const size_t plen = strlen(NAV_BODY_PREFIX);
  if (!msg || memcmp(msg, NAV_BODY_PREFIX, plen) != 0) return false;
  const char* p = msg + plen;

  NavManeuver m;
  switch (*p) {
    case 'R': m = NavManeuver::Right; break;
    case 'L': m = NavManeuver::Left; break;
    case 'S': m = NavManeuver::Straight; break;
    case 'U': m = NavManeuver::Uturn; break;
    case 'A': m = NavManeuver::Arrive; break;
    default: return false;
  }
  if (p[1] != '|') return false;
  p += 2;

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
      // доставки (body уведомления — текст), а не поле пакета, поэтому их
      // срезаем; всё остальное — битый пакет.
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

void nav_track(uint32_t now) {
  // Режим выключен — линка нет, и подсказку показывать не от кого. Сброс нужен
  // именно здесь: кольцо при 'nav off' не очищается, а экран без него остался бы
  // с последним манёвром, будто связь жива (он посерел бы только через
  // NAV_STALE_MS, то есть через 45 с).
  if (!ancs_is_enabled()) {
    if (guide.valid) clearGuidance("mode off");
    seenNotesVersion = 0xFFFFFFFF;  // при следующем включении разобрать заново
    // Кольцо при выключении режима не очищается (линк закрывает teardownLink, а
    // его DISCONNECT при выключенном ANCS не разбирается). Порог показанного
    // сбрасываем вместе с ним: иначе та же запись при следующем 'nav on'
    // считалась бы устаревшей, и подсказка не вернулась бы, хотя навигатор её
    // не закрывал.
    shownSeq = 0;
    return;
  }

  const uint32_t v = ancs_notes_version();
  if (v == seenNotesVersion) return;
  seenNotesVersion = v;

  // Источник — кольцо уведомлений ANCS: самая свежая активная запись, тело
  // которой начинается с NAV_BODY_PREFIX. Библиотека кольца сама тело не
  // разбирает, ей передаётся только префикс, поэтому приложению не нужно
  // копировать весь список уведомлений в UI-задачу на каждое событие шторки.
  AncsNote& n = noteBuf;
  if (!ancs_find_note(NAV_BODY_PREFIX, n)) {
    // Активной подсказки нет: навигатор закрыл уведомление (Removed) или линк
    // переподключился и кольцо очищено (iOS пришлёт pre-existing заново).
    clearGuidance("gone");
    return;
  }

  // Найдена более старая запись, чем та, что показывалась последней. Значит,
  // свежая из кольца ушла (`Removed`), и показывать больше нечего: подсказку
  // гасим, а старую запись не поднимаем — навигатор её уже сменил.
  if (guidanceStale(n.seq)) {
    clearGuidance("gone");
    return;
  }

  // Разбор только по полным атрибутам: усечённое по MTU тело — это обрывок
  // пакета, и «NV|R|15» выглядело бы как корректное расстояние 15 м.
  if (!n.complete) return;

  NavGuidance g = {};
  if (!nav_parse_packet(n.message, g)) {
    // Префикс есть, а формат не сошёлся: подсказку не трогаем (прежний манёвр
    // лучше выдуманного), но отмечаем в журнале — иначе «экран не обновился» не
    // отличить от «пакет не дошёл». Само тело не печатаем: текст уведомления
    // на карту не попадает. Прежняя подсказка остаётся на экране — гасить её
    // до успешного разбора нельзя, иначе мигание шторки сбрасывало бы манёвр.
    storage_log("NAVX bad uid=%lu len=%u", (unsigned long)n.uid,
                (unsigned)strlen(n.message));
    return;
  }

  // Пакет разобран — только теперь можно менять подсказку. Штатно у навигатора
  // одно уведомление (один identifier в iOS), и его Removed сразу даёт «записи
  // нет». Но если в шторке осталась вторая NV|-запись, find_note() вернёт уже
  // её, и без сброса на экране молча появился бы старый манёвр вместо
  // погашенного нового.
  if (guide.valid && n.uid != guide.uid) clearGuidance("replaced");

  g.uid = n.uid;
  g.atMs = now;
  // Порог показанного поднимаем на каждый принятый пакет и не откатываем: он
  // помнит самый свежий пакет, который был на экране, и не даёт вернуть
  // запись, которую этот пакет уже сменил.
  if (n.seq > shownSeq) shownSeq = n.seq;
  // Тот же пакет повторно — не «освежаем» возраст: иначе устаревшая подсказка
  // вечно выглядела бы живой, а на светофоре навигатор молчит при живом маршруте.
  if (sameGuidance(guide, g)) {
    g.atMs = guide.atMs;
  } else {
    guideVersion++;
    // Разбор пакета — в /elm.log: по этой строке видно, что дошло с телефона и
    // как это понял прибор.
    storage_log("NAVX uid=%lu maneuver=%c dist_m=%lu speed=%u progress=%u remain_m=%lu",
                (unsigned long)g.uid, maneuverChar(g.maneuver),
                (unsigned long)g.dist_m, (unsigned)g.speed_kmh, (unsigned)g.progress,
                (unsigned long)g.remain_m);
  }
  guide = g;
}

bool nav_get(NavGuidance& out) {
  const bool valid = guide.valid;
  if (valid) out = guide;
  return valid;
}

uint32_t nav_version() { return guideVersion; }
