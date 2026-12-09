/*
 * Данные ELM327: разбор ответов OBD-II и профили опроса.
 *
 * Модуль ничего не знает про BLE: он получает строку ответа от транспорта
 * (elm_ble.cpp) и складывает разобранные значения в снимок DashData, который
 * забирает UI. Здесь же живёт автомат опроса — какой PID спросить следующим:
 *
 *   Dash — быстрые PID как можно чаще, температура, напряжение и расход
 *          топлива (реже) — в медленном слоте;
 *   Drag — только обороты и скорость, медленные PID не запрашиваются вовсе;
 *   Diag — обычный опрос Dash плюс редкий Mode 03, пока экран открыт.
 *
 * Адаптивная пауза после ответа тоже здесь: '>' в конце строки уже означает
 * готовность, поэтому в норме паузы нет. Она растёт только если клон ответил по
 * таймауту или без нужного PID, и медленно уменьшается после серии чистых
 * ответов.
 */
#include "elm_internal.h"

#include <ctype.h>
#include <string.h>

#include "storage.h"

namespace elm {

// Поля, которые видит автомат и транспорт: снимок для UI и режим multi-PID.
// Всё остальное состояние опроса ниже и наружу не выходит.
DashData dash;            // собирается только в elmTask
bool useMultiPid = true;  // 010C0D даёт обороты и скорость за один ответ
// Протокол, на котором идёт текущий опрос (индекс в protoCmds elm327.cpp):
// 0 = CAN 29/500, 1 = KWP fast, 2 = KWP slow, 3 = авто. Влияет на формат
// ответа Mode 03 (в CAN после 43 есть байт-счётчик кодов).
uint8_t activeProto = PROTO_CAN29;

namespace {

uint32_t lastDtcPoll = 0;     // когда последний раз спрашивали Mode 03
bool requestDtcSoon = false;  // первый DTC уходит сразу после включения диагностики

// '>' в конце ответа уже говорит, что ELM принял команду и готов к следующей.
// Стартуем без паузы; дешёвые клоны иногда выдают '>' раньше, чем сбрасывают
// приёмник команд, — тогда ответ приходит без 410C или по таймауту, и пауза
// автоматически удваивается. После длинной серии удачных ответов она снова
// уменьшается, чтобы не залипать на избыточной задержке после помехи.
constexpr uint32_t POLL_GAP_MS = 0;
constexpr uint32_t POLL_GAP_STEP_MS = 8;
constexpr uint32_t POLL_GAP_MAX_MS = 120;
constexpr uint8_t POLL_GOOD_TO_RELAX = 12;  // ~2 с удачных ответов перед уменьшением паузы
constexpr uint32_t SLOW_POLL_MS = 1000;     // медленный слот: 0105, ATRV, иногда 015E
// Длина круга медленного слота: 0105, ATRV, 0105, ATRV, 015E. Пять слотов по
// SLOW_POLL_MS — расход раз в 5 с, а 0105/ATRV чередуются с интервалами 2, 3,
// 2, 3 с (в среднем 2.5 с, без расхода при круге из четырёх — ровно 2 с). Расход
// нужен только накопителю поездки (экран TRIP), и он интегрируется по времени:
// чаще раза в 5 с его опрашивать незачем, а каждый лишний слот медленного
// канала отнимает время у температуры и напряжения.
constexpr uint8_t SLOW_CYCLE = 5;
// На экране диагностики медленных PID восемь (0105, ATRV, 0104, 010E, 010F,
// 0111, 0145, 015E), поэтому слот идёт чаще: иначе положение дросселя
// обновлялось бы раз в 8 с и выглядело замершим. При 400 мс каждый показатель
// обновляется раз в 3.2 с, а быстрые обороты/скорость всё равно получают
// больше половины тактов.
constexpr uint32_t DIAG_SLOW_POLL_MS = 400;
constexpr uint8_t MULTI_FAIL_LIMIT = 3;     // Столько ответов без 41 0C — и уходим на раздельные PID
constexpr uint32_t DTC_POLL_MS = 5000;      // DTC опрашиваем раз в 5 с, только на экране диагностики
constexpr uint32_t DTC_TIMEOUT_MS = 2000;   // ответ Mode 03 длиннее обычного PID
constexpr uint8_t MAX_DTC = 8;              // сколько кодов помещается в снимке

uint32_t lastPoll = 0;
uint32_t pollGap = POLL_GAP_MS;       // адаптивная пауза: растёт только после сбоев
uint8_t pollGoodStreak = 0;           // подряд удачных ответов перед уменьшением паузы
uint32_t lastSlowPoll = 0;            // когда последний раз отправляли медленный запрос
uint8_t slowStep = 0;                 // позиция в круге медленного слота (см. nextSlowCmd)
uint8_t diagSlowStep = 0;             // какой расширенный PID спросить на экране Diag

// Расход топлива (015E = л/ч). PID есть не у всех ЭБУ, а каждый неудачный
// запрос — это занятый медленный слот. Сначала пробуем 015E; после трёх
// ответов ЭБУ без этого PID один раз пробуем 0110 (MAF, из него считается
// л/ч); если и его нет — перестаём спрашивать до переподключения, чтобы не
// тратить слоты.
enum FuelPoll : uint8_t { FUEL_PID = 0, FUEL_MAF = 1, FUEL_OFF = 2 };
uint8_t fuelPoll = FUEL_PID;
uint8_t fuelFails = 0;

// Счётчики отката на раздельные PID и журнальные бюджеты внутренние: автомату
// они не нужны.
uint8_t multiFails = 0;               // ответы без 41 0C — сигнал к откату на раздельные запросы
uint8_t pollLogBudget = 0;  // первые несколько ответов опроса пишем в журнал
uint32_t statCount = 0;     // сэмплов с прошлого POLLSTAT
uint32_t statRttSum = 0;
uint32_t statRttMax = 0;
uint32_t statSampleSum = 0;
uint32_t statSampleMax = 0;
uint32_t statLastSampleAt = 0;
uint32_t statBad = 0;       // ответов без нужного PID / по таймауту

uint8_t cmdPidStep = 0;
bool fastPairHasRpm = false;  // раздельные 010C/010D: результат пары считаем один раз

// Разбор ответов идёт только в elmTask. Буфер переиспользуется: локальные
// String/vector в горячем цикле опроса (5–10 Гц) давали бы alloc/free на каждый
// ответ и со временем фрагментировали кучу.
String hexCompact;  // ответ без пробелов для поиска PID

// Поиск ASCII-подстроки без создания копии String: ответы разбираются в elmTask
// постоянно, а toUpperCase()/substring() в горячем пути давали alloc/free.
bool containsIgnoreCase(const String& haystack, const char* needle) {
  const size_t n = haystack.length();
  const size_t m = needle ? strlen(needle) : 0;
  if (m == 0) return true;
  if (m > n) return false;
  for (size_t i = 0; i + m <= n; ++i) {
    size_t j = 0;
    while (j < m) {
      char a = haystack[i + j];
      char b = needle[j];
      if (a >= 'a' && a <= 'z') a = (char)(a - 'a' + 'A');
      if (b >= 'a' && b <= 'z') b = (char)(b - 'a' + 'A');
      if (a != b) break;
      ++j;
    }
    if (j == m) return true;
  }
  return false;
}

}  // namespace

// --- Контракт с автоматом: публикация снимка и распознавание ответов ---

// Таймштамп ставим в BLE-задаче. Для ответа OBD берём середину интервала
// запрос→ответ: значение EFI относится к моменту обработки команды, а не к моменту,
// когда парсер дочитал последний байт. Для служебных снимков tx/rx остаются нулями.
void pushData(const DashData& d, bool fromCmd) {
  DashData snap = d;
  const uint32_t now = millis();
  if (fromCmd && cmdSentAt != 0) {
    snap.t_tx_ms = cmdSentAt;
    snap.t_rx_ms = now;
    // Безопасная середина даже при переполнении millis(): разница < 2^31.
    snap.t_ms = snap.t_tx_ms + (uint32_t)(now - snap.t_tx_ms) / 2;
  } else {
    snap.t_tx_ms = 0;
    snap.t_rx_ms = 0;
    snap.t_ms = now;
  }
  ui_set_data(snap);
}

bool respHasError(const String& s) {
  return containsIgnoreCase(s, "ERROR") || containsIgnoreCase(s, "STOPPED") ||
         containsIgnoreCase(s, "NO DATA");
}

// 0100 считается удачным только если пришел ответ сервиса 41 — иначе ELM
// не нашёл ECU на выбранном протоколе, и нужно попробовать следующий.
// Подстроку «41» в сыром ответе искать нельзя: на мёртвом протоколе в текст
// попадают CAN-адреса вида 1DA1A041 и другой hex-мусор. Разбираем ответ на
// токены (пробелы и переводы строк, `readCmdResult()` уже заменил CR на LF) и
// требуем, чтобы токен именно начинался с «41»; префикс multi-frame «N:» снимаем.
bool respHasPid(const String& s) {
  if (respHasError(s)) return false;
  const int n = s.length();
  int i = 0;
  while (i < n) {
    while (i < n && (s[i] == ' ' || s[i] == '\n' || s[i] == '\t' || s[i] == '\r')) ++i;
    int j = i;
    while (j < n && s[j] != ' ' && s[j] != '\n' && s[j] != '\t' && s[j] != '\r') ++j;
    if (j > i) {
      int tokenStart = i;
      for (int k = i; k < j; ++k) {
        if (s[k] == ':') tokenStart = k + 1;
      }
      if (j - tokenStart >= 2 && s[tokenStart] == '4' && s[tokenStart + 1] == '1') {
        return true;
      }
    }
    i = j + 1;
  }
  return false;
}

namespace {

// Пауза между запросами нужна только адаптерам, которые выдают '>' раньше, чем
// готовы принять следующую команду. Такой ответ приходит по таймауту или без
// нужного PID — тогда быстро уходим на большую задержку. Длинная серия чистых
// ответов, наоборот, позволяет снова её уменьшить.
void notePollResult(bool ok) {
  const uint32_t prev = pollGap;
  if (ok) {
    if (pollGap > 0 && ++pollGoodStreak >= POLL_GOOD_TO_RELAX) {
      pollGoodStreak = 0;
      pollGap /= 2;
    }
  } else {
    pollGoodStreak = 0;
    statBad++;
    pollGap = min(max(pollGap * 2, (uint32_t)POLL_GAP_STEP_MS), (uint32_t)POLL_GAP_MAX_MS);
  }
  if (pollGap != prev) storage_log("POLL gap=%u", pollGap);
}


int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// Байт из двух hex-символов по индексу. Работает и с String, и с обычным
// буфером разбора, не создавая временных строк.
int hexByteAt(const char* s, size_t len, int idx) {
  if (!s || idx < 0 || (size_t)idx + 1 >= len) return -1;
  const int hi = hexNibble(s[idx]);
  const int lo = hexNibble(s[idx + 1]);
  return (hi < 0 || lo < 0) ? -1 : ((hi << 4) | lo);
}

int hexByte(const String& s, int idx) {
  if (idx + 1 >= (int)s.length()) return -1;
  return hexByteAt(s.c_str(), s.length(), idx);
}

// В ответе OBD могут быть пробелы, CRLF, эхо команды и номера кадров CAN
// («0: 41 0C 1A F8», «1: ...»). Оставляем только hex-цифры ответа; префикс
// «N:» перед двоеточием отбрасываем целиком: его цифры не данные, а иначе на
// CAN в compact попало бы «0410C...» и разбор PID/счётчика DTC сдвинулся бы.
void compactHex(const String& resp, String& compact) {
  compact = "";
  compact.reserve(resp.length());
  const size_t n = resp.length();
  for (size_t i = 0; i < n; i++) {
    const char c = resp[i];
    const bool hex = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
                     (c >= 'A' && c <= 'F');
    if (!hex) continue;
    // Номер кадра — одна-две hex-цифры, сразу за ними ':'.
    size_t j = i;
    bool frameNo = false;
    while (j < n && j - i < 4) {
      const char d = resp[j];
      const bool dh = (d >= '0' && d <= '9') || (d >= 'a' && d <= 'f') ||
                      (d >= 'A' && d <= 'F');
      if (dh) {
        ++j;
        continue;
      }
      frameNo = (d == ':');
      break;
    }
    if (frameNo) {
      i = j;  // цикл сделает ++i и перейдёт к байтам после ':'
      continue;
    }
    compact += (char)toupper(c);
  }
}

bool findPid(const String& compact, uint8_t service, uint8_t pid, int* bytes, size_t& count) {
  count = 0;
  char pat[6];  // 4 hex-цифры + '\0'; 6 убирает предупреждение format-truncation
  snprintf(pat, sizeof(pat), "%02X%02X", service + 0x40, pid);
  int pos = compact.indexOf(pat);
  if (pos < 0) return false;
  pos += 4;
  while (pos + 1 < (int)compact.length() && count < 8) {
    int b = hexByte(compact, pos);
    if (b < 0) break;
    bytes[count++] = b;
    pos += 2;
  }
  return count != 0;
}

bool parsePid(const String& resp, uint8_t service, uint8_t pid, int* bytes, size_t& count) {
  compactHex(resp, hexCompact);
  return findPid(hexCompact, service, pid, bytes, count);
}

// Разбор ответа с двумя быстрыми PID. В пакетном ответе нет разделителей, поэтому
// идём последовательно: после заголовка 41 <PID> пропускаем известное число байт
// этого PID. Иначе байты оборотов, случайно равные 41 0D (~4187 об/мин),
// принимались бы за заголовок скорости.
struct FastPids {
  bool hasRpm = false;
  bool hasSpeed = false;
  int rpmRaw = 0;
  int speed = 0;
};

FastPids parseFastPids(const String& resp) {
  compactHex(resp, hexCompact);
  FastPids out;
  int pos = 0;
  while (pos + 3 < (int)hexCompact.length()) {
    const int h = hexCompact.indexOf("41", pos);
    if (h < 0) break;
    const int pid = hexByte(hexCompact, h + 2);
    int nbytes = 0;
    if (pid == 0x0C) nbytes = 2;
    else if (pid == 0x0D) nbytes = 1;
    if (nbytes == 0 || h + 4 + 2 * nbytes > (int)hexCompact.length()) {
      pos = h + 2;  // не наш PID (например, часть CAN-адреса) — ищем дальше
      continue;
    }
    const int b0 = hexByte(hexCompact, h + 4);
    if (pid == 0x0C) {
      const int b1 = hexByte(hexCompact, h + 6);
      if (b0 >= 0 && b1 >= 0) {
        out.rpmRaw = b0 * 256 + b1;
        out.hasRpm = true;
      }
    } else if (b0 >= 0) {
      out.speed = b0;
      out.hasSpeed = true;
    }
    pos = h + 4 + 2 * nbytes;
  }
  return out;
}

// ATRV возвращает что-то вроде "12.6V\r>". Берём первое десятичное число и
// отбрасываем неправдоподобные значения (глубокий разряд / всплески зарядки).
bool parseVoltage(const String& resp, float& volt) {
  // Разбираем исходную строку без копий и replace(): ATRV вызывается регулярно,
  // а каждый String в этом пути — это alloc/free в куче.
  char buf[24] = {0};
  int j = 0;
  for (size_t i = 0; i < resp.length() && j < 23; i++) {
    const char c = resp[i];
    if ((c >= '0' && c <= '9') || c == '.') buf[j++] = c;
    else if (c == 'V' || c == 'v' || c == ' ') continue;  // как старый replace("V"/" ")
    else if (j > 0 && buf[j - 1] != '.') break;
  }
  const float v = atof(buf);
  if (v <= 5.0f || v >= 20.0f) return false;
  volt = v;
  return true;
}

// Разбор ответа Mode 03. Формат зависит от протокола:
//   KWP/ISO 14230 (ATSP5/ATSP4) — после 43 сразу идут пары байт кодов,
//     байта-счётчика нет;
//   CAN/ISO 15765-4 (ATSP7/ATSP6) — после 43 идёт байт с числом кодов, затем пары.
// Якортимся на первый байт ответа, а не на indexOf("43"): 0x43 может быть
// младшим байтом кода (P0143 = 01 43). Паддинг 00 00 / FF FF / 55 55 / AA AA
// пропускаем.
// Многофреймовый CAN-ответ приходит как «0: 43 02 01 33», «1: ...» — номера
// кадров снимаем, байты продолжения дописываем к тому же ответу. Разбор идёт
// потоком hex-цифр прямо из исходной строки: ни String, ни второго буфера на
// 512 байт (стек elmTask всего 6 КБ).
ElmDtcState parseDtcReply(const String& resp, ElmDtcInfo& out) {
  out = ElmDtcInfo();
  out.updatedAtMs = millis();

  if (containsIgnoreCase(resp, "NO DATA")) {
    out.state = ElmDtcState::NoData;
    return out.state;
  }
  if (resp.indexOf('?') >= 0 || containsIgnoreCase(resp, "BUFFER FULL") ||
      containsIgnoreCase(resp, "UNABLE TO CONNECT") || respHasError(resp)) {
    out.state = ElmDtcState::Error;
    return out.state;
  }

  const char* text = resp.c_str();
  const size_t n = resp.length();
  uint8_t bytes[RX_RING_SIZE / 2 + 1];
  size_t nbytes = 0;
  bool sawReply = false;
  bool first = true;  // ещё не нашли строку с ответом 43
  size_t start = 0;
  while (start <= n) {
    size_t end = start;
    while (end < n && text[end] != '\n' && text[end] != '\r' && text[end] != '>') ++end;
    size_t lineStart = start;
    size_t lineEnd = end;
    start = end + 1;

    while (lineStart < lineEnd && isspace((unsigned char)text[lineStart])) ++lineStart;
    while (lineEnd > lineStart && isspace((unsigned char)text[lineEnd - 1])) --lineEnd;
    if (lineEnd - lineStart == 2 && text[lineStart] == '0' && text[lineStart + 1] == '3')
      continue;  // эхо команды при включённом ATE

    // Номер кадра CAN («0:», «12:») — часть оформления, а не данные.
    size_t colon = lineStart;
    while (colon < lineEnd && text[colon] != ':') ++colon;
    if (colon > lineStart && colon - lineStart < 4) {
      lineStart = colon + 1;
      while (lineStart < lineEnd && isspace((unsigned char)text[lineStart])) ++lineStart;
    }

    bool hexOnly = lineEnd - lineStart >= 2;
    for (size_t i = lineStart; i < lineEnd && hexOnly; ++i) {
      const char c = text[i];
      hexOnly = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') ||
                (c >= 'a' && c <= 'f') || c == ' ';
    }
    if (!hexOnly) continue;

    // Байты строки: hex-цифры парами, пробелы между ними — не данные.
    const size_t lineBytes = nbytes;
    int hi = -1;
    for (size_t i = lineStart; i < lineEnd; ++i) {
      const int nib = hexNibble(text[i]);
      if (nib < 0) continue;
      if (hi < 0) {
        hi = nib;
      } else {
        if (nbytes < sizeof(bytes)) bytes[nbytes++] = (uint8_t)((hi << 4) | nib);
        hi = -1;
      }
    }
    const size_t got = nbytes - lineBytes;
    if (got == 0) continue;

    if (first) {
      // Эхо, склеенное с ответом при ATL0: «0343 01 33 ...» — первые два
      // символа «03» это команда, дальше уже ответ.
      if (bytes[lineBytes] == 0x03 && got >= 2 && bytes[lineBytes + 1] == 0x43) {
        memmove(&bytes[lineBytes], &bytes[lineBytes + 1], got - 1);
        nbytes--;
      }
      // 7F 03 11 / 7F 03 12 — отрицательный ответ ЭБУ на Mode 03.
      if (got >= 2 && bytes[lineBytes] == 0x7F && bytes[lineBytes + 1] == 0x03) {
        out.state = ElmDtcState::Error;
        return out.state;
      }
      if (bytes[lineBytes] != 0x43) {
        // Это не ответ Mode 03 (например, мусор от клона) — ищем дальше,
        // откатив уже прочитанные байты этой строки.
        nbytes = lineBytes;
        continue;
      }
      first = false;
      sawReply = true;
    }
  }

  if (!sawReply) {
    out.state = ElmDtcState::Error;  // таймаут или мусор
    return out.state;
  }

  // После 43: у CAN байт-счётчик, у KWP сразу пары. Для ATSP0 протокол
  // неизвестен, но формат выдаёт длина: у CAN остаток нечётный (1 + 2·N),
  // у KWP чётный (2·N).
  size_t pos = 1;  // пропускаем 43
  size_t want = MAX_DTC;
  const size_t rest = nbytes - 1;
  const bool canLike = isCanProto(activeProto) ||
                       (activeProto == PROTO_AUTO && rest >= 3 && (rest % 2) == 1);
  if (canLike && rest >= 1) {
    // Счётчик принимаем, только если он согласуется с длиной (паддинг 00 00
    // допускает лишние байты). Иначе клон отдал KWP-формат без счётчика, и
    // первый «счётчик» на самом деле старший байт кода P0133 — читаем пары.
    const uint8_t declared = bytes[1];
    if (1 + (size_t)declared * 2 <= rest) {
      pos = 2;
      if (declared <= MAX_DTC) want = declared;
    }
  }
  for (; pos + 1 < nbytes && out.count < want; pos += 2) {
    const uint16_t code = (uint16_t)((bytes[pos] << 8) | bytes[pos + 1]);
    // Паддинг: нули, 0xFFFF и битовые маски CAN (0x5555/0xAAAA).
    if (code == 0x0000 || code == 0xFFFF || code == 0x5555 || code == 0xAAAA) continue;
    out.codes[out.count++] = code;
  }

  out.state = ElmDtcState::Ok;  // ответ 43 есть, кодов может не быть
  return out.state;
}

// Профили опроса зависят от рабочего экрана:
//   Dash — быстрые PID (обороты и скорость) как можно чаще; температура,
//          напряжение и расход топлива (раз в 5 с) — в медленном слоте
//          SLOW_POLL_MS.
//   Drag — только обороты и скорость, медленные PID не запрашиваются вовсе;
//   Diag — обычный опрос Dash плюс редкий Mode 03, только пока экран открыт.
// Разбор быстрых ответов общий для всех профилей: так откат 010C0D ->
// 010C/010D (этот адаптер отвечает 7F 01 12) работает и во время замера.

// Разобрать ответ на быстрый запрос. Возвращает true, когда сэмпл пора отдать
// в UI: при 010C0D сразу, при раздельных PID — после ответа 010D (в нём оба
// значения уже свежие).
bool handleFastReply(const String& resp, bool fresh) {
  if (useMultiPid) {
    const FastPids p = parseFastPids(resp);
    // Публикуем сэмпл только когда пришли оба PID. Иначе в Drag попадёт
    // прошлый dash с новым t_ms, что испортит интерполяцию старта/финиша.
    const bool valid = p.hasRpm && p.hasSpeed;
    notePollResult(fresh && valid);
    // Откат на раздельные PID — только когда пауза уже максимальна: иначе
    // missing 410C может быть просто признаком слишком короткой паузы.
    // Условия достаточно, если адаптер вообще что-то ответил: клоны, которые
    // отдают «7F 01 12» или «SEARCHING…BUS INIT…?» без приглашения '>', иначе
    // никогда не набрали бы MULTI_FAIL_LIMIT и в гонке остался бы неверный запрос.
    const bool answered = resp.length() > 0;
    if (answered && !p.hasRpm && pollGap >= POLL_GAP_MAX_MS) {
      if (++multiFails >= MULTI_FAIL_LIMIT) {
        useMultiPid = false;
        cmdPidStep = 0;
        // Сразу после отката приоритет у быстрых PID: медленные отложим.
        lastSlowPoll = millis();
        slowStep = 0;   // круг медленного слота — с температуры
        storage_save_no_multi_elm(pendingAddr);
        storage_save_no_multi_proto(activeProto);
        storage_log("POLL multi-PID unsupported -> legacy 010C/010D/0105/ATRV proto=%d",
                    (int)activeProto);
      }
    } else if (p.hasRpm) {
      multiFails = 0;
    }
    if (p.hasRpm) dash.rpm = p.rpmRaw / 4;
    if (p.hasSpeed) dash.speed_kmh = p.speed;
    return valid;
  }

  int bytes[8];
  size_t nbytes = 0;
  if (cmdPending == "010C") {
    fastPairHasRpm = parsePid(resp, 0x01, 0x0C, bytes, nbytes) && nbytes >= 2;
    if (fastPairHasRpm) dash.rpm = (bytes[0] * 256 + bytes[1]) / 4;
    return false;  // ждём скорость; пара считается после ответа 010D
  }
  if (cmdPending == "010D") {
    bool hasSpeed = false;
    if (parsePid(resp, 0x01, 0x0D, bytes, nbytes) && nbytes >= 1) {
      dash.speed_kmh = bytes[0];
      hasSpeed = true;
    }
    // Пару считаем сэмплом только когда пришли оба PID. Иначе в Drag ушёл бы
    // свежий t_ms со старыми оборотами (или наоборот) и интерполяция
    // старта/финиша испортилась бы — как и в multi-PID ветке выше.
    const bool valid = fastPairHasRpm && hasSpeed;
    notePollResult(fresh && valid);
    fastPairHasRpm = false;
    return valid;
  }
  return false;  // useMultiPid мог переключиться посреди запроса
}

// Следующий быстрый запрос: одна команда на оба PID или две раздельные.
const char* nextFastCmd() {
  if (useMultiPid) return "010C0D";
  const char* cmd = (cmdPidStep % 2 == 0) ? "010C" : "010D";
  cmdPidStep++;
  return cmd;
}

// Медленный слот дашборда: 0105, ATRV, 0105, ATRV и пятая позиция под расход.
// Чередование температуры и напряжения остаётся строгим (интервалы 2, 3, 2, 3 с,
// в среднем 2.5 с), а расход приходит раз в 5 с — чаще накопителю поездки не
// нужно, он интегрирует по времени.
//
// Пятая позиция выбирается автоматом: измеренный 015E, запасной 0110 (MAF), а
// если ЭБУ не отдаёт ни того, ни другого — 0104 (нагрузка) для модели расхода.
// Так круг всегда из пяти слотов: укоротить его значило бы оставить модель без
// свежей нагрузки на том самом ЭБУ, ради которого она и написана.
//
// Простое «раз в 4 с забрать слот» проверено и отброшено: расход
// попадал то на место температуры, то на место напряжения, и они приходили то
// через 2, то через 4 с — показания на Dash выглядели подтормаживающими
// неравномерно.
const char* nextSlowCmd() {
  const uint8_t slot = slowStep++ % SLOW_CYCLE;
  if (slot == SLOW_CYCLE - 1) {
    if (fuelPoll == FUEL_MAF) return "0110";
    if (fuelPoll == FUEL_OFF) return "0104";
    return "015E";
  }
  return (slot % 2) ? "ATRV" : "0105";
}

// Итог запроса расхода. 015E есть не у всех ЭБУ; после трёх ответов ЭБУ без
// этого PID переходим на 0110 (MAF), а если и он молчит — выключаем расход
// совсем, чтобы не занимать медленный слот впустую. Флаг сбрасывается при
// переподключении.
//
// answered разделяет «ЭБУ ответил NO DATA» и «адаптер не ответил вовсе»:
// таймаут — это проблемы линка, а не отсутствие PID, и засчитывать его в
// отключение расхода нельзя (иначе серия таймаутов на плохом контакте
// выключила бы расход до переподключения).
void noteFuelPoll(bool parsedOk, bool answered) {
  if (fuelPoll == FUEL_OFF) return;
  if (parsedOk) {
    fuelFails = 0;
    return;
  }
  if (!answered) return;
  if (++fuelFails < 3) return;
  fuelFails = 0;
  if (fuelPoll == FUEL_PID) {
    fuelPoll = FUEL_MAF;
    storage_log("FUEL 015E unsupported, try 0110 (MAF)");
  } else {
    fuelPoll = FUEL_OFF;
    dash.hasFuel = false;
    // Слот расхода не пропадает: его занимает 0104 (нагрузка). По ней, по
    // оборотам и скорости накопитель поездки считает расход моделью
    // (src/fuel_model.cpp) — на ЭБУ без 015E/0110 это единственный источник.
    storage_log("FUEL no fuel PID, model on 0104/speed");
    // Запоминаем вывод, чтобы следующее подключение к этому же адаптеру на этом
    // же протоколе не тратило ~30 с на повторные пробы 015E/0110. Запись
    // привязана к протоколу: на другом ЭБУ может отвечать и 015E.
    storage_save_fuel_no_pid_elm(pendingAddr);
    storage_save_fuel_no_pid_proto(activeProto);
  }
}

// Медленные PID экрана Diag идут по кругу. За полный оборот обновляются оба
// значения дашборда (0105, ATRV) и шесть расширенных: расчётная нагрузка на
// двигатель (0104), угол опережения (010E), температура на входе (010F),
// положение дросселя (0111), относительное положение дросселя (0145) и расход
// топлива (015E, L/h; на ЭБУ без него — 0110 MAF, из него считается L/h).
// Значения берутся из ELMduino: A·100/255, A/2−64, A−40, A·100/255, A·100/255
// и (A·256+B)/20.
const char* nextDiagSlowCmd() {
  static const char* const cmds[] = {"0105", "ATRV", "0104", "010E",
                                     "010F", "0111", "0145"};
  constexpr uint8_t n = sizeof(cmds) / sizeof(cmds[0]);
  // Восьмой слот нужен только под измеряемый расход. Когда 015E/0110 нет,
  // отдельная позиция не нужна: вход модели — 0104 — уже стоит третьим в круге,
  // и повторять его восьмым значило бы тратить такт впустую.
  const uint8_t step = diagSlowStep++ % (fuelPoll == FUEL_OFF ? n : n + 1);
  lastSlowPoll = millis();
  if (step < n) return cmds[step];
  return fuelPoll == FUEL_MAF ? "0110" : "015E";
}

void handlePoll() {
  if (!connected || initState != INIT_DONE) return;
  // Раздельные быстрые PID. Медленные (0105/ATRV/015E) выбирает nextSlowCmd():
  // держать их в одном массиве с быстрыми больше не нужно.
  static const char* const legacyCmds[] = {"010C", "010D"};
  uint32_t now = millis();

  if (cmdState == CMD_WAIT) {
    if (!readCmdResult(cmdResp)) return;
    const bool fresh = cmdResp.indexOf('>') >= 0;
    if (pollLogBudget > 0) {
      storage_log("POLL %s -> %s", cmdPending.c_str(), cmdResp.c_str());
      pollLogBudget--;
    }
    dash.connected = true;

    // DTC — не сэмпл для дашборда: не зовём pushData() и не крутим pollGap,
    // иначе NO DATA разогнал бы адаптивную паузу и испортил бы замер.
    if (cmdPending == "03") {
      ElmDtcInfo snap;
      const ElmDtcState st = parseDtcReply(cmdResp, snap);
      snap.state = st;
      snap.updatedAtMs = now;
      setDtc(snap);
      storage_log("DTC state=%d n=%u", (int)st, (unsigned)snap.count);
      lastPoll = now;
      return;
    }

    const bool fast = cmdPending == "010C0D" || cmdPending == "010C" || cmdPending == "010D";
    bool push = false;
    if (fast) {
      push = handleFastReply(cmdResp, fresh);
    } else {
      // Медленные PID: 0105/ATRV на всех экранах, 010E/010F/0111 — только на Diag.
      int bytes[8];
      size_t nbytes = 0;
      if (cmdPending == "0105") {
        if (parsePid(cmdResp, 0x01, 0x05, bytes, nbytes) && nbytes >= 1)
          dash.coolant_c = bytes[0] - 40;
      } else if (cmdPending == "ATRV") {
        float v;
        if (parseVoltage(cmdResp, v)) dash.volt = v;
      } else if (cmdPending == "0104") {
        // Расчётная нагрузка на двигатель: A · 100 / 255.
        if (parsePid(cmdResp, 0x01, 0x04, bytes, nbytes) && nbytes >= 1) {
          dash.engine_load = bytes[0] * 100.0f / 255.0f;
          dash.hasLoad = true;
          dash.load_ms = millis();
        }
      } else if (cmdPending == "010E") {
        // Угол опережения: (A / 2) − 64. Флаг взводим только по реальному
        // ответу: неподдерживаемый PID оставляет прочерк на экране Diag.
        if (parsePid(cmdResp, 0x01, 0x0E, bytes, nbytes) && nbytes >= 1) {
          dash.timing_adv = bytes[0] / 2.0f - 64.0f;
          dash.hasTiming = true;
        }
      } else if (cmdPending == "010F") {
        // Температура на входе: A − 40.
        if (parsePid(cmdResp, 0x01, 0x0F, bytes, nbytes) && nbytes >= 1) {
          dash.intake_c = bytes[0] - 40;
          dash.hasIntake = true;
        }
      } else if (cmdPending == "0111") {
        // Положение дросселя: A · 100 / 255.
        if (parsePid(cmdResp, 0x01, 0x11, bytes, nbytes) && nbytes >= 1) {
          dash.throttle = bytes[0] * 100.0f / 255.0f;
          dash.hasThrottle = true;
        }
      } else if (cmdPending == "0145") {
        // Относительное положение дросселя: A · 100 / 255 (ELMduino,
        // relativeThrottle). Отдельный PID от 0111: у Honda это разные каналы,
        // и нуль относительного не совпадает с нулём абсолютного.
        if (parsePid(cmdResp, 0x01, 0x45, bytes, nbytes) && nbytes >= 1) {
          dash.throttle_rel = bytes[0] * 100.0f / 255.0f;
          dash.hasThrottleRel = true;
        }
      } else if (cmdPending == "015E") {
        // Расход топлива: (A·256 + B) / 20 л/ч. ЭБУ без этого PID отвечает
        // NO DATA — тогда экран TRIP честно покажет прочерк по расходу.
        const bool fuelOk = parsePid(cmdResp, 0x01, 0x5E, bytes, nbytes) && nbytes >= 2;
        if (fuelOk) {
          dash.fuel_lph = (bytes[0] * 256.0f + bytes[1]) / 20.0f;
          dash.hasFuel = true;
          // Момент настоящего ответа: накопитель поездки отличает по нему
          // свежий расход от повторяемого в каждом быстром снимке.
          dash.fuel_ms = millis();
        }
        noteFuelPoll(fuelOk, fresh);
      } else if (cmdPending == "0110") {
        // MAF (г/с) — запасной путь к расходу: ДВС с воздушным расходомером
        // часто не отдаёт 015E. Бензин 14.7:1, плотность 745 г/л:
        // г/с / 14.7 = г/с топлива, / 745 = л/с, × 3600 = л/ч.
        // Итого л/ч = MAF · 3600 / (14.7 · 745) = MAF · 0.329.
        const bool mafOk = parsePid(cmdResp, 0x01, 0x10, bytes, nbytes) && nbytes >= 2;
        if (mafOk) {
          const float maf = bytes[0] * 256.0f + bytes[1];
          dash.fuel_lph = maf * 3600.0f / (14.7f * 745.0f);
          dash.hasFuel = true;
          dash.fuel_ms = millis();
        }
        noteFuelPoll(mafOk, fresh);
      }
      // Для медленных запросов проверяем только таймаут: NO DATA у 0105 нормальна.
      notePollResult(fresh);
      push = true;
    }
    // При таймауте '>' нет — это не свежий ответ, середину интервала не используем.
    if (push) pushData(dash, fresh);
    // Реальный отклик оборотов/скорости: время запрос->ответ и интервал между
    // сэмплами. PERF меряет только CPU, а здесь видно задержку самого OBD.
    if (push && fresh && fast && cmdSentAt != 0) {
      const uint32_t rtt = now - cmdSentAt;
      statCount++;
      statRttSum += rtt;
      if (rtt > statRttMax) statRttMax = rtt;
      if (statLastSampleAt != 0) {
        const uint32_t dt = now - statLastSampleAt;
        statSampleSum += dt;
        if (dt > statSampleMax) statSampleMax = dt;
      }
      statLastSampleAt = now;
    }
    lastPoll = now;
    return;
  }

  if (now - lastPoll < pollGap) return;
  const char* cmd;
  uint32_t tmo = 900;  // локальный: elm::cmdTimeout — таймаут уже отправленной команды
  // DTC занимает уже существующий медленный слот: число команд в секунду не
  // растёт, температура/напряжение получают одно обновление позже.
  const uint32_t slowPeriod = diagMode ? DIAG_SLOW_POLL_MS : SLOW_POLL_MS;
  const bool slowDue = !raceMode && (now - lastSlowPoll >= slowPeriod);
  if (diagMode && slowDue && (requestDtcSoon || now - lastDtcPoll >= DTC_POLL_MS)) {
    cmd = "03";
    tmo = DTC_TIMEOUT_MS;
    lastDtcPoll = now;
    lastSlowPoll = now;
    requestDtcSoon = false;
  } else if (raceMode) {
    // Экран замера: только обороты и скорость.
    cmd = nextFastCmd();
  } else if (diagMode) {
    // Экран диагностики: расширенный набор медленных PID по кругу, быстрые —
    // между ними. 0110 (MAF) здесь не нужен, но профиль тот же, что у Dash,
    // поэтому дашборд получает те же значения и не «замирает» на этом экране.
    if (slowDue) {
      cmd = nextDiagSlowCmd();
    } else {
      cmd = nextFastCmd();
    }
  } else if (useMultiPid) {
    // Медленные параметры не вытесняют быстрые: между ними хотя бы секунда.
    // Температура, напряжение и (реже) расход чередуются в медленном слоте,
    // все остальные такты уходят на 010C0D.
    if (now - lastSlowPoll >= SLOW_POLL_MS) {
      cmd = nextSlowCmd();
      lastSlowPoll = now;
    } else {
      cmd = "010C0D";
    }
  } else {
    // Адаптер без multi-PID: обороты/скорость каждый цикл, температура,
    // напряжение и (реже) расход — в медленном слоте, как в multi-PID-профиле.
    if (now - lastSlowPoll >= SLOW_POLL_MS) {
      cmd = nextSlowCmd();  // 0105 / ATRV / 015E (или 0110)
      lastSlowPoll = now;
    } else {
      cmd = legacyCmds[cmdPidStep % 2];  // 010C / 010D по очереди
      cmdPidStep++;
    }
  }
  if (!sendCmdAsync(cmd, tmo)) lastPoll = now;  // чтобы не было частого повтора
}

}  // namespace

// --- Хуки автомата в состояние опроса ---

// Старт AT-инициализации: новый адаптер, опрос начинается с чистого листа.
void obdOnInitStart(const String& addr) {
  pollLogBudget = 0;
  pollGap = POLL_GAP_MS;
  pollGoodStreak = 0;
  lastSlowPoll = millis();
  slowStep = 0;   // первый медленный запрос после линка — температура
  clearDtc();
  lastDtcPoll = millis();
  requestDtcSoon = diagMode;  // если диагностика уже открыта — опросим сразу
  // Новый адаптер — заново проверяем расход: у другой машины 015E/0110 может
  // поддерживаться, а флаг «нет данных» с прошлого линка к ней не относится.
  // Круг медленного слота начинается с температуры: на старте важнее показать
  // ОЖ, чем литры.
  fuelPoll = FUEL_PID;
  fuelFails = 0;
  // Протокол ещё не выбран (handleInit дойдёт до 0100 позже), поэтому здесь
  // только сбрасываем профиль. Запись из NVS применяется в obdOnInitDone(),
  // когда activeProto уже известен: вывод об отсутствии 010C0D действителен
  // только для того протокола, на котором его сделали.
  useMultiPid = true;
  multiFails = 0;
}

// Инициализация подтверждена ответом 0100: первые ответы пишем в журнал, а
// первый быстрый запрос уходит сразу, медленные подождут SLOW_POLL_MS.
void obdOnInitDone() {
  pollLogBudget = 8;
  lastSlowPoll = millis();
  pollGap = POLL_GAP_MS;
  pollGoodStreak = 0;
  // Запись «этот адаптер не умеет 010C0D» действительна только для протокола,
  // на котором её сделали. На CAN и KWP форматы ответов разные, поэтому
  // переносить вывод с одного на другой нельзя — лишний раз зондируем.
  const int noMultiProto = storage_get_no_multi_proto();
  useMultiPid = !(storage_get_no_multi_elm().equalsIgnoreCase(pendingAddr) &&
                  noMultiProto == (int)activeProto);
  multiFails = 0;

  // Расход: если на этом же адаптере и протоколе уже подтверждено, что ни 015E,
  // ни 0110 не отвечают, не тратим ~30 с на повторный перебор — сразу отдаём
  // пятый медленный слот нагрузке 0104. Перебор заново пройдёт только при смене
  // адаптера или протокола: на другой машине PID может поддерживаться.
  // Проверка proto >= 0: при отсутствии записи getter возвращает -1, а activeProto
  // это uint8_t — сравнение с -1 не должно зависеть от неявного преобразования.
  const int fuelNoPidProto = storage_get_fuel_no_pid_proto();
  if (fuelNoPidProto >= 0 &&
      storage_get_fuel_no_pid_elm().equalsIgnoreCase(pendingAddr) &&
      fuelNoPidProto == (int)activeProto) {
    fuelPoll = FUEL_OFF;
    fuelFails = 0;
    // Прошлый линк мог отдавать 015E: без сброса экран показал бы его последнее
    // значение как живое. Накопитель отличил бы старое по fuel_ms, но на TRIP
    // это выглядело бы как расход от прежнего мотоцикла.
    dash.hasFuel = false;
  }
}

// Начало новой попытки подключения: поток опроса прошлого линка уже неактуален.
void obdOnConnectStart() { fastPairHasRpm = false; }

// Включение/выключение профиля диагностики. При уходе с экрана старые коды не
// показываем; при входе первый DTC уходит на ближайшем такте.
void obdOnDiagChanged(bool diag) {
  requestDtcSoon = diag;
  diagSlowStep = 0;
  if (diag) {
    lastSlowPoll = 0;
  } else {
    clearDtc();
    lastDtcPoll = 0;
  }
}

// Команда `fuel reset` из USB Serial. NVS уже очищен вызывающей стороной (это
// делает storage.cpp); здесь только возвращаем автомат к началу перебора, чтобы
// сброс действовал сразу, а не после переподключения адаптера.
void obdOnFuelPollReset() {
  fuelPoll = FUEL_PID;
  fuelFails = 0;
  dash.hasFuel = false;  // прошлое измерение уже не про этот перебор
  storage_log("FUEL poll reset, retry 015E/0110");
}

// Смена профиля опроса. Вызывается только когда адаптер свободен: недособранный
// ответ прошлой команды уже выброшен (bleResetCommand), счётчики обнулены.
void obdOnProfileChanged() {
  cmdPidStep = 0;
  fastPairHasRpm = false;
  lastPoll = 0;
}

// Новый линк или отключение пользователем: снимок дашборда сбрасывается, чтобы
// на экране не остались значения прошлого подключения. Незавершённая пара
// 010C/010D тоже забывается: её второй половины уже не будет.
void obdOnLinkReset(bool diag) {
  dash = {};
  dash.connected = false;
  fastPairHasRpm = false;
  clearDtc();
  requestDtcSoon = diag;
  pushData(dash);
}

// Обрыв связи: значения прошлого соединения больше не действительны.
void obdOnLinkLost() {
  dash.connected = false;
  pushData(dash);
}

// Такт опроса: одна команда в пути, разбор ответа или выбор следующей.
void obdPoll() { handlePoll(); }

// Раз в 5 с — реальная задержка адаптера: время запрос→ответ и
// интервал между сэмплами. PERF меряет CPU задачи, а здесь видно сам OBD.
void obdPollStatReport() {
  if (statCount) {
    storage_log("POLLSTAT n=%u rtt=%u/%u sample=%u/%u bad=%u gap=%u multi=%d",
                statCount, statRttSum / statCount, statRttMax,
                statSampleSum / statCount, statSampleMax, statBad,
                pollGap, useMultiPid ? 1 : 0);
  }
  statCount = statRttSum = statRttMax = 0;
  statSampleSum = statSampleMax = statBad = 0;
  statLastSampleAt = 0;
}

}  // namespace elm
