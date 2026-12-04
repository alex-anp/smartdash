/*
 * Хранилище: NVS (адрес ELM, счётчик загрузок) и LittleFS (журнал подключений).
 *
 * Журнал пишется в файл на флэше, поэтому переживает поездку, выключение
 * питания и перезагрузку. При достижении 1 МБ текущий файл становится
 * предыдущим, и начинается новый — суммарно до ~2 МБ истории.
 * Доступ из BLE-задачи и Serial/HTTP защищён мьютексом.
 */
#include "storage.h"
#include "ancs.h"
#include "screenshot.h"
#include "sim.h"
#include "ui.h"

#include <LittleFS.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <algorithm>
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <vector>

static Preferences prefs;
static SemaphoreHandle_t logMutex = nullptr;
static bool fsReady = false;
// Файл журнала держим открытым: open/close на каждую строку стоит десятки мс
// и превращался в заметный простой основного цикла (см. PERF period).
static File logFile;
static bool logFileOpen = false;
// Во время выгрузки лога запрещаем ротацию: иначе границы prev/cur в storage_read_log()
// могут внезапно поменяться, и чанки придут уже от других файлов.
static volatile bool holdLogRotation = false;

// Журнал навигации (ANCS) — независимые мьютекс и дескриптор. Файл меньше
// (512 КБ на файл: раздел один на оба журнала и каталог заездов), но держится
// открытым между строками по той же причине: частые уведомления в поездке.
static SemaphoreHandle_t navLogMutex = nullptr;
static File navLogFile;
static bool navLogFileOpen = false;
static volatile bool holdNavRotation = false;

static const char* NS = "smartdash";
static const char* KEY_LAST_ELM = "last_elm";
static const char* KEY_LAST_ELM_TYPE = "last_elm_type";
static const char* KEY_LAST_ELM_NAME = "last_elm_name";
// Зеркало last_elm* для ANCS: адрес, тип адреса и имя iPhone. Ключи ровно по
// 15 символов — длиннее NVS не позволяет.
static const char* KEY_LAST_PHONE = "last_phone";
static const char* KEY_LAST_PHONE_TYPE = "last_phone_type";
static const char* KEY_LAST_PHONE_NAME = "last_phone_name";
static const char* KEY_ELM_NO_MULTI = "elm_no_multi";  // MAC адаптера без поддержки 010C0D
static const char* KEY_DRAG_LAST = "drag_last";
static const char* KEY_DRAG_BEST_OLD = "drag_best";  // совместимость со старой прошивкой
static const char* KEY_LOG_BOOT = "log_boot";

static const char* LOG_PATH = "/elm.log";
static const char* LOG_PREV_PATH = "/elm.prev.log";

static const char* NAV_LOG_PATH = "/nav.log";
static const char* NAV_LOG_PREV_PATH = "/nav.prev.log";

static const uint32_t LOG_ROTATE_BYTES = 1024 * 1024;  // 1 МБ на файл
// Ротация nav-журнала реже, чем у elm: 512 КБ на файл. Раздел LittleFS один на
// всё (3.4 МБ): два журнала по 1 МБ + prev-файлы + каталог заездов не помещаются.
static const uint32_t NAV_LOG_ROTATE_BYTES = 512 * 1024;
static const size_t SERIAL_TAIL_BYTES = 16 * 1024;
static uint32_t bootCount = 0;

// Каждый заезд — отдельный CSV; держим последние DRAG_MAX_FILES, чтобы не
// заполнить раздел LittleFS (всего 3.5 МБ).
static const char* DRAG_DIR = "/drag";
static const uint8_t DRAG_MAX_FILES = 20;
static const char* KEY_DRAG_RUN_SEQ = "drag_run_seq";

static SemaphoreHandle_t dragMutex = nullptr;
static File dragFile;
static uint32_t dragSeq = 0;
// Отсортированный по имени (то есть по номеру заезда) список файлов каталога
// /drag. Перечисление каталога с выделением String стоит десятки миллисекунд, а
// storage_drag_begin() вызывается из UI-задачи ровно на переходе в Armed — в
// момент боевого старта замера. Поэтому каталог сканируется один раз, а дальше
// список правится инкрементально.
static std::vector<String> dragCache;
static bool dragCacheValid = false;

// Вызывается только под logMutex.
static void ensureLogOpen() {
  if (logFileOpen || !fsReady) return;
  logFile = LittleFS.open(LOG_PATH, "a");
  logFileOpen = (bool)logFile;
}

static void rotateLogIfNeeded() {
  if (holdLogRotation || !logFileOpen || logFile.size() < LOG_ROTATE_BYTES) return;
  logFile.close();
  logFileOpen = false;
  LittleFS.remove(LOG_PREV_PATH);
  LittleFS.rename(LOG_PATH, LOG_PREV_PATH);
  ensureLogOpen();
}

// --- Журнал навигации (ANCS) --------------------------------------------------
// Механика ровно как у /elm.log, но с отдельными мьютексом, дескриптором и
// порогом ротации (512 КБ). Отдельный мьютекс нарочно: уведомления приходят
// из ancsTask, и запись NAVS/NAVD не должна ждать выгрузки /elm.log в вебе.

static void ensureNavLogOpen() {
  if (navLogFileOpen || !fsReady) return;
  navLogFile = LittleFS.open(NAV_LOG_PATH, "a");
  navLogFileOpen = (bool)navLogFile;
}

static void rotateNavLogIfNeeded() {
  if (holdNavRotation || !navLogFileOpen || navLogFile.size() < NAV_LOG_ROTATE_BYTES) return;
  navLogFile.close();
  navLogFileOpen = false;
  LittleFS.remove(NAV_LOG_PREV_PATH);
  LittleFS.rename(NAV_LOG_PATH, NAV_LOG_PREV_PATH);
  ensureNavLogOpen();
}

// Имена zero-padded, поэтому лексикографический порядок = порядок заездов.
// Вызывается только под dragMutex.
static std::vector<String> dragList() {
  std::vector<String> names;
  File dir = LittleFS.open(DRAG_DIR);
  if (!dir) return names;
  while (true) {
    File f = dir.openNextFile();
    if (!f) break;
    String n = f.name();
    const int slash = n.lastIndexOf('/');
    if (slash >= 0) n = n.substring(slash + 1);
    if (n.endsWith(".csv")) names.push_back(n);
  }
  std::sort(names.begin(), names.end());
  return names;
}

static String dragPath(const String& name) {
  return String(DRAG_DIR) + "/" + name;
}

// Вызывается только под dragMutex. Полный скан каталога — один раз, дальше
// список правят storage_drag_begin()/remove()/clear().
static const std::vector<String>& dragListCached() {
  if (!dragCacheValid) {
    dragCache = dragList();
    dragCacheValid = true;
  }
  return dragCache;
}

void storage_init() {
  prefs.begin(NS, false);  // Namespace на чтение/запись
  if (!logMutex) logMutex = xSemaphoreCreateMutex();
  if (!dragMutex) dragMutex = xSemaphoreCreateMutex();
  if (!navLogMutex) navLogMutex = xSemaphoreCreateMutex();
  bootCount = prefs.getUInt(KEY_LOG_BOOT, 0) + 1;
  prefs.putUInt(KEY_LOG_BOOT, bootCount);

  // Раздел spiffs уже есть в таблице разделов default_16MB.csv (3.5 МБ).
  fsReady = LittleFS.begin(true);
  if (!fsReady) return;
  ensureLogOpen();
  ensureNavLogOpen();

  // Каталог заездов и ограничение истории. Номер берём из NVS, а не из файлов:
  // после очистки каталога нумерация не должна начинаться заново.
  LittleFS.mkdir(DRAG_DIR);
  dragSeq = prefs.getUInt(KEY_DRAG_RUN_SEQ, 0);
  std::vector<String> old = dragList();
  // Если NVS сбросился, а файлы остались — не перезаписываем старые заезды.
  for (const String& name : old) {
    const unsigned seq = (unsigned)name.substring(0, 4).toInt();
    if (seq > dragSeq) dragSeq = seq;
  }
  while (old.size() > DRAG_MAX_FILES) {
    LittleFS.remove(dragPath(old.front()).c_str());
    old.erase(old.begin());
  }
  // Тот же список оставляем в кэше, чтобы первый же заезд не сканировал каталог.
  dragCache = old;
  dragCacheValid = true;
}

String storage_get_last_elm() {
  return prefs.getString(KEY_LAST_ELM, "");  // Пустая строка = «ещё не подключались»
}

void storage_save_last_elm(const String &addr) {
  prefs.putString(KEY_LAST_ELM, addr);
}

int storage_get_last_elm_type() {
  uint32_t v = prefs.getUInt(KEY_LAST_ELM_TYPE, 0xFFFFFFFFu);
  // 0 = BLE_ADDR_PUBLIC, 1 = BLE_ADDR_RANDOM. Старые записи без типа
  // возвращают -1, чтобы драйвер сначала попробовал прямой connect, а при
  // неудаче перешёл к сканированию и узнал тип из advertisement.
  return v <= 1u ? (int)v : -1;
}

void storage_save_last_elm_type(uint8_t type) {
  prefs.putUInt(KEY_LAST_ELM_TYPE, type);
}

String storage_get_last_elm_name() {
  return prefs.getString(KEY_LAST_ELM_NAME, "");
}

void storage_save_last_elm_name(const String &name) {
  if (name.length()) prefs.putString(KEY_LAST_ELM_NAME, name);
}

// ANCS: тот же набор, что у адаптера. Пустой адрес = к телефону ещё не
// подключались, тип -1 = сохранён без типа (старая запись).
String storage_get_last_phone() { return prefs.getString(KEY_LAST_PHONE, ""); }

void storage_save_last_phone(const String &addr) {
  if (addr.length()) prefs.putString(KEY_LAST_PHONE, addr);
}

int storage_get_last_phone_type() {
  uint32_t v = prefs.getUInt(KEY_LAST_PHONE_TYPE, 0xFFFFFFFFu);
  return v <= 1u ? (int)v : -1;
}

void storage_save_last_phone_type(uint8_t type) {
  prefs.putUInt(KEY_LAST_PHONE_TYPE, type);
}

String storage_get_last_phone_name() { return prefs.getString(KEY_LAST_PHONE_NAME, ""); }

void storage_save_last_phone_name(const String &name) {
  if (name.length()) prefs.putString(KEY_LAST_PHONE_NAME, name);
}

String storage_get_no_multi_elm() { return prefs.getString(KEY_ELM_NO_MULTI, ""); }void storage_save_no_multi_elm(const String &addr) {
  if (addr.length()) prefs.putString(KEY_ELM_NO_MULTI, addr);
}

String storage_get_drag_last() { return prefs.getString(KEY_DRAG_LAST, ""); }
void storage_save_drag_last(const String& line) { prefs.putString(KEY_DRAG_LAST, line); }

// Ключ лучшего результата включает цель: 0-60 и 0-100 не должны перезаписывать
// друг друга. Буфера достаточно для "drag_best_100" и завершающего '\0'.
static void dragBestKey(uint16_t target, char* key, size_t len) {
  snprintf(key, len, "drag_best_%u", (unsigned)target);
}

String storage_get_drag_best(uint16_t target) {
  char key[20];
  dragBestKey(target, key, sizeof(key));
  String line = prefs.getString(key, "");
  if (line.length()) return line;

  // Старая прошивка хранила один общий best. Переносим его только если цель
  // совпадает с запрошенной — иначе 0-60 снова стал бы рекордом 0-100.
  String old = prefs.getString(KEY_DRAG_BEST_OLD, "");
  int comma = old.indexOf(',');
  if (comma > 0 && (uint16_t)old.substring(0, comma).toInt() == target) return old;
  return "";
}

void storage_save_drag_best(uint16_t target, const String& line) {
  char key[20];
  dragBestKey(target, key, sizeof(key));
  prefs.putString(key, line);
}

// Одна строка журнала. Переносы строк из ответов ELM заменяются на '|'.
void storage_log_v(const char* fmt, va_list ap) {
  if (!logMutex || !fsReady) return;
  char line[168];  // 192 с учётом префикса "bN tS.mmm "
  va_list ap2;
  va_copy(ap2, ap);
  vsnprintf(line, sizeof(line), fmt, ap2);
  va_end(ap2);
  for (size_t i = 0; i < sizeof(line); i++) {
    if (line[i] == '\r' || line[i] == '\n' || line[i] == '\t') line[i] = '|';
    if (line[i] == '\0') break;
  }

  xSemaphoreTake(logMutex, portMAX_DELAY);
  ensureLogOpen();
  rotateLogIfNeeded();
  if (logFileOpen) {
    const uint32_t t = millis();
    char full[224];  // line[167] + префикс bN tSSSSSS.mmm + запас
    snprintf(full, sizeof(full), "b%lu t%lu.%03lu %s", (unsigned long)bootCount,
             (unsigned long)(t / 1000), (unsigned long)(t % 1000), line);
    logFile.println(full);
  }
  xSemaphoreGive(logMutex);
}

void storage_log(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  storage_log_v(fmt, ap);
  va_end(ap);
}

static size_t fileSize(const char* path) {
  if (!LittleFS.exists(path)) return 0;
  File f = LittleFS.open(path, "r");
  if (!f) return 0;
  const size_t n = f.size();
  f.close();
  return n;
}

// Логическая длина журнала: сначала старый файл, затем текущий.
size_t storage_log_size() {
  if (!logMutex || !fsReady) return 0;
  xSemaphoreTake(logMutex, portMAX_DELAY);
  size_t n = fileSize(LOG_PREV_PATH);
  if (logFileOpen) {
    logFile.flush();  // чтобы размер видел ещё не сброшенные в флэш строки
    n += logFile.size();
  } else {
    n += fileSize(LOG_PATH);
  }
  xSemaphoreGive(logMutex);
  return n;
}

// Порционное чтение с переходом через границу двух файлов.
size_t storage_read_log(char* buf, size_t len, size_t offset) {
  if (!logMutex || !fsReady || !buf || !len) return 0;
  xSemaphoreTake(logMutex, portMAX_DELAY);
  if (logFileOpen) logFile.flush();  // читатель должен видеть последние строки
  const size_t prevSize = fileSize(LOG_PREV_PATH);
  const size_t curSize = logFileOpen ? logFile.size() : fileSize(LOG_PATH);
  const char* path = nullptr;
  size_t inFileOffset = 0;
  size_t available = 0;
  if (offset < prevSize) {
    path = LOG_PREV_PATH;
    inFileOffset = offset;
    available = prevSize - offset;
  } else if (offset < prevSize + curSize) {
    path = LOG_PATH;
    inFileOffset = offset - prevSize;
    available = curSize - inFileOffset;
  }

  size_t n = 0;
  if (path && available) {
    File f = LittleFS.open(path, "r");
    if (f && f.seek(inFileOffset, SeekSet)) {
      if (len > available) len = available;
      n = f.read((uint8_t*)buf, len);
    }
    if (f) f.close();
  }
  xSemaphoreGive(logMutex);
  return n;
}

void storage_hold_log_rotation(bool hold) {
  if (!logMutex) return;
  xSemaphoreTake(logMutex, portMAX_DELAY);
  holdLogRotation = hold;
  xSemaphoreGive(logMutex);
}

// Начало хвоста журнала, сдвинутое назад до границы строки. Иначе первая
// строка выгрузки начинается с середины и выглядит мусором.
size_t storage_log_tail_start(size_t tailBytes) {
  const size_t size = storage_log_size();
  if (!size || !tailBytes || size <= tailBytes) return 0;
  const size_t start = size - tailBytes;
  char buf[256];
  size_t pos = start;
  while (pos > 0) {
    const size_t len = pos > sizeof(buf) ? sizeof(buf) : pos;
    const size_t from = pos - len;
    const size_t n = storage_read_log(buf, len, from);
    if (!n) break;
    for (size_t i = n; i > 0; --i) {
      if (buf[i - 1] == '\n') return from + i;
    }
    pos = from;
  }
  return start;  // одна очень длинная строка без переводов — отдаём как есть
}

void storage_clear_log() {
  if (!logMutex || !fsReady) return;
  xSemaphoreTake(logMutex, portMAX_DELAY);
  if (logFileOpen) {
    logFile.close();
    logFileOpen = false;
  }
  LittleFS.remove(LOG_PATH);
  LittleFS.remove(LOG_PREV_PATH);
  xSemaphoreGive(logMutex);
}

// --- Функции журнала навигации (объявления механики выше, у rotate) ----------

void storage_nav_log_v(const char* fmt, va_list ap) {
  if (!navLogMutex || !fsReady) return;
  // 512 байт, а не 168 как у /elm.log: NAVD-строка несёт до ~250 байт текста
  // уведомления, и обрезка на 167 рвала многобайтовый UTF-8 посреди символа
  // (живой лог 2026-12-02: «...на Тверс»). Стек ancsTask (6144) это держит.
  char line[512];
  va_list ap2;
  va_copy(ap2, ap);
  vsnprintf(line, sizeof(line), fmt, ap2);
  va_end(ap2);
  for (size_t i = 0; i < sizeof(line); i++) {
    if (line[i] == '\r' || line[i] == '\n' || line[i] == '\t') line[i] = '|';
    if (line[i] == '\0') break;
  }

  xSemaphoreTake(navLogMutex, portMAX_DELAY);
  ensureNavLogOpen();
  rotateNavLogIfNeeded();
  if (navLogFileOpen) {
    const uint32_t t = millis();
    char full[540];
    snprintf(full, sizeof(full), "b%lu t%lu.%03lu %s", (unsigned long)bootCount,
             (unsigned long)(t / 1000), (unsigned long)(t % 1000), line);
    navLogFile.println(full);
  }
  xSemaphoreGive(navLogMutex);
}

void storage_nav_log(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  storage_nav_log_v(fmt, ap);
  va_end(ap);
}

static size_t navFileSize(const char* path) {
  if (!LittleFS.exists(path)) return 0;
  File f = LittleFS.open(path, "r");
  if (!f) return 0;
  const size_t n = f.size();
  f.close();
  return n;
}

size_t storage_nav_log_size() {
  if (!navLogMutex || !fsReady) return 0;
  xSemaphoreTake(navLogMutex, portMAX_DELAY);
  size_t n = navFileSize(NAV_LOG_PREV_PATH);
  if (navLogFileOpen) {
    navLogFile.flush();
    n += navLogFile.size();
  } else {
    n += navFileSize(NAV_LOG_PATH);
  }
  xSemaphoreGive(navLogMutex);
  return n;
}

size_t storage_read_nav_log(char* buf, size_t len, size_t offset) {
  if (!navLogMutex || !fsReady || !buf || !len) return 0;
  xSemaphoreTake(navLogMutex, portMAX_DELAY);
  if (navLogFileOpen) navLogFile.flush();
  const size_t prevSize = navFileSize(NAV_LOG_PREV_PATH);
  const size_t curSize = navLogFileOpen ? navLogFile.size() : navFileSize(NAV_LOG_PATH);
  const char* path = nullptr;
  size_t inFileOffset = 0;
  size_t available = 0;
  if (offset < prevSize) {
    path = NAV_LOG_PREV_PATH;
    inFileOffset = offset;
    available = prevSize - offset;
  } else if (offset < prevSize + curSize) {
    path = NAV_LOG_PATH;
    inFileOffset = offset - prevSize;
    available = curSize - inFileOffset;
  }

  size_t n = 0;
  if (path && available) {
    File f = LittleFS.open(path, "r");
    if (f && f.seek(inFileOffset, SeekSet)) {
      if (len > available) len = available;
      n = f.read((uint8_t*)buf, len);
    }
    if (f) f.close();
  }
  xSemaphoreGive(navLogMutex);
  return n;
}

void storage_hold_nav_rotation(bool hold) {
  if (!navLogMutex) return;
  xSemaphoreTake(navLogMutex, portMAX_DELAY);
  holdNavRotation = hold;
  xSemaphoreGive(navLogMutex);
}

size_t storage_nav_log_tail_start(size_t tailBytes) {
  const size_t size = storage_nav_log_size();
  if (!size || !tailBytes || size <= tailBytes) return 0;
  const size_t start = size - tailBytes;
  char buf[256];
  size_t pos = start;
  while (pos > 0) {
    const size_t len = pos > sizeof(buf) ? sizeof(buf) : pos;
    const size_t from = pos - len;
    const size_t n = storage_read_nav_log(buf, len, from);
    if (!n) break;
    for (size_t i = n; i > 0; --i) {
      if (buf[i - 1] == '\n') return from + i;
    }
    pos = from;
  }
  return start;
}

void storage_clear_nav_log() {
  if (!navLogMutex || !fsReady) return;
  xSemaphoreTake(navLogMutex, portMAX_DELAY);
  if (navLogFileOpen) {
    navLogFile.close();
    navLogFileOpen = false;
  }
  LittleFS.remove(NAV_LOG_PATH);
  LittleFS.remove(NAV_LOG_PREV_PATH);
  xSemaphoreGive(navLogMutex);
}

// --- Подробные данные заезда -------------------------------------------------

void storage_drag_begin(uint16_t target, uint32_t startMs) {
  if (!dragMutex || !fsReady) return;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (dragFile) {
    dragFile.close();
    dragFile = File();
  }
  dragSeq++;
  prefs.putUInt(KEY_DRAG_RUN_SEQ, dragSeq);

  char name[64];
  snprintf(name, sizeof(name), "%04u_t%u_b%lu.csv", (unsigned)dragSeq,
           (unsigned)target, (unsigned long)bootCount);
  dragFile = LittleFS.open(dragPath(name).c_str(), "w");
  if (dragFile) {
    char meta[96];
    snprintf(meta, sizeof(meta), "# target=%u boot=%lu start_ms=%lu", (unsigned)target,
             (unsigned long)bootCount, (unsigned long)startMs);
    dragFile.println(meta);
    dragFile.println("t_ms,tx_ms,rx_ms,rpm,speed_kmh,event,total_cs,splits");
  }

  // Оставляем только последние заезды: раздел LittleFS небольшой. Каталог не
  // перечисляем — список уже в кэше, а его изменение здесь известно точно.
  if (dragFile) {
    dragListCached();
    dragCache.push_back(String(name));
    std::sort(dragCache.begin(), dragCache.end());
    while (dragCache.size() > DRAG_MAX_FILES) {
      LittleFS.remove(dragPath(dragCache.front()).c_str());
      dragCache.erase(dragCache.begin());
    }
  }
  xSemaphoreGive(dragMutex);
}

void storage_drag_sample(uint32_t tMs, uint32_t txMs, uint32_t rxMs,
                         int rpm, int speed, const char* event) {
  if (!dragMutex || !dragFile) return;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (dragFile) {
    char line[128];
    snprintf(line, sizeof(line), "%lu,%lu,%lu,%d,%d,%s,,", (unsigned long)tMs,
             (unsigned long)txMs, (unsigned long)rxMs, rpm, speed,
             event ? event : "S");
    dragFile.println(line);
  }
  xSemaphoreGive(dragMutex);
}

void storage_drag_finish(uint32_t totalCs, const char* splits,
                         bool aborted, const char* reason) {
  if (!dragMutex || !dragFile) return;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (dragFile) {
    char event[48];
    if (aborted) snprintf(event, sizeof(event), "ABORT:%s", reason ? reason : "");
    else snprintf(event, sizeof(event), "RESULT");
    char line[192];
    snprintf(line, sizeof(line), "0,0,0,0,0,%s,%lu,%s", event,
             (unsigned long)totalCs, splits ? splits : "");
    dragFile.println(line);
    dragFile.flush();
    dragFile.close();
    dragFile = File();
  }
  xSemaphoreGive(dragMutex);
}

void storage_drag_reset() {
  if (!dragMutex || !fsReady) return;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (dragFile) {
    String name = dragFile.name();
    int slash = name.lastIndexOf('/');
    if (slash >= 0) name = name.substring(slash + 1);
    dragFile.close();
    dragFile = File();
    if (name.length()) {
      LittleFS.remove(dragPath(name).c_str());
      dragListCached();
      for (size_t i = 0; i < dragCache.size(); i++) {
        if (dragCache[i] == name) {
          dragCache.erase(dragCache.begin() + i);
          break;
        }
      }
    }
  }
  xSemaphoreGive(dragMutex);
}

size_t storage_drag_count() {
  if (!dragMutex || !fsReady) return 0;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  const size_t n = dragListCached().size();
  xSemaphoreGive(dragMutex);
  return n;
}

String storage_drag_name(size_t index) {
  if (!dragMutex || !fsReady) return String();
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  const std::vector<String>& files = dragListCached();
  String name = index < files.size() ? files[index] : String();
  xSemaphoreGive(dragMutex);
  return name;
}

size_t storage_drag_size_named(const String& name) {
  if (!name.length() || !dragMutex || !fsReady) return 0;
  // Тот же мьютекс, что и у записи: иначе размер активного заезда читался бы без
  // flush() и веб обрезал бы CSV на первом же незаписанном байте.
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (dragFile) dragFile.flush();
  File f = LittleFS.open(dragPath(name).c_str(), "r");
  const size_t n = f ? f.size() : 0;
  if (f) f.close();
  xSemaphoreGive(dragMutex);
  return n;
}

size_t storage_drag_read_named(const String& name, char* buf, size_t len, size_t offset) {
  if (!name.length() || !buf || !len) return 0;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (dragFile) dragFile.flush();  // незавершённый заезд тоже читаем полностью
  File f = LittleFS.open(dragPath(name).c_str(), "r");
  size_t n = 0;
  if (f && f.seek(offset, SeekSet)) n = f.read((uint8_t*)buf, len);
  if (f) f.close();
  xSemaphoreGive(dragMutex);
  return n;
}

// Разбор одной строки CSV; вызывается и для последней строки без перевода.
static void parseDragPeakLine(const char* line, bool& haveT0, uint32_t& t0,
                              int& maxSpd, uint32_t& maxT, bool& found) {
  if (!line[0] || line[0] == '#' || strncmp(line, "t_ms,", 5) == 0) return;
  // t_ms,tx_ms,rx_ms,rpm,speed_kmh,event,...
  char* end = nullptr;
  unsigned long tMs = strtoul(line, &end, 10);
  if (!end || *end != ',') return;
  for (int field = 0; field < 3; field++) {
    end = strchr(end + 1, ',');
    if (!end) return;
  }
  long speed = strtol(end + 1, &end, 10);
  if (!end || *end != ',') return;
  const char* event = end + 1;
  if (strncmp(event, "RESULT", 6) == 0 || strncmp(event, "ABORT", 5) == 0) return;
  if (!haveT0) {
    t0 = (uint32_t)tMs;
    haveT0 = true;
  }
  if ((int)speed > maxSpd) {
    maxSpd = (int)speed;
    maxT = (uint32_t)tMs;
    found = true;
  }
}

bool storage_drag_peak_named(const String& name, int* maxSpeedKmh, uint32_t* elapsedMs) {
  if (maxSpeedKmh) *maxSpeedKmh = 0;
  if (elapsedMs) *elapsedMs = 0;
  if (!name.length()) return false;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (dragFile) dragFile.flush();
  File f = LittleFS.open(dragPath(name).c_str(), "r");
  if (!f) {
    xSemaphoreGive(dragMutex);
    return false;
  }

  bool haveT0 = false;
  uint32_t t0 = 0;
  int maxSpd = -1;
  uint32_t maxT = 0;
  bool found = false;
  char line[160];
  size_t len = 0;
  while (f.available()) {
    int c = f.read();
    if (c < 0) break;
    if (c == '\r') continue;
    if (c != '\n') {
      if (len + 1 < sizeof(line)) line[len++] = (char)c;
      continue;
    }
    line[len] = '\0';
    len = 0;
    parseDragPeakLine(line, haveT0, t0, maxSpd, maxT, found);
  }
  // Последняя строка может не заканчиваться переводом строки.
  if (len > 0) {
    line[len] = '\0';
    parseDragPeakLine(line, haveT0, t0, maxSpd, maxT, found);
  }
  f.close();
  xSemaphoreGive(dragMutex);

  if (!found) return false;
  if (maxSpeedKmh) *maxSpeedKmh = maxSpd;
  if (elapsedMs) *elapsedMs = maxT >= t0 ? (maxT - t0) : 0;
  return true;
}

void storage_drag_remove(const String& name) {
  if (!dragMutex || !fsReady || !name.length()) return;
  // Имя приходит из веб-формы: не даём выйти за каталог /drag.
  if (name.indexOf('/') >= 0 || name.indexOf('\\') >= 0 || !name.endsWith(".csv")) return;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (dragFile && String(dragFile.name()) == dragPath(name)) {
    dragFile.close();
    dragFile = File();
  }
  LittleFS.remove(dragPath(name).c_str());
  dragListCached();
  for (size_t i = 0; i < dragCache.size(); i++) {
    if (dragCache[i] == name) {
      dragCache.erase(dragCache.begin() + i);
      break;
    }
  }
  xSemaphoreGive(dragMutex);
}

void storage_drag_clear() {
  if (!dragMutex || !fsReady) return;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (dragFile) {
    dragFile.close();
    dragFile = File();
  }
  File dir = LittleFS.open(DRAG_DIR);
  if (dir) {
    while (true) {
      File f = dir.openNextFile();
      if (!f) break;
      String n = f.name();
      const int slash = n.lastIndexOf('/');
      if (slash >= 0) n = n.substring(slash + 1);
      f.close();
      if (n.endsWith(".csv")) LittleFS.remove(dragPath(n).c_str());
    }
  }
  dragCache.clear();
  dragCacheValid = true;
  xSemaphoreGive(dragMutex);
}

void storage_dump_log_serial(bool all) {
  storage_hold_log_rotation(true);
  const size_t size = storage_log_size();
  if (!size) {
    storage_hold_log_rotation(false);
    Serial.println("ELM log: empty or LittleFS unavailable");
    return;
  }
  const size_t start = all ? 0 : storage_log_tail_start(SERIAL_TAIL_BYTES);

  Serial.printf("\n=== ELM connection log (%s), %u bytes ===\n", all ? "all" : "tail",
                (unsigned int)(size - start));
  char buf[256];
  size_t pos = start;
  while (pos < size) {
    size_t want = sizeof(buf);
    if (want > size - pos) want = size - pos;
    size_t n = storage_read_log(buf, want, pos);
    if (!n) break;
    Serial.write((uint8_t*)buf, n);
    pos += n;
  }
  Serial.println("\n=== end of log ===");
  Serial.println("Commands: log - tail, log all - full, clear - reset, sim - test data, nav - ANCS, scr - screenshot, help - hint");
  storage_hold_log_rotation(false);
}

// Выгрузка журнала навигации по USB: 'nav notelog' (хвост 16 КБ) и
// 'nav notelog all'. Ротация на время выгрузки запрещается тем же способом,
// что и у /elm.log.
void storage_dump_nav_log_serial(bool all) {
  storage_hold_nav_rotation(true);
  const size_t size = storage_nav_log_size();
  if (!size) {
    storage_hold_nav_rotation(false);
    Serial.println("NAV log: empty or LittleFS unavailable");
    return;
  }
  const size_t start = all ? 0 : storage_nav_log_tail_start(SERIAL_TAIL_BYTES);

  Serial.printf("\n=== NAV notification log (%s), %u bytes ===\n", all ? "all" : "tail",
                (unsigned int)(size - start));
  char buf[256];
  size_t pos = start;
  while (pos < size) {
    size_t want = sizeof(buf);
    if (want > size - pos) want = size - pos;
    size_t n = storage_read_nav_log(buf, want, pos);
    if (!n) break;
    Serial.write((uint8_t*)buf, n);
    pos += n;
  }
  Serial.println("\n=== end of nav log ===");
  storage_hold_nav_rotation(false);
}

// Неблокирующий разбор команд из USB Serial: verb [arg].
void storage_serial_loop() {
  // 512 байт: команды 'nav note' несут кириллицу в UTF-8 (2 байта на символ),
  // и 128-байтового буфера не хватало — строка отбрасывалась молча, как
  // «Unknown command».
  static char line[512];
  static size_t len = 0;

  // Пока идёт бинарная выгрузка кадра, пришедшие команды только мешают потоку:
  // читаем и выбрасываем их, чтобы не испортить сэмплы и контрольную сумму.
  if (screenshot_busy()) {
    while (Serial.available() > 0) (void)Serial.read();
    return;
  }

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (len == 0) continue;
      line[len] = '\0';
      len = 0;

      // Тестовый режим читает тот же поток, поэтому 'sim ...' разбирается
      // здесь, а не отдельным читателем Serial (иначе строки перехватывались
      // бы пополам между двумя обработчиками). ANCS-команды 'nav ...' — там же.
      if (sim_handle_line(line)) continue;
      if (ancs_handle_line(line)) continue;
      if (screenshot_handle_line(line)) continue;

      char verb[16] = {0};
      char arg[8] = {0};
      size_t vi = 0, ai = 0;
      bool inArg = false;
      for (char* p = line; *p; ++p) {
        if (*p == ' ' || *p == '\t') {
          if (vi) inArg = true;
          continue;
        }
        if (!inArg) {
          if (vi + 1 < sizeof(verb)) verb[vi++] = (char)tolower((unsigned char)*p);
        } else if (ai + 1 < sizeof(arg)) {
          arg[ai++] = (char)tolower((unsigned char)*p);
        }
      }

      if (strcmp(verb, "log") == 0 || strcmp(verb, "l") == 0) {
        storage_dump_log_serial(strcmp(arg, "all") == 0);
      } else if (strcmp(verb, "clear") == 0 || strcmp(verb, "c") == 0) {
        storage_clear_log();
        Serial.println("ELM log cleared");
      } else if (strcmp(verb, "view") == 0) {
        // Отладочный переход: нужен, чтобы снять новый экран скриншотом без тапов.
        // Глагол именно `view`: `screen` занят под alias выгрузки кадра в
        // screenshot_handle_line().
        if (ui_show_screen(arg)) {
          Serial.printf("view: %s\r\n", arg);
        } else {
          Serial.println("usage: view dash|drag|diag|nav|phone|elm|about");
        }
      } else if (strcmp(verb, "help") == 0 || strcmp(verb, "h") == 0) {
        Serial.println("Commands: log, log all, clear, sim (rpm/spd/coolant/volt), sim off, "
                       "nav help, view <screen>, scr - screenshot");
      } else {
        Serial.println("Unknown command. Type 'help'.");
      }
    } else if (len + 1 < sizeof(line)) {
      line[len++] = c;
    } else {
      len = 0;  // слишком длинная строка — сбрасываем
    }
  }
}
