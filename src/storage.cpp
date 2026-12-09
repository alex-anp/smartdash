/*
 * Хранилище: NVS (адрес ELM, счётчик загрузок) и microSD (журналы и заезды).
 *
 * Вся файловая часть лежит на внешней карте (4-bit SDMMC), поэтому журналы
 * переживают поездку, выключение питания и перезагрузку, а внутренний флэш не
 * изнашивается. При достижении 1 МБ текущий журнал становится предыдущим, и
 * начинается новый. Каталог заездов ограничен последними 20 CSV: карта может
 * быть большой, но старые заезды всё равно не нужны.
 *
 * Без карты прибор работает, но ничего не пишет: все функции журналов и
 * заездов молча выходят, пока карта не появится. Пропажу карты на ходу
 * ловит сама запись (неудачный println), а перемонтирование делает
 * storage_loop() в UI-задаче. Доступ из BLE-задачи и Serial/HTTP защищён
 * мьютексом.
 */
#include "storage.h"
#include "ancs.h"
#include "config.h"
#include "elm327.h"
#include "fuel_model.h"
#include "screenshot.h"
#include "settings.h"
#include "sim.h"
#include "trip.h"
#include "ui.h"

#include <FS.h>
#include <SD_MMC.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <algorithm>
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <vector>

static Preferences prefs;
static SemaphoreHandle_t logMutex = nullptr;
// Карта смонтирована, и в неё можно писать. false — карты нет, она не
// смонтировалась или пропала на ходу; тогда запись молча пропускается.
static volatile bool sdReady = false;
// Карта смонтирована (SD_MMC.begin() прошёл), но файлы ещё не открыты:
// attachCard() не смог взять мьютекс у залипшего писателя. Отдельный флаг нужен,
// чтобы в этом случае не звать begin()/end() повторно под открытыми файлами.
static volatile bool sdMounted = false;
// Запись не удалась: карту вынули или она сбойная. Снимать mount/close()
// имеет право только UI-задача (storage_loop), потому что файлы на карте
// держат три задачи; писатель лишь закрывает свой дескриптор и ставит флаг.
static volatile bool sdLost = false;
// Запись журналов разрешена. Флаги приходят из настроек (мастер + подканалы) и
// читаются писателями из разных задач, поэтому они volatile, а файл при
// выключении закрывает сам UI-задача: она же и меняет флаги.
static volatile bool logElmOn = true;
static volatile bool logNavOn = true;
// Следующая попытка монтирования (millis) и пауза между ними с ростом до
// SD_RETRY_MAX_MS: без карты прибор не должен тратить на неудачный mount
// каждый такт loop().
static uint32_t sdRetryAt = 0;
static uint32_t sdRetryGapMs = SD_RETRY_MIN_MS;

// Неудачная запись: карта заполнена или её вынули. Пара сбоев подряд — ещё не
// повод снимать mount (FAT мог не найти места под кластер), а третья уже
// означает, что карты нет. Успешная запись сбрасывает счётчик. Счётчик общий
// для трёх писателей (elmTask, ancsTask, UI), поэтому меняется под спинлоком.
static uint8_t sdWriteFails = 0;
static portMUX_TYPE sdFailMux = portMUX_INITIALIZER_UNLOCKED;
// Карта заполнена: это не пропажа карты, и снимать mount нельзя — иначе прибор
// уйдёт в бесконечный цикл mount/unmount. Просто перестаём писать на минуту и
// пробуем снова (место могли освободить с телефона).
static const uint32_t SD_FULL_RETRY_MS = 60000;
static volatile uint32_t sdFullUntil = 0;
// errno последней неудачной записи: VFS-FAT переводит FR_DENIED в EACCES (нет
// места или карта только для чтения), FR_DISK_ERR — в EIO, FR_NOT_READY — в
// ENODEV. Это позволяет отличить «место кончилось» от «карту вынули» без
// обращения к FAT из UI-задачи.
static volatile int sdLastErr = 0;

static bool sdWriteBlocked() {
  const uint32_t until = sdFullUntil;
  return until && (int32_t)(millis() - until) < 0;
}

// Свободного места меньше 256 КБ — считаем карту заполненной. Вызывается
// только из UI-задачи (storage_loop) и только как запасной путь, когда писатель
// не выставил errno: f_getfree читает FSInfo, но на сбойной карте может ждать
// диск, а этого UI-задача позволить себе не может на каждой неудаче.
static bool cardNearlyFull() {
  const uint64_t total = SD_MMC.totalBytes();
  if (!total) return false;  // карты нет или FAT не отвечает — это не «полная»
  return SD_MMC.usedBytes() + 256ULL * 1024ULL >= total;
}

// Начать счёт сбоев заново: после снятия и после установки mount старые
// отказы не должны засчитываться новому сеансу.
static void resetWriteFails() {
  portENTER_CRITICAL(&sdFailMux);
  sdWriteFails = 0;
  sdLastErr = 0;
  portEXIT_CRITICAL(&sdFailMux);
  sdFullUntil = 0;
}

// ok = запись прошла полностью, err = errno, снятый сразу после неудачной
// записи. errno нужно читать до close(): закрытие файла само обращается к
// карте и может перезаписать errno (например, ENOSPC → EIO), из-за чего
// заполненная карта выглядела бы вынутой, и mount снимался бы зря.
// Ни FAT, ни мьютексы здесь не трогаем — писатель живёт в elmTask/ancsTask,
// и любое ожидание тома на сбойной карте стоит до таймаута FatFs (10 с).
// Три сбоя подряд — флаг sdLost, а разбирается с ним UI-задача.
static void noteWrite(bool ok, int err = 0) {
  portENTER_CRITICAL(&sdFailMux);
  if (ok) {
    sdWriteFails = 0;
  } else {
    if (sdWriteFails < 255) sdWriteFails++;
    // errno пишем до флага: UI-задача читает его вместе с sdLost, и порядок
    // «сначала причина, потом флаг» не даёт ей увидеть старую причину.
    sdLastErr = err;
    if (sdWriteFails >= 3) sdLost = true;
  }
  portEXIT_CRITICAL(&sdFailMux);
}

// Файл журнала держим открытым: open/close на каждую строку стоит десятки мс
// и превращался в заметный простой основного цикла (см. PERF period).
static File logFile;
static bool logFileOpen = false;
// Размер текущего журнала считаем сами: File::size() на FAT — это stat(), а
// проверка порога ротации идёт на каждой строке.
static size_t logFileBytes = 0;
// Неудачный open (карта сбойная, файл занят) не повторяем на каждой строке:
// open на FAT стоит миллисекунды.
static uint32_t logOpenRetryAt = 0;
static volatile bool holdLogRotation = false;

// Журнал навигации (ANCS) — независимые мьютекс и дескриптор. Файл меньше
// (512 КБ на файл), но держится открытым между строками по той же причине:
// частые уведомления в поездке.
static SemaphoreHandle_t navLogMutex = nullptr;
static File navLogFile;
static bool navLogFileOpen = false;
static size_t navLogFileBytes = 0;
static uint32_t navOpenRetryAt = 0;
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
static const char* KEY_ELM_NO_MULTI_PROTO = "elm_no_multi_p";  // протокол, на котором это выяснено
// Адаптер/протокол, для которых подтверждено, что нет ни 015E, ни 0110. Тогда
// пятый медленный слот сразу отдаётся 0104 — без повторного перебора на каждом
// подключении: три отказа по 015E и три по 0110 стоят ~30 с, и всё это время
// расход считается по огрублённой скоростной ступени вместо нагрузочной.
static const char* KEY_FUEL_NO_PID = "fuel_no_pid";
static const char* KEY_FUEL_NO_PID_PROTO = "fuel_no_pid_p";
static const char* KEY_LAST_ELM_PROTO = "last_elm_proto";  // рабочий протокол прошлого запуска
static const char* KEY_DRAG_LAST = "drag_last";
static const char* KEY_DRAG_BEST_OLD = "drag_best";  // совместимость со старой прошивкой
static const char* KEY_LOG_BOOT = "log_boot";

static const char* LOG_PATH = "/elm.log";
static const char* LOG_PREV_PATH = "/elm.prev.log";

static const char* NAV_LOG_PATH = "/nav.log";
static const char* NAV_LOG_PREV_PATH = "/nav.prev.log";

static const uint32_t LOG_ROTATE_BYTES = 1024 * 1024;  // 1 МБ на файл
// Ротация nav-журнала реже, чем у elm: 512 КБ на файл. Карта большая, но
// уведомления идут пачками, а выгрузка «всего файла» в браузер должна
// оставаться быстрой.
static const uint32_t NAV_LOG_ROTATE_BYTES = 512 * 1024;
static const size_t SERIAL_TAIL_BYTES = 16 * 1024;
// Неудачный open журнала не повторяем на каждой строке: open на FAT стоит
// миллисекунды, а строки PERF идут каждые 5 с.
static const uint32_t SD_OPEN_RETRY_MS = 5000;
static uint32_t bootCount = 0;

// Каждый заезд — отдельный CSV; держим последние DRAG_MAX_FILES, чтобы список
// в вебе и разбор каталога не росли без предела.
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
  if (logFileOpen || !sdReady || sdLost || !logElmOn) return;
  const uint32_t now = millis();
  if ((int32_t)(now - logOpenRetryAt) < 0) return;  // open() на FAT — миллисекунды
  logFile = SD_MMC.open(LOG_PATH, "a");
  // errno снимаем сразу после open(): причина отказа важна, пока она свежая.
  const int err = logFile ? 0 : errno;
  logFileOpen = (bool)logFile;
  if (!logFileOpen) {
    logOpenRetryAt = now + SD_OPEN_RETRY_MS;
    // Не смогли открыть файл на смонтированной карте — это тоже признак, что
    // карты уже нет (или она сбойная): три таких отказа подряд снимут mount.
    noteWrite(false, err);
    return;
  }
  // Размер существующего файла нужен, чтобы ротация сработала на уже большом
  // журнале, а не только после 1 МБ, записанного за эту загрузку.
  logFileBytes = logFile.size();
}

static void rotateLogIfNeeded() {
  if (holdLogRotation || !logFileOpen || logFileBytes < LOG_ROTATE_BYTES) return;
  logFile.close();
  logFileOpen = false;
  SD_MMC.remove(LOG_PREV_PATH);
  SD_MMC.rename(LOG_PATH, LOG_PREV_PATH);
  ensureLogOpen();
}

// --- Журнал навигации (ANCS) --------------------------------------------------
// Механика ровно как у /elm.log, но с отдельными мьютексом, дескриптором и
// порогом ротации (512 КБ). Отдельный мьютекс нарочно: уведомления приходят
// из ancsTask, и запись NAVS/NAVD не должна ждать выгрузки /elm.log в вебе.

static void ensureNavLogOpen() {
  if (navLogFileOpen || !sdReady || sdLost || !logNavOn) return;
  const uint32_t now = millis();
  if ((int32_t)(now - navOpenRetryAt) < 0) return;
  navLogFile = SD_MMC.open(NAV_LOG_PATH, "a");
  const int err = navLogFile ? 0 : errno;
  navLogFileOpen = (bool)navLogFile;
  if (!navLogFileOpen) {
    navOpenRetryAt = now + SD_OPEN_RETRY_MS;
    noteWrite(false, err);
    return;
  }
  navLogFileBytes = navLogFile.size();
}

static void rotateNavLogIfNeeded() {
  if (holdNavRotation || !navLogFileOpen || navLogFileBytes < NAV_LOG_ROTATE_BYTES) return;
  navLogFile.close();
  navLogFileOpen = false;
  SD_MMC.remove(NAV_LOG_PREV_PATH);
  SD_MMC.rename(NAV_LOG_PATH, NAV_LOG_PREV_PATH);
  ensureNavLogOpen();
}

// Имена zero-padded, поэтому лексикографический порядок = порядок заездов.
// Вызывается только под dragMutex.
static std::vector<String> dragList() {
  std::vector<String> names;
  if (!sdReady) return names;
  File dir = SD_MMC.open(DRAG_DIR);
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

// Номер заезда и ограничение истории. Номер берём из NVS, а не из файлов:
// после очистки каталога нумерация не должна начинаться заново.
// Вызывается только под dragMutex.
static void initDragDir() {
  if (!sdReady) return;
  SD_MMC.mkdir(DRAG_DIR);
  dragSeq = prefs.getUInt(KEY_DRAG_RUN_SEQ, 0);
  std::vector<String> old = dragList();
  // Если NVS сбросился, а файлы остались — не перезаписываем старые заезды.
  for (const String& name : old) {
    const unsigned seq = (unsigned)name.substring(0, 4).toInt();
    if (seq > dragSeq) dragSeq = seq;
  }
  while (old.size() > DRAG_MAX_FILES) {
    SD_MMC.remove(dragPath(old.front()).c_str());
    old.erase(old.begin());
  }
  // Тот же список оставляем в кэше, чтобы первый же заезд не сканировал каталог.
  dragCache = old;
  dragCacheValid = true;
}

// Монтирование карты. SD_MMC.begin() без format_if_mount_failed: чужую карту
// форматировать нельзя. Частота 20 МГц (SDMMC_FREQ_DEFAULT), а не 40 МГц:
// журнал пишется мелкими строками, а нестабильный high-speed даёт таймауты на
// дешёвых картах. 1-bit режим не включаем — у платы разведены все четыре линии.
static bool mountCard() {
  if (!SD_MMC.setPins(SD_CLK, SD_CMD, SD_D0, SD_D1, SD_D2, SD_D3)) return false;
  // maxOpenFiles: elm.log, nav.log, активный CSV заезда, плюс чтение для веба.
  return SD_MMC.begin("/sdcard", false /*4-bit*/, false /*no format*/, SDMMC_FREQ_DEFAULT, 8);
}

static void closeFiles() {
  if (logFileOpen) {
    logFile.close();
    logFileOpen = false;
  }
  if (navLogFileOpen) {
    navLogFile.close();
    navLogFileOpen = false;
  }
  if (dragFile) {
    dragFile.close();
    dragFile = File();
  }
}

// Обработка «карта пропала»: закрыть файлы и снять mount. Только UI-задача —
// остальные писатели лишь закрывают свой дескриптор и ставят флаг sdLost.
// Мьютексы берём с нулевым ожиданием: писатель может застрять в fwrite на
// сбойной карте до таймаута FatFs (10 с), и UI-задача не должна его ждать.
// Если не все мьютексы свободны, возвращаем false и пробуем в следующем такте.
static bool detachCard() {
  if (xSemaphoreTake(dragMutex, 0) != pdTRUE) return false;
  if (xSemaphoreTake(logMutex, 0) != pdTRUE) {
    xSemaphoreGive(dragMutex);
    return false;
  }
  if (xSemaphoreTake(navLogMutex, 0) != pdTRUE) {
    xSemaphoreGive(logMutex);
    xSemaphoreGive(dragMutex);
    return false;
  }
  const bool wasReady = sdReady;
  closeFiles();
  sdReady = false;
  sdLost = false;
  resetWriteFails();
  // end() вызываем, пока мьютексы ещё у нас: так ни один писатель не может
  // открыть файл на файловой системе, которую прямо сейчас снимают.
  if (wasReady) SD_MMC.end();
  sdMounted = false;
  xSemaphoreGive(navLogMutex);
  xSemaphoreGive(logMutex);
  xSemaphoreGive(dragMutex);
  sdRetryGapMs = SD_RETRY_MIN_MS;
  sdRetryAt = millis() + SD_RETRY_MIN_MS;
  return true;
}

// Карта смонтирована: открыть журналы и подготовить каталог заездов.
// attach вызывается сразу после успешного begin(), поэтому мьютексы свободны;
// всё равно берём их неблокирующе — UI-задача не должна ждать писателя.
static bool attachCard() {
  if (xSemaphoreTake(dragMutex, 0) != pdTRUE) return false;
  if (xSemaphoreTake(logMutex, 0) != pdTRUE) {
    xSemaphoreGive(dragMutex);
    return false;
  }
  if (xSemaphoreTake(navLogMutex, 0) != pdTRUE) {
    xSemaphoreGive(logMutex);
    xSemaphoreGive(dragMutex);
    return false;
  }
  sdReady = true;
  sdLost = false;
  sdRetryGapMs = SD_RETRY_MIN_MS;
  // Сброс перед открытием: иначе пауза неудачного open() из прошлого сеанса
  // отложит открытие журнала на SD_OPEN_RETRY_MS.
  logOpenRetryAt = 0;
  navOpenRetryAt = 0;
  resetWriteFails();
  ensureLogOpen();
  ensureNavLogOpen();
  // Неудачный open() во время самого монтирования ещё не значит, что карта
  // пропала (файл мог быть занят), — счёт начинаем после него.
  resetWriteFails();
  xSemaphoreGive(navLogMutex);
  xSemaphoreGive(logMutex);
  // Каталог заездов перечисляем уже без журнальных мьютексов: скан каталога
  // занимает десятки мс, и elmTask не должен всё это время ждать записи строки.
  initDragDir();
  xSemaphoreGive(dragMutex);
  return true;
}

static void scheduleSdRetry() {
  sdRetryAt = millis() + sdRetryGapMs;
  sdRetryGapMs = sdRetryGapMs < SD_RETRY_MAX_MS ? sdRetryGapMs * 2 : SD_RETRY_MAX_MS;
}

// Монтирование карты — отдельной короткоживущей задачей на core 0, как подъём
// AP в web.cpp: неудачный mount на пустом слоте занимает сотни миллисекунд, а
// UI-задача в это время не должна ждать диск. Задача меняет только SD_MMC и
// флаги результата; всё, что трогает File и каталоги, делает UI-задача.
// Результат передаётся под спинлоком: флаги читаются с другого ядра, и
// последовательность «результат, затем свобода» без барьера не гарантирована.
static volatile uint8_t mountState = 0;  // 0 — задача не запущена, 1 — идёт mount
static volatile int8_t mountResult = -1;  // -1 — нет результата, 0 — неудача, 1 — успех
static portMUX_TYPE mountMux = portMUX_INITIALIZER_UNLOCKED;

static void sdMountTask(void*) {
  const bool ok = mountCard();
  portENTER_CRITICAL(&mountMux);
  mountResult = ok ? 1 : 0;
  mountState = 0;
  portEXIT_CRITICAL(&mountMux);
  vTaskDelete(nullptr);
}

// Строка BOOT пишется один раз за загрузку — при первом успешном монтировании,
// а не в setup(): карта может появиться и через минуту, и тогда отметка
// загрузки всё равно попадёт в журнал (с текущим счётчиком попыток).
static bool bootLogged = false;

static void logBootOnce() {
  if (bootLogged) return;
  bootLogged = true;
  storage_log("BOOT");
}

void storage_init() {
  prefs.begin(NS, false);  // Namespace на чтение/запись
  if (!logMutex) logMutex = xSemaphoreCreateMutex();
  if (!dragMutex) dragMutex = xSemaphoreCreateMutex();
  if (!navLogMutex) navLogMutex = xSemaphoreCreateMutex();
  bootCount = prefs.getUInt(KEY_LOG_BOOT, 0) + 1;
  prefs.putUInt(KEY_LOG_BOOT, bootCount);

  // Монтирование не делаем здесь: на пустом слоте оно занимает до секунды, а
  // setup() не должен ждать диск. Первый такт loop() запустит sdmount на core 0,
  // и дальше всё идёт обычным путём — как при карте, вставленной на ходу.
  sdRetryGapMs = SD_RETRY_MIN_MS;
  sdRetryAt = millis();
}

// Закрывает файл канала, который выключили. Вызывается из storage_set_log_flags()
// и, если мьютекс был занят, повторно из storage_loop(): иначе дескриптор
// остался бы на карте до перезагрузки. Мьютексы берём только если свободны:
// вызов идёт из UI-задачи, и ждать залипшего писателя ей нельзя.
static void closeDisabledLogFiles() {
  if (!logElmOn && logFileOpen && logMutex && xSemaphoreTake(logMutex, 0) == pdTRUE) {
    logFile.flush();
    logFile.close();
    logFileOpen = false;
    xSemaphoreGive(logMutex);
  }
  if (!logNavOn && navLogFileOpen && navLogMutex && xSemaphoreTake(navLogMutex, 0) == pdTRUE) {
    navLogFile.flush();
    navLogFile.close();
    navLogFileOpen = false;
    xSemaphoreGive(navLogMutex);
  }
}

// Раз в такт loop(): забрать результат фонового монтирования, заметить пропажу
// карты и, если её нет, запустить следующую попытку по таймеру.
void storage_loop() {
  if (!logMutex) return;

  // Запись выключили, но закрыть файл сразу не удалось (писатель держал
  // мьютекс) — добираем здесь: иначе дескриптор останется открытым до
  // перезагрузки, и вынутая карта не будет замечена.
  closeDisabledLogFiles();

  // Результат фоновой задачи забираем под спинлоком: mountState и mountResult
  // пишутся на другом ядре.
  portENTER_CRITICAL(&mountMux);
  const int8_t result = mountResult;
  const bool busy = mountState != 0;
  mountResult = -1;
  portEXIT_CRITICAL(&mountMux);

  if (result >= 0) {
    if (result == 1) {
      sdMounted = true;
      if (!attachCard()) {
        // Мьютекс занят залипшим писателем. SD_MMC.end() здесь нельзя: файлы
        // на карте ещё открыты, и снятие FATFS под работающим fwrite — это
        // разыменование освобождённого состояния. Просто повторим позже:
        // mount уже поднят, begin() звать не нужно (см. ветку sdMounted ниже).
        scheduleSdRetry();
        return;
      }
      logBootOnce();
      storage_log("SD mount ok");
    } else {
      scheduleSdRetry();
    }
    return;
  }

  if (sdReady) {
    if (sdLost) {
      // Писатель мог упереться не в пропажу карты, а в её заполнение или в
      // read-only: тогда mount снимать нельзя (цикл mount/unmount). Точную
      // причину писатель кладёт в sdLastErr; f_getfree — запасной путь, если
      // VFS не выставил errno (у open() он тоже может остаться пустым).
      const int err = sdLastErr;
      const bool fullOrReadOnly =
          (err == ENOSPC || err == EACCES) || (err == 0 && cardNearlyFull());
      if (fullOrReadOnly) {
        resetWriteFails();  // обнуляет и sdFullUntil — ставим паузу после него
        sdFullUntil = millis() + SD_FULL_RETRY_MS;
        sdLost = false;
        return;
      }
      detachCard();  // может не взять мьютекс — повторим на следующем такте
    }
    return;
  }

  if (busy) return;
  if ((int32_t)(millis() - sdRetryAt) < 0) return;

  // Карта смонтирована, но журналы не открыты: mount не повторяем, только
  // attach. Повторный begin() при живом mount вернул бы true, а end() под
  // открытыми файлами недопустим.
  if (sdMounted) {
    if (attachCard()) {
      logBootOnce();
      storage_log("SD mount ok");
    } else {
      scheduleSdRetry();
    }
    return;
  }

  portENTER_CRITICAL(&mountMux);
  mountState = 1;
  mountResult = -1;
  portEXIT_CRITICAL(&mountMux);
  if (xTaskCreatePinnedToCore(sdMountTask, "sdmount", 8192, nullptr, 1, nullptr, 0) != pdPASS) {
    portENTER_CRITICAL(&mountMux);
    mountState = 0;
    portEXIT_CRITICAL(&mountMux);
    scheduleSdRetry();
  }
}

bool storage_sd_ready() { return sdReady; }

// Выключенный канал сразу отпускает свой файл: иначе дескриптор останется на
// карте до перезагрузки, а при интенсивной записи (ANCS) данные продолжали бы
// копиться в буфере FAT.
void storage_set_log_flags(bool elm, bool nav) {
  const bool elmChanged = (elm != logElmOn);
  const bool navChanged = (nav != logNavOn);
  logElmOn = elm;
  logNavOn = nav;
  // При включении время следующей попытки open() обнуляем: иначе пауза
  // SD_OPEN_RETRY_MS от прошлой неудачи отложит открытие файла.
  if (elmChanged) logOpenRetryAt = 0;
  if (navChanged) navOpenRetryAt = 0;
  closeDisabledLogFiles();
  // Маркер включения: строки BOOT в этом сеансе могло не быть (журнал был
  // выключен при монтировании), и без отметки непонятно, где началась запись.
  if (elmChanged && elm) storage_log("LOGS elm on");
  if (navChanged && nav) storage_nav_log("LOGS nav on");
}

// Ответ на `logs`/`log on|off`/`nlog on|off`: одно состояние на всех, чтобы
// из терминала было видно и мастер, и подканалы.
static void printLogFlags() {
  Serial.printf("LOGS master=%s elm=%s nav=%s (drag always on)\r\n",
                gSettings.logsEnabled ? "on" : "off", gSettings.logElm ? "on" : "off",
                gSettings.logNav ? "on" : "off");
}

// Короткая подпись состояния карты для экрана About и веба: «32 GB» или
// «NO CARD». Размер берём у карты, а не у FAT: cardSize() доступен даже без
// подсчёта свободных кластеров и не сканирует таблицу размещения.
String storage_sd_label() {
  if (!sdReady) return String("NO CARD");
  const uint64_t mb = SD_MMC.cardSize() / (1024ULL * 1024ULL);
  if (!mb) return String("NO CARD");  // mount снят между проверкой и запросом
  char buf[24];
  if (mb >= 1024) {
    snprintf(buf, sizeof(buf), "%u GB", (unsigned)((mb + 512) / 1024));
  } else {
    snprintf(buf, sizeof(buf), "%u MB", (unsigned)mb);
  }
  return String(buf);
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

String storage_get_no_multi_elm() { return prefs.getString(KEY_ELM_NO_MULTI, ""); }
void storage_save_no_multi_elm(const String &addr) {
  if (addr.length()) prefs.putString(KEY_ELM_NO_MULTI, addr);
}

int storage_get_no_multi_proto() {
  uint32_t v = prefs.getUInt(KEY_ELM_NO_MULTI_PROTO, 0xFFFFFFFFu);
  return v <= 4u ? (int)v : -1;
}

void storage_save_no_multi_proto(uint8_t idx) {
  prefs.putUInt(KEY_ELM_NO_MULTI_PROTO, idx);
}

String storage_get_fuel_no_pid_elm() { return prefs.getString(KEY_FUEL_NO_PID, ""); }
void storage_save_fuel_no_pid_elm(const String &addr) {
  // Пустая строка — явная очистка записи (команда `fuel reset`), поэтому
  // проверки на длину здесь нет, в отличие от last_elm: стереть нужно уметь.
  prefs.putString(KEY_FUEL_NO_PID, addr);
}

// Протокол, на котором выяснилось отсутствие 015E/0110. Как и у multi-PID,
// запись действительна только для него: на другом протоколе ЭБУ может отвечать
// иначе, и тогда перебор нужно пройти заново. -1 = записи нет.
int storage_get_fuel_no_pid_proto() {
  uint32_t v = prefs.getUInt(KEY_FUEL_NO_PID_PROTO, 0xFFFFFFFFu);
  return v <= 4u ? (int)v : -1;
}

void storage_save_fuel_no_pid_proto(uint8_t idx) {
  prefs.putUInt(KEY_FUEL_NO_PID_PROTO, idx);
}

// Рабочий протокол ELM (индекс в таблице драйвера), -1 = ещё не определён.
// Нужен, чтобы следующая загрузка начинала перебор с него, а не с CAN.
int storage_get_last_elm_proto() {
  uint32_t v = prefs.getUInt(KEY_LAST_ELM_PROTO, 0xFFFFFFFFu);
  return v <= 4u ? (int)v : -1;
}

void storage_save_last_elm_proto(uint8_t idx) {
  prefs.putUInt(KEY_LAST_ELM_PROTO, idx);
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
  if (!logMutex || !sdReady || sdLost || !logElmOn) return;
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
  // Ротацию пробуем даже на заполненной карте: rename/remove места не требуют,
  // а освободившийся prev-файл даёт писать дальше.
  rotateLogIfNeeded();
  if (logFileOpen && !sdWriteBlocked()) {
    const uint32_t t = millis();
    char full[224];  // line[167] + префикс bN tSSSSSS.mmm + запас
    const int n = snprintf(full, sizeof(full), "b%lu t%lu.%03lu %s", (unsigned long)bootCount,
                           (unsigned long)(t / 1000), (unsigned long)(t % 1000), line);
    // Неудачная запись = карта заполнена или её вынули. Файл закрываем сами,
    // а разбирается с потерей карты storage_loop() в UI-задаче: здесь нельзя
    // снимать mount, пока другие задачи держат свои файлы на той же карте.
    // println() возвращает число записанных байт, поэтому ловим и обрезанную
    // запись: диск заполнен или карта пропала посреди строки.
    const size_t wrote = logFile.println(full);
    // errno читаем только при оборванной записи: при сбое самого snprintf
    // причина не в карте, и старый errno классифицировал бы её неверно.
    const int err = (n > 0 && wrote < (size_t)n) ? errno : 0;
    if (n <= 0 || wrote < (size_t)n) {
      logFile.close();
      logFileOpen = false;
      noteWrite(false, err);
    } else {
      logFileBytes += wrote;
      noteWrite(true);
    }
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
  if (!sdReady || !path) return 0;
  if (!SD_MMC.exists(path)) return 0;
  File f = SD_MMC.open(path, "r");
  if (!f) return 0;
  const size_t n = f.size();
  f.close();
  return n;
}

// Логическая длина журнала: сначала старый файл, затем текущий.
size_t storage_log_size() {
  if (!logMutex || !sdReady) return 0;
  xSemaphoreTake(logMutex, portMAX_DELAY);
  // Перепроверяем под мьютексом: detachCard() снимает mount и меняет флаг
  // только с ним же в руках, поэтому здесь значение согласовано с состоянием FS.
  if (!sdReady) {
    xSemaphoreGive(logMutex);
    return 0;
  }
  size_t n = fileSize(LOG_PREV_PATH);
  if (logFileOpen) {
    n += logFileBytes;  // считаем сами: stat() на FAT дороже, чем счётчик
  } else {
    n += fileSize(LOG_PATH);
  }
  xSemaphoreGive(logMutex);
  return n;
}

// Порционное чтение с переходом через границу двух файлов.
size_t storage_read_log(char* buf, size_t len, size_t offset) {
  if (!logMutex || !sdReady || !buf || !len) return 0;
  xSemaphoreTake(logMutex, portMAX_DELAY);
  if (!sdReady) {  // mount мог быть снят между проверкой и мьютексом
    xSemaphoreGive(logMutex);
    return 0;
  }
  if (logFileOpen) logFile.flush();  // читатель должен видеть последние строки
  const size_t prevSize = fileSize(LOG_PREV_PATH);
  const size_t curSize = logFileOpen ? logFileBytes : fileSize(LOG_PATH);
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
    File f = SD_MMC.open(path, "r");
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
  if (!logMutex || !sdReady) return;
  xSemaphoreTake(logMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(logMutex);
    return;
  }
  if (logFileOpen) {
    logFile.close();
    logFileOpen = false;
    logFileBytes = 0;
  }
  SD_MMC.remove(LOG_PATH);
  SD_MMC.remove(LOG_PREV_PATH);
  xSemaphoreGive(logMutex);
}

// --- Функции журнала навигации (объявления механики выше, у rotate) ----------

void storage_nav_log_v(const char* fmt, va_list ap) {
  if (!navLogMutex || !sdReady || sdLost || !logNavOn) return;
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
  rotateNavLogIfNeeded();  // на заполненной карте ротация освобождает prev
  if (navLogFileOpen && !sdWriteBlocked()) {
    const uint32_t t = millis();
    char full[540];
    const int n = snprintf(full, sizeof(full), "b%lu t%lu.%03lu %s", (unsigned long)bootCount,
                           (unsigned long)(t / 1000), (unsigned long)(t % 1000), line);
    const size_t wrote = navLogFile.println(full);
    const int err = (n > 0 && wrote < (size_t)n) ? errno : 0;
    if (n <= 0 || wrote < (size_t)n) {
      navLogFile.close();
      navLogFileOpen = false;
      noteWrite(false, err);
    } else {
      navLogFileBytes += wrote;
      noteWrite(true);
    }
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
  if (!sdReady || !path) return 0;
  if (!SD_MMC.exists(path)) return 0;
  File f = SD_MMC.open(path, "r");
  if (!f) return 0;
  const size_t n = f.size();
  f.close();
  return n;
}

size_t storage_nav_log_size() {
  if (!navLogMutex || !sdReady) return 0;
  xSemaphoreTake(navLogMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(navLogMutex);
    return 0;
  }
  size_t n = navFileSize(NAV_LOG_PREV_PATH);
  if (navLogFileOpen) {
    n += navLogFileBytes;
  } else {
    n += navFileSize(NAV_LOG_PATH);
  }
  xSemaphoreGive(navLogMutex);
  return n;
}

size_t storage_read_nav_log(char* buf, size_t len, size_t offset) {
  if (!navLogMutex || !sdReady || !buf || !len) return 0;
  xSemaphoreTake(navLogMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(navLogMutex);
    return 0;
  }
  if (navLogFileOpen) navLogFile.flush();
  const size_t prevSize = navFileSize(NAV_LOG_PREV_PATH);
  const size_t curSize = navLogFileOpen ? navLogFileBytes : navFileSize(NAV_LOG_PATH);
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
    File f = SD_MMC.open(path, "r");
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
  if (!navLogMutex || !sdReady) return;
  xSemaphoreTake(navLogMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(navLogMutex);
    return;
  }
  if (navLogFileOpen) {
    navLogFile.close();
    navLogFileOpen = false;
    navLogFileBytes = 0;
  }
  SD_MMC.remove(NAV_LOG_PATH);
  SD_MMC.remove(NAV_LOG_PREV_PATH);
  xSemaphoreGive(navLogMutex);
}

// --- Подробные данные заезда -------------------------------------------------

void storage_drag_begin(uint16_t target, uint32_t startMs) {
  if (!dragMutex || !sdReady || sdLost || sdWriteBlocked()) return;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (!sdReady) {  // mount сняли между проверкой и мьютексом
    xSemaphoreGive(dragMutex);
    return;
  }
  if (dragFile) {
    dragFile.close();
    dragFile = File();
  }
  dragSeq++;
  prefs.putUInt(KEY_DRAG_RUN_SEQ, dragSeq);

  char name[64];
  snprintf(name, sizeof(name), "%04u_t%u_b%lu.csv", (unsigned)dragSeq,
           (unsigned)target, (unsigned long)bootCount);
  dragFile = SD_MMC.open(dragPath(name).c_str(), "w");
  bool opened = false;
  int dragOpenErr = dragFile ? 0 : errno;  // причина отказа open(), пока свежая
  if (dragFile) {
    char meta[96];
    snprintf(meta, sizeof(meta), "# target=%u boot=%lu start_ms=%lu", (unsigned)target,
             (unsigned long)bootCount, (unsigned long)startMs);
    static const char* header = "t_ms,tx_ms,rx_ms,rpm,speed_kmh,event,total_cs,splits";
    // println() возвращает число байт вместе с CRLF: если оно меньше длины
    // строки, запись оборвалась — карта пропала или заполнена.
    const bool metaOk = dragFile.println(meta) >= strlen(meta);
    const bool headOk = dragFile.println(header) >= strlen(header);
    opened = metaOk && headOk;
    // errno до close(): причина отказа нужна до того, как файл закроют.
    dragOpenErr = opened ? 0 : errno;
    dragFile.flush();  // метаданные должны пережить выдёргивание питания
    if (!opened) {
      dragFile.close();
      dragFile = File();
      dragCacheValid = false;  // файл мог остаться пустым — перечитаем каталог
    }
  }
  // open() на исправной карте тоже может не удаться (нет места, битый каталог):
  // это такая же потеря карты, как и неудачная запись.
  noteWrite(opened, dragOpenErr);

  // Оставляем только последние заезды: список в вебе не должен расти, а
  // старые CSV на карте всё равно никому не нужны. Каталог не перечисляем —
  // список уже в кэше, а его изменение здесь известно точно.
  if (dragFile) {
    dragListCached();
    dragCache.push_back(String(name));
    std::sort(dragCache.begin(), dragCache.end());
    while (dragCache.size() > DRAG_MAX_FILES) {
      SD_MMC.remove(dragPath(dragCache.front()).c_str());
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
    const int n = snprintf(line, sizeof(line), "%lu,%lu,%lu,%d,%d,%s,,", (unsigned long)tMs,
                           (unsigned long)txMs, (unsigned long)rxMs, rpm, speed,
                           event ? event : "S");
    // Как и в журналах: неудачная запись значит, что карты больше нет.
    // Закрываем дескриптор, разбор пропажи делает storage_loop().
    const size_t wrote = dragFile.println(line);
    const int err = (n > 0 && wrote < (size_t)n) ? errno : 0;
    if (n <= 0 || wrote < (size_t)n) {
      dragFile.close();
      dragFile = File();
      noteWrite(false, err);
    } else {
      noteWrite(true);
    }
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
    const int n = snprintf(line, sizeof(line), "0,0,0,0,0,%s,%lu,%s", event,
                           (unsigned long)totalCs, splits ? splits : "");
    const size_t wrote = dragFile.println(line);
    const int err = (n > 0 && wrote < (size_t)n) ? errno : 0;
    dragFile.flush();
    dragFile.close();
    dragFile = File();
    noteWrite(n > 0 && wrote >= (size_t)n, err);
  }
  xSemaphoreGive(dragMutex);
}

void storage_drag_reset() {
  if (!dragMutex || !sdReady) return;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(dragMutex);
    return;
  }
  if (dragFile) {
    String name = dragFile.name();
    int slash = name.lastIndexOf('/');
    if (slash >= 0) name = name.substring(slash + 1);
    dragFile.close();
    dragFile = File();
    if (name.length()) {
      SD_MMC.remove(dragPath(name).c_str());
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
  if (!dragMutex || !sdReady) return 0;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(dragMutex);
    return 0;
  }
  const size_t n = dragListCached().size();
  xSemaphoreGive(dragMutex);
  return n;
}

String storage_drag_name(size_t index) {
  if (!dragMutex || !sdReady) return String();
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(dragMutex);
    return String();
  }
  const std::vector<String>& files = dragListCached();
  String name = index < files.size() ? files[index] : String();
  xSemaphoreGive(dragMutex);
  return name;
}

size_t storage_drag_size_named(const String& name) {
  if (!name.length() || !dragMutex || !sdReady) return 0;
  // Тот же мьютекс, что и у записи: иначе размер активного заезда читался бы без
  // flush() и веб обрезал бы CSV на первом же незаписанном байте.
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(dragMutex);
    return 0;
  }
  if (dragFile) dragFile.flush();
  File f = SD_MMC.open(dragPath(name).c_str(), "r");
  const size_t n = f ? f.size() : 0;
  if (f) f.close();
  xSemaphoreGive(dragMutex);
  return n;
}

size_t storage_drag_read_named(const String& name, char* buf, size_t len, size_t offset) {
  if (!dragMutex || !sdReady || !name.length() || !buf || !len) return 0;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(dragMutex);
    return 0;
  }
  if (dragFile) dragFile.flush();  // незавершённый заезд тоже читаем полностью
  File f = SD_MMC.open(dragPath(name).c_str(), "r");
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
  if (!sdReady) {
    xSemaphoreGive(dragMutex);
    return false;
  }
  if (dragFile) dragFile.flush();
  File f = SD_MMC.open(dragPath(name).c_str(), "r");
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
  if (!dragMutex || !sdReady || !name.length()) return;
  // Имя приходит из веб-формы: не даём выйти за каталог /drag.
  if (name.indexOf('/') >= 0 || name.indexOf('\\') >= 0 || !name.endsWith(".csv")) return;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(dragMutex);
    return;
  }
  if (dragFile && String(dragFile.name()) == dragPath(name)) {
    dragFile.close();
    dragFile = File();
  }
  SD_MMC.remove(dragPath(name).c_str());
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
  if (!dragMutex || !sdReady) return;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(dragMutex);
    return;
  }
  if (dragFile) {
    dragFile.close();
    dragFile = File();
  }
  File dir = SD_MMC.open(DRAG_DIR);
  if (dir) {
    while (true) {
      File f = dir.openNextFile();
      if (!f) break;
      String n = f.name();
      const int slash = n.lastIndexOf('/');
      if (slash >= 0) n = n.substring(slash + 1);
      f.close();
      if (n.endsWith(".csv")) SD_MMC.remove(dragPath(n).c_str());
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
    Serial.println("ELM log: empty or microSD unavailable");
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
  Serial.println("Commands: log - tail, log all - full, log/nlog/logs on|off - recording, clear - reset, sim - test data, trip [reset] - trip counters, nav - ANCS, scr - screenshot, help - hint");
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
    Serial.println("NAV log: empty or microSD unavailable");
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

// Дополнительно для скриптов и скриншотов: `sd` печатает состояние карты и
// список файлов в корне — так проверяется, что TF-слот реально смонтирован.
static void dumpSdState() {
  if (!sdReady) {
    Serial.println("SD: not mounted (no card or mount failed)");
    return;
  }
  // Открытые журналы держат данные в буфере FAT: без flush() листинг покажет
  // 0 байт у только что записанного файла, и это читается как «не пишется».
  if (logMutex && xSemaphoreTake(logMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (logFileOpen) logFile.flush();
    xSemaphoreGive(logMutex);
  }
  if (navLogMutex && xSemaphoreTake(navLogMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (navLogFileOpen) navLogFile.flush();
    xSemaphoreGive(navLogMutex);
  }
  if (dragMutex && xSemaphoreTake(dragMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (dragFile) dragFile.flush();
    xSemaphoreGive(dragMutex);
  }
  Serial.printf("SD: mounted, card %lu MB, used %lu MB\n",
                (unsigned long)(SD_MMC.cardSize() / (1024ULL * 1024ULL)),
                (unsigned long)(SD_MMC.usedBytes() / (1024ULL * 1024ULL)));
  File dir = SD_MMC.open("/");
  if (!dir) return;
  while (true) {
    File f = dir.openNextFile();
    if (!f) break;
    Serial.printf("  %-24s %10lu%s\n", f.name(), (unsigned long)f.size(),
                  f.isDirectory() ? "/" : "");
    f.close();
  }
  dir.close();

  // Заезды лежат в подкаталоге, и без этой части `sd` выглядел так, будто CSV
  // не создаются: в корне виден только сам каталог /drag с нулевым размером.
  File drag = SD_MMC.open(DRAG_DIR);
  if (!drag) return;
  Serial.println("  /drag:");
  while (true) {
    File f = drag.openNextFile();
    if (!f) break;
    const char* n = f.name();
    const char* slash = strrchr(n, '/');
    Serial.printf("    %-22s %10lu\n", slash ? slash + 1 : n, (unsigned long)f.size());
    f.close();
  }
  drag.close();
}

// Печать расхода в строке `trip`: источник (измерение или модель), текущие
// литры в час и накопленное. Без источника калибровку не с чем сверять —
// непонятно, «модель занижает» или «модель вообще не работает».
static void printFuelState() {
  Serial.printf("FUEL calib=%.3f tier=%s lph=%.2f total=%.1f ml dist=%lu m\n",
                fuel_model_calib() / 1000.0, trip_fuel_tier_name(),
                (double)trip_fuel_lph(), (double)(trip_fuel_ml()),
                (unsigned long)trip_fuel_dist_m());
  // Запись «на этом адаптере нет 015E/0110»: без неё не понять, почему прибор
  // сразу идёт на 0104 или, наоборот, каждый раз тратит ~30 с на перебор.
  const int proto = storage_get_fuel_no_pid_proto();
  Serial.printf("FUEL no_pid_elm=%s proto=%d\n",
                storage_get_fuel_no_pid_elm().c_str(), proto);
}

// Счётчики текущей поездки для сценариев симуляции: скрипт не может открыть
// экран глазами, а по этим строкам видно, что реально накопилось.
static void printTripStats() {
  const TripStats st = trip_stats();
  // Пробег печатается тем же правилом, что и на экране: до 100 км — три целых
  // разряда и десятая («000.9» для 996 м), дальше — целые километры («9999»).
  // Иначе 996 м выглядят в консоли как «1.00 km», а на экране как «000.9 km», и
  // сверка сценария идёт с расхождением. Десятая — это (м % 1000) / 100, а не
  // м / 100: второе дало бы десятки километров под видом десятых («009.9»).
  char dist[16];
  if (st.distance_m < 100000u) {
    snprintf(dist, sizeof(dist), "%03u.%u", (unsigned)(st.distance_m / 1000u),
             (unsigned)((st.distance_m % 1000u) / 100u));
  } else {
    snprintf(dist, sizeof(dist), "%u", (unsigned)(st.distance_m / 1000u));
  }
  // Средний расход — тоже как на экране: прочерк, пока он неизвестен.
  char fuel[16];
  if (st.fuel_dist_m < 100u || !st.hasFuel) {
    snprintf(fuel, sizeof(fuel), "--");
  } else {
    snprintf(fuel, sizeof(fuel), "%u.%u", (unsigned)(st.avg_l100_x10 / 10u),
             (unsigned)(st.avg_l100_x10 % 10u));
  }
  // Температура и напряжение — с теми же прочерками, что на экране: иначе
  // «нет данных» печаталось бы как `maxcool=-1000 minvolt=0.0`, и по строке
  // нельзя было бы отличить отсутствие сэмплов от настоящего нуля.
  char cool[8];
  if (st.max_coolant <= COOLANT_NO_DATA) {
    snprintf(cool, sizeof(cool), "--");
  } else {
    snprintf(cool, sizeof(cool), "%d", (int)st.max_coolant);
  }
  char volt[8];
  if (st.min_volt_dv == 0) {
    snprintf(volt, sizeof(volt), "--");
  } else {
    snprintf(volt, sizeof(volt), "%u.%u", (unsigned)(st.min_volt_dv / 10u),
             (unsigned)(st.min_volt_dv % 10u));
  }
  Serial.printf("TRIP dist=%s km (%lu m) time=%u:%02u:%02u avg=%u km/h "
                "maxspd=%u maxrpm=%u maxcool=%s minvolt=%s fuel=%s l/100km\n",
                dist, (unsigned long)st.distance_m,
                (unsigned)(st.engine_ms / 3600000u),
                (unsigned)((st.engine_ms / 60000u) % 60u),
                (unsigned)((st.engine_ms / 1000u) % 60u),
                (unsigned)st.avg_speed, (unsigned)st.max_speed,
                (unsigned)st.max_rpm, cool, volt, fuel);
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
        // `log on|off` переключает канал, `log`/`log all` — выгрузка.
        if (strcmp(arg, "on") == 0 || strcmp(arg, "off") == 0) {
          settings_set_log_channel(&gSettings.logElm, strcmp(arg, "on") == 0);
          printLogFlags();
        } else {
          storage_dump_log_serial(strcmp(arg, "all") == 0);
        }
      } else if (strcmp(verb, "nlog") == 0) {
        // Отдельный глагол, потому что `nav ...` целиком принадлежит ANCS.
        if (strcmp(arg, "on") == 0 || strcmp(arg, "off") == 0) {
          settings_set_log_channel(&gSettings.logNav, strcmp(arg, "on") == 0);
          printLogFlags();
        } else {
          Serial.println("usage: nlog on|off");
        }
      } else if (strcmp(verb, "logs") == 0) {
        if (strcmp(arg, "on") == 0 || strcmp(arg, "off") == 0) {
          settings_set_logs_enabled(strcmp(arg, "on") == 0);
          printLogFlags();
        } else {
          printLogFlags();
        }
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
          Serial.println("usage: view dash|trip|drag|diag|nav|phone|elm|about");
        }
      } else if (strcmp(verb, "trip") == 0) {
        // Счётчики поездки: `trip` — напечатать, `trip reset` — обнулить.
        // Нужно для сценариев симуляции: сброс жестом удержания скрипту
        // недоступен, а распечатка показывает, что реально накопилось в NVS,
        // без чтения экрана глазами.
        if (strcmp(arg, "reset") == 0) {
          trip_reset();
          Serial.println("trip: reset");
        } else {
          printTripStats();
        }
      } else if (strcmp(verb, "fuel") == 0) {
        // Калибровка и диагностика модели расхода (src/fuel_model.cpp).
        // `fuel k=1.34` — множитель из сверки по баку: залили полный, trip
        // reset, проехали D км, залили L литров, фактический 100·L/D поделили
        // на показанный прибором. `fuel` без аргумента печатает состояние.
        if (arg[0] == 'k' && arg[1] == '=') {
          // arg собран по одному символу, обрезан до 7 знаков и приведён к
          // нижнему регистру. Дробную часть из него не восстановить, поэтому
          // множитель читаем заново из исходной строки после '='.
          const char* eq = strchr(line, '=');
          const float k = eq ? (float)atof(eq + 1) : 1.0f;
          const uint16_t permille = (uint16_t)lroundf(k * 1000.0f);
          fuel_model_set_calib(permille);
          Serial.printf("fuel: calib=%.3f\n", fuel_model_calib() / 1000.0f);
        } else if (strcmp(arg, "reset") == 0) {
          // Сброс кэша «этот адаптер не отдаёт 015E/0110». Нужен после смены
          // адаптера или прошивки ЭБУ, чтобы перебор PID прошёл заново.
          // NVS чистим здесь, а сам автомат опроса возвращаем к началу через
          // elm_reset_fuel_poll(): без этого fuelPoll остался бы FUEL_OFF до
          // переподключения, и команда не давала бы того, что обещает.
          storage_save_fuel_no_pid_elm("");
          storage_save_fuel_no_pid_proto(0xFF);
          elm_reset_fuel_poll();
          Serial.println("fuel: no_pid cache cleared, poll reset");
        } else {
          printFuelState();
        }
      } else if (strcmp(verb, "sd") == 0) {
        dumpSdState();
      } else if (strcmp(verb, "help") == 0 || strcmp(verb, "h") == 0) {
        Serial.println("Commands: log, log all, log on|off, nlog on|off, logs [on|off], clear, "
                       "sd - card state, sim (rpm/spd/coolant/volt), sim off, trip [reset], "
                       "fuel [k=1.34|reset], nav help, view <screen>, scr - screenshot");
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
