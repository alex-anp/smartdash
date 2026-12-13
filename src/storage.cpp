/*
 * Хранилище: NVS (адрес ELM, счётчик загрузок) и microSD (журналы и заезды).
 *
 * Вся файловая часть лежит на внешней карте (4-bit SDMMC), поэтому журнал и
 * заезды переживают поездку, выключение питания и перезагрузку, а внутренний
 * флэш не изнашивается. При достижении 1 МБ текущий журнал становится
 * предыдущим, и начинается новый. Каталог заездов ограничен последними 20 CSV:
 * карта может быть большой, но старые заезды всё равно не нужны.
 *
 * Без карты прибор работает, но ничего не пишет: все функции журнала и
 * заездов молча выходят, пока карта не появится. Пропажу карты на ходу
 * ловит сама запись (неудачный println), а перемонтирование делает
 * storage_loop() в UI-задаче. Доступ из BLE-задачи и Serial/HTTP защищён
 * мьютексом.
 *
 * Журнал пишется асинхронно: задачи-источники кладут готовую строку в
 * FreeRTOS-очередь, а файл на карте трогает единственная loggerTask. Так
 * задача не ждёт ни мьютекса канала, ни FatFs на сбойной карте.
 */
#include "storage.h"
#include "config.h"
#include "perf.h"

#include <FS.h>
#include <SD_MMC.h>
#include <esp_core_dump.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <algorithm>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

static Preferences prefs;
// Карта смонтирована, и в неё можно писать. false — карты нет, она не
// смонтировалась или пропала на ходу; тогда запись молча пропускается.
static volatile bool sdReady = false;
// Карта смонтирована (SD_MMC.begin() прошёл), но файлы ещё не открыты:
// attachCard() не смог взять мьютекс у залипшего писателя. Отдельный флаг нужен,
// чтобы в этом случае не звать begin()/end() повторно под открытыми файлами.
static volatile bool sdMounted = false;
// Запись не удалась: карту вынули или она сбойная. Снимать mount/close()
// имеет право только UI-задача (storage_loop), потому что файлы на карте
// держат loggerTask и UI-задача (CSV заезда); писатель лишь закрывает свой
// дескриптор и ставит флаг.
static volatile bool sdLost = false;
// Запись журнала разрешена. Флаг приходит из настроек и читается писателями из
// разных задач, поэтому он volatile, а файл при выключении закрывает сама
// UI-задача: она же и меняет флаг.
static volatile bool logElmOn = true;
// Следующая попытка монтирования (millis) и пауза между ними с ростом до
// SD_RETRY_MAX_MS: без карты прибор не должен тратить на неудачный mount
// каждый такт loop().
static uint32_t sdRetryAt = 0;
static uint32_t sdRetryGapMs = SD_RETRY_MIN_MS;

// Неудачная запись: карта заполнена или её вынули. Пара сбоев подряд — ещё не
// повод снимать mount (FAT мог не найти места под кластер), а третья уже
// означает, что карты нет. Успешная запись сбрасывает счётчик. Счётчик общий
// для loggerTask (журналы) и UI-задачи (CSV заезда), поэтому меняется под
// спинлоком. Тот же спинлок защищает logDropped: её трогают все задачи-источники.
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

// Канал журнала: свой мьютекс, дескриптор и порог ротации.
//
// Файл держим открытым: open/close на каждую строку стоит десятки мс и заметно
// затягивает основной цикл (см. PERF period). Размер считаем сами: File::size()
// на FAT — это stat(), а порог ротации проверяется на каждой строке. Неудачный
// open не повторяем на каждой строке: open на FAT стоит миллисекунды.
struct LogChannel {
  SemaphoreHandle_t mutex = nullptr;
  QueueHandle_t queue = nullptr;      // очередь строк к loggerTask
  File file;
  bool open = false;
  size_t bytes = 0;
  uint32_t openRetryAt = 0;
  bool holdRotation = false;
  const char* path = nullptr;
  const char* prevPath = nullptr;
  uint32_t rotateBytes = 0;
  volatile bool* enabled = nullptr;   // выключатель канала из настроек
};

// Мьютекс канала отделяет писателя от выгрузки журнала: чтение в вебе не
// должно ловить строку в момент дописывания.
static LogChannel elmLog{nullptr, nullptr, File(), false, 0, 0, false,
                         "/elm.log", "/elm.prev.log", 1024 * 1024, &logElmOn};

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

// Вызывается только под мьютексом своего канала.
static void ensureLogOpen(LogChannel& ch) {
  if (ch.open || !sdReady || sdLost || !*ch.enabled) return;
  const uint32_t now = millis();
  if ((int32_t)(now - ch.openRetryAt) < 0) return;  // open() на FAT — миллисекунды
  ch.file = SD_MMC.open(ch.path, "a");
  // errno снимаем сразу после open(): причина отказа важна, пока она свежая.
  const int err = ch.file ? 0 : errno;
  ch.open = (bool)ch.file;
  if (!ch.open) {
    ch.openRetryAt = now + SD_OPEN_RETRY_MS;
    // Не смогли открыть файл на смонтированной карте — это тоже признак, что
    // карты уже нет (или она сбойная): три таких отказа подряд снимут mount.
    noteWrite(false, err);
    return;
  }
  // Размер существующего файла нужен, чтобы ротация сработала на уже большом
  // журнале, а не только после первого мегабайта за эту загрузку.
  ch.bytes = ch.file.size();
}

static void rotateLogIfNeeded(LogChannel& ch) {
  if (ch.holdRotation || !ch.open || ch.bytes < ch.rotateBytes) return;
  ch.file.close();
  ch.open = false;
  SD_MMC.remove(ch.prevPath);
  SD_MMC.rename(ch.path, ch.prevPath);
  ensureLogOpen(ch);
}

// --- Асинхронная запись журнала --------------------------------------------
//
// Задача-источник (elmTask, ancsTask, UI, веб, колбэки NimBLE) только
// форматирует строку и кладёт её в очередь; файл на карте трогает одна
// loggerTask. Раньше строка писалась прямо в источнике: мьютекс канала ждался
// до portMAX_DELAY, а сбойная карта держала fwrite до таймаута FatFs (10 с) —
// и вместе с писателем замирала UI-задача с тач-панелью. Теперь эти задержки
// ни одна задача-источник не наследует.
//
// Очередь ограничена и не блокирует никогда: при переполнении строка
// отбрасывается, счётчик потерь уходит в строку PERF. Время строки (tS.mmm)
// снимается в момент постановки в очередь, а не при записи: иначе отложенная
// запись соврала бы о времени события.
//
static const uint8_t LOG_QUEUE_DEPTH = 32;
// Пока задача спит, новая строка ждёт не дольше этого. Для журнала это
// незаметно, а просыпаться 50 раз в секунду на пустой очереди почти бесплатно.
static const uint32_t LOG_TASK_TICK_MS = 20;
// Буфер полной строки: префикс "bN tS.mmm " (~20 байт) плюс текст и CRLF.
static const size_t LOG_FULL_ELM = 224;

struct LogMsgElm {
  uint32_t tMs;
  char text[168];
};

// Счётчик отброшенных строк (переполнение очереди). Читается из perf.cpp.
static volatile uint32_t logDropped = 0;
// loggerTask извлёк сообщение, но ещё не дописал его: очередь уже пуста, а
// файл — нет. Без флага выгрузка может прочитать журнал между dequeue и
// записью и потерять последнюю строку.
static volatile bool logWriterBusy = false;

// Очередь и её хранилище. Память очереди — только внутренняя DRAM и никогда
// PSRAM: во время записи во флеш (NVS, OTA) кэш отключается, и обращение к
// PSRAM из другой задачи в этот момент роняет прибор. 6 КБ внутренней DRAM
// при свободных сотнях килобайт на это не влияет.
static StaticQueue_t elmQueueCtrl;
static void* elmQueueStore = nullptr;
static QueueHandle_t elmQueue = nullptr;

static void* logAlloc(size_t n) {
  return heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

// Переносы строк и табы в журнале заменяются на '|': одна строка файла — одно
// событие, иначе выгрузку в веб и разбор сценариями рвёт на куски.
static void sanitizeLogText(char* text, size_t cap) {
  for (size_t n = 0; n + 1 < cap && text[n]; ++n) {
    if (text[n] == '\r' || text[n] == '\n' || text[n] == '\t') text[n] = '|';
  }
}

// Строка уже отформатирована вызывающей задачей — здесь только файл.
static void writeLogLine(LogChannel& ch, const char* text, uint32_t tMs,
                         char* full, size_t fullCap) {
  if (!ch.mutex || !sdReady || sdLost || !*ch.enabled) return;
  xSemaphoreTake(ch.mutex, portMAX_DELAY);
  ensureLogOpen(ch);
  // Ротацию пробуем даже на заполненной карте: rename/remove места не требуют,
  // а освободившийся prev-файл даёт писать дальше.
  rotateLogIfNeeded(ch);
  if (ch.open && !sdWriteBlocked()) {
    const int n = snprintf(full, fullCap, "b%lu t%lu.%03lu %s", (unsigned long)bootCount,
                           (unsigned long)(tMs / 1000), (unsigned long)(tMs % 1000), text);
    // Неудачная запись = карта заполнена или её вынули. Файл закрываем сами,
    // а разбирается с потерей карты storage_loop() в UI-задаче: здесь нельзя
    // снимать mount, пока другие задачи держат свои файлы на той же карте.
    // println() возвращает число записанных байт, поэтому ловим и обрезанную
    // запись: диск заполнен или карта пропала посреди строки.
    const size_t wrote = ch.file.println(full);
    // errno читаем только при оборванной записи: при сбое самого snprintf
    // причина не в карте, и старый errno классифицировал бы её неверно.
    const int err = (n > 0 && wrote < (size_t)n) ? errno : 0;
    if (n <= 0 || wrote < (size_t)n) {
      ch.file.close();
      ch.open = false;
      noteWrite(false, err);
    } else {
      ch.bytes += wrote;
      noteWrite(true);
    }
  }
  xSemaphoreGive(ch.mutex);
}

// Форматирование и постановка в очередь.
template <typename Msg>
static void queueLog(LogChannel& ch, QueueHandle_t queue, const char* fmt, va_list ap) {
  if (!queue || !ch.mutex || !sdReady || sdLost || !*ch.enabled) return;
  Msg msg;
  va_list ap2;
  va_copy(ap2, ap);
  vsnprintf(msg.text, sizeof(msg.text), fmt, ap2);
  va_end(ap2);
  sanitizeLogText(msg.text, sizeof(msg.text));
  msg.tMs = millis();
  // Никогда не ждём: журнал не имеет права тормозить опрос OBD или тач.
  if (xQueueSend(queue, &msg, 0) != pdTRUE) {
    portENTER_CRITICAL(&sdFailMux);
    const uint32_t dropped = logDropped;
    logDropped = dropped + 1;  // ++ у volatile даёт предупреждение -Wvolatile
    portEXIT_CRITICAL(&sdFailMux);
  }
}

// Единственный писатель журнала. Приоритет 0 — ниже elmTask/ancsTask (1):
// радио и опрос OBD вытесняют запись, а не наоборот. Раньше эту же запись
// делал сам elmTask, и долгий fwrite замораживал BLE; теперь он лишь
// задерживает строки в очереди, а при переполнении они отбрасываются (drop).
static void loggerTask(void*) {
  LogMsgElm elm;
  char full[LOG_FULL_ELM];
  auto writeElm = [&]() {
    const uint32_t t = micros();
    writeLogLine(elmLog, elm.text, elm.tMs, full, LOG_FULL_ELM);
    perf_add(PERF_LOGW, micros() - t);
  };
  for (;;) {
    // Флаг поднимается ДО извлечения из очереди, и это принципиально: если
    // ставить его уже после xQueueReceive, между этими двумя шагами остаётся
    // окно, в котором строка покинула очередь, но ещё не попала в файл. В
    // этом окне drainLogQueue() увидел бы пустую очередь и опущенный флаг,
    // решил бы, что писать больше нечего, и выгрузка не досчиталась бы
    // последней строки — ровно то, от чего флаг и заводился.
    logWriterBusy = true;
    bool wrote = false;
    // Очередь дренажим до конца: за время записи одной строки могла
    // скопиться пачка (опрос OBD пишет сразу несколько строк при ошибке
    // протокола).
    while (xQueueReceive(elmQueue, &elm, 0) == pdTRUE) {
      writeElm();
      wrote = true;
    }
    logWriterBusy = false;
    // Работать нечего — спим. Просыпаться на пустой очереди 50 раз в секунду
    // дешевле, чем держать блокирующий приём: он поднял бы logWriterBusy на
    // всё время ожидания, и каждая выгрузка ждала бы полный такт впустую.
    if (!wrote) vTaskDelay(pdMS_TO_TICKS(LOG_TASK_TICK_MS));
  }
}

static void initLogQueues() {
  elmQueueStore = logAlloc(LOG_QUEUE_DEPTH * sizeof(LogMsgElm));
  if (!elmQueueStore) return;  // без очереди журнал просто молчит
  elmQueue = xQueueCreateStatic(LOG_QUEUE_DEPTH, sizeof(LogMsgElm),
                                (uint8_t*)elmQueueStore, &elmQueueCtrl);
  // Стек 6144: не только snprintf префикса, но и FatFs-запись (f_write →
  // SDMMC-драйвер). Раньше эту же цепочку тянула elmTask с теми же 6144.
  // Приоритет 0: запись журнала — самая низкая работа в системе, она уступает
  // и elmTask/ancsTask, и UI-задаче. Очередь при переполнении теряет строки,
  // но опрос OBD и тач не ждут диск.
  if (!elmQueue ||
      xTaskCreatePinnedToCore(loggerTask, "logger", 6144, nullptr, 0, nullptr, 0) != pdPASS) {
    // Очередь без читателя — это утечка строк и 100 мс ожидания в каждой
    // выгрузке. Лучше молчать совсем: канал остаётся выключенным.
    elmQueue = nullptr;
    elmLog.queue = nullptr;
    free(elmQueueStore);
    elmQueueStore = nullptr;
    return;
  }
  elmLog.queue = elmQueue;
}

// Дождаться, пока задача-писатель разберёт очередь, или истечь сроку. Нужно
// только явным выгрузкам (`log`, веб): без ожидания последние строки ещё лежат
// в очереди, и «журнал пуст» выглядит как ошибка. Вызывается из UI-задачи,
// поэтому срок короткий.
static void drainLogQueue(LogChannel& ch, uint32_t timeoutMs) {
  if (!ch.queue) return;
  const uint32_t start = millis();
  while (uxQueueMessagesWaiting(ch.queue) > 0 || logWriterBusy) {
    if ((uint32_t)(millis() - start) >= timeoutMs) return;
    vTaskDelay(1);
  }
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
  // maxOpenFiles: elm.log, активный CSV заезда, плюс чтение для веба.
  return SD_MMC.begin("/sdcard", false /*4-bit*/, false /*no format*/, SDMMC_FREQ_DEFAULT, 8);
}

static void closeFiles() {
  if (elmLog.open) {
    elmLog.file.close();
    elmLog.open = false;
  }
  if (dragFile) {
    dragFile.close();
    dragFile = File();
  }
}

// Оба мьютекса (журнал и файл заезда) берутся неблокирующе в одном порядке.
// Нужны обе операции: закрытие файлов при потере карты и открытие при
// монтировании. false — писатель занят, попытку повторяет следующий такт.
static bool lockAllFiles() {
  if (xSemaphoreTake(dragMutex, 0) != pdTRUE) return false;
  if (xSemaphoreTake(elmLog.mutex, 0) != pdTRUE) {
    xSemaphoreGive(dragMutex);
    return false;
  }
  return true;
}

static void unlockLogMutexes() { xSemaphoreGive(elmLog.mutex); }

static void unlockAllFiles() {
  unlockLogMutexes();
  xSemaphoreGive(dragMutex);
}

// Обработка «карта пропала»: закрыть файлы и снять mount. Только UI-задача —
// остальные писатели лишь закрывают свой дескриптор и ставят флаг sdLost.
// Мьютексы берём с нулевым ожиданием: писатель может застрять в fwrite на
// сбойной карте до таймаута FatFs (10 с), и UI-задача не должна его ждать.
// Если не все мьютексы свободны, возвращаем false и пробуем в следующем такте.
static bool detachCard() {
  if (!lockAllFiles()) return false;
  const bool wasReady = sdReady;
  closeFiles();
  sdReady = false;
  sdLost = false;
  resetWriteFails();
  // end() вызываем, пока мьютексы ещё у нас: так ни один писатель не может
  // открыть файл на файловой системе, которую прямо сейчас снимают.
  if (wasReady) SD_MMC.end();
  sdMounted = false;
  unlockAllFiles();
  sdRetryGapMs = SD_RETRY_MIN_MS;
  sdRetryAt = millis() + SD_RETRY_MIN_MS;
  return true;
}

// Карта смонтирована: открыть журналы и подготовить каталог заездов.
// attach вызывается сразу после успешного begin(), поэтому мьютексы свободны;
// всё равно берём их неблокирующе — UI-задача не должна ждать писателя.
static bool attachCard() {
  if (!lockAllFiles()) return false;
  sdReady = true;
  sdLost = false;
  sdRetryGapMs = SD_RETRY_MIN_MS;
  // Сброс перед открытием: иначе пауза неудачного open() из прошлого сеанса
  // отложит открытие журнала на SD_OPEN_RETRY_MS.
  elmLog.openRetryAt = 0;
  resetWriteFails();
  ensureLogOpen(elmLog);
  // Неудачный open() во время самого монтирования ещё не значит, что карта
  // пропала (файл мог быть занят), — счёт начинаем после него.
  resetWriteFails();
  unlockLogMutexes();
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

static const char* resetReasonText(esp_reset_reason_t r) {
  switch (r) {
  case ESP_RST_POWERON:   return "POWERON";
  case ESP_RST_EXT:       return "EXT_PIN";
  case ESP_RST_SW:        return "SW_RESTART";
  case ESP_RST_PANIC:     return "PANIC";
  case ESP_RST_INT_WDT:   return "INT_WDT";
  case ESP_RST_TASK_WDT:  return "TASK_WDT";
  case ESP_RST_WDT:       return "WDT";
  case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
  case ESP_RST_BROWNOUT:  return "BROWNOUT";
  case ESP_RST_SDIO:      return "SDIO";
  case ESP_RST_USB:       return "USB";
  case ESP_RST_JTAG:      return "JTAG";
  case ESP_RST_EFUSE:     return "EFUSE";
  case ESP_RST_PWR_GLITCH:return "PWR_GLITCH";
  case ESP_RST_CPU_LOCKUP:return "CPU_LOCKUP";
  case ESP_RST_UNKNOWN:
  default:                return "UNKNOWN";
  }
}

// Почему перезагрузились — читается один раз и запоминается.
//
// Панику ESP-IDF печатает в UART0 (CONFIG_ESP_CONSOLE_UART_DEFAULT), а у
// прибора консоль — USB CDC. Текст паники уходит в никуда, поэтому «прибор
// перезагрузился» до этой строки нельзя было отличить от «прошивка упала»:
// обе причины выглядели одинаково — экран гаснет и рисуется дашборд.
//
// esp_reset_reason() читается из RTC-регистра и переживает сброс, а coredump
// (CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH) хранит имя упавшей задачи и адрес.
// Вместе они делят причины на две группы:
//   PANIC/INT_WDT/TASK_WDT/CPU_LOCKUP — виновата прошивка (assert, стек, WDT);
//   BROWNOUT/PWR_GLITCH/POWERON      — виновато питание (просадка, контакт).
static esp_reset_reason_t bootReason = ESP_RST_UNKNOWN;
static bool bootReasonRead = false;

static esp_reset_reason_t currentBootReason() {
  if (!bootReasonRead) {
    bootReason = esp_reset_reason();
    bootReasonRead = true;
  }
  return bootReason;
}

const char* storage_reset_reason_text() { return resetReasonText(currentBootReason()); }
int storage_reset_reason_code() { return (int)currentBootReason(); }

// Паника оставляет в разделе coredump имя задачи и точку отказа. Проверять
// целостность — отдельное чтение флеша (десятки мс), поэтому только когда
// причина сброса действительно паническая: на штатной загрузке это лишнее.
// Тип summary объявлен в esp_core_dump.h только при включённом coredump во
// флеш в формате ELF — в этой сборке так и есть (sdkconfig), но условие
// повторяем, чтобы выключение coredump не ломало сборку.
#if CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH && CONFIG_ESP_COREDUMP_DATA_FORMAT_ELF
static void logPanicDetail() {
  size_t addr = 0, size = 0;
  if (esp_core_dump_image_get(&addr, &size) != ESP_OK) return;
  esp_core_dump_summary_t* sum =
      (esp_core_dump_summary_t*)logAlloc(sizeof(esp_core_dump_summary_t));
  if (!sum) return;
  if (esp_core_dump_get_summary(sum) == ESP_OK) {
    storage_log("PANIC task=%s pc=0x%08lx depth=%lu corrupt=%d",
                sum->exc_task, (unsigned long)sum->exc_pc,
                (unsigned long)sum->exc_bt_info.depth,
                (int)sum->exc_bt_info.corrupted);
    // Верхушка стека вызовов: по адресам из firmware.elf видно, кто упал.
    for (uint32_t i = 0; i < sum->exc_bt_info.depth && i < 6; i++) {
      storage_log("PANIC bt[%lu]=0x%08lx", (unsigned long)i,
                  (unsigned long)sum->exc_bt_info.bt[i]);
    }
  }
  free(sum);
}
#else
static void logPanicDetail() {}
#endif

static void logBootOnce() {
  if (bootLogged) return;
  bootLogged = true;
  storage_log("BOOT reason=%s(%d) sd=%d", resetReasonText(currentBootReason()),
              (int)currentBootReason(), sdReady ? 1 : 0);
  const esp_reset_reason_t why = currentBootReason();
  const bool crashy = why == ESP_RST_PANIC || why == ESP_RST_INT_WDT ||
                      why == ESP_RST_TASK_WDT || why == ESP_RST_WDT ||
                      why == ESP_RST_CPU_LOCKUP;
  if (crashy) logPanicDetail();
}


void storage_init() {
  prefs.begin(NS, false);  // Namespace на чтение/запись
  if (!elmLog.mutex) elmLog.mutex = xSemaphoreCreateMutex();
  if (!dragMutex) dragMutex = xSemaphoreCreateMutex();
  // Очереди и loggerTask — до первого storage_log(): строка BOOT пишется уже
  // при монтировании карты. Задаче нужен уже созданный мьютекс канала.
  initLogQueues();
  bootCount = prefs.getUInt(KEY_LOG_BOOT, 0) + 1;
  prefs.putUInt(KEY_LOG_BOOT, bootCount);

  // Монтирование не делаем здесь: на пустом слоте оно занимает до секунды, а
  // setup() не должен ждать диск. Первый такт loop() запустит sdmount на core 0,
  // и дальше всё идёт обычным путём — как при карте, вставленной на ходу.
  sdRetryGapMs = SD_RETRY_MIN_MS;
  sdRetryAt = millis();
}

// Закрывает файл канала, который выключили. Вызывается из storage_set_log_enabled()
// и, если мьютекс был занят, повторно из storage_loop(): иначе дескриптор
// остался бы на карте до перезагрузки. Мьютексы берём только если свободны:
// вызов идёт из UI-задачи, и ждать залипшего писателя ей нельзя.
static void closeDisabledLogFiles() {
  if (logElmOn || !elmLog.open || !elmLog.mutex) return;
  if (xSemaphoreTake(elmLog.mutex, 0) != pdTRUE) return;
  elmLog.file.flush();
  elmLog.file.close();
  elmLog.open = false;
  xSemaphoreGive(elmLog.mutex);
}

// Раз в такт loop(): забрать результат фонового монтирования, заметить пропажу
// карты и, если её нет, запустить следующую попытку по таймеру.
void storage_loop() {
  if (!elmLog.mutex) return;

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

// Выключенный журнал сразу отпускает свой файл: иначе дескриптор останется на
// карте до перезагрузки, а данные продолжали бы копиться в буфере FAT.
void storage_set_log_enabled(bool on) {
  const bool changed = (on != logElmOn);
  logElmOn = on;
  // При включении время следующей попытки open() обнуляем: иначе пауза
  // SD_OPEN_RETRY_MS от прошлой неудачи отложит открытие файла.
  if (changed) elmLog.openRetryAt = 0;
  closeDisabledLogFiles();
  // Маркер включения: строки BOOT в этом сеансе могло не быть (журнал был
  // выключен при монтировании), и без отметки непонятно, где началась запись.
  if (changed && on) storage_log("LOGS on");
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

void storage_log_v(const char* fmt, va_list ap) {
  // 168 байт текста: столько же, сколько раньше писалось в /elm.log.
  queueLog<LogMsgElm>(elmLog, elmQueue, fmt, ap);
}

void storage_log(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  storage_log_v(fmt, ap);
  va_end(ap);
}

// Счётчик строк, отброшенных из-за переполнения очереди. Без него «журнал
// молчит» не отличить от «строки не дошли»: PERF пишет это число.
uint32_t storage_log_dropped() { return logDropped; }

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
static size_t logSize(LogChannel& ch) {
  if (!ch.mutex || !sdReady) return 0;
  // Строки ещё могут лежать в очереди: без ожидания свежий журнал выглядел бы
  // пустым, а счётчик байт — отставшим. Срок короткий: это UI-задача.
  drainLogQueue(ch, 100);
  xSemaphoreTake(ch.mutex, portMAX_DELAY);
  // Перепроверяем под мьютексом: detachCard() снимает mount и меняет флаг
  // только с ним же в руках, поэтому здесь значение согласовано с состоянием FS.
  if (!sdReady) {
    xSemaphoreGive(ch.mutex);
    return 0;
  }
  size_t n = fileSize(ch.prevPath);
  // Открытый файл считаем по счётчику: stat() на FAT дороже.
  n += ch.open ? ch.bytes : fileSize(ch.path);
  xSemaphoreGive(ch.mutex);
  return n;
}

// Порционное чтение с переходом через границу двух файлов.
static size_t readLog(LogChannel& ch, char* buf, size_t len, size_t offset) {
  if (!ch.mutex || !sdReady || !buf || !len) return 0;
  xSemaphoreTake(ch.mutex, portMAX_DELAY);
  if (!sdReady) {  // mount мог быть снят между проверкой и мьютексом
    xSemaphoreGive(ch.mutex);
    return 0;
  }
  if (ch.open) ch.file.flush();  // читатель должен видеть последние строки
  const size_t prevSize = fileSize(ch.prevPath);
  const size_t curSize = ch.open ? ch.bytes : fileSize(ch.path);
  const char* path = nullptr;
  size_t inFileOffset = 0;
  size_t available = 0;
  if (offset < prevSize) {
    path = ch.prevPath;
    inFileOffset = offset;
    available = prevSize - offset;
  } else if (offset < prevSize + curSize) {
    path = ch.path;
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
  xSemaphoreGive(ch.mutex);
  return n;
}

// Начало хвоста журнала, сдвинутое назад до границы строки. Иначе первая
// строка выгрузки начинается с середины и выглядит мусором.
static size_t logTailStart(LogChannel& ch, size_t tailBytes) {
  const size_t size = logSize(ch);
  if (!size || !tailBytes || size <= tailBytes) return 0;
  const size_t start = size - tailBytes;
  char buf[256];
  size_t pos = start;
  while (pos > 0) {
    const size_t len = pos > sizeof(buf) ? sizeof(buf) : pos;
    const size_t from = pos - len;
    const size_t n = readLog(ch, buf, len, from);
    if (!n) break;
    for (size_t i = n; i > 0; --i) {
      if (buf[i - 1] == '\n') return from + i;
    }
    pos = from;
  }
  return start;  // одна очень длинная строка без переводов — отдаём как есть
}

static void holdLogRotation(LogChannel& ch, bool hold) {
  if (!ch.mutex) return;
  xSemaphoreTake(ch.mutex, portMAX_DELAY);
  ch.holdRotation = hold;
  xSemaphoreGive(ch.mutex);
}

static void clearLog(LogChannel& ch) {
  if (!ch.mutex || !sdReady) return;
  // Строки, поставленные до очистки, не должны появиться в новом файле.
  drainLogQueue(ch, 100);
  xSemaphoreTake(ch.mutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(ch.mutex);
    return;
  }
  if (ch.open) {
    ch.file.close();
    ch.open = false;
    ch.bytes = 0;
  }
  SD_MMC.remove(ch.path);
  SD_MMC.remove(ch.prevPath);
  xSemaphoreGive(ch.mutex);
}

size_t storage_log_size() { return logSize(elmLog); }
size_t storage_read_log(char* buf, size_t len, size_t offset) {
  return readLog(elmLog, buf, len, offset);
}
void storage_hold_log_rotation(bool hold) { holdLogRotation(elmLog, hold); }
size_t storage_log_tail_start(size_t tailBytes) { return logTailStart(elmLog, tailBytes); }
void storage_clear_log() { clearLog(elmLog); }

// Мьютекс файла заезда с повторной проверкой готовности карты: mount мог быть
// снят между проверкой флага и захватом мьютекса.
static bool lockDrag() {
  if (!dragMutex) return false;
  xSemaphoreTake(dragMutex, portMAX_DELAY);
  if (!sdReady) {
    xSemaphoreGive(dragMutex);
    return false;
  }
  return true;
}

// --- Подробные данные заезда -------------------------------------------------

void storage_drag_begin(uint16_t target, uint32_t startMs) {
  if (!sdReady || sdLost || sdWriteBlocked()) return;
  if (!lockDrag()) return;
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
  if (!lockDrag()) return;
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
  if (!lockDrag()) return 0;
  const size_t n = dragListCached().size();
  xSemaphoreGive(dragMutex);
  return n;
}

String storage_drag_name(size_t index) {
  if (!lockDrag()) return String();
  const std::vector<String>& files = dragListCached();
  String name = index < files.size() ? files[index] : String();
  xSemaphoreGive(dragMutex);
  return name;
}

size_t storage_drag_size_named(const String& name) {
  if (!name.length()) return 0;
  // Тот же мьютекс, что и у записи: иначе размер активного заезда читался бы без
  // flush() и веб обрезал бы CSV на первом же незаписанном байте.
  if (!lockDrag()) return 0;
  if (dragFile) dragFile.flush();
  File f = SD_MMC.open(dragPath(name).c_str(), "r");
  const size_t n = f ? f.size() : 0;
  if (f) f.close();
  xSemaphoreGive(dragMutex);
  return n;
}

size_t storage_drag_read_named(const String& name, char* buf, size_t len, size_t offset) {
  if (!name.length() || !buf || !len) return 0;
  if (!lockDrag()) return 0;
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
  if (!lockDrag()) return false;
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
  // Имя приходит из веб-формы: не даём выйти за каталог /drag.
  if (!name.length() || name.indexOf('/') >= 0 || name.indexOf('\\') >= 0 ||
      !name.endsWith(".csv")) {
    return;
  }
  if (!lockDrag()) return;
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
  if (!lockDrag()) return;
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

// Выгрузка журнала по USB: хвост SERIAL_TAIL_BYTES или весь файл. Ротация на
// время выгрузки запрещается, иначе границы prev/cur сдвинутся и куски
// прочитаются из разных файлов.
static bool dumpLogSerial(LogChannel& ch, const char* shortName, const char* longName,
                          bool all) {
  holdLogRotation(ch, true);
  const size_t size = logSize(ch);
  if (!size) {
    holdLogRotation(ch, false);
    Serial.printf("%s log: empty or microSD unavailable\n", shortName);
    return false;
  }
  const size_t start = all ? 0 : logTailStart(ch, SERIAL_TAIL_BYTES);

  Serial.printf("\n=== %s log (%s), %u bytes ===\n", longName, all ? "all" : "tail",
                (unsigned int)(size - start));
  char buf[256];
  size_t pos = start;
  while (pos < size) {
    size_t want = sizeof(buf);
    if (want > size - pos) want = size - pos;
    const size_t n = readLog(ch, buf, want, pos);
    if (!n) break;
    Serial.write((uint8_t*)buf, n);
    pos += n;
  }
  holdLogRotation(ch, false);
  return true;
}

void storage_dump_log_serial(bool all) {
  if (!dumpLogSerial(elmLog, "ELM", "ELM connection", all)) return;
  Serial.println("\n=== end of log ===");
  Serial.println("Commands: log - tail, log all - full, log/logs on|off - recording, clear - reset, sim - test data, trip [reset] - trip counters, nav - ANCS, scr - screenshot, help - hint");
}

// Дополнительно для скриптов и скриншотов: `sd` печатает состояние карты и
// список файлов в корне — так проверяется, что TF-слот реально смонтирован.
// Живёт здесь, а не в serial_cli: нужны внутренние sdReady/elmLog/dragFile.
void storage_dump_sd_state() {
  if (!sdReady) {
    Serial.println("SD: not mounted (no card or mount failed)");
    return;
  }
  // Открытые журналы держат данные в буфере FAT: без flush() листинг покажет
  // 0 байт у только что записанного файла, и это читается как «не пишется».
  if (elmLog.mutex && xSemaphoreTake(elmLog.mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (elmLog.open) elmLog.file.flush();
    xSemaphoreGive(elmLog.mutex);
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

