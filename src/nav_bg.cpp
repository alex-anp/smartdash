/*
 * Фон-карта экрана Nav: приём JPEG с телефона и декодирование в PSRAM.
 *
 * Поток:
 *   UI-задача: nav_bg_apply_command() (команда IMG из CMD) + nav_bg_poll()
 *              (бинарные чанки из характеристики IMG);
 *   задача декодера: JPEG -> спрайт 360x360 и затемнение -> переключение
 *              активного спрайта и событие IMG OK/ERR телефону.
 *
 * Декодирование идёт в отдельной задаче, чтобы TJpgD не замораживал тач и
 * анимации UI. Два спрайта-буфера в PSRAM: декодер пишет в неактивный, UI
 * читает активный; переключение — одна volatile-переменная.
 */
#include "nav_bg.h"

#include <string.h>

#include <ctype.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "blelink.h"
#include "nav_map.h"
#include "config.h"
#include "display.h"
#include "storage.h"

namespace {

// Максимальный размер JPEG-кадра фона. 360x360 q25 обычно 5-8 КБ, запас нужен
// на сложную карту и возможное повышение качества.
constexpr size_t IMG_MAX_BYTES = 48 * 1024;
// Максимальная сторона JPEG: больше экрана декодировать незачем.
constexpr int IMG_MAX_SIDE = 360;

// Разбор команды `IMG <id> <w> <h> <bytes> <crc32>`. Ручной, как и NV|: без
// regex и таблиц, любое расхождение — отказ.
bool parseUint(const char*& p, uint32_t& out) {
  if (*p < '0' || *p > '9') return false;
  uint64_t n = 0;
  int digits = 0;
  while (*p >= '0' && *p <= '9') {
    n = n * 10 + (uint64_t)(*p - '0');
    if (++digits > 10 || n > 0xFFFFFFFFull) return false;
    p++;
  }
  out = (uint32_t)n;
  return true;
}

// CRC-32 (полином 0xEDB88320), инкрементально: считаем по мере приёма чанков.
uint32_t crc32Update(uint32_t crc, const uint8_t* data, size_t len) {
  while (len--) {
    crc ^= *data++;
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
  }
  return crc;
}

// Буфер спрайта LovyanGFX с глубиной 16 бит хранит пиксели в порядке
// swap565 (старший и младший байт переставлены относительно стандартного
// RGB565). Перед разбором каналов и после сборки байты меняются местами.
inline uint16_t bswap16(uint16_t v) {
  return (uint16_t)((v >> 8) | (v << 8));
}

// Приём кадра (пишет только UI-задача).
uint8_t* rxBuf = nullptr;        // сюда кладутся чанки
uint32_t rxId = 0;
uint32_t rxBytes = 0;
uint32_t rxCrcExpected = 0;
uint32_t rxCrc = 0xFFFFFFFFu;
uint32_t rxReceived = 0;
int rxWidth = 0;
int rxHeight = 0;
bool rxActive = false;
// Момент последнего принятого чанка: если телефон потерял часть чанков и
// кадр не дособрался, приём обрывается по паузе и телефон получает IMG ERR,
// а не ждёт свой таймаут подтверждения.
uint32_t rxLastChunkAt = 0;
constexpr uint32_t RX_STALL_MS = 1800;

// Буфер декодирования, буфер готового к декодированию кадра и задача.
// Три буфера по 48 КБ в PSRAM: UI-задача принимает следующий кадр в rxBuf,
// пока декодер разбирает предыдущий в decodeBuf, а queueBuf ждёт своей очереди.
uint8_t* decodeBuf = nullptr;
uint8_t* queueBuf = nullptr;
SemaphoreHandle_t frameReady = nullptr;
volatile bool decodeBusy = false;
volatile uint32_t pendingFrameId = 0;
volatile size_t pendingFrameBytes = 0;
volatile int pendingWidth = 0;
volatile int pendingHeight = 0;
TaskHandle_t decoderHandle = nullptr;
// Кадр принят и подтверждён телефону, ждёт свободного декодера (UI-задача).
bool completedPending = false;
uint32_t completedId = 0;
size_t completedBytes = 0;
int completedWidth = 0;
int completedHeight = 0;

// Два спрайта фона в PSRAM: декодер пишет в неактивный и переключает индекс.
LGFX_Sprite* bgSprites[2] = {nullptr, nullptr};
volatile int activeBg = -1;
volatile bool bgReady = false;
volatile uint32_t bgVersion = 0;
// Эпоха очистки: clear() увеличивает её, и декодер не публикует кадр,
// начатый до очистки (обрыв линка или nav end во время декодирования).
volatile uint32_t clearEpoch = 0;
// Активный спрайт не должен быть перезаписан, пока UI его читает: счётчик
// «читающих» UI-задач (одна UI-задача, простого флага достаточно).
volatile bool uiReadingBg = false;

// Последний запрошенный кадр: нужен, чтобы повторный/устаревший чанк не попал
// в сборку после начала нового кадра.
uint32_t currentFrameId = 0;
bool haveFrameId = false;

const uint16_t* activePixels() {
  const int idx = activeBg;
  if (!bgReady || idx < 0 || idx > 1 || !bgSprites[idx]) return nullptr;
  return static_cast<const uint16_t*>(bgSprites[idx]->getBuffer());
}

void postImgEvent(bool ok, uint32_t id) {
  char msg[32];
  snprintf(msg, sizeof(msg), "IMG %s %lu", ok ? "OK" : "ERR", (unsigned long)id);
  blelink_event_post(msg);
}

void decoderTask(void*) {
  for (;;) {
    if (xSemaphoreTake(frameReady, portMAX_DELAY) != pdTRUE) continue;
    const uint32_t id = pendingFrameId;
    const size_t bytes = pendingFrameBytes;
    const int w = pendingWidth;
    const int h = pendingHeight;
    if (bytes == 0 || bytes > IMG_MAX_BYTES || w <= 0 || h <= 0 ||
        w > IMG_MAX_SIDE || h > IMG_MAX_SIDE) {
      decodeBusy = false;
      postImgEvent(false, id);
      continue;
    }

    // Ждём, пока UI дочитает активный спрайт: на прошлом кадре активным стал
    // buffer 0, и этот кадр пишется в buffer 1 (бывший активный), который UI
    // ещё может копировать в кадр. Ждать нужно ДО записи, а не после декода.
    {
      uint32_t waitStart = millis();
      while (uiReadingBg && (uint32_t)(millis() - waitStart) < 100) vTaskDelay(1);
    }
    // Пишем в неактивный спрайт: если фона ещё нет — в первый.
    const int target = (activeBg == 0) ? 1 : 0;
    LGFX_Sprite* sp = bgSprites[target];
    if (!sp) {
      decodeBusy = false;
      postImgEvent(false, id);
      continue;
    }
    sp->fillScreen(TFT_BLACK);
    const uint32_t epoch = clearEpoch;
    const float sx = (float)SCREEN_WIDTH / (float)w;
    const float sy = (float)SCREEN_HEIGHT / (float)h;
    const bool decoded = sp->drawJpg(decodeBuf, (uint32_t)bytes, 0, 0,
                                     SCREEN_WIDTH, SCREEN_HEIGHT, 0, 0, sx, sy);
    if (!decoded) {
      storage_log("NAVBG decode fail id=%lu bytes=%u %dx%d", (unsigned long)id,
                  (unsigned)bytes, w, h);
      decodeBusy = false;
      postImgEvent(false, id);
      continue;
    }

    // Пока декодировали, фон могли погасить (конец маршрута/обрыв): тогда
    // кадр не публикуем, иначе старая карта вернулась бы после очистки.
    if (epoch != clearEpoch) {
      decodeBusy = false;
      continue;
    }
    activeBg = target;
    bgReady = true;
    bgVersion++;
    decodeBusy = false;
    storage_log("NAVBG frame id=%lu bytes=%u %dx%d", (unsigned long)id, (unsigned)bytes, w, h);
    // IMG OK уже ушёл телефону сразу после сборки и проверки CRC.
  }
}

void finishRx(bool ok, const char* why) {
  if (!rxActive) return;
  rxActive = false;
  if (!ok) {
    storage_log("NAVBG aborted id=%lu (%s)", (unsigned long)rxId, why);
    postImgEvent(false, rxId);
    return;
  }
  const uint32_t crc = ~rxCrc;
  if (crc != rxCrcExpected) {
    storage_log("NAVBG crc fail id=%lu got=%08lX want=%08lX", (unsigned long)rxId,
                (unsigned long)crc, (unsigned long)rxCrcExpected);
    postImgEvent(false, rxId);
    return;
  }
  // Кадр собран и проверен: подтверждаем телефону сразу, не дожидаясь
  // декодирования — пока ESP32 декодирует, следующий кадр уже принимается.
  // Содержимое rxBuf уходит в queueBuf, а приём продолжается в освободившийся
  // буфер.
  uint8_t* tmp = queueBuf;
  queueBuf = rxBuf;
  rxBuf = tmp;
  completedId = rxId;
  completedBytes = (size_t)rxBytes;
  completedWidth = rxWidth;
  completedHeight = rxHeight;
  completedPending = true;
  postImgEvent(true, rxId);
}

}  // namespace

void nav_bg_init() {
  if (decoderHandle) return;
  for (int i = 0; i < 2; ++i) {
    bgSprites[i] = new LGFX_Sprite(&display_get());
    bgSprites[i]->setPsram(true);
    bgSprites[i]->setColorDepth(16);
    if (!bgSprites[i]->createSprite(SCREEN_WIDTH, SCREEN_HEIGHT)) {
      storage_log("NAVBG no memory for sprite %d", i);
    }
  }
  rxBuf = static_cast<uint8_t*>(
      heap_caps_malloc(IMG_MAX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  decodeBuf = static_cast<uint8_t*>(
      heap_caps_malloc(IMG_MAX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  queueBuf = static_cast<uint8_t*>(
      heap_caps_malloc(IMG_MAX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  frameReady = xSemaphoreCreateBinary();
  if (!rxBuf || !decodeBuf || !queueBuf || !frameReady) {
    storage_log("NAVBG init failed (no memory)");
    return;
  }
  if (xTaskCreatePinnedToCore(decoderTask, "navbg", 8192, nullptr, 1, &decoderHandle, 0) != pdPASS) {
    decoderHandle = nullptr;
    storage_log("NAVBG decoder task failed");
    return;
  }
  storage_log("NAVBG ready max=%u", (unsigned)IMG_MAX_BYTES);
}

bool nav_bg_apply_command(const char* cmd, uint32_t now) {
  (void)now;
  if (!cmd) return false;
  // Принимаем и `IMG ...`, и `img ...`: регистр префикса не должен ломать кадр.
  if (tolower((unsigned char)cmd[0]) != 'i' || tolower((unsigned char)cmd[1]) != 'm' ||
      tolower((unsigned char)cmd[2]) != 'g' || cmd[3] != ' ') {
    return false;
  }
  const char* p = cmd + 4;
  // До пяти чисел через пробел.
  uint32_t id = 0, w = 0, h = 0, bytes = 0, crc = 0;
  if (!parseUint(p, id) || *p++ != ' ') return false;
  if (!parseUint(p, w) || *p++ != ' ') return false;
  if (!parseUint(p, h) || *p++ != ' ') return false;
  if (!parseUint(p, bytes) || *p++ != ' ') return false;
  if (!parseUint(p, crc)) return false;
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
  if (*p != '\0') return false;

  if (w == 0 || h == 0 || w > IMG_MAX_SIDE || h > IMG_MAX_SIDE ||
      bytes == 0 || bytes > IMG_MAX_BYTES) {
    storage_log("NAVBG bad params id=%lu w=%lu h=%lu bytes=%lu", (unsigned long)id,
                (unsigned long)w, (unsigned long)h, (unsigned long)bytes);
    return true;  // формат верный, но кадр не примем; телефон получит таймаут/ERR
  }

  // Предыдущий недособранный кадр отбрасываем: телефон мог его бросить.
  // Незавершённую сцену прерываем: кольцо IMG общее.
  nav_map_abort_rx("img start");
  if (rxActive) finishRx(false, "new img");
  // Кольцо IMG не чистим: телефон шлёт чанки сразу за командой, и первые
  // чанки нового кадра уже могут лежать в кольце. Старые чанки всё равно
  // отсекаются в poll по несовпадению id, а новый кадр дождётся разбора
  // команды и заберёт свои чанки из кольца.
  rxId = id;
  rxWidth = (int)w;
  rxHeight = (int)h;
  rxBytes = bytes;
  rxCrcExpected = crc;
  rxCrc = 0xFFFFFFFFu;
  rxReceived = 0;
  rxActive = true;
  rxLastChunkAt = millis();
  haveFrameId = true;
  currentFrameId = id;
  storage_log("NAVBG start id=%lu w=%lu h=%lu bytes=%lu", (unsigned long)id,
              (unsigned long)w, (unsigned long)h, (unsigned long)bytes);
  return true;
}

void nav_bg_poll() {
  // Есть проверенный кадр в очереди — отдаём его свободному декодеру.
  if (completedPending && !decodeBusy && decodeBuf && queueBuf) {
    uint8_t* tmp = decodeBuf;
    decodeBuf = queueBuf;
    queueBuf = tmp;
    pendingFrameId = completedId;
    pendingFrameBytes = completedBytes;
    pendingWidth = completedWidth;
    pendingHeight = completedHeight;
    completedPending = false;
    decodeBusy = true;
    xSemaphoreGive(frameReady);
  }
  // Сцена векторной карты принимается из того же кольца IMG: пока она
  // собирается, чанки забирает nav_map_poll().
  if (nav_map_receiving()) return;
  if (!rxActive) {
    // Ни одно сообщение не принимается: запоздавшие чанки прерванной сцены
    // или кадра выбрасываем, иначе они забивают кольцо IMG и блокируют
    // очередь записи телефона (на слабом линке это выглядит как зависание).
    uint8_t chunk[BLELINK_IMG_CHUNK_MAX];
    size_t len = 0;
    for (int i = 0; i < 24; ++i) {
      if (!blelink_take_img_chunk(chunk, sizeof(chunk), &len)) break;
    }
    return;
  }
  if (!rxBuf) return;
  // Телефон перестал присылать чанки (потеря на радиоканале): кадр уже не
  // собрать, сообщаем ERR, чтобы телефон сразу начал следующий кадр.
  if ((uint32_t)(millis() - rxLastChunkAt) > RX_STALL_MS) {
    finishRx(false, "stall");
    return;
  }
  uint8_t chunk[BLELINK_IMG_CHUNK_MAX];
  size_t len = 0;
  // За такт разбираем до 24 чанков (вместимость кольца канала): кадр 360x360
  // приходит десятками чанков подряд, и по 8 за такт кольцо не успевало.
  for (int i = 0; i < 24; ++i) {
    if (!blelink_take_img_chunk(chunk, sizeof(chunk), &len)) break;
    if (!rxActive || len < 4) continue;
    const uint16_t id = (uint16_t)(chunk[0] | (chunk[1] << 8));
    const uint16_t offset = (uint16_t)(chunk[2] | (chunk[3] << 8));
    if (id != (uint16_t)rxId) {
      // Запоздавший чанк прошлого (уже брошенного) кадра: пропускаем, текущий
      // кадр он не портит.
      continue;
    }
    if (offset != (uint16_t)rxReceived) {
      // Разрыв внутри текущего кадра: собрать его уже нельзя.
      finishRx(false, "chunk order");
      continue;
    }
    const size_t payload = len - 4;
    if (rxReceived + payload > rxBytes || rxReceived + payload > IMG_MAX_BYTES) {
      finishRx(false, "overflow");
      continue;
    }
    memcpy(rxBuf + rxReceived, chunk + 4, payload);
    rxCrc = crc32Update(rxCrc, chunk + 4, payload);
    rxReceived += (uint32_t)payload;
    rxLastChunkAt = millis();
    if (rxReceived >= rxBytes) {
      finishRx(true, "done");
      break;  // остальные чанки относятся уже к следующему кадру
    }
  }
}

bool nav_bg_available() { return bgReady && activePixels() != nullptr; }

uint32_t nav_bg_version() { return bgVersion; }

const uint16_t* nav_bg_pixels() { return activePixels(); }

bool nav_bg_draw(lgfx::LGFX_Device& dst) {
  const uint16_t* px = activePixels();
  if (!px) return false;
  uiReadingBg = true;
  // pushImage копирует строки в спрайт кадра; из PSRAM в PSRAM это memcpy-путь
  // Panel_Sprite::writeImage, без построчного DMA в панель.
  dst.pushImage(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, px);
  uiReadingBg = false;
  return true;
}

bool nav_bg_debug_submit(const uint8_t* data, size_t len, int w, int h) {
  if (!data || len == 0 || len > IMG_MAX_BYTES || w <= 0 || h <= 0 ||
      w > IMG_MAX_SIDE || h > IMG_MAX_SIDE) return false;
  if (!rxBuf || !queueBuf) return false;
  if (rxActive) finishRx(false, "debug");
  memcpy(queueBuf, data, len);
  completedId = ++currentFrameId;
  completedBytes = len;
  completedWidth = w;
  completedHeight = h;
  completedPending = true;
  return true;
}

bool nav_bg_busy() { return decodeBusy || completedPending; }

void nav_bg_abort_rx(const char* why) {
  if (rxActive) finishRx(false, why);
}

void nav_bg_clear(const char* why) {
  clearEpoch++;
  if (rxActive) finishRx(false, "clear");
  // Проверенный, но ещё не отданный декодеру кадр тоже отбрасываем: иначе
  // после очистки он занял бы декодер впустую (и без того был бы отброшен
  // по clearEpoch, но лучше не тратить время на его декодирование).
  completedPending = false;
  if (!bgReady && activeBg < 0) return;
  bgReady = false;
  bgVersion++;
  storage_log("NAVBG cleared (%s)", why ? why : "?");
}
