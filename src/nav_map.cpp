/*
 * Векторная навигационная карта экрана Nav.
 *
 * Поток:
 *   UI-задача: nav_map_apply_command() (команда SCN из CMD), nav_map_poll()
 *              (бинарные чанки сцены из характеристики IMG) и
 *              nav_map_apply_pose() (команда PS из CMD);
 *   отрисовка: nav_map_draw() каждый кадр экрана Nav — тёмный фон, линия
 *              маршрута капсулами с ореолом, стрелка-курсор в центре.
 *
 * Координаты сцены — широта/долгота в 1e-7 градуса; проекция в локальные метры
 * от текущей позы делается при отрисовке.
 */
#include "nav_map.h"

#include <ctype.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>

#include "blelink.h"
#include "nav_bg.h"
#include "config.h"
#include "storage.h"

namespace {

constexpr size_t SCENE_MAX_BYTES = 32 * 1024;
constexpr size_t BG_MAX_BYTES = 32 * 1024;
constexpr size_t BD_MAX_BYTES = 48 * 1024;
constexpr int SCENE_MAX_POINTS = 2000;
constexpr int BG_MAX_WAYS = 1500;
constexpr int BG_MAX_POINTS = 6000;
constexpr int BD_MAX_BUILDINGS = 2500;
constexpr int BD_MAX_POINTS = 12000;
// Пауза между чанками, после которой сообщение считается потерянным. При
// MTU 23 (после переподключения, до обмена MTU) сцена/улицы идут сотнями
// мелких чанков; 900 мс не хватало, кадр обрывался по stall.
constexpr uint32_t SCENE_STALL_MS = 1800;

// Приём сцены (пишет только UI-задача).
uint8_t* rxBuf = nullptr;
uint32_t rxId = 0;
uint32_t rxBytes = 0;
uint32_t rxCrcExpected = 0;
uint32_t rxCrc = 0xFFFFFFFFu;
uint32_t rxReceived = 0;
uint32_t rxLastChunkAt = 0;
bool rxActive = false;
// Что именно принимается: 0 — сцена маршрута, 1 — фоновые улицы,
// 2 — контуры зданий, 3 — улицы и здания одним сообщением (BX).
uint8_t rxKind = 0;

// Готовая сцена: широта/долгота в 1e-7 градуса.
double* sceneLat = nullptr;
double* sceneLon = nullptr;
int sceneCount = 0;
bool sceneReady = false;
// Индекс начала непройденной части маршрута: обрезка по текущей позе
// (двигается только вперёд, чтобы шум GPS не возвращал пройденный участок).
int sceneCutIndex = 0;

// Поза принимается от UI-задачи и читается задачей рендера: 32-битные
// поля обновляются атомарно, двойная широта/долгота хранится в E7 (int32).
volatile int32_t poseLatE7 = 0, poseLonE7 = 0;
volatile int32_t poseHeading10 = 0, poseSpeed10 = 0;
volatile bool havePose = false;

// Данные карты (сцена, улицы, здания) меняются редко и пишутся в UI-задаче,
// а читаются задачей рендера — защищены мьютексом.
SemaphoreHandle_t dataMutex = nullptr;

// Кадр собирается в отдельной задаче на core 0: полный рендер (фон, здания,
// улицы, маршрут) занимает десятки миллисекунд, и в UI-задаче он вызывал
// фризы тача и анимаций. UI только отдаёт готовый буфер на экран (~2-3 мс).
TaskHandle_t renderTaskHandle = nullptr;
SemaphoreHandle_t frameMutex = nullptr;   // защищает буферы кадров
uint16_t* frontBuf = nullptr;             // готовый кадр (читает UI)
uint16_t* backBuf = nullptr;              // куда рисует задача рендера
volatile uint32_t stateVersion = 0;       // меняется при новых данных/позе
volatile uint32_t builtVersion = 0;       // версия готового кадра
volatile bool frameReady = false;

// Короткий RAII-захват dataMutex: данные карты пишет UI-задача, читает
// задача рендера.
struct DataLock {
  bool held;
  DataLock() : held(dataMutex && xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {}
  ~DataLock() { if (held) xSemaphoreGive(dataMutex); }
};

// Сглаженный масштаб живёт в задаче рендера (UI его не трогает).
float renderPxPerM = 0.9f;

// Фоновые улицы: координаты точек в метрах от origin (x на восток, y на юг).
// Класс каждого отрезка — у точки, с которой он начинается (wayClass[i]).
double bgOriginLat = 0, bgOriginLon = 0;
int16_t* bgX = nullptr;
int16_t* bgY = nullptr;
uint8_t* bgClass = nullptr;
uint16_t* bgWayStart = nullptr;  // bgWayCount + 1 смещений начала путей
int bgWayCount = 0;
int bgPointCount = 0;
bool bgReady = false;

// Контуры зданий: точки в метрах от своего origin, пути — замкнутые полигоны.
double bdOriginLat = 0, bdOriginLon = 0;
int16_t* bdX = nullptr;
int16_t* bdY = nullptr;
uint16_t* bdStart = nullptr;  // bdCount + 1 смещений начала контуров
int bdCount = 0;
int bdPointCount = 0;
bool bdReady = false;


float targetScale(float speedKph) {
  static constexpr float kSpeed[] = {0, 15, 30, 50, 70, 90};
  static constexpr float kScale[] = {0.95f, 0.88f, 0.8f, 0.68f, 0.58f, 0.5f};
  if (speedKph <= kSpeed[0]) return kScale[0];
  const int n = (int)(sizeof(kSpeed) / sizeof(kSpeed[0]));
  if (speedKph >= kSpeed[n - 1]) return kScale[n - 1];
  for (int i = 1; i < n; ++i) {
    if (speedKph <= kSpeed[i]) {
      const float t = (speedKph - kSpeed[i - 1]) / (kSpeed[i] - kSpeed[i - 1]);
      return kScale[i - 1] + (kScale[i] - kScale[i - 1]) * t;
    }
  }
  return kScale[n - 1];
}
// Курсор — в центре экрана.
constexpr float CURSOR_X = SCREEN_WIDTH / 2.0f;
constexpr float CURSOR_Y = SCREEN_HEIGHT / 2.0f;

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

bool parseInt(const char*& p, int32_t& out) {
  bool neg = false;
  if (*p == '-') { neg = true; p++; }
  else if (*p == '+') { p++; }
  uint32_t v = 0;
  if (!parseUint(p, v)) return false;
  out = neg ? -(int32_t)v : (int32_t)v;
  return true;
}

bool skipSpace(const char*& p) {
  if (*p != ' ') return false;
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
  return true;
}

uint32_t crc32Update(uint32_t crc, const uint8_t* data, size_t len) {
  while (len--) {
    crc ^= *data++;
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
  }
  return crc;
}

int32_t readI32(const uint8_t* p) {
  return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                   ((uint32_t)p[3] << 24));
}

void postMapEvent(bool ok, uint32_t id) {
  char msg[32];
  snprintf(msg, sizeof(msg), "MAP %s %lu", ok ? "OK" : "ERR", (unsigned long)id);
  blelink_event_post(msg);
}

void finishRx(bool ok, const char* why) {
  if (!rxActive) return;
  rxActive = false;
  DataLock lock;
  if (!ok) {
    storage_log("NAVMAP aborted id=%lu (%s)", (unsigned long)rxId, why);
    postMapEvent(false, rxId);
    return;
  }
  const uint32_t crc = ~rxCrc;
  if (crc != rxCrcExpected) {
    storage_log("NAVMAP crc fail id=%lu got=%08lX want=%08lX", (unsigned long)rxId,
                (unsigned long)crc, (unsigned long)rxCrcExpected);
    postMapEvent(false, rxId);
    return;
  }
  if (rxKind == 3) {
    // Улицы и здания одним сообщением (BX): заголовок
    // `u8 1, u8 0, u16 wayCount, u16 buildingCount, int32 origin, int32 origin`,
    // затем пути улиц (класс + точки) и контуры зданий.
    if (rxBytes < 14) { postMapEvent(false, rxId); return; }
    const uint8_t versionByte = rxBuf[0];
    const uint16_t wayCount = (uint16_t)(rxBuf[2] | (rxBuf[3] << 8));
    const uint16_t bldCount = (uint16_t)(rxBuf[4] | (rxBuf[5] << 8));
    if (versionByte != 1 || wayCount == 0 || wayCount > BG_MAX_WAYS ||
        bldCount > BD_MAX_BUILDINGS) {
      storage_log("NAVMAP bad bx id=%lu ver=%u ways=%u blds=%u bytes=%lu", (unsigned long)rxId,
                  (unsigned)versionByte, (unsigned)wayCount, (unsigned)bldCount,
                  (unsigned long)rxBytes);
      postMapEvent(false, rxId);
      return;
    }
    const int32_t originLatE7 = readI32(rxBuf + 6);
    const int32_t originLonE7 = readI32(rxBuf + 10);
    if (!bgX || !bgY || !bgClass || !bgWayStart || !bdX || !bdY || !bdStart) {
      postMapEvent(false, rxId);
      return;
    }
    // Проверка размеров: пути улиц, затем здания, всё до конца сообщения.
    size_t scan = 14;
    int wayPts = 0, bldPts = 0;
    bool ok = true;
    for (uint16_t w = 0; w < wayCount && ok; ++w) {
      if (scan + 3 > rxBytes) { ok = false; break; }
      const uint16_t n = (uint16_t)(rxBuf[scan + 1] | (rxBuf[scan + 2] << 8));
      if (n < 2) { ok = false; break; }
      scan += 3u + (size_t)n * 4u;
      if (scan > rxBytes || wayPts + n > BG_MAX_POINTS) { ok = false; break; }
      wayPts += n;
    }
    for (uint16_t i = 0; i < bldCount && ok; ++i) {
      if (scan + 2 > rxBytes) { ok = false; break; }
      const uint16_t n = (uint16_t)(rxBuf[scan] | (rxBuf[scan + 1] << 8));
      if (n < 3) { ok = false; break; }
      scan += 2u + (size_t)n * 4u;
      if (scan > rxBytes || bldPts + n > BD_MAX_POINTS) { ok = false; break; }
      bldPts += n;
    }
    if (!ok || scan != rxBytes) {
      storage_log("NAVMAP bad bx points id=%lu bytes=%lu", (unsigned long)rxId,
                  (unsigned long)rxBytes);
      postMapEvent(false, rxId);
      return;
    }
    size_t off = 14;
    int t = 0;
    for (uint16_t w = 0; w < wayCount; ++w) {
      const uint8_t cls = rxBuf[off];
      const uint16_t n = (uint16_t)(rxBuf[off + 1] | (rxBuf[off + 2] << 8));
      off += 3;
      bgWayStart[w] = (uint16_t)t;
      for (uint16_t i = 0; i < n; ++i) {
        bgX[t] = (int16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
        bgY[t] = (int16_t)(rxBuf[off + 2] | (rxBuf[off + 3] << 8));
        bgClass[t] = cls;
        off += 4;
        ++t;
      }
    }
    bgWayStart[wayCount] = (uint16_t)t;
    bgWayCount = (int)wayCount;
    bgOriginLat = (double)originLatE7 / 1e7;
    bgOriginLon = (double)originLonE7 / 1e7;
    bgPointCount = t;
    bgReady = true;

    t = 0;
    for (uint16_t i = 0; i < bldCount; ++i) {
      const uint16_t n = (uint16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
      off += 2;
      bdStart[i] = (uint16_t)t;
      for (uint16_t k = 0; k < n; ++k) {
        bdX[t] = (int16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
        bdY[t] = (int16_t)(rxBuf[off + 2] | (rxBuf[off + 3] << 8));
        off += 4;
        ++t;
      }
    }
    bdStart[bldCount] = (uint16_t)t;
    bdCount = (int)bldCount;
    bdOriginLat = (double)originLatE7 / 1e7;
    bdOriginLon = (double)originLonE7 / 1e7;
    bdPointCount = t;
    bdReady = true;

    stateVersion = stateVersion + 1;
    storage_log("NAVMAP bx id=%lu ways=%u pts=%d blds=%u bpts=%d", (unsigned long)rxId,
                (unsigned)wayCount, wayPts, (unsigned)bldCount, bldPts);
    postMapEvent(true, rxId);
    return;
  }
  if (rxKind == 2) {
    // Контуры зданий: заголовок и список замкнутых полигонов.
    if (rxBytes < 12) { postMapEvent(false, rxId); return; }
    const uint8_t versionByte = rxBuf[0];
    const uint16_t count = (uint16_t)(rxBuf[2] | (rxBuf[3] << 8));
    if (versionByte != 1 || count == 0 || count > BD_MAX_BUILDINGS) {
      storage_log("NAVMAP bad bd id=%lu ver=%u count=%u bytes=%lu", (unsigned long)rxId,
                  (unsigned)versionByte, (unsigned)count, (unsigned long)rxBytes);
      postMapEvent(false, rxId);
      return;
    }
    const int32_t originLatE7 = readI32(rxBuf + 4);
    const int32_t originLonE7 = readI32(rxBuf + 8);
    if (!bdX || !bdY || !bdStart) { postMapEvent(false, rxId); return; }
    size_t scan = 12;
    int total = 0;
    bool ok = true;
    for (uint16_t i = 0; i < count; ++i) {
      if (scan + 2 > rxBytes) { ok = false; break; }
      const uint16_t n = (uint16_t)(rxBuf[scan] | (rxBuf[scan + 1] << 8));
      if (n < 3) { ok = false; break; }
      scan += 2u + (size_t)n * 4u;
      if (scan > rxBytes || total + n > BD_MAX_POINTS) { ok = false; break; }
      total += n;
    }
    if (!ok || scan != rxBytes) {
      storage_log("NAVMAP bad bd points id=%lu count=%u bytes=%lu", (unsigned long)rxId,
                  (unsigned)count, (unsigned long)rxBytes);
      postMapEvent(false, rxId);
      return;
    }
    size_t off = 12;
    int t = 0;
    for (uint16_t i = 0; i < count; ++i) {
      const uint16_t n = (uint16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
      off += 2;
      bdStart[i] = (uint16_t)t;
      for (uint16_t k = 0; k < n; ++k) {
        bdX[t] = (int16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
        bdY[t] = (int16_t)(rxBuf[off + 2] | (rxBuf[off + 3] << 8));
        off += 4;
        ++t;
      }
    }
    bdStart[count] = (uint16_t)t;
    bdCount = (int)count;
    bdOriginLat = (double)originLatE7 / 1e7;
    bdOriginLon = (double)originLonE7 / 1e7;
    bdPointCount = t;
    bdReady = true;
    stateVersion = stateVersion + 1;
    storage_log("NAVMAP bd id=%lu count=%u pts=%d", (unsigned long)rxId, (unsigned)count, total);
    postMapEvent(true, rxId);
    return;
  }
  if (rxKind == 1) {
    // Фоновые улицы: проверяем заголовок и раскладываем точки в массивы.
    if (rxBytes < 12) { postMapEvent(false, rxId); return; }
    const uint8_t versionByte = rxBuf[0];
    const uint16_t wayCount = (uint16_t)(rxBuf[2] | (rxBuf[3] << 8));
    if (versionByte != 1 || wayCount == 0 || wayCount > BG_MAX_WAYS) {
      storage_log("NAVMAP bad bg id=%lu ver=%u ways=%u bytes=%lu", (unsigned long)rxId,
                  (unsigned)versionByte, (unsigned)wayCount, (unsigned long)rxBytes);
      postMapEvent(false, rxId);
      return;
    }
    const int32_t originLatE7 = readI32(rxBuf + 4);
    const int32_t originLonE7 = readI32(rxBuf + 8);
    if (!bgX || !bgY || !bgClass || !bgWayStart) { postMapEvent(false, rxId); return; }
    size_t off = 12;
    int total = 0;
    bool ok = true;
    // Сначала проверяем, что все пути помещаются, и считаем точки.
    size_t scan = off;
    for (uint16_t w = 0; w < wayCount; ++w) {
      if (scan + 3 > rxBytes) { ok = false; break; }
      const uint16_t n = (uint16_t)(rxBuf[scan + 1] | (rxBuf[scan + 2] << 8));
      if (n < 2) { ok = false; break; }
      scan += 3u + (size_t)n * 4u;
      if (scan > rxBytes || total + n > BG_MAX_POINTS) { ok = false; break; }
      total += n;
    }
    if (!ok || scan != rxBytes) {
      storage_log("NAVMAP bad bg points id=%lu ways=%u bytes=%lu", (unsigned long)rxId,
                  (unsigned)wayCount, (unsigned long)rxBytes);
      postMapEvent(false, rxId);
      return;
    }
    int t = 0;
    for (uint16_t w = 0; w < wayCount; ++w) {
      const uint8_t cls = rxBuf[off];
      const uint16_t n = (uint16_t)(rxBuf[off + 1] | (rxBuf[off + 2] << 8));
      off += 3;
      bgWayStart[w] = (uint16_t)t;
      for (uint16_t i = 0; i < n; ++i) {
        const int16_t dx = (int16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
        const int16_t dy = (int16_t)(rxBuf[off + 2] | (rxBuf[off + 3] << 8));
        off += 4;
        bgX[t] = dx;
        bgY[t] = dy;
        bgClass[t] = cls;
        ++t;
      }
    }
    bgWayStart[wayCount] = (uint16_t)t;
    bgWayCount = (int)wayCount;
    bgOriginLat = (double)originLatE7 / 1e7;
    bgOriginLon = (double)originLonE7 / 1e7;
    bgPointCount = t;
    bgReady = true;
    stateVersion = stateVersion + 1;
    storage_log("NAVMAP bg id=%lu ways=%u pts=%d", (unsigned long)rxId, (unsigned)wayCount, total);
    postMapEvent(true, rxId);
    return;
  }
  if (rxBytes < 4) { postMapEvent(false, rxId); return; }
  const uint8_t versionByte = rxBuf[0];
  const uint16_t count = (uint16_t)(rxBuf[2] | (rxBuf[3] << 8));
  if (versionByte != 1 || count < 2 || count > SCENE_MAX_POINTS ||
      rxBytes != 4u + (uint32_t)count * 8u) {
    storage_log("NAVMAP bad scene id=%lu ver=%u count=%u bytes=%lu", (unsigned long)rxId,
                (unsigned)versionByte, (unsigned)count, (unsigned long)rxBytes);
    postMapEvent(false, rxId);
    return;
  }
  if (!sceneLat || !sceneLon) { postMapEvent(false, rxId); return; }
  for (int i = 0; i < (int)count; ++i) {
    sceneLat[i] = (double)readI32(rxBuf + 4 + i * 8) / 1e7;
    sceneLon[i] = (double)readI32(rxBuf + 4 + i * 8 + 4) / 1e7;
  }
  sceneCount = (int)count;
  if (!havePose) {
    poseLatE7 = (int32_t)llround(sceneLat[0] * 1e7);
    poseLonE7 = (int32_t)llround(sceneLon[0] * 1e7);
    havePose = true;
  }
  sceneReady = true;
  stateVersion = stateVersion + 1;
  storage_log("NAVMAP scene id=%lu n=%u", (unsigned long)rxId, (unsigned)count);
  postMapEvent(true, rxId);
}

void ensureBuffers() {
  if (!rxBuf) {
    rxBuf = static_cast<uint8_t*>(
        heap_caps_malloc(BD_MAX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  if (!sceneLat) {
    sceneLat = static_cast<double*>(
        heap_caps_malloc(SCENE_MAX_POINTS * sizeof(double), MALLOC_CAP_SPIRAM));
    sceneLon = static_cast<double*>(
        heap_caps_malloc(SCENE_MAX_POINTS * sizeof(double), MALLOC_CAP_SPIRAM));
  }
  if (!bgX) {
    bgX = static_cast<int16_t*>(
        heap_caps_malloc(BG_MAX_POINTS * sizeof(int16_t), MALLOC_CAP_SPIRAM));
    bgY = static_cast<int16_t*>(
        heap_caps_malloc(BG_MAX_POINTS * sizeof(int16_t), MALLOC_CAP_SPIRAM));
    bgClass = static_cast<uint8_t*>(heap_caps_malloc(BG_MAX_POINTS, MALLOC_CAP_SPIRAM));
    bgWayStart = static_cast<uint16_t*>(
        heap_caps_malloc((BG_MAX_WAYS + 1) * sizeof(uint16_t), MALLOC_CAP_SPIRAM));
  }
  if (!bdX) {
    bdX = static_cast<int16_t*>(
        heap_caps_malloc(BD_MAX_POINTS * sizeof(int16_t), MALLOC_CAP_SPIRAM));
    bdY = static_cast<int16_t*>(
        heap_caps_malloc(BD_MAX_POINTS * sizeof(int16_t), MALLOC_CAP_SPIRAM));
    bdStart = static_cast<uint16_t*>(
        heap_caps_malloc((BD_MAX_BUILDINGS + 1) * sizeof(uint16_t), MALLOC_CAP_SPIRAM));
  }
}

// Локальные метры от позы, снятой в начале кадра (рендер-задача).
struct LocalPose {
  double lat, lon;
  float headingRad;
};
LocalPose framePose = {0, 0, 0};

void takePose() {
  framePose.lat = (double)poseLatE7 / 1e7;
  framePose.lon = (double)poseLonE7 / 1e7;
  framePose.headingRad = (float)poseHeading10 / 10.0f * 0.017453292519943295f;
}

float metersX(double lon, double lat) {
  return (float)((lon - framePose.lon) * 111320.0 * cos(framePose.lat * 0.017453292519943295));
}
float metersY(double lat) {
  return (float)(-(lat - framePose.lat) * 110540.0);
}

void toScreen(float x, float y, float headingRad, float& sx, float& sy) {
  const float c = cosf(headingRad), s = sinf(headingRad);
  sx = CURSOR_X + (x * c + y * s) * renderPxPerM;
  sy = CURSOR_Y + (-x * s + y * c) * renderPxPerM;
}

uint16_t rgb565(uint32_t c) {
  return (uint16_t)(((c >> 8) & 0xF800) | ((c >> 5) & 0x07E0) | ((c >> 3) & 0x1F));
}

uint32_t spread565(uint16_t c) {
  return (c | ((uint32_t)c << 16)) & 0x07E0F81F;
}

inline uint16_t bswap16(uint16_t v) {
  return (uint16_t)((v >> 8) | (v << 8));
}

// Буфер хранится в порядке swap565 (старший байт первым) — так же, как буферы
// спрайтов LovyanGFX, которые pushImage(uint16_t*) выводит без конвертации.
// Смешиваем в native RGB565, а храним с перестановкой байт.
inline void blendPixel(uint16_t* p, uint16_t rgb, int a) {
  if (a <= 0) return;
  uint32_t d = spread565(bswap16(*p));
  uint32_t src = spread565(rgb);
  d = ((d * (32 - a) + src * a) >> 5) & 0x07E0F81F;
  *p = bswap16((uint16_t)(d | (d >> 16)));
}

void setPixelSafe(uint16_t* buf, int x, int y, uint16_t rgb, int a) {
  if (x < 0 || x >= SCREEN_WIDTH || y < 0 || y >= SCREEN_HEIGHT || a <= 0) return;
  blendPixel(buf + y * SCREEN_WIDTH + x, rgb, a);
}

// Заполнение горизонтального интервала [xl, xr) строки цветом с прозрачностью
// 0..32: края с антиалиасингом, середина — прямой записью (без blend).
void fillSpanAlpha(uint16_t* buf, int y, float xl, float xr, uint16_t rgb, int alpha) {
  if (xr <= xl || alpha <= 0) return;
  if (xr <= 0 || xl >= SCREEN_WIDTH) return;
  if (xl < 0) xl = 0;
  if (xr > SCREEN_WIDTH) xr = SCREEN_WIDTH;
  uint16_t* row = buf + y * SCREEN_WIDTH;
  const int il = (int)xl, ir = (int)xr;
  if (il >= ir) {
    if (il >= 0 && il < SCREEN_WIDTH) {
      const int a = (int)((xr - xl) * alpha + 0.5f);
      if (a > 0) blendPixel(row + il, rgb, a);
    }
    return;
  }
  const int ca = (int)((il + 1 - xl) * alpha + 0.5f);
  if (ca > 0) blendPixel(row + il, rgb, ca);
  const int x0 = il + 1, x1 = ir - 1;
  if (x1 >= x0) {
    if (alpha >= 32) {
      const uint16_t v = bswap16(rgb);
      uint16_t* p = row + x0;
      for (int x = x0; x <= x1; ++x) *p++ = v;
    } else {
      for (int x = x0; x <= x1; ++x) blendPixel(row + x, rgb, alpha);
    }
  }
  if (ir < SCREEN_WIDTH) {
    const int cb = (int)((xr - ir) * alpha + 0.5f);
    if (cb > 0) blendPixel(row + ir, rgb, cb);
  }
}

// Горизонтальный интервал капсулы на строке yc (центр пикселя): пересечение
// полосы вокруг отрезка с полукругами на концах. Без per-pixel sqrt.
bool capsuleSpan(float ax, float ay, float bx, float by, float ux, float uy, float len,
                 float r, float yc, float& xl, float& xr) {
  if (yc < fminf(ay, by) - r || yc > fmaxf(ay, by) + r) return false;
  float lo = -1e9f, hi = 1e9f;
  bool body = len > 0.001f;
  const float dyy = yc - ay;
  if (body) {
    if (fabsf(uy) > 1e-4f) {
      const float xm = ax + dyy * (ux / uy);
      const float hw = r / fabsf(uy);
      lo = xm - hw;
      hi = xm + hw;
    } else if (fabsf(dyy) > r) {
      body = false;
    }
    if (body) {
      if (fabsf(ux) > 1e-4f) {
        float t0 = ax - dyy * (uy / ux);
        float t1 = t0 + len / ux;
        if (t0 > t1) { const float t = t0; t0 = t1; t1 = t; }
        if (t0 > lo) lo = t0;
        if (t1 < hi) hi = t1;
      } else {
        const float g = dyy * uy;
        if (g < 0 || g > len) body = false;
      }
    }
    if (body && lo > hi) body = false;
  }
  bool any = body;
  float a = lo, b = hi;
  const float r2 = r * r;
  const float da = yc - ay, db = yc - by;
  if (da * da < r2) {
    const float h = sqrtf(r2 - da * da);
    if (any) { if (a > ax - h) a = ax - h; if (b < ax + h) b = ax + h; }
    else { a = ax - h; b = ax + h; any = true; }
  }
  if (len > 0.001f && db * db < r2) {
    const float h = sqrtf(r2 - db * db);
    if (any) { if (a > bx - h) a = bx - h; if (b < bx + h) b = bx + h; }
    else { a = bx - h; b = bx + h; any = true; }
  }
  xl = a;
  xr = b;
  return any;
}

// Капсула: отрезок с радиусом; ядро + мягкий ореол. Построчно: на каждой
// строке вычисляется интервал капсулы, середина заливается напрямую.
void drawCapsule(uint16_t* buf, float ax, float ay, float bx, float by,
                 float rc, float rg, uint16_t coreRgb, uint16_t glowRgb) {
  const float dx = bx - ax, dy = by - ay;
  const float len = sqrtf(dx * dx + dy * dy);
  const float ux = len > 0.001f ? dx / len : 0.0f;
  const float uy = len > 0.001f ? dy / len : 0.0f;
  int y0 = (int)floorf(fminf(ay, by) - rg), y1 = (int)ceilf(fmaxf(ay, by) + rg);
  if (y1 < 0 || y0 >= SCREEN_HEIGHT) return;
  y0 = y0 < 0 ? 0 : y0;
  y1 = y1 >= SCREEN_HEIGHT ? SCREEN_HEIGHT - 1 : y1;
  const bool hasGlow = rg > rc + 0.01f;
  const float rgMid = hasGlow ? (rg + rc) * 0.5f : rg;
  for (int y = y0; y <= y1; ++y) {
    const float yc = y + 0.5f;
    float xl, xr;
    if (hasGlow) {
      // Ореол двумя полупрозрачными кольцами: снаружи слабее, ближе к
      // ядру ярче — видимое мягкое свечение без per-pixel градиента.
      if (capsuleSpan(ax, ay, bx, by, ux, uy, len, rg, yc, xl, xr)) {
        fillSpanAlpha(buf, y, xl, xr, glowRgb, 4);
      }
      if (capsuleSpan(ax, ay, bx, by, ux, uy, len, rgMid, yc, xl, xr)) {
        fillSpanAlpha(buf, y, xl, xr, glowRgb, 6);
      }
    }
    if (capsuleSpan(ax, ay, bx, by, ux, uy, len, rc, yc, xl, xr)) {
      fillSpanAlpha(buf, y, xl, xr, coreRgb, 32);
    }
  }
}

// Стрелка курсора: остриё вверх (y растёт вниз), выемка в основании; два
// прохода — обводка крупнее и заливка внутри.
void drawArrow(uint16_t* buf, float cx, float cy, uint16_t fillRgb, uint16_t strokeRgb) {
  for (int pass = 0; pass < 2; ++pass) {
    const uint16_t col = pass ? fillRgb : strokeRgb;
    const float tipY = cy - (pass ? 12.0f : 14.5f);
    const float baseY = cy + (pass ? 9.5f : 12.0f);
    const float notchY = cy + (pass ? 2.0f : 3.0f);
    const float halfW = pass ? 8.0f : 10.5f;
    int y0 = (int)floorf(tipY), y1 = (int)ceilf(baseY);
    y0 = y0 < 0 ? 0 : y0;
    y1 = y1 >= SCREEN_HEIGHT ? SCREEN_HEIGHT - 1 : y1;
    for (int y = y0; y <= y1; ++y) {
      const float py = y + 0.5f;
      if (py < tipY || py > baseY) continue;
      const float outer = halfW * (py - tipY) / (baseY - tipY);
      const float notch = py > notchY ? halfW * (py - notchY) / (baseY - notchY) : 0.0f;
      int xa = (int)ceilf(cx - outer - 0.5f);
      int xb = (int)floorf(cx + outer - 0.5f);
      xa = xa < 0 ? 0 : xa;
      xb = xb >= SCREEN_WIDTH ? SCREEN_WIDTH - 1 : xb;
      for (int x = xa; x <= xb; ++x) {
        const float px = x + 0.5f - cx;
        if (notch > 0 && fabsf(px) < notch) continue;
        setPixelSafe(buf, x, y, col, 32);
      }
    }
  }
}

// Здания: заливка полигонов по чётности (scanline) + тонкий контур.
// Полигоны маленькие (до десятков точек), поэтому сортировка пересечений на
// каждой строке недорога.
void drawBuildingPolygon(uint16_t* buf, const float* xs, const float* ys, int n,
                         uint16_t fillRgb, uint16_t edgeRgb, bool outline) {
  if (n < 3) return;
  float minY = ys[0], maxY = ys[0];
  for (int i = 1; i < n; ++i) {
    if (ys[i] < minY) minY = ys[i];
    if (ys[i] > maxY) maxY = ys[i];
  }
  int y0 = (int)floorf(minY), y1 = (int)ceilf(maxY);
  if (y1 < 0 || y0 >= SCREEN_HEIGHT) return;
  y0 = y0 < 0 ? 0 : y0;
  y1 = y1 >= SCREEN_HEIGHT ? SCREEN_HEIGHT - 1 : y1;
  const uint16_t fillStored = bswap16(fillRgb);

  for (int y = y0; y <= y1; ++y) {
    const float py = y + 0.5f;
    float inter[64];
    int cnt = 0;
    for (int i = 0; i < n; ++i) {
      const int j = (i + 1 == n) ? 0 : i + 1;
      const float ay = ys[i], by = ys[j];
      if ((ay <= py && by > py) || (by <= py && ay > py)) {
        const float t = (py - ay) / (by - ay);
        if (cnt < 64) inter[cnt++] = xs[i] + t * (xs[j] - xs[i]);
      }
    }
    if (cnt < 2) continue;
    for (int i = 1; i < cnt; ++i) {
      const float v = inter[i];
      int j = i - 1;
      while (j >= 0 && inter[j] > v) { inter[j + 1] = inter[j]; --j; }
      inter[j + 1] = v;
    }
    for (int k = 0; k + 1 < cnt; k += 2) {
      int xa = (int)ceilf(inter[k] - 0.5f);
      int xb = (int)floorf(inter[k + 1] - 0.5f);
      xa = xa < 0 ? 0 : xa;
      xb = xb >= SCREEN_WIDTH ? SCREEN_WIDTH - 1 : xb;
      if (xa > xb) continue;
      uint16_t* p = buf + y * SCREEN_WIDTH + xa;
      for (int x = xa; x <= xb; ++x) *p++ = fillStored;
    }
  }
  // Контур: тонкие капсулы (span-отрисовка, быстро). У мелких зданий
  // (меньше ~5 px) контур не рисуем: всё равно не виден, а строк много.
  if (!outline) return;
  for (int i = 0; i < n; ++i) {
    const int j = (i + 1 == n) ? 0 : i + 1;
    drawCapsule(buf, xs[i], ys[i], xs[j], ys[j], 0.8f, 0.8f, edgeRgb, edgeRgb);
  }
}

void drawBackgroundBuildings(uint16_t* buf, float headingRad) {
  if (!bdReady || bdCount <= 0 || !bdX || !bdY || !bdStart) return;
  const float originX = (float)((bdOriginLon - framePose.lon) * 111320.0 *
                                cos(framePose.lat * 0.017453292519943295));
  const float originY = (float)(-(bdOriginLat - framePose.lat) * 110540.0);
  const float c = cosf(headingRad), s = sinf(headingRad);
  const uint16_t fillRgb = rgb565(0x0E1F36);
  const uint16_t edgeRgb = rgb565(0x1E3E62);
  static float xs[64], ys[64];
  for (int b = 0; b < bdCount; ++b) {
    const int first = bdStart[b];
    const int last = bdStart[b + 1];
    const int n = last - first;
    if (n < 3 || n > 64) continue;
    bool anyVisible = false;
    for (int i = 0; i < n; ++i) {
      const float mx = originX + (float)bdX[first + i];
      const float my = originY + (float)bdY[first + i];
      const float sx = CURSOR_X + (mx * c + my * s) * renderPxPerM;
      const float sy = CURSOR_Y + (-mx * s + my * c) * renderPxPerM;
      xs[i] = sx;
      ys[i] = sy;
      if (sx > -20 && sx < SCREEN_WIDTH + 20 && sy > -20 && sy < SCREEN_HEIGHT + 20) anyVisible = true;
    }
    if (!anyVisible) continue;
    float bw = 0, bh = 0;
    {
      float minX = xs[0], maxX = xs[0], minY = ys[0], maxY = ys[0];
      for (int i = 1; i < n; ++i) {
        if (xs[i] < minX) minX = xs[i]; else if (xs[i] > maxX) maxX = xs[i];
        if (ys[i] < minY) minY = ys[i]; else if (ys[i] > maxY) maxY = ys[i];
      }
      bw = maxX - minX; bh = maxY - minY;
      if (maxX < 0 || minX > SCREEN_WIDTH || maxY < 0 || minY > SCREEN_HEIGHT) continue;
    }
    drawBuildingPolygon(buf, xs, ys, n, fillRgb, edgeRgb, bw >= 6.0f || bh >= 6.0f);
  }
}

// Цвета фоновых улиц по классам: 0 — крупные, 1 — обычные, 2 — проезды.
uint16_t bgStreetColor(uint8_t cls) {
  switch (cls) {
    case 0: return rgb565(0x4A9BE8);
    case 1: return rgb565(0x2F6FA8);
    default: return rgb565(0x1E4668);
  }
}

// Фоновые улицы: координаты точек уже в метрах от origin (обновляются при
// смене origin), поэтому при движении пересчитывается только сдвиг/поворот.
void drawBackgroundStreets(uint16_t* buf, float headingRad) {
  if (!bgReady || bgWayCount <= 0 || !bgX || !bgY || !bgClass || !bgWayStart) return;
  // Сдвиг origin относительно текущей позы (метры): точка пути =
  // origin + (dx, dy) − pose.
  const float originX = (float)((bgOriginLon - framePose.lon) * 111320.0 *
                                cos(framePose.lat * 0.017453292519943295));
  const float originY = (float)(-(bgOriginLat - framePose.lat) * 110540.0);
  const float c = cosf(headingRad), s = sinf(headingRad);
  for (int w = 0; w < bgWayCount; ++w) {
    const int first = bgWayStart[w];
    const int last = bgWayStart[w + 1];
    if (last - first < 2) continue;
    const uint8_t cls = bgClass[first];
    const uint16_t col = bgStreetColor(cls);
    const float rc = cls == 0 ? 2.6f : cls == 1 ? 1.8f : 1.1f;
    float prevX = 0, prevY = 0;
    bool havePrev = false;
    for (int i = first; i < last; ++i) {
      const float mx = originX + (float)bgX[i];
      const float my = originY + (float)bgY[i];
      const float sx = CURSOR_X + (mx * c + my * s) * renderPxPerM;
      const float sy = CURSOR_Y + (-mx * s + my * c) * renderPxPerM;
      if (havePrev) {
        // Короткие сегменты пропускаем, соединяя предыдущую точку со
        // следующей значимой: улицы OSM часто идут точками через 1–2 м.
        const float ddx = sx - prevX, ddy = sy - prevY;
        if (i + 1 < last && ddx * ddx + ddy * ddy < 4.0f) continue;
        const float minx = fminf(prevX, sx), maxx = fmaxf(prevX, sx);
        const float miny = fminf(prevY, sy), maxy = fmaxf(prevY, sy);
        if (maxx > -4 && minx < SCREEN_WIDTH + 4 && maxy > -4 && miny < SCREEN_HEIGHT + 4) {
          // Улицы рисуются без ореола: один интервал на строку.
          drawCapsule(buf, prevX, prevY, sx, sy, rc, rc, col, col);
        }
      }
      prevX = sx;
      prevY = sy;
      havePrev = true;
    }
  }
}

// Ровный тёмно-синий фон без градиента: один цвет на весь экран.
void fillBackground(uint16_t* buf) {
  const uint16_t c = bswap16(rgb565(0x0A1838));
  uint16_t* p = buf;
  for (int i = 0; i < SCREEN_WIDTH * SCREEN_HEIGHT; ++i) *p++ = c;
}

}  // namespace

void renderTask(void*);
void ensureDrawBuffers() {
  const size_t pixels = (size_t)SCREEN_WIDTH * SCREEN_HEIGHT;
  if (!frontBuf) {
    frontBuf = static_cast<uint16_t*>(
        heap_caps_malloc(pixels * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  if (!backBuf) {
    backBuf = static_cast<uint16_t*>(
        heap_caps_malloc(pixels * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
}

void nav_map_init() {
  ensureBuffers();
  ensureDrawBuffers();
  if (!dataMutex) dataMutex = xSemaphoreCreateMutex();
  if (!frameMutex) frameMutex = xSemaphoreCreateMutex();
  if (dataMutex && frameMutex && !renderTaskHandle) {
    if (xTaskCreatePinnedToCore(renderTask, "navmap", 8192, nullptr, 1, &renderTaskHandle, 0) != pdPASS) {
      renderTaskHandle = nullptr;
      storage_log("NAVMAP render task failed");
    }
  }
  storage_log("NAVMAP ready max=%u", (unsigned)SCENE_MAX_BYTES);
}

bool nav_map_apply_command(const char* cmd, uint32_t now) {
  (void)now;
  if (!cmd) return false;
  const bool isScene = tolower((unsigned char)cmd[0]) == 's' && tolower((unsigned char)cmd[1]) == 'c' &&
                       tolower((unsigned char)cmd[2]) == 'n' && cmd[3] == ' ';
  const bool isBg = tolower((unsigned char)cmd[0]) == 'b' && tolower((unsigned char)cmd[1]) == 'g' &&
                    cmd[2] == ' ';
  const bool isBd = tolower((unsigned char)cmd[0]) == 'b' && tolower((unsigned char)cmd[1]) == 'd' &&
                    cmd[2] == ' ';
  const bool isBx = tolower((unsigned char)cmd[0]) == 'b' && tolower((unsigned char)cmd[1]) == 'x' &&
                    cmd[2] == ' ';
  if (!isScene && !isBg && !isBd && !isBx) return false;
  const char* p = cmd + (isScene ? 4 : 3);
  uint32_t id = 0, bytes = 0, crc = 0;
  if (!parseUint(p, id) || !skipSpace(p)) return false;
  if (!parseUint(p, bytes) || !skipSpace(p)) return false;
  if (!parseUint(p, crc)) return false;
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
  if (*p != '\0') return false;

  const size_t limit = isScene ? SCENE_MAX_BYTES : ((isBd || isBx) ? BD_MAX_BYTES : BG_MAX_BYTES);
  if (bytes < 4 || bytes > limit) {
    storage_log("NAVMAP bad params id=%lu bytes=%lu", (unsigned long)id, (unsigned long)bytes);
    return true;
  }
  ensureBuffers();
  if (!rxBuf) { postMapEvent(false, id); return true; }
  // Кадр фона и сцена делят кольцо IMG: незавершённое сообщение другого
  // вида прерываем.
  nav_bg_abort_rx(isScene ? "scene start" : (isBd ? "bd start" : (isBx ? "bx start" : "bg start")));
  if (rxActive) finishRx(false, "new message");
  rxId = id;
  rxBytes = bytes;
  rxCrcExpected = crc;
  rxCrc = 0xFFFFFFFFu;
  rxReceived = 0;
  rxActive = true;
  rxKind = isScene ? 0 : (isBd ? 2 : (isBx ? 3 : 1));
  rxLastChunkAt = millis();
  storage_log("%s start id=%lu bytes=%lu",
              isScene ? "NAVMAP" : (isBd ? "NAVMAP bd" : (isBx ? "NAVMAP bx" : "NAVMAP bg")),
              (unsigned long)id, (unsigned long)bytes);
  return true;
}

bool nav_map_apply_pose(const char* cmd) {
  if (!cmd) return false;
  if (tolower((unsigned char)cmd[0]) != 'p' || tolower((unsigned char)cmd[1]) != 's' ||
      cmd[2] != ' ') {
    return false;
  }
  const char* p = cmd + 3;
  int32_t lat = 0, lon = 0, heading = 0, speed = 0;
  if (!parseInt(p, lat) || !skipSpace(p)) return false;
  if (!parseInt(p, lon) || !skipSpace(p)) return false;
  if (!parseInt(p, heading) || !skipSpace(p)) return false;
  if (!parseInt(p, speed)) return false;
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
  if (*p != '\0') return false;

  poseLatE7 = lat;
  poseLonE7 = lon;
  poseHeading10 = heading;
  poseSpeed10 = speed;
  havePose = true;
  stateVersion = stateVersion + 1;
  return true;
}

void nav_map_poll() {
  if (rxActive && (uint32_t)(millis() - rxLastChunkAt) > SCENE_STALL_MS) {
    finishRx(false, "stall");
  }
  if (!rxActive || !rxBuf) return;
  uint8_t chunk[BLELINK_IMG_CHUNK_MAX];
  size_t len = 0;
  for (int i = 0; i < 24; ++i) {
    if (!blelink_take_img_chunk(chunk, sizeof(chunk), &len)) break;
    if (!rxActive || len < 4) continue;
    const uint16_t id = (uint16_t)(chunk[0] | (chunk[1] << 8));
    const uint16_t offset = (uint16_t)(chunk[2] | (chunk[3] << 8));
    if (id != (uint16_t)rxId) continue;
    if (offset != (uint16_t)rxReceived) {
      finishRx(false, "chunk order");
      continue;
    }
    const size_t payload = len - 4;
    if (rxReceived + payload > rxBytes || rxReceived + payload > BD_MAX_BYTES) {
      // (SCENE_MAX_BYTES == BG_MAX_BYTES: общий предел буфера)
      finishRx(false, "overflow");
      continue;
    }
    memcpy(rxBuf + rxReceived, chunk + 4, payload);
    rxCrc = crc32Update(rxCrc, chunk + 4, payload);
    rxReceived += (uint32_t)payload;
    rxLastChunkAt = millis();
    if (rxReceived >= rxBytes) {
      finishRx(true, "done");
      break;
    }
  }
}

bool nav_map_receiving() { return rxActive; }

bool nav_map_available() { return sceneReady && sceneCount >= 2; }

uint32_t nav_map_version() { return stateVersion; }

// Собирает текущий кадр в backBuf (выполняется в задаче рендера).
void renderFrame() {
  if (!backBuf || !sceneReady || sceneCount < 2 || !sceneLat || !sceneLon) return;
  // Поза кадра: курс/скорость и сглаженный масштаб.
  takePose();
  const float speed = (float)poseSpeed10 / 10.0f;
  const float target = targetScale(speed);
  renderPxPerM += (target - renderPxPerM) * 0.3f;
  const float headingRad = framePose.headingRad;

  fillBackground(backBuf);
  drawBackgroundBuildings(backBuf, headingRad);
  drawBackgroundStreets(backBuf, headingRad);
  const uint16_t routeCore = rgb565(0xA6FF3D);
  const uint16_t routeGlow = rgb565(0x96FF3C);

  int routeStart = sceneCutIndex;
  float startX = 0, startY = 0;
  bool haveStart = false;
  if (sceneCount >= 2 && sceneCutIndex < sceneCount - 1) {
    float bestD2 = 1e18f;
    int bestSeg = -1;
    float bestPx = 0, bestPy = 0;
    float ax = metersX(sceneLon[sceneCutIndex], sceneLat[sceneCutIndex]);
    float ay = metersY(sceneLat[sceneCutIndex]);
    for (int i = sceneCutIndex; i < sceneCount - 1; ++i) {
      const float bx = metersX(sceneLon[i + 1], sceneLat[i + 1]);
      const float by = metersY(sceneLat[i + 1]);
      const float dx = bx - ax, dy = by - ay;
      const float len2 = dx * dx + dy * dy;
      float t = len2 > 1e-6f ? (-(ax * dx + ay * dy)) / len2 : 0.0f;
      if (t < 0) t = 0; else if (t > 1) t = 1;
      const float px = ax + t * dx, py = ay + t * dy;
      const float d2 = px * px + py * py;
      if (d2 < bestD2) {
        bestD2 = d2; bestSeg = i; bestPx = px; bestPy = py;
      }
      ax = bx; ay = by;
    }
    if (bestSeg >= 0 && bestD2 <= 40.0f * 40.0f) {
      sceneCutIndex = bestSeg;
      routeStart = bestSeg;
      startX = bestPx;
      startY = bestPy;
      haveStart = true;
    }
  }

  for (int pass = 0; pass < 2; ++pass) {
    float prevX = 0, prevY = 0;
    bool havePrev = false;
    int firstIndex = routeStart;
    if (haveStart) {
      toScreen(startX, startY, headingRad, prevX, prevY);
      havePrev = true;
      firstIndex = routeStart + 1;
    } else if (routeStart < sceneCount) {
      const float mx = metersX(sceneLon[routeStart], sceneLat[routeStart]);
      const float my = metersY(sceneLat[routeStart]);
      toScreen(mx, my, headingRad, prevX, prevY);
      havePrev = true;
      firstIndex = routeStart + 1;
    }
    for (int i = firstIndex; i < sceneCount; ++i) {
      const float mx = metersX(sceneLon[i], sceneLat[i]);
      const float my = metersY(sceneLat[i]);
      float sx, sy;
      toScreen(mx, my, headingRad, sx, sy);
      if (havePrev) {
        const float dx = sx - prevX, dy = sy - prevY;
        if (i + 1 < sceneCount && dx * dx + dy * dy < 6.0f) continue;
        const float minx = fminf(prevX, sx), maxx = fmaxf(prevX, sx);
        const float miny = fminf(prevY, sy), maxy = fmaxf(prevY, sy);
        if (maxx > -16 && minx < SCREEN_WIDTH + 16 && maxy > -16 && miny < SCREEN_HEIGHT + 16) {
          if (pass == 0) drawCapsule(backBuf, prevX, prevY, sx, sy, 2.5f, 10.0f, routeGlow, routeGlow);
          else drawCapsule(backBuf, prevX, prevY, sx, sy, 3.0f, 3.0f, routeCore, routeCore);
        }
      }
      prevX = sx;
      prevY = sy;
      havePrev = true;
    }
  }

  // Точка назначения — маленький ромб в конце маршрута, если виден.
  {
    const float mx = metersX(sceneLon[sceneCount - 1], sceneLat[sceneCount - 1]);
    const float my = metersY(sceneLat[sceneCount - 1]);
    float dx, dy;
    toScreen(mx, my, headingRad, dx, dy);
    if (dx > 12 && dx < SCREEN_WIDTH - 12 && dy > 12 && dy < SCREEN_HEIGHT - 12) {
      const float r = 6.0f;
      const uint16_t fill = rgb565(0xA6FF3D);
      for (int y = (int)(dy - r); y <= (int)(dy + r); ++y) {
        for (int x = (int)(dx - r); x <= (int)(dx + r); ++x) {
          if (fabsf(x + 0.5f - dx) + fabsf(y + 0.5f - dy) <= r) {
            setPixelSafe(backBuf, x, y, fill, 32);
          }
        }
      }
    }
  }

  drawArrow(backBuf, CURSOR_X, CURSOR_Y, rgb565(0xFFFFFF), rgb565(0x020816));
}

void renderTask(void*) {
  for (;;) {
    if (stateVersion == builtVersion && frameReady) {
      vTaskDelay(pdMS_TO_TICKS(8));
      continue;
    }
    if (dataMutex && xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      const uint32_t v = stateVersion;
      if (sceneReady && sceneCount >= 2) {
        renderFrame();
        if (frameMutex && xSemaphoreTake(frameMutex, portMAX_DELAY) == pdTRUE) {
          uint16_t* t = frontBuf;
          frontBuf = backBuf;
          backBuf = t;
          frameReady = true;
          builtVersion = v;
          xSemaphoreGive(frameMutex);
        }
      } else {
        builtVersion = v;
      }
      xSemaphoreGive(dataMutex);
    }
  }
}

// Копирует готовый кадр карты (frontBuf, в PSRAM) в текущий спрайт кадра UI.
// PushImage по 360 строк в PSRAM занимает ~20 мс — это фриз; поэтому кадр
// копируется построчно (memcpy строки 720 Б — ~3-4 мс суммарно), а
// переключение frontBuf/backBuf идёт под коротким frameMutex только вокруг
// смены указателя.
void nav_map_draw(uint16_t* dstBuffer) {
  if (!sceneReady || sceneCount < 2 || !frontBuf || !dstBuffer) return;
  // Копируем под frameMutex, чтобы рендер-задача не подменила кадр посреди
  // копирования. Без memset: буфер сразу перезаписывается.
  if (frameMutex && xSemaphoreTake(frameMutex, portMAX_DELAY) == pdTRUE) {
    if (frameReady) {
      uint32_t t0 = micros();
      // 32-битными словами: memcpy из PSRAM в PSRAM вдвое медленнее.
      const size_t pixels = (size_t)SCREEN_WIDTH * SCREEN_HEIGHT;
      uint32_t* d = reinterpret_cast<uint32_t*>(dstBuffer);
      const uint32_t* src = reinterpret_cast<const uint32_t*>(frontBuf);
      for (size_t i = 0; i < pixels / 2; ++i) d[i] = src[i];
      if (pixels & 1) dstBuffer[pixels - 1] = frontBuf[pixels - 1];
      const uint32_t dt = micros() - t0;
      if (dt > 8000) storage_log("NAVMAP copy us=%lu", (unsigned long)dt);
    }
    xSemaphoreGive(frameMutex);
  }
}

void nav_map_abort_rx(const char* why) {
  if (rxActive) finishRx(false, why);
}

bool nav_map_debug_scene(const int32_t* latE7, const int32_t* lonE7, int count,
                         int32_t poseLatE7, int32_t poseLonE7, float headingDeg) {
  if (!latE7 || !lonE7 || count < 2 || count > SCENE_MAX_POINTS) return false;
  ensureBuffers();
  DataLock lock;
  if (!sceneLat || !sceneLon) return false;
  for (int i = 0; i < count; ++i) {
    sceneLat[i] = (double)latE7[i] / 1e7;
    sceneLon[i] = (double)lonE7[i] / 1e7;
  }
  sceneCount = count;
  sceneCutIndex = 0;
  poseLatE7 = poseLatE7;
  poseLonE7 = poseLonE7;
  poseHeading10 = (int32_t)llround(headingDeg * 10.0f);
  poseSpeed10 = 0;
  renderPxPerM = targetScale(0);
  havePose = true;
  sceneReady = true;
  stateVersion = stateVersion + 1;
  return true;
}

// Тестовые фоновые улицы без телефона: сетка кварталов вокруг позы.
// Позволяет проверить отрисовку улиц на столе (команда `navmap bg`).
bool nav_map_debug_bg(int32_t originLatE7, int32_t originLonE7) {
  ensureBuffers();
  DataLock lock;
  if (!bgX || !bgY || !bgClass || !bgWayStart) return false;
  const int grid = 8;
  int t = 0, ways = 0;
  const int16_t step = 80;  // 80 м между улицами
  for (int i = 0; i <= grid; ++i) {
    const int16_t off = (int16_t)((i - grid / 2) * step);
    // вертикальная улица
    if (t + 2 <= BG_MAX_POINTS && ways < BG_MAX_WAYS) {
      bgWayStart[ways] = (uint16_t)t;
      bgX[t] = off; bgY[t] = -4 * step; bgClass[t] = (i % 2 == 0) ? 0 : 1; ++t;
      bgX[t] = off; bgY[t] = 4 * step; bgClass[t] = (i % 2 == 0) ? 0 : 1; ++t;
      ++ways;
    }
    // горизонтальная улица
    if (t + 2 <= BG_MAX_POINTS && ways < BG_MAX_WAYS) {
      bgWayStart[ways] = (uint16_t)t;
      bgX[t] = -4 * step; bgY[t] = off; bgClass[t] = (i % 2 == 0) ? 0 : 1; ++t;
      bgX[t] = 4 * step; bgY[t] = off; bgClass[t] = (i % 2 == 0) ? 0 : 1; ++t;
      ++ways;
    }
  }
  bgWayStart[ways] = (uint16_t)t;
  bgWayCount = ways;
  bgPointCount = t;
  bgOriginLat = (double)originLatE7 / 1e7;
  bgOriginLon = (double)originLonE7 / 1e7;
  bgReady = true;
  stateVersion = stateVersion + 1;
  return true;
}

// Тестовые здания без телефона: несколько прямоугольников вокруг origin.
bool nav_map_debug_bd(int32_t originLatE7, int32_t originLonE7) {
  ensureBuffers();
  DataLock lock;
  if (!bdX || !bdY || !bdStart) return false;
  int t = 0, n = 0;
  for (int gy = -3; gy <= 3 && n < BD_MAX_BUILDINGS; ++gy) {
    for (int gx = -3; gx <= 3 && n < BD_MAX_BUILDINGS; ++gx) {
      const int16_t x = (int16_t)(gx * 80 + 15);
      const int16_t y = (int16_t)(gy * 80 + 15);
      if (t + 4 > BD_MAX_POINTS) break;
      bdStart[n++] = (uint16_t)t;
      bdX[t] = x; bdY[t] = y; ++t;
      bdX[t] = (int16_t)(x + 45); bdY[t] = y; ++t;
      bdX[t] = (int16_t)(x + 45); bdY[t] = (int16_t)(y + 35); ++t;
      bdX[t] = x; bdY[t] = (int16_t)(y + 35); ++t;
    }
  }
  bdStart[n] = (uint16_t)t;
  bdCount = n;
  bdPointCount = t;
  bdOriginLat = (double)originLatE7 / 1e7;
  bdOriginLon = (double)originLonE7 / 1e7;
  bdReady = true;
  stateVersion = stateVersion + 1;
  return true;
}

void nav_map_clear(const char* why) {
  if (rxActive) finishRx(false, "clear");
  DataLock lock;
  sceneReady = false;
  sceneCount = 0;
  sceneCutIndex = 0;
  bgReady = false;
  bgPointCount = 0;
  bgWayCount = 0;
  bdReady = false;
  bdPointCount = 0;
  bdCount = 0;
  havePose = false;
  frameReady = false;
  builtVersion = stateVersion;
  stateVersion = stateVersion + 1;
  storage_log("NAVMAP cleared (%s)", why ? why : "?");
}
