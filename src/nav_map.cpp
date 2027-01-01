/*
 * Векторная навигационная карта экрана Nav.
 *
 * Поток:
 *   UI-задача: nav_map_apply_command() (команды SCN/BG/BD/BX из CMD),
 *              nav_map_poll() (бинарные чанки из характеристики IMG) и
 *              nav_map_apply_pose() (команда PS из CMD);
 *   задача рендера на core 0: собирает кадр в backBuf и публикует его в
 *              frontBuf; nav_map_take_frame() из UI лишь меняет буфер спрайта
 *              на готовый кадр, без копирования.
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
// Пауза между чанками, после которой сообщение считается потерянным: при
// MTU 23 (после переподключения, до обмена MTU) сцена идёт сотнями мелких
// чанков.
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

// Готовая сцена: точки в метрах от origin сцены (x на восток, y на юг).
// Два слота: UI-задача пишет в неактивный, задача рендера читает снимок
// активного без долгого мьютекса.
struct SceneData {
  float* x = nullptr;
  float* y = nullptr;
  double originLat = 0, originLon = 0;
  double cosOriginLat = 1.0;
  int32_t originLatE7 = 0, originLonE7 = 0;
  int count = 0;
  bool ready = false;
  uint32_t gen = 0;  // номер сцены: по нему рендер сбрасывает разрез маршрута
};
SceneData scenes[2];
int activeScene = 0;

// Индекс начала непройденной части маршрута и доля сегмента (0…1), где стоит
// срез. Обрезка по текущей позе двигается только вперёд, чтобы шум GPS не
// возвращал пройденный участок. Пока маршрут не захвачен (новая сцена),
// ближайшая точка ищется по всей сцене; после захвата — только вперёд в
// пределах небольшого окна по длине маршрута: так пересечение петли или
// эстакады не перескакивает на более позднюю ветку и петля не исчезает.
// Живёт в задаче рендера.
int sceneCutIndex = 0;
float sceneCutT = 0.0f;
uint32_t cutSceneGen = 0;
uint32_t nextSceneGen = 0;
bool routeLocked = false;
uint32_t lastCutMs = 0;

// Радиус поиска текущей точки на маршруте, допуск выбора более ранней ветки
// при почти одинаковом расстоянии и окно продвижения среза вперёд по длине
// маршрута (запас + пройденное с прошлого кадра расстояние по скорости).
constexpr float ROUTE_MATCH_RADIUS_M = 40.0f;
constexpr float ROUTE_TIE_TOLERANCE_M = 3.0f;
constexpr float ROUTE_LOOKAHEAD_MARGIN_M = 20.0f;
constexpr float ROUTE_LOOKAHEAD_SPEED_FACTOR = 1.5f;

// Поза: широта/долгота в 1e-7, курс (градусы × 10), скорость (км/ч × 10).
// Снимок четырёх полей делается под poseMutex, чтобы кадр не смешал новую
// широту со старым курсом.
int32_t poseLatE7 = 0, poseLonE7 = 0;
int32_t poseHeading10 = 0, poseSpeed10 = 0;
bool havePose = false;
SemaphoreHandle_t poseMutex = nullptr;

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
float* routeSx = nullptr;                 // экранные координаты точек маршрута на кадр
float* routeSy = nullptr;
volatile uint32_t stateVersion = 0;       // меняется при новых данных/позе
volatile uint32_t builtVersion = 0;       // версия данных, из которой собран кадр
volatile uint32_t frameSeq = 0;           // номер опубликованного кадра (для UI)
volatile bool frameReady = false;         // frontBuf хотя бы раз собран
volatile bool framePending = false;       // новый кадр ещё не забрала UI-задача
// Какие слоты сейчас читает задача рендера: писатель выбирает другой слот.
volatile bool renderBusy = false;
// Задача рендера не спит в ожидании работы: собирает кадр или продолжает
// двигать позу. В отличие от renderBusy не сбрасывается между кадрами, поэтому
// UI-задача надёжно видит, что рендер ещё будет трогать PSRAM.
volatile bool renderWork = false;
volatile int renderScene = 0, renderBg = 0, renderBd = 0;

// Счётчики задачи рендера за отчётный интервал (PERF): сколько кадров
// собрано, среднее и максимальное время сборки.
uint32_t renderReportAt = 0;
uint32_t renderCount = 0;
uint32_t renderUsSum = 0;
uint32_t renderUsMax = 0;
// Разбивка времени кадра по этапам (для оценки, что именно тормозит).
uint32_t renderSecFill = 0, renderSecBd = 0, renderSecBg = 0, renderSecRoute = 0,
         renderSecArrow = 0;
uint32_t renderSecFillSum = 0, renderSecBdSum = 0, renderSecBgSum = 0,
         renderSecRouteSum = 0, renderSecArrowSum = 0;

// Короткий RAII-захват dataMutex: данные карты пишет UI-задача, читает
// задача рендера.
struct DataLock {
  bool held;
  DataLock() : held(dataMutex && xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {}
  ~DataLock() { if (held) xSemaphoreGive(dataMutex); }
};

// Короткий RAII-захват poseMutex: позу пишет UI-задача, читает рендер.
struct PoseLock {
  bool held;
  PoseLock() : held(poseMutex && xSemaphoreTake(poseMutex, portMAX_DELAY) == pdTRUE) {}
  ~PoseLock() { if (held) xSemaphoreGive(poseMutex); }
};

// Сглаженный масштаб живёт в задаче рендера (UI его не трогает).
float renderPxPerM = 4.5f;

// Фоновые улицы: координаты точек в метрах от origin (x на восток, y на юг).
// Класс каждого отрезка — у точки, с которой он начинается (wayClass[i]).
// cosOriginLat — косинус широты origin: x пересчитан телефоном с ним, а
// отрисовка идёт в системе позы со своим косинусом, поэтому при сдвиге
// x умножается на их отношение.
struct BgData {
  double originLat = 0, originLon = 0;
  double cosOriginLat = 1.0;
  int16_t* x = nullptr;
  int16_t* y = nullptr;
  uint8_t* cls = nullptr;
  uint16_t* wayStart = nullptr;  // wayCount + 1 смещений начала путей
  int wayCount = 0;
  int pointCount = 0;
  bool ready = false;
};
BgData bgs[2];
int activeBg = 0;

// Контуры зданий: точки в метрах от своего origin, пути — замкнутые полигоны.
struct BdData {
  double originLat = 0, originLon = 0;
  double cosOriginLat = 1.0;
  int16_t* x = nullptr;
  int16_t* y = nullptr;
  uint16_t* start = nullptr;  // count + 1 смещений начала контуров
  int count = 0;
  int pointCount = 0;
  bool ready = false;
};
BdData bds[2];
int activeBd = 0;

// Снимок всех данных карты для одного кадра (задача рендера).
struct MapSnapshot {
  SceneData scene;
  BgData bg;
  BdData bd;
  uint8_t theme = 0;
};

int writeSceneSlotLocked() {
  return renderBusy ? (renderScene == 0 ? 1 : 0) : (activeScene == 0 ? 1 : 0);
}
int writeBgSlotLocked() {
  return renderBusy ? (renderBg == 0 ? 1 : 0) : (activeBg == 0 ? 1 : 0);
}
int writeBdSlotLocked() {
  return renderBusy ? (renderBd == 0 ? 1 : 0) : (activeBd == 0 ? 1 : 0);
}


float targetScale(float speedKph) {
  // Крупнее на всех скоростях: на месте виден почти один перекрёсток
  // (радиус ~40 м), на 90 км/ч — ~180 м вместо прежних ~360 м.
  static constexpr float kSpeed[] = {0, 15, 30, 50, 70, 90};
  static constexpr float kScale[] = {4.5f, 3.0f, 2.2f, 1.6f, 1.25f, 1.0f};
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

bool sceneSlotAllocated(const SceneData& s) { return s.x && s.y; }
bool bgSlotAllocated(const BgData& b) {
  return b.x && b.y && b.cls && b.wayStart;
}
bool bdSlotAllocated(const BdData& b) { return b.x && b.y && b.start; }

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
    const int ws = writeBgSlotLocked();
    const int ds = writeBdSlotLocked();
    BgData& bg = bgs[ws];
    BdData& bd = bds[ds];
    if (!bgSlotAllocated(bg) || !bdSlotAllocated(bd)) {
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
      bg.wayStart[w] = (uint16_t)t;
      for (uint16_t i = 0; i < n; ++i) {
        bg.x[t] = (int16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
        bg.y[t] = (int16_t)(rxBuf[off + 2] | (rxBuf[off + 3] << 8));
        bg.cls[t] = cls;
        off += 4;
        ++t;
      }
    }
    bg.wayStart[wayCount] = (uint16_t)t;
    bg.wayCount = (int)wayCount;
    bg.originLat = (double)originLatE7 / 1e7;
    bg.originLon = (double)originLonE7 / 1e7;
    bg.cosOriginLat = cos(bg.originLat * 0.017453292519943295);
    bg.pointCount = t;
    bg.ready = true;

    t = 0;
    for (uint16_t i = 0; i < bldCount; ++i) {
      const uint16_t n = (uint16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
      off += 2;
      bd.start[i] = (uint16_t)t;
      for (uint16_t k = 0; k < n; ++k) {
        bd.x[t] = (int16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
        bd.y[t] = (int16_t)(rxBuf[off + 2] | (rxBuf[off + 3] << 8));
        off += 4;
        ++t;
      }
    }
    bd.start[bldCount] = (uint16_t)t;
    bd.count = (int)bldCount;
    bd.originLat = (double)originLatE7 / 1e7;
    bd.originLon = (double)originLonE7 / 1e7;
    bd.cosOriginLat = cos(bd.originLat * 0.017453292519943295);
    bd.pointCount = t;
    bd.ready = true;

    activeBg = ws;
    activeBd = ds;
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
    const int ds = writeBdSlotLocked();
    BdData& bd = bds[ds];
    if (!bdSlotAllocated(bd)) { postMapEvent(false, rxId); return; }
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
      bd.start[i] = (uint16_t)t;
      for (uint16_t k = 0; k < n; ++k) {
        bd.x[t] = (int16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
        bd.y[t] = (int16_t)(rxBuf[off + 2] | (rxBuf[off + 3] << 8));
        off += 4;
        ++t;
      }
    }
    bd.start[count] = (uint16_t)t;
    bd.count = (int)count;
    bd.originLat = (double)originLatE7 / 1e7;
    bd.originLon = (double)originLonE7 / 1e7;
    bd.cosOriginLat = cos(bd.originLat * 0.017453292519943295);
    bd.pointCount = t;
    bd.ready = true;
    activeBd = ds;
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
    const int ws = writeBgSlotLocked();
    BgData& bg = bgs[ws];
    if (!bgSlotAllocated(bg)) { postMapEvent(false, rxId); return; }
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
      bg.wayStart[w] = (uint16_t)t;
      for (uint16_t i = 0; i < n; ++i) {
        const int16_t dx = (int16_t)(rxBuf[off] | (rxBuf[off + 1] << 8));
        const int16_t dy = (int16_t)(rxBuf[off + 2] | (rxBuf[off + 3] << 8));
        off += 4;
        bg.x[t] = dx;
        bg.y[t] = dy;
        bg.cls[t] = cls;
        ++t;
      }
    }
    bg.wayStart[wayCount] = (uint16_t)t;
    bg.wayCount = (int)wayCount;
    bg.originLat = (double)originLatE7 / 1e7;
    bg.originLon = (double)originLonE7 / 1e7;
    bg.cosOriginLat = cos(bg.originLat * 0.017453292519943295);
    bg.pointCount = t;
    bg.ready = true;
    activeBg = ws;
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
  const int ss = writeSceneSlotLocked();
  SceneData& scene = scenes[ss];
  if (!sceneSlotAllocated(scene)) { postMapEvent(false, rxId); return; }
  const int32_t originLatE7 = readI32(rxBuf + 4);
  const int32_t originLonE7 = readI32(rxBuf + 4 + 4);
  const double originLat = (double)originLatE7 / 1e7;
  const double originLon = (double)originLonE7 / 1e7;
  const double cosOrigin = cos(originLat * 0.017453292519943295);
  const double mLon = 111320.0 * cosOrigin;
  for (int i = 0; i < (int)count; ++i) {
    const int32_t latE7 = readI32(rxBuf + 4 + i * 8);
    const int32_t lonE7 = readI32(rxBuf + 4 + i * 8 + 4);
    scene.x[i] = (float)((double)(lonE7 - originLonE7) / 1e7 * mLon);
    scene.y[i] = (float)(-(double)(latE7 - originLatE7) / 1e7 * 110540.0);
  }
  scene.originLat = originLat;
  scene.originLon = originLon;
  scene.cosOriginLat = cosOrigin;
  scene.originLatE7 = originLatE7;
  scene.originLonE7 = originLonE7;
  scene.count = (int)count;
  scene.ready = true;
  scene.gen = ++nextSceneGen;
  activeScene = ss;
  {
    PoseLock plock;
    if (!havePose) {
      poseLatE7 = originLatE7;
      poseLonE7 = originLonE7;
      havePose = true;
    }
  }
  stateVersion = stateVersion + 1;
  storage_log("NAVMAP scene id=%lu n=%u", (unsigned long)rxId, (unsigned)count);
  postMapEvent(true, rxId);
}

void ensureBuffers() {
  if (!rxBuf) {
    rxBuf = static_cast<uint8_t*>(
        heap_caps_malloc(BD_MAX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  for (int s = 0; s < 2; ++s) {
    if (!scenes[s].x) {
      scenes[s].x = static_cast<float*>(
          heap_caps_malloc(SCENE_MAX_POINTS * sizeof(float), MALLOC_CAP_SPIRAM));
    }
    if (!scenes[s].y) {
      scenes[s].y = static_cast<float*>(
          heap_caps_malloc(SCENE_MAX_POINTS * sizeof(float), MALLOC_CAP_SPIRAM));
    }
    if (!bgs[s].x) {
      bgs[s].x = static_cast<int16_t*>(
          heap_caps_malloc(BG_MAX_POINTS * sizeof(int16_t), MALLOC_CAP_SPIRAM));
    }
    if (!bgs[s].y) {
      bgs[s].y = static_cast<int16_t*>(
          heap_caps_malloc(BG_MAX_POINTS * sizeof(int16_t), MALLOC_CAP_SPIRAM));
    }
    if (!bgs[s].cls) {
      bgs[s].cls = static_cast<uint8_t*>(heap_caps_malloc(BG_MAX_POINTS, MALLOC_CAP_SPIRAM));
    }
    if (!bgs[s].wayStart) {
      bgs[s].wayStart = static_cast<uint16_t*>(
          heap_caps_malloc((BG_MAX_WAYS + 1) * sizeof(uint16_t), MALLOC_CAP_SPIRAM));
    }
    if (!bds[s].x) {
      bds[s].x = static_cast<int16_t*>(
          heap_caps_malloc(BD_MAX_POINTS * sizeof(int16_t), MALLOC_CAP_SPIRAM));
    }
    if (!bds[s].y) {
      bds[s].y = static_cast<int16_t*>(
          heap_caps_malloc(BD_MAX_POINTS * sizeof(int16_t), MALLOC_CAP_SPIRAM));
    }
    if (!bds[s].start) {
      bds[s].start = static_cast<uint16_t*>(
          heap_caps_malloc((BD_MAX_BUILDINGS + 1) * sizeof(uint16_t), MALLOC_CAP_SPIRAM));
    }
  }
}

// Активная сцена для чтения (в UI-задаче под dataMutex, в рендере — из снимка).
SceneData activeSceneData() { return scenes[activeScene]; }

// Локальные метры от позы, снятой в начале кадра (рендер-задача).
struct LocalPose {
  double lat, lon;
  float headingRad;
};
LocalPose framePose = {0, 0, 0};
float frameSpeed = 0.0f;

// Сглаживание позы: задача рендера плавно доводит показанную позу до
// последнего PS за POSE_TAU_S. При редких пакетах позы карта едет
// непрерывно, а не прыгает раз в секунду.
constexpr float POSE_TAU_S = 0.15f;
double shownLat = 0, shownLon = 0;
float shownHeadingDeg = 0, shownSpeedKph = 0;
bool shownValid = false;
uint32_t lastFrameUs = 0;
uint32_t lastPoseMs = 0;
volatile bool poseSnapRequest = false;
volatile bool scaleSnapRequest = false;

float wrapAngleDeg(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

bool readTargetPose(double& lat, double& lon, float& headingDeg, float& speedKph) {
  int32_t ilat = 0, ilon = 0, ih = 0, isp = 0;
  bool ok = false;
  if (poseMutex && xSemaphoreTake(poseMutex, portMAX_DELAY) == pdTRUE) {
    ok = havePose;
    ilat = poseLatE7;
    ilon = poseLonE7;
    ih = poseHeading10;
    isp = poseSpeed10;
    xSemaphoreGive(poseMutex);
  }
  if (!ok) return false;
  lat = (double)ilat / 1e7;
  lon = (double)ilon / 1e7;
  headingDeg = (float)ih / 10.0f;
  speedKph = (float)isp / 10.0f;
  return true;
}

bool poseAnimating() {
  double tLat, tLon;
  float tH, tSp;
  if (!readTargetPose(tLat, tLon, tH, tSp)) return false;
  if (poseSnapRequest || !shownValid) return true;
  const double mLon = 111320.0 * cos(shownLat * 0.017453292519943295);
  const double dLat = (tLat - shownLat) * 110540.0;
  const double dLon = (tLon - shownLon) * mLon;
  return fabs(dLat) > 0.15 || fabs(dLon) > 0.15 ||
         fabsf(wrapAngleDeg(tH - shownHeadingDeg)) > 0.5f ||
         fabsf(tSp - shownSpeedKph) > 0.2f;
}

void updateFramePose(float dt) {
  double tLat, tLon;
  float tH, tSp;
  if (!readTargetPose(tLat, tLon, tH, tSp)) return;
  if (poseSnapRequest) {
    poseSnapRequest = false;
    shownValid = false;
  }
  if (!shownValid) {
    shownLat = tLat;
    shownLon = tLon;
    shownHeadingDeg = tH;
    shownSpeedKph = tSp;
    shownValid = true;
  } else if (dt > 0.0f) {
    const float k = 1.0f - expf(-dt / POSE_TAU_S);
    shownLat += (tLat - shownLat) * k;
    shownLon += (tLon - shownLon) * k;
    shownHeadingDeg += wrapAngleDeg(tH - shownHeadingDeg) * k;
    shownSpeedKph += (tSp - shownSpeedKph) * k;
  }
  framePose.lat = shownLat;
  framePose.lon = shownLon;
  framePose.headingRad = shownHeadingDeg * 0.017453292519943295f;
  frameSpeed = shownSpeedKph;
}

// Косинус широты текущей позы: нужен и для перевода долготы в метры, и для
// масштаба фона. Считается один раз на кадр, а не на каждую точку маршрута.
double frameCosLat = 1.0;

void toScreen(float x, float y, float c, float s, float& sx, float& sy) {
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
    const float tipY = cy - (pass ? 15.5f : 20.0f);
    const float baseY = cy + (pass ? 12.5f : 17.0f);
    const float notchY = cy + (pass ? 2.5f : 4.0f);
    const float halfW = pass ? 9.7f : 14.5f;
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

// Палитра темы векторной карты. Индекс — значение настройки navTheme
// (SETTINGS_NAV_THEME в include/settings.h): 0 — классическая, 1 — синяя по
// референсу, 2 — серая по второму референсу, 3 — розовая по третьему
// референсу.
struct MapTheme {
  uint32_t background;
  uint32_t buildingFill;
  uint32_t buildingEdge;
  uint32_t streetMajor;
  uint32_t streetNormal;
  uint32_t streetMinor;
  uint32_t route;
  uint32_t routeGlow;
  uint32_t destination;
  uint32_t arrowFill;
  uint32_t arrowStroke;
  uint32_t arrowCircleColor;
  bool arrowCircle;
};

const MapTheme kThemes[] = {
    // Классическая: тёмно-синий фон, синие улицы, салатовый маршрут, белая
    // стрелка с тёмной обводкой.
    {0x0A1838, 0x0E1F36, 0x1E3E62, 0x4A9BE8, 0x2F6FA8, 0x1E4668,
     0xA6FF3D, 0x96FF3C, 0xA6FF3D, 0xFFFFFF, 0x020816, 0x000000, false},
    // Синяя по референсу: серо-синий фон, светлые здания, тёмные улицы,
    // голубой маршрут, голубая стрелка с белой обводкой.
    {0x3B4E6C, 0x4C6987, 0x33445A, 0x2E3442, 0x303B4D, 0x344357,
     0x0D8CF5, 0x1479D0, 0x0D8CF5, 0x0D8CF5, 0xFFFFFF, 0x000000, false},
    // Серая по второму референсу: тёмно-серый фон, более тёмные здания,
    // светлые серые крупные улицы, серо-голубые обычные, зелёный маршрут,
    // белая стрелка с серой обводкой.
    {0x4B4B4B, 0x3E3E44, 0x5A5A60, 0x8A8A8A, 0x6E7778, 0x5C6668,
     0x34C400, 0x2EA800, 0x34C400, 0xFFFFFF, 0x9E9E9E, 0x000000, false},
    // Розовая по третьему референсу: светлый серо-розовый фон, серые здания,
    // серо-голубые улицы, розовый маршрут со светлым ореолом, белая стрелка
    // в чёрном круге.
    {0xA8A0A0, 0x908A8E, 0x7E7A80, 0x858B99, 0x95929A, 0x9D989C,
     0xF06CB8, 0xF8C8E4, 0xF06CB8, 0xFFFFFF, 0x000000, 0x000000, true},
};
constexpr uint8_t NAV_THEME_COUNT = sizeof(kThemes) / sizeof(kThemes[0]);

// Тема, запрошенная UI-задачей; задача рендера сравнивает её с builtTheme и
// при расхождении собирает кадр заново. Невалидный индекс — классическая тема.
volatile uint8_t requestedTheme = 0;
volatile uint8_t builtTheme = 0xFF;

const MapTheme& themeFor(uint8_t idx) {
  return kThemes[idx < NAV_THEME_COUNT ? idx : 0];
}

void drawBackgroundBuildings(uint16_t* buf, const BdData& bd, float headingRad,
                             const MapTheme& theme) {
  if (!bd.ready || bd.count <= 0 || !bd.x || !bd.y || !bd.start) return;
  const float originX = (float)((bd.originLon - framePose.lon) * 111320.0 * frameCosLat);
  const float originY = (float)(-(bd.originLat - framePose.lat) * 110540.0);
  // Точки зданий закодированы с косинусом широты origin, а кадр строится в
  // системе позы: разница косинусов даёт масштаб по x.
  const float xScale = (float)(frameCosLat / bd.cosOriginLat);
  const float c = cosf(headingRad), s = sinf(headingRad);
  const uint16_t fillRgb = rgb565(theme.buildingFill);
  const uint16_t edgeRgb = rgb565(theme.buildingEdge);
  static float xs[64], ys[64];
  for (int b = 0; b < bd.count; ++b) {
    const int first = bd.start[b];
    const int last = bd.start[b + 1];
    const int n = last - first;
    if (n < 3 || n > 64) continue;
    bool anyVisible = false;
    for (int i = 0; i < n; ++i) {
      const float mx = originX + (float)bd.x[first + i] * xScale;
      const float my = originY + (float)bd.y[first + i];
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
uint16_t bgStreetColor(uint8_t cls, const MapTheme& theme) {
  switch (cls) {
    case 0: return rgb565(theme.streetMajor);
    case 1: return rgb565(theme.streetNormal);
    default: return rgb565(theme.streetMinor);
  }
}

// Фоновые улицы: координаты точек уже в метрах от origin (обновляются при
// смене origin), поэтому при движении пересчитывается только сдвиг/поворот.
void drawBackgroundStreets(uint16_t* buf, const BgData& bg, float headingRad,
                           const MapTheme& theme) {
  if (!bg.ready || bg.wayCount <= 0 || !bg.x || !bg.y || !bg.cls || !bg.wayStart) return;
  // Сдвиг origin относительно текущей позы (метры): точка пути =
  // origin + (dx, dy) − pose.
  const float originX = (float)((bg.originLon - framePose.lon) * 111320.0 * frameCosLat);
  const float originY = (float)(-(bg.originLat - framePose.lat) * 110540.0);
  const float xScale = (float)(frameCosLat / bg.cosOriginLat);
  const float c = cosf(headingRad), s = sinf(headingRad);
  for (int w = 0; w < bg.wayCount; ++w) {
    const int first = bg.wayStart[w];
    const int last = bg.wayStart[w + 1];
    if (last - first < 2) continue;
    const uint8_t cls = bg.cls[first];
    const uint16_t col = bgStreetColor(cls, theme);
    // Ширина улицы следует за масштабом (в метрах), но ограничена по
    // пикселям: на сильном приближении не раздувается, на дальнем не исчезает.
    const float baseR = cls == 0 ? 2.6f : cls == 1 ? 1.8f : 1.1f;
    const float maxR = cls == 0 ? 8.0f : cls == 1 ? 6.5f : 4.5f;
    float rc = baseR * renderPxPerM;
    if (rc > maxR) rc = maxR;
    if (rc < 0.8f) rc = 0.8f;
    float prevX = 0, prevY = 0;
    bool havePrev = false;
    for (int i = first; i < last; ++i) {
      const float mx = originX + (float)bg.x[i] * xScale;
      const float my = originY + (float)bg.y[i];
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

// Ровный фон без градиента: один цвет выбранной темы на весь экран.
void fillBackground(uint16_t* buf, const MapTheme& theme) {
  const uint16_t c = bswap16(rgb565(theme.background));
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
  if (!routeSx) {
    routeSx = static_cast<float*>(
        heap_caps_malloc(SCENE_MAX_POINTS * sizeof(float), MALLOC_CAP_SPIRAM));
  }
  if (!routeSy) {
    routeSy = static_cast<float*>(
        heap_caps_malloc(SCENE_MAX_POINTS * sizeof(float), MALLOC_CAP_SPIRAM));
  }
}

void nav_map_set_theme(uint8_t theme) { requestedTheme = theme; }

void nav_map_init() {
  ensureBuffers();
  ensureDrawBuffers();
  if (!dataMutex) dataMutex = xSemaphoreCreateMutex();
  if (!frameMutex) frameMutex = xSemaphoreCreateMutex();
  if (!poseMutex) poseMutex = xSemaphoreCreateMutex();
  if (dataMutex && frameMutex && poseMutex && !renderTaskHandle) {
    if (xTaskCreatePinnedToCore(renderTask, "navmap", 8192, nullptr, 1, &renderTaskHandle, 0) != pdPASS) {
      renderTaskHandle = nullptr;
      storage_log("NAVMAP render task failed");
      return;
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

  {
    PoseLock plock;
    poseLatE7 = lat;
    poseLonE7 = lon;
    poseHeading10 = heading;
    poseSpeed10 = speed;
    havePose = true;
  }
  // Пакет раз в несколько секунд (первый после старта, после переподключения
  // или большой разрыв) — не едем к нему плавно, а сразу встаём в точку.
  const uint32_t nowMs = millis();
  if (lastPoseMs == 0 || (uint32_t)(nowMs - lastPoseMs) > 1500) poseSnapRequest = true;
  lastPoseMs = nowMs;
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

bool nav_map_available() {
  DataLock lock;
  const SceneData s = activeSceneData();
  return s.ready && s.count >= 2;
}

// Версия готового кадра: UI перерисовывает карту только когда задача рендера
// собрала новый кадр.
uint32_t nav_map_version() { return frameSeq; }

// Собирает текущий кадр в backBuf по снимку данных (выполняется в задаче
// рендера). Снимок делается под dataMutex, а сам рендер идёт уже без него,
// чтобы приём новых данных в UI-задаче не ждал кадра.
bool renderFrame(const MapSnapshot& snap) {
  const SceneData& scene = snap.scene;
  if (!backBuf || !routeSx || !routeSy || !scene.ready || scene.count < 2 || !scene.x || !scene.y)
    return false;
  // Новая сцена — свой разрез маршрута с начала, но масштаб НЕ сбрасываем:
  // он зависит только от скорости; иначе каждое обновление сцены (обрезка
  // хвоста, догрузка улиц) давало бы скачок зума на постоянной скорости.
  if (scene.gen != cutSceneGen) {
    cutSceneGen = scene.gen;
    sceneCutIndex = 0;
    sceneCutT = 0.0f;
    routeLocked = false;
    lastCutMs = 0;
  }
  // Поза кадра: сглаженные позиция/курс/скорость и масштаб.
  const uint32_t nowUs = micros();
  float dt = lastFrameUs ? (float)(nowUs - lastFrameUs) / 1e6f : 0.03f;
  lastFrameUs = nowUs;
  if (dt > 0.05f) dt = 0.05f;
  updateFramePose(dt);
  frameCosLat = cos(framePose.lat * 0.017453292519943295);
  const float target = targetScale(frameSpeed);
  if (scaleSnapRequest) {
    scaleSnapRequest = false;
    renderPxPerM = target;
  } else {
    renderPxPerM += (target - renderPxPerM) * 0.3f;
  }
  const float headingRad = framePose.headingRad;
  const float hc = cosf(headingRad), hs = sinf(headingRad);
  const float sceneOriginX =
      (float)((scene.originLon - framePose.lon) * 111320.0 * frameCosLat);
  const float sceneOriginY = (float)(-(scene.originLat - framePose.lat) * 110540.0);
  const float sceneXScale = (float)(frameCosLat / scene.cosOriginLat);
  auto pointX = [&](int i) { return sceneOriginX + scene.x[i] * sceneXScale; };
  auto pointY = [&](int i) { return sceneOriginY + scene.y[i]; };

  const uint32_t ts0 = micros();
  const MapTheme& theme = themeFor(snap.theme);
  fillBackground(backBuf, theme);
  const uint32_t ts1 = micros();
  drawBackgroundBuildings(backBuf, snap.bd, headingRad, theme);
  const uint32_t ts2 = micros();
  drawBackgroundStreets(backBuf, snap.bg, headingRad, theme);
  const uint32_t ts3 = micros();
  const uint16_t routeCore = rgb565(theme.route);
  const uint16_t routeGlow = rgb565(theme.routeGlow);

  const int sceneCount = scene.count;
  if (sceneCutIndex < 0) sceneCutIndex = 0;
  if (sceneCutIndex > sceneCount - 2) sceneCutIndex = sceneCount - 2;
  if (sceneCutT < 0.0f) sceneCutT = 0.0f;
  if (sceneCutT > 1.0f) sceneCutT = 1.0f;

  // Продвижение среза только вперёд: после захвата маршрута смотрим лишь на
  // небольшое окно по длине от текущей точки. Пройденное с прошлого кадра
  // расстояние оценивается по скорости, чтобы резкий скачок позы не оставил
  // срез позади.
  const uint32_t nowMs = millis();
  const uint32_t elapsedMs = lastCutMs ? (uint32_t)(nowMs - lastCutMs) : 0;
  lastCutMs = nowMs;
  const float lookaheadM =
      ROUTE_LOOKAHEAD_MARGIN_M +
      fabsf(frameSpeed) * ((float)elapsedMs / 1000.0f / 3.6f) *
          ROUTE_LOOKAHEAD_SPEED_FACTOR;

  int bestSeg = -1;
  float bestT = 0.0f;
  float bestDist = 1e18f;
  if (sceneCount >= 2) {
    float cumulative = 0.0f;
    for (int i = sceneCutIndex; i < sceneCount - 1; ++i) {
      if (routeLocked && i > sceneCutIndex && cumulative > lookaheadM) break;
      const float bx = pointX(i + 1);
      const float by = pointY(i + 1);
      const float ax = pointX(i);
      const float ay = pointY(i);
      const float dx = bx - ax, dy = by - ay;
      const float len2 = dx * dx + dy * dy;
      float t = len2 > 1e-6f ? (-(ax * dx + ay * dy)) / len2 : 0.0f;
      if (t < 0) t = 0; else if (t > 1) t = 1;
      if (routeLocked && i == sceneCutIndex && t < sceneCutT) t = sceneCutT;
      const float px = ax + t * dx, py = ay + t * dy;
      const float dist = sqrtf(px * px + py * py);
      // Более поздний сегмент должен быть заметно ближе: при пересечении петли
      // или эстакады почти одинаковое расстояние остаётся за ранней веткой.
      if (bestSeg < 0 || dist < bestDist - ROUTE_TIE_TOLERANCE_M) {
        bestSeg = i;
        bestT = t;
        bestDist = dist;
      }
      const float segLen = sqrtf(len2);
      cumulative += (i == sceneCutIndex ? (1.0f - sceneCutT) * segLen : segLen);
    }
    if (bestSeg >= 0 && bestDist <= ROUTE_MATCH_RADIUS_M) {
      sceneCutIndex = bestSeg;
      sceneCutT = bestT;
      routeLocked = true;
    }
  }

  // Точка среза всегда лежит на текущем сегменте и начинает линию маршрута;
  // следующая рисуемая точка — его конец, поэтому линия не может уйти назад.
  const float saX = pointX(sceneCutIndex);
  const float saY = pointY(sceneCutIndex);
  const float sbX = pointX(sceneCutIndex + 1);
  const float sbY = pointY(sceneCutIndex + 1);
  const float startX = saX + (sbX - saX) * sceneCutT;
  const float startY = saY + (sbY - saY) * sceneCutT;

  // Проецируем точки маршрута один раз на кадр: два прохода рисования
  // (ореол, затем ядро) читают уже готовые экранные координаты.
  for (int i = sceneCutIndex; i < sceneCount; ++i) {
    toScreen(pointX(i), pointY(i), hc, hs, routeSx[i], routeSy[i]);
  }

  for (int pass = 0; pass < 2; ++pass) {
    // Ореол шире ядра (6 px), поэтому его можно вести по более редким точкам:
    // короткие сегменты склеиваются в хорду. Ядро маршрута — по точному порогу.
    const float skip2 = pass == 0 ? 64.0f : 6.0f;
    float prevX = 0, prevY = 0;
    toScreen(startX, startY, hc, hs, prevX, prevY);
    for (int i = sceneCutIndex + 1; i < sceneCount; ++i) {
      const float sx = routeSx[i], sy = routeSy[i];
      const float dx = sx - prevX, dy = sy - prevY;
      if (i + 1 < sceneCount && dx * dx + dy * dy < skip2) continue;
      const float minx = fminf(prevX, sx), maxx = fmaxf(prevX, sx);
      const float miny = fminf(prevY, sy), maxy = fmaxf(prevY, sy);
      if (maxx > -16 && minx < SCREEN_WIDTH + 16 && maxy > -16 && miny < SCREEN_HEIGHT + 16) {
        if (pass == 0) drawCapsule(backBuf, prevX, prevY, sx, sy, 2.5f, 6.0f, routeGlow, routeGlow);
        else drawCapsule(backBuf, prevX, prevY, sx, sy, 3.0f, 3.0f, routeCore, routeCore);
      }
      prevX = sx;
      prevY = sy;
    }
  }

  const uint32_t ts4 = micros();

  // Точка назначения — маленький ромб в конце маршрута, если виден.
  {
    const float mx = pointX(sceneCount - 1);
    const float my = pointY(sceneCount - 1);
    float dx, dy;
    toScreen(mx, my, hc, hs, dx, dy);
    if (dx > 12 && dx < SCREEN_WIDTH - 12 && dy > 12 && dy < SCREEN_HEIGHT - 12) {
      const float r = 6.0f;
      const uint16_t fill = rgb565(theme.destination);
      for (int y = (int)(dy - r); y <= (int)(dy + r); ++y) {
        for (int x = (int)(dx - r); x <= (int)(dx + r); ++x) {
          if (fabsf(x + 0.5f - dx) + fabsf(y + 0.5f - dy) <= r) {
            setPixelSafe(backBuf, x, y, fill, 32);
          }
        }
      }
    }
  }

  if (theme.arrowCircle) {
    const uint16_t circle = rgb565(theme.arrowCircleColor);
    const float r = 21.0f;
    const int y0 = (int)floorf(CURSOR_Y - r), y1 = (int)ceilf(CURSOR_Y + r);
    for (int y = y0; y <= y1; ++y) {
      for (int x = y0; x <= y1; ++x) {
        const float dx = x + 0.5f - CURSOR_X;
        const float dy = y + 0.5f - CURSOR_Y;
        if (dx * dx + dy * dy <= r * r) setPixelSafe(backBuf, x, y, circle, 32);
      }
    }
  }
  drawArrow(backBuf, CURSOR_X, CURSOR_Y, rgb565(theme.arrowFill),
            rgb565(theme.arrowStroke));
  const uint32_t ts5 = micros();
  renderSecFill = ts1 - ts0;
  renderSecBd = ts2 - ts1;
  renderSecBg = ts3 - ts2;
  renderSecRoute = ts4 - ts3;
  renderSecArrow = ts5 - ts4;
  return true;
}

void renderTask(void*) {
  for (;;) {
    bool haveScene = false;
    bool haveSnap = false;
    bool idle = false;
    uint32_t v = 0;
    int sSlot = 0, bSlot = 0, dSlot = 0;
    MapSnapshot snap;
    const bool animating = poseAnimating();
    const uint8_t theme = requestedTheme;
    if (dataMutex && xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      v = stateVersion;
      sSlot = activeScene;
      bSlot = activeBg;
      dSlot = activeBd;
      snap.scene = scenes[sSlot];
      snap.bg = bgs[bSlot];
      snap.bd = bds[dSlot];
      snap.theme = theme;
      haveScene = snap.scene.ready && snap.scene.count >= 2;
      haveSnap = haveScene && snap.scene.x && snap.scene.y && frontBuf && backBuf &&
                 routeSx && routeSy;
      // renderBusy ставится до чтения данных в UI-задаче: писатель тогда
      // выберет другой слот и не тронет снимки, которые рендер уже держит.
      // Пока поза едет к цели, кадр пересобирается на каждом такте задачи;
      // смена темы пересобирает кадр и в покое.
      idle = v == builtVersion && !(haveScene && animating) &&
             (frameReady || !haveScene) && (!haveScene || theme == builtTheme);
      if (!idle && haveSnap) {
        renderBusy = true;
        renderWork = true;
        renderScene = sSlot;
        renderBg = bSlot;
        renderBd = dSlot;
      }
      xSemaphoreGive(dataMutex);
    }
    if (idle) {
      renderWork = false;
      vTaskDelay(pdMS_TO_TICKS(8));
      continue;
    }
    bool rendered = false;
    if (haveSnap) {
      const uint32_t r0 = micros();
      rendered = renderFrame(snap);
      const uint32_t rdt = micros() - r0;
      if (rendered) {
        renderCount++;
        renderUsSum += rdt;
        if (rdt > renderUsMax) renderUsMax = rdt;
        renderSecFillSum += renderSecFill;
        renderSecBdSum += renderSecBd;
        renderSecBgSum += renderSecBg;
        renderSecRouteSum += renderSecRoute;
        renderSecArrowSum += renderSecArrow;
      }
      bool publish = false;
      if (rendered && dataMutex && xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
        // Пока кадр рисовался, могла прийти очистка или новая сцена: старый
        // снимок публиковать нельзя, следующий такт возьмёт актуальный.
        const SceneData& cur = scenes[activeScene];
        publish = cur.ready && cur.gen == snap.scene.gen;
        xSemaphoreGive(dataMutex);
      }
      if (publish && frameMutex && xSemaphoreTake(frameMutex, portMAX_DELAY) == pdTRUE) {
        uint16_t* t = frontBuf;
        frontBuf = backBuf;
        backBuf = t;
        frameReady = true;
        framePending = true;
        builtVersion = v;
        builtTheme = snap.theme;
        frameSeq = frameSeq + 1;
        xSemaphoreGive(frameMutex);
      }
      renderBusy = false;
    } else {
      renderWork = false;
      if (!haveScene) builtVersion = v;
    }
    // Уступаем процессор idle-задаче core 0 (сторожевой таймер) и остальным
    // задачам, даже если поза обновляется непрерывно.
    vTaskDelay(pdMS_TO_TICKS(rendered ? 1 : 8));
    const uint32_t nowMs = millis();
    if (nowMs - renderReportAt >= 5000) {
      renderReportAt = nowMs;
      if (renderCount) {
        storage_log("NAVMAP rps n=%lu avg=%lu max=%lu us | fill=%lu bd=%lu bg=%lu route=%lu arrow=%lu us",
                    (unsigned long)renderCount,
                    (unsigned long)(renderUsSum / renderCount),
                    (unsigned long)renderUsMax,
                    (unsigned long)(renderSecFillSum / renderCount),
                    (unsigned long)(renderSecBdSum / renderCount),
                    (unsigned long)(renderSecBgSum / renderCount),
                    (unsigned long)(renderSecRouteSum / renderCount),
                    (unsigned long)(renderSecArrowSum / renderCount));
      }
      renderCount = 0;
      renderUsSum = 0;
      renderUsMax = 0;
      renderSecFillSum = 0;
      renderSecBdSum = 0;
      renderSecBgSum = 0;
      renderSecRouteSum = 0;
      renderSecArrowSum = 0;
    }
  }
}

// Отдаёт свежий кадр карты прямо в буфер спрайта UI без копирования: буфер
// спрайта (spare) остаётся у карты как место под следующий кадр, а готовый
// кадр переходит спрайту. Возвращает nullptr, если нового кадра нет.
uint16_t* nav_map_take_frame(uint16_t* spare) {
  uint16_t* fresh = nullptr;
  if (!spare || !frameMutex) return nullptr;
  if (xSemaphoreTake(frameMutex, portMAX_DELAY) == pdTRUE) {
    if (framePending && frontBuf && frontBuf != spare) {
      fresh = frontBuf;
      frontBuf = spare;
      framePending = false;
    }
    xSemaphoreGive(frameMutex);
  }
  return fresh;
}

// Просит задачу рендера собрать кадр заново, если нового готового нет.
void nav_map_request_refresh() {
  if (!frameMutex) return;
  if (xSemaphoreTake(frameMutex, portMAX_DELAY) == pdTRUE) {
    if (!framePending && stateVersion == builtVersion) stateVersion = stateVersion + 1;
    xSemaphoreGive(frameMutex);
  }
}

// Ожидание нового кадра для синхронной отрисовки (переход по экранам и
// подготовка кадра карусели): ждёт, пока задача рендера опубликует кадр.
bool nav_map_wait_frame(uint32_t timeoutMs) {
  const uint32_t start = millis();
  while ((uint32_t)(millis() - start) < timeoutMs) {
    if (framePending) return true;
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  return framePending;
}

bool nav_map_busy() {
  // Признаки занятости и готовность сцены читаем под одним dataMutex: задача
  // рендера ставит renderBusy/renderWork под ним же, поэтому нельзя увидеть
  // сцену готовой до того, как станет видна начавшаяся сборка кадра.
  bool ready = false;
  bool working = false;
  if (dataMutex && xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
    working = renderBusy || renderWork;
    const SceneData& s = scenes[activeScene];
    ready = s.ready && s.count >= 2 && s.x && s.y && frontBuf && backBuf &&
            routeSx && routeSy;
    xSemaphoreGive(dataMutex);
  }
  if (working) return true;
  // Без готовой сцены задача рендера кадр не собирает и PSRAM не трогает:
  // поза, пришедшая до первой сцены, не должна держать запись прошивки.
  if (!ready) return false;
  // Позу и тему рендер сверяет сам; здесь достаточно признаков, которые
  // меняет UI-задача. Сглаживание позы отражает renderWork.
  return stateVersion != builtVersion || requestedTheme != builtTheme;
}

void nav_map_abort_rx(const char* why) {
  if (rxActive) finishRx(false, why);
}

bool nav_map_debug_scene(const int32_t* latE7, const int32_t* lonE7, int count,
                         int32_t debugPoseLatE7, int32_t debugPoseLonE7, float headingDeg) {
  if (!latE7 || !lonE7 || count < 2 || count > SCENE_MAX_POINTS) return false;
  ensureBuffers();
  DataLock lock;
  const int ss = writeSceneSlotLocked();
  SceneData& scene = scenes[ss];
  if (!sceneSlotAllocated(scene)) return false;
  const int32_t originLatE7 = latE7[0];
  const int32_t originLonE7 = lonE7[0];
  const double originLat = (double)originLatE7 / 1e7;
  const double originLon = (double)originLonE7 / 1e7;
  const double cosOrigin = cos(originLat * 0.017453292519943295);
  const double mLon = 111320.0 * cosOrigin;
  for (int i = 0; i < count; ++i) {
    scene.x[i] = (float)((double)(lonE7[i] - originLonE7) / 1e7 * mLon);
    scene.y[i] = (float)(-(double)(latE7[i] - originLatE7) / 1e7 * 110540.0);
  }
  scene.originLat = originLat;
  scene.originLon = originLon;
  scene.cosOriginLat = cosOrigin;
  scene.originLatE7 = originLatE7;
  scene.originLonE7 = originLonE7;
  scene.count = count;
  scene.ready = true;
  scene.gen = ++nextSceneGen;
  activeScene = ss;
  {
    PoseLock plock;
    poseLatE7 = debugPoseLatE7;
    poseLonE7 = debugPoseLonE7;
    poseHeading10 = (int32_t)llround(headingDeg * 10.0f);
    poseSpeed10 = 0;
    havePose = true;
  }
  poseSnapRequest = true;
  lastPoseMs = millis();
  stateVersion = stateVersion + 1;
  return true;
}

// Тестовые фоновые улицы без телефона: сетка кварталов вокруг позы.
// Позволяет проверить отрисовку улиц на столе (команда `navmap bg`).
bool nav_map_debug_bg(int32_t originLatE7, int32_t originLonE7) {
  ensureBuffers();
  DataLock lock;
  const int ws = writeBgSlotLocked();
  BgData& bg = bgs[ws];
  if (!bgSlotAllocated(bg)) return false;
  const int grid = 8;
  int t = 0, ways = 0;
  const int16_t step = 80;  // 80 м между улицами
  for (int i = 0; i <= grid; ++i) {
    const int16_t off = (int16_t)((i - grid / 2) * step);
    // вертикальная улица
    if (t + 2 <= BG_MAX_POINTS && ways < BG_MAX_WAYS) {
      bg.wayStart[ways] = (uint16_t)t;
      bg.x[t] = off; bg.y[t] = -4 * step; bg.cls[t] = (i % 2 == 0) ? 0 : 1; ++t;
      bg.x[t] = off; bg.y[t] = 4 * step; bg.cls[t] = (i % 2 == 0) ? 0 : 1; ++t;
      ++ways;
    }
    // горизонтальная улица
    if (t + 2 <= BG_MAX_POINTS && ways < BG_MAX_WAYS) {
      bg.wayStart[ways] = (uint16_t)t;
      bg.x[t] = -4 * step; bg.y[t] = off; bg.cls[t] = (i % 2 == 0) ? 0 : 1; ++t;
      bg.x[t] = 4 * step; bg.y[t] = off; bg.cls[t] = (i % 2 == 0) ? 0 : 1; ++t;
      ++ways;
    }
  }
  bg.wayStart[ways] = (uint16_t)t;
  bg.wayCount = ways;
  bg.pointCount = t;
  bg.originLat = (double)originLatE7 / 1e7;
  bg.originLon = (double)originLonE7 / 1e7;
  bg.cosOriginLat = cos(bg.originLat * 0.017453292519943295);
  bg.ready = true;
  activeBg = ws;
  stateVersion = stateVersion + 1;
  return true;
}

// Тестовые здания без телефона: несколько прямоугольников вокруг origin.
bool nav_map_debug_bd(int32_t originLatE7, int32_t originLonE7) {
  ensureBuffers();
  DataLock lock;
  const int ds = writeBdSlotLocked();
  BdData& bd = bds[ds];
  if (!bdSlotAllocated(bd)) return false;
  int t = 0, n = 0;
  for (int gy = -3; gy <= 3 && n < BD_MAX_BUILDINGS; ++gy) {
    for (int gx = -3; gx <= 3 && n < BD_MAX_BUILDINGS; ++gx) {
      const int16_t x = (int16_t)(gx * 80 + 15);
      const int16_t y = (int16_t)(gy * 80 + 15);
      if (t + 4 > BD_MAX_POINTS) break;
      bd.start[n++] = (uint16_t)t;
      bd.x[t] = x; bd.y[t] = y; ++t;
      bd.x[t] = (int16_t)(x + 45); bd.y[t] = y; ++t;
      bd.x[t] = (int16_t)(x + 45); bd.y[t] = (int16_t)(y + 35); ++t;
      bd.x[t] = x; bd.y[t] = (int16_t)(y + 35); ++t;
    }
  }
  bd.start[n] = (uint16_t)t;
  bd.count = n;
  bd.pointCount = t;
  bd.originLat = (double)originLatE7 / 1e7;
  bd.originLon = (double)originLonE7 / 1e7;
  bd.cosOriginLat = cos(bd.originLat * 0.017453292519943295);
  bd.ready = true;
  activeBd = ds;
  stateVersion = stateVersion + 1;
  return true;
}

void nav_map_clear(const char* why) {
  if (rxActive) finishRx(false, "clear");
  DataLock lock;
  activeScene = 0;
  scenes[0].ready = false;
  scenes[0].count = 0;
  scenes[0].gen = 0;
  scenes[1].ready = false;
  scenes[1].count = 0;
  scenes[1].gen = 0;
  sceneCutIndex = 0;
  sceneCutT = 0.0f;
  cutSceneGen = 0;
  routeLocked = false;
  lastCutMs = 0;
  activeBg = 0;
  bgs[0].ready = false;
  bgs[0].pointCount = 0;
  bgs[0].wayCount = 0;
  bgs[1].ready = false;
  bgs[1].pointCount = 0;
  bgs[1].wayCount = 0;
  activeBd = 0;
  bds[0].ready = false;
  bds[0].pointCount = 0;
  bds[0].count = 0;
  bds[1].ready = false;
  bds[1].pointCount = 0;
  bds[1].count = 0;
  {
    PoseLock plock;
    havePose = false;
  }
  shownValid = false;
  poseSnapRequest = true;
  scaleSnapRequest = true;
  lastPoseMs = 0;
  lastFrameUs = 0;
  frameReady = false;
  framePending = false;
  builtVersion = stateVersion;
  stateVersion = stateVersion + 1;
  frameSeq = frameSeq + 1;
  storage_log("NAVMAP cleared (%s)", why ? why : "?");
}
