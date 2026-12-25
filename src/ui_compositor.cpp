/*
 * Композитор кадра: спрайты, «грязные» прямоугольники и вывод на панель.
 *
 * Вынесено из src/ui.cpp без изменения поведения: ui.cpp дёргает
 * begin_frame()/dirty()/end_frame(), а вся механика QSPI-вывода живёт здесь.
 * Архитектура и контракт — docs/UI_DEV.md.
 */
#include "ui_compositor.h"

#include <esp_heap_caps.h>
#include <string.h>

#include "config.h"
#include "display.h"

namespace ui {
namespace {

// Полноэкранные back-буферы. PSRAM разгружает внутреннюю ОЗУ от кадра ~252 КБ;
// pushSprite() — единственная прямая запись в панель за кадр.
//
// Буферов два, потому что анимация карусели показывает сразу два экрана —
// уезжающий и приезжающий. Кадры «пинг-понгуют»: front_canvas() — то, что видно
// на панели, back_canvas() — куда заранее рисуется следующий экран. Обмен —
// указателями, а не объектами: у LGFX_Sprite внутри свои буферы.
LGFX_Sprite canvasA(&display_get());
LGFX_Sprite canvasB(&display_get());
LGFX_Sprite* frontSprite = nullptr;
LGFX_Sprite* backSprite = nullptr;
bool canvasOk = false;

// Спрайт, в который идёт рисование. Обычно передний; пока готовится второй
// экран карусели — задний. nullptr до первого begin_frame().
LGFX_Sprite* drawSprite = nullptr;

// Кадр собирается в задний спрайт: вывод на панель откладывается до
// carousel_blit(), иначе анимация начнётся с мигания.
bool frameSilent = false;
// Разрешён ли частичный вывод в этом кадре. Решает вызывающий: стартовая
// анимация Dash гоняет десятки прямоугольников за 100 мс, её дешевле отдать
// целым кадром.
bool framePartialOk = true;

// Вывод из PSRAM нельзя отдавать напрямую в QSPI-панель: при одновременной
// записи PSRAM (задача рендера карты) GDMA сбоит и на экране идут
// горизонтальные полосы. Копируем полосу в буфер внутренней DMA-памяти и
// отдаём его одним блоком — этим путём идут и частичные области, и полный кадр.
constexpr int PARTIAL_SLICE_H = 32;
uint16_t* partialBuf = nullptr;

// Отложенные области спрайта, которые нужно вывести на панель. Обычно их 1–3:
// дуга RPM, блок скорости, нижняя строка. Полный кадр — только при смене экрана.
// Худший кадр экрана Diag — 21 прямоугольник. При переполнении dirty() включает
// полный кадр, поэтому запас должен покрывать все элементы разом.
constexpr uint8_t DIRTY_RECT_MAX = 24;
struct DirtyRect { int16_t x, y, w, h; };
DirtyRect dirtyRects[DIRTY_RECT_MAX];
uint8_t dirtyRectCount = 0;
bool needFullFlush = false;

// Вывести один прямоугольник спрайта полосами через внутренний DMA-буфер.
void flush_rect(const DirtyRect& r) {
  if (!partialBuf) { needFullFlush = true; return; }
  auto& disp = display_get();
  const uint16_t* src = static_cast<const uint16_t*>(frontSprite->getBuffer());
  for (int y = r.y; y < r.y + r.h; y += PARTIAL_SLICE_H) {
    const int rows = min(PARTIAL_SLICE_H, r.y + r.h - y);
    if (r.x == 0 && r.w == SCREEN_WIDTH) {
      memcpy(partialBuf, src + (size_t)y * SCREEN_WIDTH,
             (size_t)rows * SCREEN_WIDTH * sizeof(uint16_t));
    } else {
      for (int row = 0; row < rows; ++row) {
        memcpy(partialBuf + row * r.w, src + (y + row) * SCREEN_WIDTH + r.x,
               (size_t)r.w * sizeof(uint16_t));
      }
    }
    disp.pushImageDMA(r.x, y, r.w, rows, partialBuf);
  }
}

void flush_full() {
  dirtyRectCount = 0;
  needFullFlush = false;
  if (!canvasOk) return;
  if (frameSilent) return;  // кадр собирается для анимации, на панель рано
  display_get().clearClipRect();  // полный кадр не должен попасть под старый clip
  if (partialBuf) {
    const DirtyRect all{0, 0, SCREEN_WIDTH, SCREEN_HEIGHT};
    flush_rect(all);
    return;
  }
  frontSprite->pushSprite(0, 0);
}

}  // namespace

// Спрайты кадра создаются поверх выделенных нами буферов в PSRAM: буфер
// спрайта можно поменять с буфером готового кадра карты без копирования.
// При обычном createSprite() спрайт владеет буфером и освобождает его при
// подмене, а здесь оба буфера переходят из рук в руки.
void* allocCanvas() {
  return heap_caps_malloc((size_t)SCREEN_WIDTH * SCREEN_HEIGHT * sizeof(uint16_t),
                          MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

void compositor_init() {
  if (!canvasOk) {
    // Оба спрайта одинаковы; панели важен только тот, что сейчас виден.
    canvasA.setPsram(true);
    canvasA.setColorDepth(16);
    canvasB.setPsram(true);
    canvasB.setColorDepth(16);
    frontSprite = &canvasA;
    backSprite = &canvasB;
    void* a = allocCanvas();
    void* b = allocCanvas();
    if (a && b) {
      canvasA.setBuffer(a, SCREEN_WIDTH, SCREEN_HEIGHT, 16);
      canvasB.setBuffer(b, SCREEN_WIDTH, SCREEN_HEIGHT, 16);
      canvasOk = true;
    } else {
      if (a) heap_caps_free(a);
      if (b) heap_caps_free(b);
      frontSprite = backSprite = nullptr;
    }
  }
  if (!partialBuf) {
    partialBuf = static_cast<uint16_t*>(heap_caps_malloc(
        SCREEN_WIDTH * PARTIAL_SLICE_H * sizeof(uint16_t),
        MALLOC_CAP_DMA | MALLOC_CAP_8BIT));
  }
  drawSprite = nullptr;
  frameSilent = false;
  framePartialOk = true;
  dirtyRectCount = 0;
  needFullFlush = false;
}

bool compositor_ready() { return canvasOk; }

LGFX_Sprite* front_canvas() { return frontSprite; }
LGFX_Sprite* back_canvas() { return backSprite; }

uint16_t* target_buffer() {
  if (!canvasOk) return nullptr;
  LGFX_Sprite* s = drawSprite ? drawSprite : frontSprite;
  return s ? static_cast<uint16_t*>(s->getBuffer()) : nullptr;
}

uint16_t* swap_target_buffer(uint16_t* newBuf) {
  if (!canvasOk || !newBuf) return nullptr;
  LGFX_Sprite* s = drawSprite ? drawSprite : frontSprite;
  if (!s) return nullptr;
  uint16_t* old = static_cast<uint16_t*>(s->getBuffer());
  if (!old || old == newBuf) return nullptr;
  s->setBuffer(newBuf, SCREEN_WIDTH, SCREEN_HEIGHT, 16);
  return old;
}

lgfx::LGFX_Device& target() {
  if (!canvasOk) return display_get();
  return drawSprite ? (lgfx::LGFX_Device&)*drawSprite
                    : (lgfx::LGFX_Device&)*frontSprite;
}

void begin_frame(LGFX_Sprite* sprite, bool silent, bool allow_partial) {
  drawSprite = canvasOk ? sprite : nullptr;
  frameSilent = silent;
  framePartialOk = allow_partial;
  // Области прошлого кадра уже выведены end_frame(); если кадр не выводили,
  // они описывают другой спрайт и здесь только мешают.
  dirtyRectCount = 0;
}

void target_front() { drawSprite = nullptr; frameSilent = false; framePartialOk = true; }

void dirty(int x, int y, int w, int h) {
  if (w <= 0 || h <= 0) return;
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > SCREEN_WIDTH) w = SCREEN_WIDTH - x;
  if (y + h > SCREEN_HEIGHT) h = SCREEN_HEIGHT - y;
  if (w <= 0 || h <= 0) return;

  // Слипаем пересекающиеся области: их всё равно нельзя вывести независимо
  // без риска затереть соседний виджет.
  for (uint8_t i = 0; i < dirtyRectCount; i++) {
    DirtyRect& r = dirtyRects[i];
    const int rx = r.x, ry = r.y, rw = r.w, rh = r.h;
    const int x1 = max(rx, x);
    const int y1 = max(ry, y);
    const int x2 = min(rx + rw, x + w);
    const int y2 = min(ry + rh, y + h);
    if (x1 < x2 && y1 < y2) {
      const int nx = min(rx, x);
      const int ny = min(ry, y);
      r.w = max(rx + rw, x + w) - nx;
      r.h = max(ry + rh, y + h) - ny;
      r.x = nx;
      r.y = ny;
      return;
    }
  }
  if (dirtyRectCount < DIRTY_RECT_MAX) {
    dirtyRects[dirtyRectCount++] = {(int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h};
  } else {
    // Хуже всего — вывести один кадр целиком, но никогда не теряем обновление.
    needFullFlush = true;
  }
}

void request_full_frame() { needFullFlush = true; }

void set_partial_allowed(bool allowed) { framePartialOk = allowed; }

void end_frame() {
  if (!canvasOk) { dirtyRectCount = 0; needFullFlush = false; return; }
  // Кадр собирается в задний спрайт для анимации: на панель его выведет
  // carousel_blit(), когда оба экрана будут готовы.
  if (frameSilent) { dirtyRectCount = 0; needFullFlush = false; return; }
  // Стартовая анимация меняет за 100 мс сразу дугу, скорость и низ — за 4 с
  // это десятки передач. Выводим её целым кадром: анимация не влияет на опрос.
  //
  // Поворот панели частичному выводу не мешает. pushImageDMA() и pushSprite()
  // попадают в один и тот же Panel_LCD::writeImage(): он не транспонирует
  // данные, а отдаёт координаты логического окна в setWindow(), и физическую
  // раскладку (MADCTL панели) применяет уже контроллер дисплея. Спрайт лежит в
  // раскладке rotation 0, и полоса из него всегда читается построчно слева
  // направо в логических координатах — для поворота это ровно то, что ждёт
  // контроллер. Отличие от полного кадра — только размер окна, поэтому при
  // 0/90/180/270 работает один и тот же путь.
  if (needFullFlush || !framePartialOk || !partialBuf) { flush_full(); return; }
  if (dirtyRectCount == 0) return;

  for (uint8_t i = 0; i < dirtyRectCount; i++) flush_rect(dirtyRects[i]);
  dirtyRectCount = 0;
}

void drop_frame() {
  dirtyRectCount = 0;
  needFullFlush = false;
}

// Вывести прямоугольник спрайта в панель полосами через внутренний DMA-буфер.
// Прямой pushSprite из PSRAM не годится: при одновременной записи PSRAM
// (рендер карты) GDMA сбоит, а ожидание SPI_USR в Bus_SPI::dc_control может
// зависнуть навсегда. Копируем полосу в internal DMA buffer, как flush_rect.
void blit_sprite_rect(lgfx::LGFX_Device& dst, LGFX_Sprite* sprite, int srcX, int srcY,
                      int w, int h, int dstX, int dstY) {
  if (!partialBuf || !sprite || w <= 0 || h <= 0) return;
  const uint16_t* src = static_cast<const uint16_t*>(sprite->getBuffer());
  if (!src) return;
  for (int y = 0; y < h; y += PARTIAL_SLICE_H) {
    const int rows = min(PARTIAL_SLICE_H, h - y);
    for (int row = 0; row < rows; ++row) {
      memcpy(partialBuf + (size_t)row * w,
             src + (size_t)(srcY + y + row) * SCREEN_WIDTH + srcX,
             (size_t)w * sizeof(uint16_t));
    }
    dst.pushImageDMA(dstX, dstY + y, w, rows, partialBuf);
  }
}

void carousel_blit(lgfx::LGFX_Device& dst, int32_t offset) {
  if (!canvasOk) return;
  const int32_t off = constrain(offset, -(int32_t)SCREEN_WIDTH, (int32_t)SCREEN_WIDTH);
  dst.clearClipRect();
  if (off == 0) {
    blit_sprite_rect(dst, frontSprite, 0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, 0, 0);
    return;
  }

  // Передний кадр: видимая часть [max(0,off), min(W, off+W)).
  const int32_t fx0 = max((int32_t)0, off);
  const int32_t fx1 = min((int32_t)SCREEN_WIDTH, off + SCREEN_WIDTH);
  if (fx1 > fx0) {
    blit_sprite_rect(dst, frontSprite, fx0 - off, 0, fx1 - fx0, SCREEN_HEIGHT, fx0, 0);
  }

  // Задний кадр: вплотную к переднему.
  const int32_t backX = off > 0 ? off - SCREEN_WIDTH : SCREEN_WIDTH + off;
  const int32_t bx0 = max((int32_t)0, backX);
  const int32_t bx1 = min((int32_t)SCREEN_WIDTH, backX + SCREEN_WIDTH);
  if (bx1 > bx0) {
    blit_sprite_rect(dst, backSprite, bx0 - backX, 0, bx1 - bx0, SCREEN_HEIGHT, bx0, 0);
  }
  dst.clearClipRect();
}

void swap_canvases() {
  LGFX_Sprite* t = frontSprite;
  frontSprite = backSprite;
  backSprite = t;
}

}  // namespace ui
