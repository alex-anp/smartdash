/*
 * Композитор кадра: спрайты, изменённые области по строкам и вывод на панель.
 *
 * ui.cpp дёргает begin_frame()/dirty()/end_frame(), а вся механика QSPI-вывода
 * живёт здесь: два полноэкранных спрайта, полосы через внутренний DMA-буфер,
 * полный кадр и кадр перехода. Архитектура и контракт — docs/UI_DEV.md.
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
// экран перехода — задний. nullptr до первого begin_frame().
LGFX_Sprite* drawSprite = nullptr;

// Кадр собирается в задний спрайт: вывод на панель откладывается до
// slide_blit(), иначе анимация начнётся с мигания.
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

// Изменения копятся по строкам: в каждой строке — до SPAN_MAX отрезков
// столбцов [x0..x1] включительно. Отрезки, зазор между которыми не больше
// SPAN_GAP, сливаются в один: пиксели в зазоре уже верны в спрайте, а лишняя
// передача окна на панель дороже нескольких скопированных пикселей.
// В end_frame() одинаковые отрезки соседних строк собираются в вертикальные
// серии и выводятся одной областью на серию; лимита на число изменённых
// прямоугольников за кадр нет.
constexpr int SPAN_MAX = 4;
constexpr int SPAN_GAP = 48;
struct RowSpans {
  int16_t x0[SPAN_MAX];
  int16_t x1[SPAN_MAX];
  uint8_t n;
};
RowSpans dirtyRows[SCREEN_HEIGHT];
bool hasDirty = false;
bool needFullFlush = false;

// Убрать отрезок из строки, подставив на его место последний.
void dropSpan(RowSpans& r, int i) {
  r.n--;
  r.x0[i] = r.x0[r.n];
  r.x1[i] = r.x1[r.n];
}

// Добавить в строку отрезок [x0..x1]: слить с пересекающимися или близкими,
// а если мест нет — расширить тот, который вырастет меньше всего.
void addSpan(RowSpans& r, int x0, int x1) {
  for (;;) {
    bool joined = false;
    for (int i = 0; i < r.n; i++) {
      if (x0 > r.x1[i] + SPAN_GAP || x1 < r.x0[i] - SPAN_GAP) continue;
      if (r.x0[i] < x0) x0 = r.x0[i];
      if (r.x1[i] > x1) x1 = r.x1[i];
      dropSpan(r, i);
      joined = true;
      break;
    }
    if (joined) continue;  // после расширения отрезок мог сойтись с соседним
    if (r.n < SPAN_MAX) {
      r.x0[r.n] = (int16_t)x0;
      r.x1[r.n] = (int16_t)x1;
      r.n++;
      return;
    }
    int best = 0;
    int grow = 1 << 30;
    for (int i = 0; i < r.n; i++) {
      const int a = x0 < r.x0[i] ? x0 : r.x0[i];
      const int b = x1 > r.x1[i] ? x1 : r.x1[i];
      const int g = (b - a) - (r.x1[i] - r.x0[i]);
      if (g < grow) {
        grow = g;
        best = i;
      }
    }
    if (r.x0[best] < x0) x0 = r.x0[best];
    if (r.x1[best] > x1) x1 = r.x1[best];
    dropSpan(r, best);
  }
}

void sortRowSpans(RowSpans& r) {
  for (int i = 1; i < r.n; i++) {
    for (int j = i; j > 0 && r.x0[j] < r.x0[j - 1]; j--) {
      const int16_t a = r.x0[j], b = r.x1[j];
      r.x0[j] = r.x0[j - 1];
      r.x1[j] = r.x1[j - 1];
      r.x0[j - 1] = a;
      r.x1[j - 1] = b;
    }
  }
}

bool hasSpan(const RowSpans& r, int x0, int x1) {
  for (int i = 0; i < r.n; i++) {
    if (r.x0[i] == x0 && r.x1[i] == x1) return true;
  }
  return false;
}

void clearDirtyRows() {
  if (!hasDirty) return;
  for (int y = 0; y < SCREEN_HEIGHT; y++) dirtyRows[y].n = 0;
  hasDirty = false;
}

// Вывести одну горизонтальную полосу спрайта [x, x+w) × [y, y+rows) через
// внутренний DMA-буфер. Полная ширина копируется одним memcpy.
void flush_span(int x, int y, int w, int rows) {
  const uint16_t* src = static_cast<const uint16_t*>(frontSprite->getBuffer());
  if (x == 0 && w == SCREEN_WIDTH) {
    memcpy(partialBuf, src + (size_t)y * SCREEN_WIDTH,
           (size_t)rows * SCREEN_WIDTH * sizeof(uint16_t));
  } else {
    for (int row = 0; row < rows; ++row) {
      memcpy(partialBuf + (size_t)row * w, src + (size_t)(y + row) * SCREEN_WIDTH + x,
             (size_t)w * sizeof(uint16_t));
    }
  }
  display_get().pushImageDMA(x, y, w, rows, partialBuf);
}

// Вывести отрезок [x0..x1] за строки y..y1-1, резать на полосы по
// PARTIAL_SLICE_H, потому что буфер полосы рассчитан на эту высоту.
void flush_span_run(int x0, int x1, int y, int y1) {
  const int w = x1 - x0 + 1;
  for (int sy = y; sy < y1; sy += PARTIAL_SLICE_H) {
    const int rows = min(PARTIAL_SLICE_H, y1 - sy);
    flush_span(x0, sy, w, rows);
  }
}

void flush_full() {
  needFullFlush = false;
  if (!canvasOk) return;
  if (frameSilent) return;  // кадр собирается для анимации, на панель рано
  display_get().clearClipRect();  // полный кадр не должен попасть под старый clip
  if (partialBuf) {
    for (int y = 0; y < SCREEN_HEIGHT; y += PARTIAL_SLICE_H) {
      const int rows = min(PARTIAL_SLICE_H, SCREEN_HEIGHT - y);
      flush_span(0, y, SCREEN_WIDTH, rows);
    }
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
  clearDirtyRows();
  needFullFlush = false;
}

bool compositor_ready() { return canvasOk; }

bool slide_ready() { return canvasOk && partialBuf; }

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
  clearDirtyRows();
}

void target_front() { drawSprite = nullptr; frameSilent = false; framePartialOk = true; }

void dirty(int x, int y, int w, int h) {
  if (w <= 0 || h <= 0) return;
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > SCREEN_WIDTH) w = SCREEN_WIDTH - x;
  if (y + h > SCREEN_HEIGHT) h = SCREEN_HEIGHT - y;
  if (w <= 0 || h <= 0) return;

  const int x1 = x + w - 1;
  const int y1 = y + h - 1;
  for (int row = y; row <= y1; row++) addSpan(dirtyRows[row], x, x1);
  hasDirty = true;
}

void request_full_frame() { needFullFlush = true; }

void set_partial_allowed(bool allowed) { framePartialOk = allowed; }

void end_frame() {
  if (!canvasOk) {
    clearDirtyRows();
    needFullFlush = false;
    return;
  }
  // Кадр собирается в задний спрайт для анимации: на панель его выведет
  // slide_blit(), когда оба экрана будут готовы.
  if (frameSilent) {
    clearDirtyRows();
    needFullFlush = false;
    return;
  }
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
  if (needFullFlush || !framePartialOk || !partialBuf) {
    flush_full();
    clearDirtyRows();
    return;
  }
  if (!hasDirty) return;

  // Сортируем отрезки в строках: одинаковые отрезки соседних строк ищем
  // сравнением, а вертикальные серии выводим одним проходом на отрезок.
  for (int y = 0; y < SCREEN_HEIGHT; y++) sortRowSpans(dirtyRows[y]);

  for (int y = 0; y < SCREEN_HEIGHT; y++) {
    const RowSpans& row = dirtyRows[y];
    for (uint8_t i = 0; i < row.n; i++) {
      const int x0 = row.x0[i];
      const int x1 = row.x1[i];
      // Серия уже началась выше — её выведет верхняя строка.
      if (y > 0 && hasSpan(dirtyRows[y - 1], x0, x1)) continue;
      int y1 = y + 1;
      while (y1 < SCREEN_HEIGHT && hasSpan(dirtyRows[y1], x0, x1)) y1++;
      flush_span_run(x0, x1, y, y1);
    }
  }
  clearDirtyRows();
}

void drop_frame() {
  clearDirtyRows();
  needFullFlush = false;
}

// Вывести передний спрайт целиком полосами ширины экрана: каждая полоса
// копируется в partialBuf одним memcpy и уходит на панель одним pushImageDMA.
void push_full_sprite(lgfx::LGFX_Device& dst) {
  const uint16_t* src = static_cast<const uint16_t*>(frontSprite->getBuffer());
  if (!src) return;
  for (int y = 0; y < SCREEN_HEIGHT; y += PARTIAL_SLICE_H) {
    const int rows = min(PARTIAL_SLICE_H, SCREEN_HEIGHT - y);
    memcpy(partialBuf, src + (size_t)y * SCREEN_WIDTH,
           (size_t)rows * SCREEN_WIDTH * sizeof(uint16_t));
    dst.pushImageDMA(0, y, SCREEN_WIDTH, rows, partialBuf);
  }
}

// Горизонтальный переход: в каждой полосе полной ширины слева и справа от
// шва лежат видимые части переднего и заднего спрайтов. Полоса собирается в
// partialBuf и уходит одним pushImageDMA, а не двумя отдельными окнами.
void slide_horizontal(lgfx::LGFX_Device& dst, int32_t off) {
  const uint16_t* f = static_cast<const uint16_t*>(frontSprite->getBuffer());
  const uint16_t* b = static_cast<const uint16_t*>(backSprite->getBuffer());
  if (!f || !b) return;

  // Видимые столбцы переднего кадра — [fx0, fx1), исходный столбец fx0-off.
  const int32_t fx0 = max((int32_t)0, off);
  const int32_t fx1 = min((int32_t)SCREEN_WIDTH, off + SCREEN_WIDTH);
  // Задний кадр примыкает к переднему швом.
  const int32_t backX = off > 0 ? off - SCREEN_WIDTH : SCREEN_WIDTH + off;
  const int32_t bx0 = max((int32_t)0, backX);
  const int32_t bx1 = min((int32_t)SCREEN_WIDTH, backX + SCREEN_WIDTH);

  const int32_t fw = fx1 - fx0;
  const int32_t bw = bx1 - bx0;
  for (int y = 0; y < SCREEN_HEIGHT; y += PARTIAL_SLICE_H) {
    const int rows = min(PARTIAL_SLICE_H, SCREEN_HEIGHT - y);
    for (int row = 0; row < rows; ++row) {
      uint16_t* dstRow = partialBuf + (size_t)row * SCREEN_WIDTH;
      const size_t srcRow = (size_t)(y + row) * SCREEN_WIDTH;
      if (fw > 0) {
        memcpy(dstRow + fx0, f + srcRow + (fx0 - off),
               (size_t)fw * sizeof(uint16_t));
      }
      if (bw > 0) {
        memcpy(dstRow + bx0, b + srcRow + (bx0 - backX),
               (size_t)bw * sizeof(uint16_t));
      }
    }
    dst.pushImageDMA(0, y, SCREEN_WIDTH, rows, partialBuf);
  }
}

// Вертикальный переход: строки экрана принадлежат переднему кадру выше шва и
// заднему ниже, либо наоборот. Полоса полной ширины копируется одним memcpy,
// если не пересекает шов; через шов строки берутся из нужного спрайта.
void slide_vertical(lgfx::LGFX_Device& dst, int32_t off) {
  const uint16_t* f = static_cast<const uint16_t*>(frontSprite->getBuffer());
  const uint16_t* b = static_cast<const uint16_t*>(backSprite->getBuffer());
  if (!f || !b) return;

  // Видимые строки переднего кадра — [fy0, fy1), исходная строка fy0-off.
  const int32_t fy0 = max((int32_t)0, off);
  const int32_t fy1 = min((int32_t)SCREEN_HEIGHT, off + SCREEN_HEIGHT);
  const int32_t backY = off > 0 ? off - SCREEN_HEIGHT : SCREEN_HEIGHT + off;
  const int32_t by0 = max((int32_t)0, backY);
  const int32_t by1 = min((int32_t)SCREEN_HEIGHT, backY + SCREEN_HEIGHT);

  for (int y = 0; y < SCREEN_HEIGHT; y += PARTIAL_SLICE_H) {
    const int rows = min(PARTIAL_SLICE_H, SCREEN_HEIGHT - y);
    if (y >= fy0 && y + rows <= fy1) {
      memcpy(partialBuf, f + (size_t)(y - off) * SCREEN_WIDTH,
             (size_t)rows * SCREEN_WIDTH * sizeof(uint16_t));
    } else if (y >= by0 && y + rows <= by1) {
      memcpy(partialBuf, b + (size_t)(y - backY) * SCREEN_WIDTH,
             (size_t)rows * SCREEN_WIDTH * sizeof(uint16_t));
    } else {
      for (int row = 0; row < rows; ++row) {
        const int v = y + row;
        const uint16_t* src =
            (v >= fy0 && v < fy1)
                ? f + (size_t)(v - off) * SCREEN_WIDTH
                : b + (size_t)(v - backY) * SCREEN_WIDTH;
        memcpy(partialBuf + (size_t)row * SCREEN_WIDTH, src,
               (size_t)SCREEN_WIDTH * sizeof(uint16_t));
      }
    }
    dst.pushImageDMA(0, y, SCREEN_WIDTH, rows, partialBuf);
  }
}

void slide_blit(lgfx::LGFX_Device& dst, int32_t dx, int32_t dy) {
  if (!canvasOk) return;
  dst.clearClipRect();
  if (!partialBuf) {
    // Без буфера полосы переход невозможен (slideStartDrag его не начнёт);
    // аварийно показываем передний кадр целиком.
    frontSprite->pushSprite(0, 0);
    return;
  }
  if (dy == 0) {
    const int32_t off = constrain(dx, -(int32_t)SCREEN_WIDTH, (int32_t)SCREEN_WIDTH);
    if (off == 0) {
      push_full_sprite(dst);
      return;
    }
    slide_horizontal(dst, off);
    return;
  }
  const int32_t off = constrain(dy, -(int32_t)SCREEN_HEIGHT, (int32_t)SCREEN_HEIGHT);
  if (off == 0) {
    push_full_sprite(dst);
    return;
  }
  slide_vertical(dst, off);
}

void swap_canvases() {
  LGFX_Sprite* t = frontSprite;
  frontSprite = backSprite;
  backSprite = t;
}

}  // namespace ui
