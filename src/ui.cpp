/*
 * Оркестратор UI-задачи и экраны прибора.
 *
 * Компоновка рассчитана на круглую панель 360x360:
 *   - внешняя дуга : сплошной индикатор RPM, радиусы 160..176, 150°..390°;
 *                   неактивная часть окрашена приглушённым цветом зоны,
 *                   на горящем конце — красная полоска
 *   - внутренняя шкала: риски каждые 1000 об/мин, подписи каждые 2000, радиусы 138..150
 *   - центр        : семисегментная скорость 0..99 км/ч
 *   - низ          : температура, напряжение и статус ELM
 *
 * Здесь живут такт UI (снимок, накопители, ввод, карусель), сами экраны и их
 * view. Спрайты и вывод кадра — в `ui_compositor.cpp`, контракт экрана — в
 * `ui_screen.h`; архитектура описана в `docs/UI_DEV.md`.
 */
#include "ui.h"

#include <math.h>
#include <string.h>

#include "battery_icon.h"
#include "ancs.h"
#include "nav.h"
#include "config.h"
#include "display.h"
#include "dragrace.h"
#include "elm327.h"
#include "font_digits.h"
#include "nav_arrows.h"
#include "perf.h"
#include "segment_digits.h"
#include "settings.h"
#include "sim.h"
#include "snowflake_icon.h"
#include "storage.h"
#include "temp_icon.h"
#include "trip.h"
#include "ui_compositor.h"
#include "ui_screen.h"
#include "web.h"

namespace {

// Общие цвета интерфейса: подписи и неактивные элементы, линии-разделители,
// погашенные точки статуса. Одинаковы на всех экранах.
constexpr uint16_t UI_LABEL = 0x8410;      // мелкие подписи и служебный текст
constexpr uint16_t UI_SUBTLE = 0xC618;     // вторичный текст: адреса, счётчики, кнопки
constexpr uint16_t UI_DIM = 0x4208;        // неактивные сегменты и точки
constexpr uint16_t UI_RULE = 0x2104;       // линии-разделители
constexpr uint16_t UI_FRAME = 0x1082;      // рамка экрана, фон неактивных строк
constexpr uint16_t UI_OK_BG = 0x0420;      // тёмно-зелёный фон активного элемента
constexpr uint16_t UI_BUSY_BG = 0x6A40;    // тёмно-янтарный фон занятого элемента

// Внешняя дуга индикатора. Центр (180,180); старт 150° ставит ноль внизу слева,
// разворот 240° заканчивается внизу справа. Дуга сплошная.
constexpr int RPM_ARC_R_OUT = 176;
constexpr int RPM_ARC_R_IN = 160;
constexpr float RPM_ARC_START = 150.0f;  // всего 240 градусов
constexpr float RPM_ARC_SWEEP = 240.0f;

// Красный указатель на горящем конце заливки: радиальная полоска, выступающая
// за внутренний и внешний край дуги. Внутрь она заходит дальше, чем наружу.
constexpr uint16_t RPM_MARKER_COLOR = TFT_RED;
constexpr int RPM_MARKER_W = 4;        // толщина по касательной
constexpr int RPM_MARKER_EXTEND_OUT = 2;  // выступ наружу
constexpr int RPM_MARKER_EXTEND_IN = 9;   // выступ внутрь до внешнего края шкалы RPM (r=150)
constexpr int RPM_MARKER_R_OUT = RPM_ARC_R_OUT + RPM_MARKER_EXTEND_OUT;  // 178
constexpr int RPM_MARKER_R_IN = RPM_ARC_R_IN - RPM_MARKER_EXTEND_IN;     // 151
// Растр fillArc захватывает радиус r ± 0.5 px. Чтобы стирание выступа не
// задевало саму дугу (176/160), чёрные полосы идут 177..178 и 159..151.
constexpr int RPM_ERASE_OUT_IN = RPM_ARC_R_OUT + 1;
constexpr int RPM_ERASE_IN_OUT = RPM_ARC_R_IN - 1;
// Незаполненная часть дуги окрашивается приглушённым цветом своей зоны:
// яркая заливка оборотов рисуется поверх неё.

// Отдельная внутренняя шкала: риски каждые 1000 об/мин, цифры каждые 2000.
// Меньший радиус делает её читаемой и не задевает закрашенную дугу.
constexpr int RPM_SCALE_R_OUT = 150;
constexpr int RPM_SCALE_R_IN = 138;
constexpr int RPM_SCALE_TICK_PX = 2;
constexpr int RPM_SCALE_LABEL_R = 122;
constexpr uint16_t RPM_SCALE_COLOR = 0x8044;  // #820826, тёмно-красная шкала с рисками

// --- Табло скорости: одно на Dash и Nav -------------------------------------
// Форма у табло одна — два семисегментных разряда и подпись "km/h" под ними,
// прижатая правым краем к правому краю младшего разряда. Отличаются только
// размеры и положение, поэтому геометрия приходит параметром (SpeedGauge), а не
// зашита в функцию: иначе на Nav появилась бы вторая копия отрисовки со своим
// размером разряда и своей подписью по центру, и правки пришлось бы делать
// дважды.
//
// Диапазон — 0…99 км/ч, третьего разряда нет: на скутере 100+ не бывает, а
// пустая третья позиция всю поездку выглядела бы поломкой. Значение вне
// диапазона показывается как 99, а не отбрасывается — сама величина остаётся в
// навигационном пакете и в журнале, обрезается только изображение.
//
// Оба разряда существуют всегда: у 0…9 десяткам передаётся -1 — сегменты гаснут,
// но место остаётся видимым, поэтому табло не «прыгает» и не кажется выключенным.
struct SpeedGauge {
  int cx;         // центр пары разрядов
  int y0;         // верх разрядов
  int digitW;
  int digitH;
  int segT;       // толщина сегмента
  int spacing;    // зазор между разрядами
  int labelDy;    // от низа разрядов до центра подписи "km/h"
  // Индекс шрифта в fontdata[], а не размер: третий аргумент drawString() —
  // именно индекс, и 3 там означает GLCD 5×7, а не «в три раза крупнее».
  // Масштаб задаётся setTextSize(), но подписи он не нужен: Font2 (индекс 2)
  // без растяжения — тот же шрифт, что у статуса ELM и процентов прогресса.
  uint8_t labelFont;
};

constexpr int SPEED_GAUGE_MAX = 99;
// Стираемая область вокруг цифр. По бокам и сверху запас есть, снизу его почти
// нет: под разрядами сразу начинается подпись "km/h", и щедрый отступ снизу
// срезал бы её верх.
constexpr int SPEED_CLEAR_PAD_X = 7;
constexpr int SPEED_CLEAR_PAD_TOP = 6;
constexpr int SPEED_CLEAR_PAD_BOTTOM = 2;

// Dash: крупное табло по центру круга, подпись рисуется один раз в статике.
constexpr SpeedGauge DASH_SPEED_GAUGE = {
    SCREEN_CENTER_X, SCREEN_CENTER_Y - 56, 56, 96, 10, 14, 18, 2};

// ЖК-блок в стиле Honda Dunk: окно 206x56, утопленное в чёрную рамку.
// Фон — приглушённый желтоватый «old-school LCD», символы — чёрные сегменты;
// погашенные сегменты чуть темнее.
constexpr int BOTTOM_X = 77;
constexpr int BOTTOM_Y = 259;
constexpr int BOTTOM_W = 206;
constexpr int BOTTOM_H = 56;
constexpr uint16_t LCD_BG_COLOR = 0xFD80;        // #FFB300, оранжевая подсветка
constexpr uint16_t LCD_SEG_OFF_COLOR = 0xDCC0;   // #D99A00, погашенные сегменты
constexpr uint16_t LCD_EDGE_DARK = 0x7AA0;       // #7A5400, тёмная кромка по всему периметру
// Эффект утопления делается внутри окна: подсветка у краёв чуть темнее, к
// центру переходит в основной оранжевый. Снаружи рамки нет.
constexpr int LCD_VIGNETTE_W = 4;
constexpr uint16_t LCD_VIGNETTE[LCD_VIGNETTE_W] = {
  0x6A40, 0x9B40, 0xC440, 0xED00  // #6B4900 → #ECA100
};
constexpr int LCD_RADIUS = 6;
// Высота цифр нижнего блока; сами сегменты заданы масками в
// tools/segment-digit-mask.txt (получаются 20×28 пикселей).
constexpr int LCD_DIGIT_H = 28;

// Цвета варианта LED: активный сегмент — как у статуса ELM, погашенный —
// такой же тёмно-серый, как у цифр скорости.
constexpr uint16_t LED_SEG_ON_COLOR = TFT_ORANGE;
constexpr uint16_t LED_SEG_OFF_COLOR = UI_FRAME;

// Красная зона иконки батареи зафиксирована на 11 В (см. docs/SMARTDASH_DEV.md).
constexpr float LED_BATT_RED_V = 11.0f;

// Статус ELM выводится сразу под ЖК-окном (дуга RPM проходит по верхней
// половине, поэтому под окном свободно).
constexpr int STATUS_CLEAR_X = 110;
constexpr int STATUS_CLEAR_Y = 328;
constexpr int STATUS_CLEAR_W = 140;
constexpr int STATUS_CLEAR_H = 18;
constexpr int STATUS_Y = 336;  // между нижним краем ЖК (315) и краем экрана (360)

// Спрайты, «грязные» прямоугольники и вывод на панель живут в ui_compositor.cpp:
// там же вся механика QSPI и частичного вывода. Здесь остаются короткие обёртки
// под имена, которые зовут draw_* (flush/addDirtyRect/flushDirty); решение
// «полный кадр или кусками» принимает композитор по allowsPartial() экрана.

VehicleSample cur;  // Последние значения (анимация или ELM), только UI-задача

// Инерция стрелки тахометра: дуга рисуется по сглаженному значению, а не по
// сырому cur.rpm. Падение медленнее роста. Сглаживание идёт каждый тик UI, а не
// только по новым снимкам.
constexpr float RPM_TAU_UP_MS = 250.0f;
constexpr float RPM_TAU_DOWN_MS = 600.0f;
float shownRpm = 0.0f;
uint32_t lastRpmSmoothMs = 0;

// Уровень линка. Источник истины один — фасад ELM: снимок данных больше не
// носит копию connected, поэтому Dash не может показать «ELM OK», когда
// транспорта уже нет, и наоборот. Тестовый режим `sim` имитирует подключённый
// адаптер, поэтому учитывается тем же правилом.
enum class LinkIndicator : uint8_t {
  Busy,  // адаптера нет, идёт поиск: мигающие точки
  Ok,    // линк есть и инициализация завершена
  Off    // радио отдано телефону (elm_is_paused)
};

// Порядок проверок задаёт приоритет: подключённый адаптер важнее паузы, потому
// что на паузе elm_is_connected() уже false, а пауза с живым линком невозможна.
LinkIndicator linkIndicator() {
  if (elm_is_connected() || sim_is_active()) return LinkIndicator::Ok;
  if (elm_is_paused()) return LinkIndicator::Off;
  return LinkIndicator::Busy;
}

// Одноразовая стартовая анимация. Идёт только пока ELM не подключён;
// 40 шагов × 100 мс ≈ 4 секунды, затем все значения остаются нулями.
constexpr uint32_t SWEEP_INTERVAL_MS = 100;
constexpr int SWEEP_STEPS = 40;
uint32_t last_sweep_ms = 0;
int sweep_step = 0;
bool sweep_done = false;

// Идентификаторы экранов и их контракт живут в include/ui_screen.h: тот же
// список нужен таблице экранов и команде `view <name>`.
// Текущий экран и точки возврата модальных окон. Менять только через
// switchScreen(), читать — через screen(): случайное присваивание «на месте»
// разъехалось бы с отрисовкой и сбросом кэшей.
struct ScreenState {
  ui::Id cur = ui::Id::Dash;
  ui::Id elmReturn = ui::Id::Dash;  // куда вернуться при свайпе вниз с ELM
  ui::Id phoneReturn = ui::Id::Nav; // то же для окна подключения к телефону
};
ScreenState screenState;

ui::Id screen() { return screenState.cur; }

// Радио держит телефон: `elm_set_paused(true)` от ANCS, на дашборде это индикатор
// «ELM OFF». Смотрим на паузу, а не на AncsStatus::Linked: пока телефон
// переподключается, линка ещё нет, а радио по-прежнему не у адаптера.
// Тестовый режим `sim` радио не паузит, но если телефон уже занял его, сценарии
// drag/dash всё равно должны открывать свои экраны.
bool radioHeldByPhone() { return elm_is_paused() && !sim_is_active(); }

// Навигация разделена по осям и по текущему экрану (ELM/About/Phone — модальные):
//   с Dash: вверх — ELM Monitor, вниз — About;
//   с Nav: вверх — Phone Monitor, вниз игнорируется;
//   горизонтальная карусель: Dash → Trip → Drag → Diag → Nav → Dash;
//     свайп влево — вперёд по карусели, свайп вправо — назад;
//     BOOT всегда крутит вперёд, с модального экрана уходит на Dash;
//   с ELM Monitor и Phone Monitor: вниз — вернуться туда, откуда пришли;
//   с About: вверх — Dash;
//   на Trip/Drag/Diag/Nav вертикальные свайпы игнорируются.
// Пока радио у телефона (индикатор «ELM OFF»), карусель сжимается до Dash ↔ Nav:
// Trip, Drag и Diag без OBD показывать нечего.
ui::Id carouselMainScreen(ui::Id s, bool forward) {
  if (radioHeldByPhone()) {
    // Из Dash в любую сторону — Nav, из Nav назад — Dash. Со «лишнего» экрана
    // (Trip/Drag/Diag) уводим на Dash: он не должен оставаться доступным.
    if (s == ui::Id::Dash) return ui::Id::Nav;
    return ui::Id::Dash;
  }
  if (s == ui::Id::Dash)
    return forward ? ui::Id::Trip : ui::Id::Nav;
  if (s == ui::Id::Trip) return forward ? ui::Id::Drag : ui::Id::Dash;
  if (s == ui::Id::Drag) return forward ? ui::Id::Diag : ui::Id::Trip;
  if (s == ui::Id::Diag)
    return forward ? ui::Id::Nav : ui::Id::Drag;
  if (s == ui::Id::Nav)
    return forward ? ui::Id::Dash : ui::Id::Diag;
  return ui::Id::Dash;  // модальные экраны в карусели не участвуют
}

// Кнопка BOOT: один шаг вперёд по той же карусели.
ui::Id otherMainScreen(ui::Id s) {
  return carouselMainScreen(s, true);
}

void switchScreen(ui::Id next);  // определено ниже, после draw_* и saveDragResult

// Анимация карусели: определена ниже вместе с draw_*, но нужна poll_touch()
// и ui_loop(), которые стоят раньше.
bool carouselBegin(ui::Id from, ui::Id to, int dir);
void carouselDraw();
void carouselPrepare(ui::Id to);
bool carouselStep();
void applyScreenState(ui::Id next, bool resetCaches);
void drawScreenFrame(ui::Id s);
void resetDrawCaches();

// Состояние экрана замера разгона. Цель фиксированная: замер завершается по
// сбросу оборотов, а результат пишется по реально достигнутой скорости.
uint32_t lastDragDraw = 0;
DragState lastDragState = DragState::Disabled;
bool dragSampleSeen = false;  // был ли хотя бы один сэмпл именно на экране Drag

// Адрес/имя цели подключения для строки статуса ELM Monitor. Часть состояния
// экрана, поэтому differ видит его изменение (см. elm_view()).
String connectTarget;

// phoneHoldsRadio помнит, что Dash уже переведён в «нет данных», пока радио
// держит телефон: снимок обнуляется один раз на переходе, а не каждый такт.
bool phoneHoldsRadio = false; // elm_is_paused() в прошлом такте
// Состояние линка в прошлом такте: нужно, чтобы заметить именно переход
// «был → пропал». Снимок данных этого перехода больше не несёт (connected из
// него убран), а накопителю поездки нужно знать, что интервал разорван.
bool linkWasConnected = false;

// Конечный автомат тача. Свайп определяется, пока палец ещё на экране (маленькая
// задержка); тап формируется только при отпускании и смещении менее 24 px.
struct TouchInput {
  bool pressed = false;
  bool swipeHandled = false;
  int32_t x = 0;
  int32_t y = 0;
  int32_t startX = 0;
  int32_t startY = 0;
  uint32_t startedAt = 0;
  uint32_t lastClick = 0;   // защита от повторного свайпа/тапа/кнопки
  uint32_t lastTapAt = 0;   // для двойного тапа: сброс замера на Drag
};
TouchInput touch;

// Переход карусели: экран не тащится за пальцем, а проигрывается анимация
// фиксированной длительности — событие свайпа уже поймано, и его направление
// известно. Пока кадр смещён, на панель уходят две обрезанные половины:
// уезжающий кадр из frontSprite и приезжающий из backSprite. Как только
// смещение добито до полной ширины, буферы меняются местами, и обычный путь
// (один спрайт) снова работает без накладных расходов.
//
// Состояния:
//   Idle   — анимации нет, панель показывает frontSprite;
//   Moving — идёт анимация перехода, offset едет к ±SCREEN_WIDTH.
struct CarouselAnim {
  enum class Phase { Idle, Moving };
  Phase phase = Phase::Idle;
  ui::Id from = ui::Id::Dash;   // экран в frontSprite
  ui::Id to = ui::Id::Dash;     // экран в backSprite
  // +1 — следующий экран приезжает справа (свайп влево), -1 — слева.
  int dir = 1;
  int32_t offset = 0;           // смещение переднего кадра, px
  int32_t lastDrawn = 0;        // смещение, уже выведенное на панель
  uint32_t moveStart = 0;
  // Какой экран сейчас лежит в заднем спрайте. После обмена спрайтами там
  // остаётся кадр, с которого уехали, поэтому обратный свайп не требует
  // перерисовки: Dash в спрайт рисуется 41 мс, а Trip — 12.7 мс, и платить
  // это на старте анимации незачем.
  bool backValid = false;
  bool backDrawn = false;      // кэши описывают задний экран (см. carouselPrepare)
  ui::Id backScreen = ui::Id::Dash;
  uint32_t backAt = 0;          // когда задний кадр снят
};
CarouselAnim carousel;

// Длительность перехода. 220 мс — привычный по мобильным ОС темп «смена
// экрана»: движение читается, но ждать его не приходится. Кадр из двух
// обрезанных половин стоит ~18 мс, это ~10 кадров.
constexpr uint32_t CAROUSEL_MOVE_MS = 220;
// Сколько задний кадр считается свежим. Пока он актуален, обратный свайп
// обходится без подготовки: у Dash это 41 мс, и на старте анимации они видны
// как «кадр замер, потом поехал». Дольше держать нельзя: на приезжающем экране
// видны значения с момента съёмки, а они успевают устареть.
constexpr uint32_t CAROUSEL_CACHE_MS = 1500;

// Экран About показывает только данные устройства и кнопку WEB; настройки
// правятся в веб-форме. web_loop() выставляет флаг, ui_loop() инвалидирует
// экраны и перерисовывает кадр.
bool settingsRedrawPending = false;
int appliedRotation = -1;  // уже применённый к панели поворот, градусы

// Линейное преобразование RPM в угол с ограничением по текущей шкале.
float rpm_angle(int rpm) {
  rpm = constrain(rpm, 0, gSettings.rpmMax);
  return RPM_ARC_START + RPM_ARC_SWEEP * ((float)rpm / (float)gSettings.rpmMax);
}

// Цель отрисовки: спрайт текущего кадра; без кадра — передний спрайт. Панель
// напрямую — только аварийный путь, когда PSRAM не хватило на спрайты.
lgfx::LGFX_Device& g() { return ui::target(); }

// Поворот меняет MADCTL панели и адресацию спрайта, поэтому применяется только
// здесь — в UI-задаче — и всегда сопровождается полной перерисовкой кадра.
void apply_rotation() {
  if (appliedRotation == gSettings.rotation) return;
  appliedRotation = gSettings.rotation;
  display_set_rotation(appliedRotation);
  ui::request_full_frame();
}

// Обёртки экранов над композитором. flush() — кадр целиком (экраны, которые
// всегда рисуются с нуля), addDirtyRect() — накопить область, flushDirty() —
// вывести накопленное. Решение «полный кадр или кусками» принимает композитор
// по allowsPartial() экрана: экраны о выводе не думают.
void flush() {
  ui::request_full_frame();
  ui::end_frame();
}

void addDirtyRect(int x, int y, int w, int h) { ui::dirty(x, y, w, h); }

void flushDirty() {
  // Полный кадр или кусками — свойство экрана, а не номер: пока идёт стартовая
  // анимация Dash, кадр выводится целиком, а физически это тот же частичный путь.
  ui::set_partial_allowed(ui::screen_for(screen()).allowsPartial());
  ui::end_frame();
}

// Индикатор «идёт попытка»: строка статуса и три точки справа от неё. Активная
// точка считается от millis(), а не от перерисовки экрана, поэтому на Dash, ELM
// Monitor, Nav и Phone индикатор мигает одинаково. У промежуточных состояний
// (скан, подключение, инициализация) текст один и тот же, а точки показывают,
// что процесс жив.
constexpr uint32_t DOT_PERIOD_MS = 260;
constexpr int DOT_STEP = 14;   // шаг между центрами точек
constexpr int DOT_R = 4;       // радиус активной точки
constexpr int DOT_GAP = 10;    // от правого края текста до первой точки
// Полоса стирания под точки: от левого края первой до правого края третьей.
constexpr int DOTS_W = DOT_STEP * 2 + DOT_R * 2;
constexpr int DOTS_H = DOT_R * 2 + 2;

// Фаза точек — часть view, а не скрытое состояние: экран считает её из времени
// такта (Frame::now), поэтому differ видит смену фазы как обычное поле картинки.
// -1 — точек нет.
int8_t busyDotPhase(uint32_t now) {
  return (int8_t)((now / DOT_PERIOD_MS) % 3);
}

// Что уже выведено на панель: по этой записи экран перерисовывает только полосу
// с точками при смене фазы, не собирая кадр целиком (полный кадр ELM Monitor
// стоит ~50 мс). Геометрия запоминается, а не пересчитывается: текст к этому
// моменту может быть уже другим. Экрана здесь нет намеренно: точки трогает
// только тот экран, который их нарисовал, а чужие экраны зовут hideBusyLine().
struct BusyLine {
  bool shown = false;
  int y = 0;
  uint16_t color = 0;
  int cx = 0;      // центр средней точки
  int8_t phase = -1;  // фаза, выведенная на панель
};
BusyLine busyLine;

// Центр средней из трёх точек: группа стоит вплотную к правому краю текста
// шириной textW. Ширина меряется Font2, поэтому точки не уезжают от строки.
int busyDotsCenter(int textW) {
  return SCREEN_CENTER_X + textW / 2 + DOT_GAP + DOT_R + DOT_STEP;
}

// Три точки вокруг центра cx: активна одна, по фазе.
// Один примитив на все экраны, поэтому мигание везде одинаковое.
void drawBusyDots(lgfx::LGFX_Device& d, int cx, int y, uint16_t color, int phase) {
  for (int i = 0; i < 3; i++) {
    const bool lit = i == phase;
    d.fillCircle(cx + (i - 1) * DOT_STEP, y, lit ? DOT_R : DOT_R - 1,
                 lit ? color : UI_DIM);
  }
}

// Единственная функция индикатора «идёт попытка»: текст по центру экрана и три
// точки сразу за его правым краем. Фаза приходит полем view, поэтому экран сам
// решает, когда её менять, и перерисовка полосы тоже принадлежит ему.
//
// Геометрия запоминается для частичной перерисовки: смену фазы делает
// drawBusyDotsOnly(), и рисовать ради неё весь экран не нужно.
void drawBusyLine(lgfx::LGFX_Device& d, const char* text, int y, uint16_t color,
                  int phase) {
  const int textW = d.textWidth(text, &fonts::Font2);
  const int cx = busyDotsCenter(textW);
  d.setTextDatum(lgfx::middle_center);
  d.setTextColor(color, TFT_BLACK);
  d.drawString(text, SCREEN_CENTER_X, y, 2);
  drawBusyDots(d, cx, y, color, phase);
  // Кадр для карусели рисуется в задний спрайт, но запись описывает экран,
  // который в него нарисован. Пока кадр едет, точки не трогаются; после обмена
  // спрайтов кэши сбрасываются и строка рисуется заново.
  busyLine.shown = true;
  busyLine.y = y;
  busyLine.color = color;
  busyLine.cx = cx;
  busyLine.phase = (int8_t)phase;
}

// Экран перерисован целиком или перешёл в состояние без точек: запись о
// нарисованной строке больше не описывает панель.
void hideBusyLine() { busyLine.shown = false; }

// Смена фазы: перерисовываем только полосу точек, текст не трогаем — иначе он
// мигал бы на каждой смене. Вызывается экраном, который владеет строкой.
void drawBusyDotsOnly(int phase) {
  if (!busyLine.shown || busyLine.phase == phase) return;
  auto& d = g();
  const int x0 = busyLine.cx - DOT_STEP - DOT_R;
  const int y0 = busyLine.y - DOT_R - 1;
  d.fillRect(x0, y0, DOTS_W, DOTS_H, TFT_BLACK);
  drawBusyDots(d, busyLine.cx, busyLine.y, busyLine.color, phase);
  busyLine.phase = (int8_t)phase;
  addDirtyRect(x0, y0, DOTS_W, DOTS_H);
}

// Прямоугольник в координатах экрана: x/y — левый верхний угол, w/h — размер.
// Один и тот же объект используется и для отрисовки, и для тап-зоны, поэтому
// кнопка и её область нажатия не могут разъехаться при правке геометрии.
struct UiRect {
  int16_t x, y, w, h;
  bool contains(int32_t px, int32_t py) const {
    return px >= x && px <= x + w && py >= y && py <= y + h;
  }
};

// Кнопка Scan/To ELM на экране ELM Monitor: под списком найденных устройств.
constexpr UiRect ELM_SCAN_BTN = {130, 294, 100, 28};
// Кнопка Connect/Disconnect в окне Phone Monitor (шире, на той же строке).
constexpr UiRect PHONE_BTN = {90, 94, 180, 28};
// Кнопка WEB на экране About: центр между строкой статуса (y=264) и подсказкой
// про свайп (y=340).
constexpr UiRect WEB_BTN = {85, 278, 190, 48};

// Список найденных адаптеров на ELM Monitor: одна колонка на всю ширину.
//
// Узкая ячейка дробит имена: на 280 px помещается полное имя и RSSI с единицами,
// а при двух колонках имя обрезается уже на середине. Фильтр Apple-пакетов и
// приоритет `compatible` держат в списке единицы, поэтому вторая колонка не нужна.
constexpr int ELM_LIST_X = 40;
constexpr int ELM_LIST_Y = 92;
constexpr int ELM_LIST_W = 280;
constexpr int ELM_LIST_ROW_H = 28;
constexpr int ELM_LIST_PITCH = 30;
constexpr int ELM_LIST_ROWS = 6;
constexpr int ELM_LIST_COUNT = ELM_LIST_ROWS;  // всего ячеек = слотов хранения
// Держать в согласии с MAX_FOUND (include/elm_internal.h): хранилище обязано
// вмещать все видимые строки, иначе часть найденного молча не доедет до экрана.

// Индекс записи под точкой или -1, если точка вне списка/в промежутке.
int elm_list_row_at(int32_t x, int32_t y) {
  if (x < ELM_LIST_X || x > ELM_LIST_X + ELM_LIST_W) return -1;
  if (y < ELM_LIST_Y) return -1;
  const int row = (y - ELM_LIST_Y) / ELM_LIST_PITCH;
  if (row < 0 || row >= ELM_LIST_ROWS) return -1;
  if (y - (ELM_LIST_Y + row * ELM_LIST_PITCH) > ELM_LIST_ROW_H) return -1;
  return row;
}

// Порог жеста: свайп — от 60 px по одной оси и вдвое больше, чем по другой;
// тап — смещение меньше 24 px и удержание меньше 800 мс.
constexpr int SWIPE_MIN_PX = 60;
constexpr int SWIPE_RATIO = 2;
constexpr int TAP_MAX_SHIFT = 24;

// Ограничивающий прямоугольник участка кольца rIn..rOut между двумя углами.
// Учитываются оба радиуса: по одному наружному внутренняя часть дуги выходит за
// границы, и на панели остаются старые пиксели. stepDeg — шаг выборки по углу,
// padPx — запас по всем сторонам: скругления на концах дуги лежат
// перпендикулярно радиусу и выходят за крайние точки выборки, поэтому расширять
// углы бесполезно — проще раздуть готовый прямоугольник.
void markRingDirty(float fromDeg, float toDeg, int rIn, int rOut, int padPx = 1,
                   float stepDeg = 3.0f) {
  if (toDeg < fromDeg) { const float t = fromDeg; fromDeg = toDeg; toDeg = t; }
  int minX = SCREEN_WIDTH, minY = SCREEN_HEIGHT, maxX = 0, maxY = 0;
  auto add = [&](float deg, int r) {
    const float a = deg * (float)M_PI / 180.0f;
    const int x = SCREEN_CENTER_X + (int)lroundf(cosf(a) * (float)r);
    const int y = SCREEN_CENTER_Y + (int)lroundf(sinf(a) * (float)r);
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
  };
  for (int r : {rIn, rOut}) {
    add(fromDeg, r);
    add(toDeg, r);
    for (float a = ceilf(fromDeg / stepDeg) * stepDeg; a < toDeg; a += stepDeg) add(a, r);
  }
  addDirtyRect(minX - padPx, minY - padPx,
               maxX - minX + 2 * padPx + 1, maxY - minY + 2 * padPx + 1);
}

// Участок дуги RPM вместе с выступом указателя.
void markArcDirty(float fromAngle, float toAngle) {
  markRingDirty(fromAngle, toAngle, RPM_MARKER_R_IN, RPM_MARKER_R_OUT, 2, 2.0f);
}

// Неактивная часть тахометра: по всей дуге приглушённый цвет зоны. Рисуется
// только в статике и при полном обновлении; при обычном изменении RPM кусок
// дуги перекрашивается в цвет своей зоны.
void fillArcRange(int rpmFrom, int rpmTo, uint16_t color);  // определено ниже
void drawRpmBgRange(int from, int to);                     // определено ниже

void draw_arc_bg() {
  drawRpmBgRange(0, gSettings.rpmMax);
}

void draw_rpm_scale() {
  auto& d = g();

  // Статичная геометрия шкалы. Рисуется один раз в спрайт и больше не трогается:
  // draw_rpm() работает только с внешними радиусами 160..176.
  //
  // Тонкая опорная дуга внутри дуги индикатора.
  d.fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, RPM_SCALE_R_OUT, RPM_SCALE_R_OUT - 1,
            RPM_ARC_START, RPM_ARC_START + RPM_ARC_SWEEP, RPM_SCALE_COLOR);

  // Одна тонкая риска на каждые 1000 об/мин, полностью отделена от внешней дуги.
  for (int rpm = 0; rpm <= gSettings.rpmMax; rpm += 1000) {
    float a = rpm_angle(rpm) * (float)M_PI / 180.0f;
    float ca = cosf(a), sa = sinf(a);
    float nx = -sa, ny = ca;
    int x1 = SCREEN_CENTER_X + (int)(ca * RPM_SCALE_R_OUT);
    int y1 = SCREEN_CENTER_Y + (int)(sa * RPM_SCALE_R_OUT);
    int x2 = SCREEN_CENTER_X + (int)(ca * RPM_SCALE_R_IN);
    int y2 = SCREEN_CENTER_Y + (int)(sa * RPM_SCALE_R_IN);

    int half = RPM_SCALE_TICK_PX / 2;
    for (int off = -half; off < RPM_SCALE_TICK_PX - half; off++) {
      int ox = (int)(nx * off);
      int oy = (int)(ny * off);
      d.drawLine(x1 + ox, y1 + oy, x2 + ox, y2 + oy, RPM_SCALE_COLOR);
    }
  }

  // Цифры каждые 2000 об/мин (в тысячах).
  d.setTextDatum(middle_center);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  for (int k = 0; k <= gSettings.rpmMax / 1000; k += 2) {
    float a = rpm_angle(k * 1000) * (float)M_PI / 180.0f;
    int x = SCREEN_CENTER_X + (int)(cosf(a) * RPM_SCALE_LABEL_R);
    int y = SCREEN_CENTER_Y + (int)(sinf(a) * RPM_SCALE_LABEL_R);
    char buf[8];  // метки шкалы — тысячи оборотов (до 16), диапазон компилятору неизвестен
    snprintf(buf, sizeof(buf), "%d", k);
    d.drawString(buf, x, y, &RPM_Digits);
  }
}

// Внешние зоны индикатора. Границы берутся из настроек: красная зона задана
// прямо (rpmRed), оранжевая начинается на SETTINGS_RPM_ZONE_SPAN раньше неё.
// color  — активная заливка текущих оборотов;
// bgColor — ещё более приглушённый цвет той же зоны для неактивной части дуги.
struct RpmZone { int from; int to; uint16_t color; uint16_t bgColor; };

// Яркость зон в процентах от базового цвета TFT_*: активная заливка и подложка.
constexpr uint8_t RPM_ACTIVE_BRIGHTNESS = 70;
constexpr uint8_t RPM_IDLE_BRIGHTNESS = 10;

// Масштабировать каждый канал RGB565 на percent без переноса битов между каналами.
constexpr uint16_t rpmColor(uint16_t c, uint8_t percent) {
  return (uint16_t)((((((c & 0xF800) >> 11) * percent / 100) << 11)) |
                    (((((c & 0x07E0) >> 5) * percent / 100) << 5)) |
                    (((c & 0x001F) * percent / 100)));
}

// Граница зелёной зоны: на столько об/мин раньше красной начинается оранжевая.
// settings_normalize() держит красную внутри шкалы, но не гарантирует ей запас
// в SETTINGS_RPM_ZONE_SPAN: при максимуме 8000 и красной 7000 оранжевая вышла бы
// 5000–7000, а при красной 6000 граница 4000. Ниже нуля она не опускается —
// поэтому max(0, ...), иначе зелёная зона получила бы отрицательную длину.
int rpm_zone_mid() {
  return max(0, gSettings.rpmRed - SETTINGS_RPM_ZONE_SPAN);
}

// Номер зоны тахометра для текущих оборотов: 0 — зелёная, 1 — оранжевая,
// 2 — красная. Единственный источник порогов: и главный экран (через
// getRpmZones), и сектор RPM на Diag берут их отсюда, поэтому смена красной
// зоны в настройках не может развести экраны.
int rpm_zone_index(int rpm) {
  if (rpm < rpm_zone_mid()) return 0;
  if (rpm < gSettings.rpmRed) return 1;
  return 2;
}

// Цвет зоны по её номеру в полную яркость.
uint16_t rpm_zone_color(int zone) {
  return zone == 0 ? TFT_GREEN : (zone == 1 ? TFT_ORANGE : TFT_RED);
}

void getRpmZones(RpmZone zones[3]) {
  zones[0] = {0, rpm_zone_mid(), rpmColor(rpm_zone_color(0), RPM_ACTIVE_BRIGHTNESS),
              rpmColor(rpm_zone_color(0), RPM_IDLE_BRIGHTNESS)};
  zones[1] = {rpm_zone_mid(), gSettings.rpmRed,
              rpmColor(rpm_zone_color(1), RPM_ACTIVE_BRIGHTNESS),
              rpmColor(rpm_zone_color(1), RPM_IDLE_BRIGHTNESS)};
  zones[2] = {gSettings.rpmRed, gSettings.rpmMax,
              rpmColor(rpm_zone_color(2), RPM_ACTIVE_BRIGHTNESS),
              rpmColor(rpm_zone_color(2), RPM_IDLE_BRIGHTNESS)};
}

// Залить один интервал дуги и пометить только его границы как грязные.
void fillArcRange(int rpmFrom, int rpmTo, uint16_t color) {
  rpmFrom = constrain(rpmFrom, 0, gSettings.rpmMax);
  rpmTo = constrain(rpmTo, 0, gSettings.rpmMax);
  if (rpmFrom >= rpmTo) return;
  const float a0 = rpm_angle(rpmFrom);
  const float a1 = rpm_angle(rpmTo);
  g().fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, RPM_ARC_R_OUT, RPM_ARC_R_IN,
              a0, a1, color);
  markArcDirty(a0, a1);
}

// Залить участок дуги [from, to] с разбивкой по зонам. bg=false — яркая часть
// (текущие обороты), bg=true — приглушённая подложка неактивной части.
void drawRpmRange(int from, int to, bool bg) {
  RpmZone zones[3];
  getRpmZones(zones);
  for (const auto& z : zones) {
    const int a = max(from, z.from);
    const int b = min(to, z.to);
    if (a < b) fillArcRange(a, b, bg ? z.bgColor : z.color);
  }
}

void drawRpmBgRange(int from, int to) { drawRpmRange(from, to, true); }
void drawRpmColorRange(int from, int to) { drawRpmRange(from, to, false); }

// Угловая полуширина полоски: на среднем радиусе дуги она даёт ~RPM_MARKER_W px.
float rpmMarkerHalfAngle() {
  const float rMid = (RPM_ARC_R_OUT + RPM_ARC_R_IN) / 2.0f;
  return asinf((RPM_MARKER_W / 2.0f) / rMid) * 180.0f / (float)M_PI;
}

// Углы полоски ограничиваются шкалой: иначе у нуля и у максимума её клин
// заходит за торец дуги, а стирание восстанавливает цвет только внутри дуги.
void rpmMarkerAngles(int rpm, float& from, float& to) {
  const float a = rpm_angle(rpm);
  const float half = rpmMarkerHalfAngle();
  from = max(a - half, RPM_ARC_START);
  to = min(a + half, RPM_ARC_START + RPM_ARC_SWEEP);
}

// Красная полоска на горящем конце заливки. Выходит за оба края дуги, но не
// выходит за пределы шкалы. Рисуется и на нуле.
void drawRpmMarker(int rpm) {
  rpm = constrain(rpm, 0, gSettings.rpmMax);
  float a0, a1;
  rpmMarkerAngles(rpm, a0, a1);
  if (a0 >= a1) return;
  g().fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, RPM_MARKER_R_OUT, RPM_MARKER_R_IN,
              a0, a1, RPM_MARKER_COLOR);
  markArcDirty(a0, a1);
}

// Стереть предыдущую полоску: середина возвращается цвету зоны (до указателя
// была заливка, после — приглушённая подложка), выступы вне дуги — чёрному фону.
void eraseRpmMarker(int rpm) {
  rpm = constrain(rpm, 0, gSettings.rpmMax);
  float a0, a1;
  rpmMarkerAngles(rpm, a0, a1);
  const int dRpm = (int)ceilf(rpmMarkerHalfAngle() / RPM_ARC_SWEEP * gSettings.rpmMax);
  drawRpmColorRange(max(rpm - dRpm, 0), rpm);
  drawRpmBgRange(rpm, min(rpm + dRpm, gSettings.rpmMax));
  auto& d = g();
  d.fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, RPM_MARKER_R_OUT, RPM_ERASE_OUT_IN,
            a0, a1, TFT_BLACK);
  d.fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, RPM_ERASE_IN_OUT, RPM_MARKER_R_IN,
            a0, a1, TFT_BLACK);
  markArcDirty(a0, a1);
}

// Полная перерисовка дуги (после смены экрана/статики).
void draw_rpm(int rpm) {
  rpm = constrain(rpm, 0, gSettings.rpmMax);
  draw_arc_bg();
  drawRpmColorRange(0, rpm);
  drawRpmMarker(rpm);
}

// Инкрементальное обновление: при росте заливаем только новый участок активным
// цветом зоны, при падении возвращаем убранный в приглушённый цвет. Указатель
// переносим на новый конец заливки.
void update_rpm(int oldRpm, int newRpm) {
  oldRpm = constrain(oldRpm, 0, gSettings.rpmMax);
  newRpm = constrain(newRpm, 0, gSettings.rpmMax);
  if (newRpm == oldRpm) return;
  eraseRpmMarker(oldRpm);
  if (newRpm < oldRpm) drawRpmBgRange(newRpm, oldRpm);
  else drawRpmColorRange(oldRpm, newRpm);
  drawRpmMarker(newRpm);
}

// Семисегментная цифра из скруглённых прямоугольников. Битовые маски — классическая
// раскладка abcdefg: бит0=A (верх), бит1=B (верхний правый), ... бит6=G (середина).
// draw_seg_mask рисует произвольную маску; gap задаёт зазор между сегментами.
uint8_t digitMask(int digit) {
  static const uint8_t seg[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
  return (digit >= 0 && digit <= 9) ? seg[digit] : 0;
}

void draw_seg_mask(lgfx::LGFX_Device& d, int x, int y, int w, int h, int t,
                   uint8_t m, uint16_t on, uint16_t off, int gap,
                   bool evenGaps = false) {
  auto col = [&](bool en) { return en ? on : off; };
  int r = t / 3;
  int mid = evenGaps ? y + (h - t) / 2 : y + h / 2 - t / 2;
  int vTop = y + t + gap;
  int upperH = evenGaps ? mid - vTop - gap : (h - 3 * t) / 2 - gap;
  int lowerTop = evenGaps ? mid + t + gap : mid + t / 2 + gap;
  int lowerH = evenGaps ? y + h - t - gap - lowerTop : upperH;

  d.fillRoundRect(x + t + gap, y, w - 2 * t - 2 * gap, t, r, col(m & 0x01));             // A
  d.fillRoundRect(x + w - t, vTop, t, upperH, r, col(m & 0x02));                         // B
  d.fillRoundRect(x + w - t, lowerTop, t, lowerH, r, col(m & 0x04));                     // C
  d.fillRoundRect(x + t + gap, y + h - t, w - 2 * t - 2 * gap, t, r, col(m & 0x08));     // D
  d.fillRoundRect(x, lowerTop, t, lowerH, r, col(m & 0x10));                             // E
  d.fillRoundRect(x, vTop, t, upperH, r, col(m & 0x20));                                 // F
  d.fillRoundRect(x + t + gap, mid, w - 2 * t - 2 * gap, t, r, col(m & 0x40));           // G
}

void draw_seg_digit(lgfx::LGFX_Device& d, int x, int y, int w, int h, int t, int digit, uint16_t on, uint16_t off) {
  draw_seg_mask(d, x, y, w, h, t, digitMask(digit), on, off, 2);
}

// Нарисовать табло скорости. Подпись "km/h" здесь не стирается и не рисуется:
// статику с ней рисует вызывающий (Dash — draw_static(), Nav — кадр целиком), а
// здесь перерисовывается только прямоугольник цифр. Стираемая область прижата
// к цифрам снизу — под ними сразу подпись.
//
// Вывод на панель виджет не делает: кадр заканчивает вызывающий. На Dash это
// flushDirty() всего экрана (там же дуга RPM и нижний блок), на Nav — flush()
// целого кадра: и табло, и подпись живут внутри одного кадра, и выводить их
// порознь значило бы показать цифры раньше, чем подпись и остальную раскладку.
void draw_speed_gauge(const SpeedGauge& s, int speed, uint16_t on, uint16_t off) {
  auto& d = g();
  speed = constrain(speed, 0, SPEED_GAUGE_MAX);
  const int totalW = s.digitW * 2 + s.spacing;
  const int x0 = s.cx - totalW / 2;

  const int clearX = x0 - SPEED_CLEAR_PAD_X;
  const int clearY = s.y0 - SPEED_CLEAR_PAD_TOP;
  const int clearW = totalW + 2 * SPEED_CLEAR_PAD_X;
  const int clearH = s.digitH + SPEED_CLEAR_PAD_TOP + SPEED_CLEAR_PAD_BOTTOM;
  d.fillRect(clearX, clearY, clearW, clearH, TFT_BLACK);
  addDirtyRect(clearX, clearY, clearW, clearH);

  // Десятки у 0…9 гасятся (-1), младший разряд горит всегда.
  const int tens = speed / 10;
  draw_seg_digit(d, x0, s.y0, s.digitW, s.digitH, s.segT, tens == 0 ? -1 : tens,
                 on, off);
  draw_seg_digit(d, x0 + s.digitW + s.spacing, s.y0, s.digitW, s.digitH, s.segT,
                 speed % 10, on, off);
}

// Подпись "km/h" под табло. Правый край совпадает с правым краем младшего
// разряда — так подпись читается как часть индикатора, а не как отдельная строка.
// Шрифт задаётся индексом в fontdata[] (см. labelFont), а не третьим аргументом
// как масштабом: drawString() принимает там индекс шрифта.
void draw_speed_label(const SpeedGauge& s, uint16_t color) {
  auto& d = g();
  const int right = s.cx + (s.digitW * 2 + s.spacing) / 2;
  d.setTextDatum(middle_right);
  d.setTextColor(color, TFT_BLACK);
  d.drawString("km/h", right, s.y0 + s.digitH + s.labelDy, s.labelFont);
  d.setTextDatum(middle_center);
}

// ЖК-окно: скруглённая чёрная рамка, внутри — подсветка с лёгким затемнением
// у краёв по всему периметру. Нужно только LCD-варианту.
[[maybe_unused]] void draw_lcd_frame(lgfx::LGFX_Device& d) {
  d.fillRoundRect(BOTTOM_X, BOTTOM_Y, BOTTOM_W, BOTTOM_H, LCD_RADIUS, TFT_BLACK);

  const int ix = BOTTOM_X + 2;
  const int iy = BOTTOM_Y + 2;
  const int iw = BOTTOM_W - 4;
  const int ih = BOTTOM_H - 4;
  const int ir = LCD_RADIUS - 2;
  d.fillRoundRect(ix, iy, iw, ih, ir, LCD_BG_COLOR);
  // Внутреннее затемнение по периметру: от тёмного оранжевого у рамки к фону.
  for (int i = 0; i < LCD_VIGNETTE_W; ++i) {
    d.drawRoundRect(ix + i, iy + i, iw - 2 * i, ih - 2 * i,
                    max(0, ir - i), LCD_VIGNETTE[i]);
  }
  // Одинаковая тёмная кромка по всему периметру: затемнение не должно
  // обрываться снизу и справа.
  d.drawRoundRect(ix, iy, iw, ih, ir, LCD_EDGE_DARK);
}

// Текстовая маска: один '#' = один пиксель экрана, без масштабирования.
// Пиксели рисуются горизонтальными отрезками, x0/y0 — левый верхний угол.
void draw_mask(lgfx::LGFX_Device& d, int x0, int y0, int w, int h,
               const char* const* rows, uint16_t color) {
  for (int row = 0; row < h; ++row) {
    const char* bits = rows[row];
    int run = -1;
    for (int col = 0; col <= w; ++col) {
      const bool ink = col < w && bits[col] == '#';
      if (ink && run < 0) run = col;
      if (!ink && run >= 0) {
        d.drawFastHLine(x0 + run, y0 + row, col - run, color);
        run = -1;
      }
    }
  }
}

// Иконка нижнего блока: маска центрируется по точке (x, y).
void draw_icon_mask(lgfx::LGFX_Device& d, int x, int y, int w, int h,
                    const char* const* rows, uint16_t color) {
  draw_mask(d, x - w / 2, y - h / 2, w, h, rows, color);
}

// Та же маска, уменьшенная до стороны `dst` и центрированная по (x, y).
// Ближайший сосед без сглаживания: стрелка манёвра — это сплошной контур из
// толстых штрихов, и сглаживание на 360-пиксельном экране дало бы серую кайму
// вместо белой кромки. Коэффициент усадки 96/72 = 1.33, поэтому каждый пиксель
// источника либо попадает в цель, либо пропускается — дыр в контуре нет, потому
// что самый тонкий штрих в масках заметно толще единицы.
void draw_icon_mask_scaled(lgfx::LGFX_Device& d, int x, int y, int srcW, int srcH,
                           int dst, const char* const* rows, uint16_t color) {
  const int x0 = x - dst / 2;
  const int y0 = y - dst / 2;
  for (int dy = 0; dy < dst; ++dy) {
    const int sy = dy * srcH / dst;
    const char* bits = rows[sy];
    int run = -1;
    for (int dx = 0; dx <= dst; ++dx) {
      const int sx = dx * srcW / dst;
      const bool ink = dx < dst && bits[sx] == '#';
      if (ink && run < 0) run = dx;
      if (!ink && run >= 0) {
        d.drawFastHLine(x0 + run, y0 + dy, dx - run, color);
        run = -1;
      }
    }
  }
}

// Цифры нижнего блока: сначала погашенная основа (все сегменты), затем поверх —
// горящие сегменты выбранной цифры. x/y — левый верхний угол разряда.
void draw_digit_mask(lgfx::LGFX_Device& d, int x, int y, int w,
                     const char* const* rows, uint16_t color) {
  draw_mask(d, x, y, w, SEG_DIGIT_H, rows, color);
}

// Строка «055 - 05.35» на экране замера: тот же процедурный seven-segment
// рендер, что и скорость на Dash, только мельче (цифра 24×36, сегмент 4 px).
// Разряды фиксированные: три под скорость, четыре под таймер. У разряда со
// значением сегменты цифры горят, остальные остаются серыми. Пока данных нет,
// серый весь индикатор. В ожидании активен только младший разряд скорости,
// таймер виден целиком: «0 - 0.00».
void draw_seg_line(lgfx::LGFX_Device& d, const char* text, int centerX, int y,
                   uint16_t on, uint16_t off, bool inactive, bool idle) {
  constexpr int W = 24;
  constexpr int H = 36;
  constexpr int T = 4;
  auto advance = [](char ch) {
    if (ch >= '0' && ch <= '9') return W + 3;
    if (ch == '-') return 20;
    if (ch == '.') return 12;
    return 10;  // пробел и ':'
  };

  int total = 0;
  for (const char* p = text; *p; ++p) total += advance(*p);
  int x = centerX - total / 2;
  const int top = y - H / 2;
  bool inTimer = false;
  bool speedLeading = true;
  int speedIdx = 0;

  for (const char* p = text; *p; ++p) {
    if (*p >= '0' && *p <= '9') {
      bool dim;
      if (inTimer) {
        // Таймер всегда показывает значение целиком, в том числе в ожидании:
        // "0 - 0.00", а не "0 - 0" или ".00" в начале заезда.
        dim = false;
      } else if (idle) {
        // В ожидании активен только младший разряд скорости.
        dim = speedIdx != 2;
      } else {
        dim = speedLeading && *p == '0';
        if (!dim) speedLeading = false;
      }
      const int digit = (inactive || dim) ? -1 : *p - '0';
      draw_seg_digit(d, x, top, W, H, T, digit, on, off);
      ++speedIdx;
    } else if (*p == '-') {
      inTimer = true;
      d.fillRoundRect(x + 4, y - T / 2, W / 2, T, T / 2, inactive ? off : on);
    } else if (*p == '.') {
      d.fillCircle(x + T, top + H - T / 2, T / 2, inactive ? off : on);
    }
    x += advance(*p);
  }
}

void draw_temp_icon(lgfx::LGFX_Device& d, int x, int y, uint16_t color) {
  draw_icon_mask(d, x, y, TEMP_ICON_W, TEMP_ICON_H, TEMP_ICON_ROWS, color);
}

// Отрицательная температура обозначается снежинкой вместо градусника.
void draw_snowflake_icon(lgfx::LGFX_Device& d, int x, int y, uint16_t color) {
  draw_icon_mask(d, x, y, SNOWFLAKE_ICON_W, SNOWFLAKE_ICON_H, SNOWFLAKE_ICON_ROWS, color);
}

void draw_batt_icon(lgfx::LGFX_Device& d, int x, int y, uint16_t color) {
  draw_icon_mask(d, x, y, BATTERY_ICON_W, BATTERY_ICON_H, BATTERY_ICON_ROWS, color);
}

// Общий вывод значений: геометрия иконок/цифр одинакова у обоих вариантов,
// отличаются только цвета. Позиции не выносятся в константы намеренно — это
// уже подобранная под круглый экран компоновка.
void draw_bottom_content(lgfx::LGFX_Device& d, int coolant_c, float volt,
                         uint16_t segOn, uint16_t segOff,
                         uint16_t tempIconColor, uint16_t voltIconColor,
                         uint16_t dotColor) {
  // Отступ содержимого от верхнего края рамки.
  const int y = BOTTOM_Y + 13;
  // Маска каждой цифры хранится в tools/segment-digit-mask.txt и правится вручную,
  // как маски иконок. Размер разряда — 20×28; -1 гасит разряд.
  auto seg = [&](int x, int digit) {
    draw_digit_mask(d, x, y, SEG_DIGIT_W, SEG_DIGIT_BASE_ROWS, segOff);
    const int idx = digit >= 0 && digit <= 9 ? digit : SEG_DIGIT_BLANK;
    draw_digit_mask(d, x, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[idx], segOn);
  };

  // Иконка стоит слева от числа: перед двумя разрядами помещается третий
  // разряд «1». Отрицательную температуру показывает снежинка, цифры —
  // абсолютное значение.
  const int shownCoolant = coolant_c <= COOLANT_NO_DATA ? 0 : coolant_c;
  const bool negative = shownCoolant < 0;
  // Максимум 199 °C, минимум −99 °C (старший разряд занят иконкой-снежинкой).
  const int absC = constrain(negative ? -shownCoolant : shownCoolant, 0,
                             negative ? 99 : 199);
  if (negative) {
    draw_snowflake_icon(d, 94, y + LCD_DIGIT_H - SNOWFLAKE_ICON_H / 2, tempIconColor);
  } else {
    draw_temp_icon(d, 94, y + LCD_DIGIT_H - TEMP_ICON_H / 2, tempIconColor);
  }
  // Третий разряд всегда виден: два правых вертикальных сегмента DIGIT 1.
  // В неактивном состоянии они тусклые, для 100…199 °C загораются поверх.
  draw_digit_mask(d, 94, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[1], segOff);
  if (!negative && absC >= 100) {
    draw_digit_mask(d, 94, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[1], segOn);
  }
  // Две младшие цифры: для 123 это «2» и «3», старшая единица рисуется выше.
  const int t1 = absC >= 10 ? (absC / 10) % 10 : -1;
  const int t2 = absC % 10;
  seg(118, t1);
  seg(142, t2);
  // Знак «°» — цвет активных цифр, а не цвет иконки температуры.
  d.drawCircle(167, y + 3, 3, segOn);
  // Разделитель по центру между температурой и напряжением.
  d.drawFastVLine(179, y + 2, 24, segOff);

  // Напряжение: батарея, три цифры с десятичной точкой. Иконка прижата к
  // нижнему краю цифр.
  draw_batt_icon(d, 198, y + LCD_DIGIT_H - BATTERY_ICON_H / 2, voltIconColor);
  // Напряжение показываем всегда: при отсутствии данных (volt <= 0.1, NaN,
  // отрицательное значение) выводим 0.0, а не погашенные разряды.
  const float shownVolt = isfinite(volt) && volt > 0.0f ? volt : 0.0f;
  const int tenths = constrain((int)lroundf(shownVolt * 10.0f), 0, 199);
  // Старший разряд — только «1», как у температуры: два правых вертикальных
  // сегмента тусклые и загораются для 10.0…19.9 В.
  draw_digit_mask(d, 200, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[1], segOff);
  if (tenths >= 100) {
    draw_digit_mask(d, 200, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[1], segOn);
  }
  const int v2 = (tenths / 10) % 10;
  const int v3 = tenths % 10;
  seg(224, v2);
  d.fillCircle(246, y + LCD_DIGIT_H - 1, 1, dotColor);
  seg(248, v3);
}

// Индикатор ELM под нижним блоком — одинаковый у LCD и LED вариантов.
// Состояние линка приходит из фасада ELM (linkIndicator()), а не из снимка
// данных: связь с OBD и значения PID — разные вещи, и склеивать их в одно поле
// снимка нельзя, иначе копия живёт своей жизнью.
void draw_elm_status(LinkIndicator link, int dotPhaseValue) {
  auto& d = g();
  if (link == LinkIndicator::Ok) {
    hideBusyLine();
    d.setTextDatum(middle_center);
    d.setTextColor(TFT_GREEN, TFT_BLACK);
    d.drawString("ELM OK", SCREEN_CENTER_X, STATUS_Y, 2);
  }
  else if (link == LinkIndicator::Off)
  {
    // Радио у телефона: адаптер не «потерян», а отдан сознательно.
    hideBusyLine();
    d.setTextDatum(middle_center);
    d.setTextColor(TFT_ORANGE, TFT_BLACK);
    d.drawString("ELM OFF", SCREEN_CENTER_X, STATUS_Y, 2);
  }
  else
  {
    drawBusyLine(d, "ELM", STATUS_Y, TFT_ORANGE, dotPhaseValue);
  }
}

// Цвета иконок в LED-варианте — по порогам настроек. Нет данных — 0, то есть
// холодно/просадка: иконка показывает нижнее состояние своей шкалы.
uint16_t temp_status_color(int coolant_c) {
  // Нет данных = 0 °C, то есть ниже порога «холодно»: иконка голубая.
  const int shownCoolant = coolant_c <= COOLANT_NO_DATA ? 0 : coolant_c;
  if (shownCoolant < gSettings.coolantLow) return TFT_CYAN;
  if (shownCoolant <= gSettings.coolantHigh) return TFT_GREEN;
  return TFT_RED;
}

uint16_t volt_status_color(float volt) {
  // Нет данных = 0.0 В, то есть ниже 11 В: батарея должна быть красной.
  const float shownVolt = isfinite(volt) && volt > 0.0f ? volt : 0.0f;
  if (shownVolt < LED_BATT_RED_V) return TFT_RED;
  if (shownVolt < gSettings.voltMid) return TFT_ORANGE;
  if (shownVolt <= gSettings.voltHigh) return TFT_GREEN;
  return TFT_RED;
}

// Температура воздуха на входе для сектора Diag: до 15 °C воздух холодный
// (синий), 15…25 — норма (зелёный), выше 25 — перегрев впуска (красный).
// На главном экране этого показателя нет, поэтому границы живут здесь.
constexpr int INTAKE_COOL_C = 15;
constexpr int INTAKE_HOT_C = 25;

uint16_t intake_status_color(int intake_c) {
  if (intake_c < INTAKE_COOL_C) return TFT_BLUE;
  if (intake_c <= INTAKE_HOT_C) return TFT_GREEN;
  return TFT_RED;
}

// Нижний блок: рамка/фон по варианту сборки и содержимое с цветами своего
// варианта. Вариант 0 — LCD: чёрные сегменты на оранжевой подсветке; вариант 1 —
// LED: оранжевые активные сегменты на чёрном фоне, иконки красятся по порогам.
// Линк и фаза точек приходят параметрами: они часть view, а не читаются заново
// в середине отрисовки.
void draw_bottom(int coolant_c, float volt, LinkIndicator link, int dotPhaseValue) {
  auto& d = g();
#if SMARTDASH_BOTTOM_STYLE == 1
  d.fillRect(BOTTOM_X, BOTTOM_Y, BOTTOM_W, BOTTOM_H, TFT_BLACK);
#else
  draw_lcd_frame(d);
#endif
  addDirtyRect(BOTTOM_X, BOTTOM_Y, BOTTOM_W, BOTTOM_H);
  // Полоса статуса ELM стирается целиком: в ней меняются и текст, и точки.
  d.fillRect(STATUS_CLEAR_X, STATUS_CLEAR_Y, STATUS_CLEAR_W, STATUS_CLEAR_H, TFT_BLACK);
  addDirtyRect(STATUS_CLEAR_X, STATUS_CLEAR_Y, STATUS_CLEAR_W, STATUS_CLEAR_H);

#if SMARTDASH_BOTTOM_STYLE == 1
  draw_bottom_content(d, coolant_c, volt, LED_SEG_ON_COLOR, LED_SEG_OFF_COLOR,
                      temp_status_color(coolant_c), volt_status_color(volt),
                      LED_SEG_ON_COLOR);
#else
  draw_bottom_content(d, coolant_c, volt, TFT_BLACK, LCD_SEG_OFF_COLOR,
                      TFT_BLACK, TFT_BLACK, TFT_BLACK);
#endif
  draw_elm_status(link, dotPhaseValue);
}

// Однократный фон: чёрная заливка, тонкая внешняя окружность, не закрашенная дуга
// RPM, внутренняя шкала и подпись скорости. Динамические виджеты накладывает
// draw_dash_screen(). Полный кадр: статика обязана попасть на панель целиком.
void draw_static() {
  auto& d = g();
  d.fillScreen(TFT_BLACK);
  d.drawCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, 179, UI_FRAME);
  draw_arc_bg();
  draw_rpm_scale();
  // Подпись скорости тем же шрифтом, что и статус ELM (Font2, без масштабирования).
  draw_speed_label(DASH_SPEED_GAUGE, UI_SUBTLE);

  ui::request_full_frame();
}

// --- Главный экран (Dash) ---------------------------------------------------
// Что видно на дашборде. Дуга, скорость, нижний блок и полоса статуса — это и
// есть ключ перерисовки; сравниваются те же поля, которые попадут на панель.
// Поля rpm/speed уже приведены к тому, что рисуется (сглаженные обороты и
// ограниченная скорость), — иначе differ реагировал бы на невидимые изменения.
struct DashView {
  int rpm = 0;            // сглаженное значение для дуги
  int speed = 0;          // 0…99, как на табло
  int coolant_c = COOLANT_NO_DATA;
  uint16_t volt_dv = 0;   // десятые вольта: цифра показывает именно их
  uint8_t link = 0;       // LinkIndicator числом
  int8_t dotPhase = -1;   // фаза точек статуса, -1 — точек нет
  bool sweep = false;     // идёт стартовая анимация: кадр выводится целиком
};

bool sameDashView(const DashView& a, const DashView& b) {
  return a.rpm == b.rpm && a.speed == b.speed && a.coolant_c == b.coolant_c &&
         a.volt_dv == b.volt_dv && a.link == b.link &&
         a.dotPhase == b.dotPhase && a.sweep == b.sweep;
}

// Сглаживание оборотов живёт здесь, а не в рисовании: стрелка должна двигаться
// каждый тик UI (~2 мс), даже когда кадр не выводится. Иначе на первом же
// «пропущенном» такте значение скакнуло бы.
int smoothRpm(uint32_t now, bool freshStatic) {
  const float target = constrain(cur.rpm, 0, gSettings.rpmMax);
  if (freshStatic || lastRpmSmoothMs == 0 || now - lastRpmSmoothMs > 1000) {
    shownRpm = target;
  } else {
    const uint32_t dt = now - lastRpmSmoothMs;
    const float tau = target >= shownRpm ? RPM_TAU_UP_MS : RPM_TAU_DOWN_MS;
    shownRpm += (target - shownRpm) * (1.0f - expf(-(float)dt / tau));
  }
  lastRpmSmoothMs = now;
  return (int)lroundf(shownRpm);
}

DashView dash_view(uint32_t now, bool freshStatic) {
  DashView v;
  v.rpm = smoothRpm(now, freshStatic);
  v.speed = constrain(cur.speed_kmh, 0, 99);
  v.coolant_c = cur.coolant_c;
  v.volt_dv = (uint16_t)constrain((int)lroundf(cur.volt * 10.0f), 0, 199);
  v.link = (uint8_t)linkIndicator();
  // Точки мигают только пока идёт попытка поднять линк, поэтому фаза — часть
  // view: differ перерисует полосу, а не весь нижний блок.
  v.dotPhase = linkIndicator() == LinkIndicator::Busy
                   ? busyDotPhase(now)
                   : -1;
  v.sweep = !sweep_done;
  return v;
}

// Нарисовать разницу. prev == nullptr — свежая статика: дугу и все виджеты
// рисуем целиком. Иначе каждый виджет перерисовывается только при изменении
// своего поля, а дуга — инкрементально (update_rpm).
void draw_dash_screen(const DashView* prev, const DashView& v) {
  if (!prev) draw_static();

  if (!prev || prev->rpm != v.rpm) {
    // prev->rpm < 0 не бывает: сглаживание не уходит ниже нуля, поэтому
    // «свежая статика» — это только отсутствие prev.
    if (!prev) draw_rpm(v.rpm);
    else update_rpm(prev->rpm, v.rpm);
  }

  if (!prev || prev->speed != v.speed)
    draw_speed_gauge(DASH_SPEED_GAUGE, v.speed, TFT_WHITE, UI_FRAME);

  const bool bottomChanged =
      !prev || prev->coolant_c != v.coolant_c || prev->volt_dv != v.volt_dv ||
      prev->link != v.link;
  if (bottomChanged)
    draw_bottom(v.coolant_c, (float)v.volt_dv / 10.0f, (LinkIndicator)v.link,
                v.dotPhase < 0 ? 0 : v.dotPhase);
  // Смена фазы точек — только полоса точек: текст «ELM» не перерисовывается,
  // иначе он мигал бы на каждой смене.
  else if (prev && prev->dotPhase >= 0 && v.dotPhase >= 0 &&
           prev->dotPhase != v.dotPhase)
    drawBusyDotsOnly(v.dotPhase);

  flushDirty();
}

// Человекочитаемая строка статуса для ELM Monitor. Если задан конкретный адрес,
// он добавлен в текст. Слово ELM в строках не повторяется: заголовок экрана уже
// называется ELM.
// Цвет строки статуса ELM: зелёный при линке, серый в простое, оранжевый во
// всех промежуточных состояниях.
uint16_t elm_link_color(bool linked, ElmStatus st) {
  if (linked) return TFT_GREEN;
  return st == ElmStatus::Idle ? UI_LABEL : TFT_ORANGE;
}

// Идёт попытка поднять линк: в этот момент рядом со статусом крутятся точки.
bool elm_busy(ElmStatus st) {
  return st == ElmStatus::Scanning || st == ElmStatus::Connecting ||
         st == ElmStatus::Initializing;
}

String elm_status_text(ElmStatus s) {
  switch (s) {
    case ElmStatus::Idle:         return "Idle";
    case ElmStatus::Scanning:     return "Scanning devices";
    case ElmStatus::Connecting:   return connectTarget.length() ? ("Connecting " + connectTarget) : String("Connecting...");
    case ElmStatus::Initializing: return "Initializing...";
    case ElmStatus::Connected:    return connectTarget.length() ? ("Connected: " + connectTarget) : String("Connected");
  }
  return "";
}

// Заголовок экрана: чёрный фон, белая надпись по центру. Так начинается
// каждый полноэкранный вид, кроме Dash и Diag со своей графикой. Заливка
// стирает и полосу точек, поэтому запись о ней больше не описывает панель.
void screenHeader(lgfx::LGFX_Device& d, const char* title, int y, int scale) {
  d.fillScreen(TFT_BLACK);
  hideBusyLine();
  d.setTextDatum(middle_center);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString(title, SCREEN_CENTER_X, y, scale);
}

// Декоративная линия-разделитель на экранах (цвет общий для всех).
void drawRule(lgfx::LGFX_Device& d, int y, int x = 40, int w = 280) {
  d.drawFastHLine(x, y, w, UI_RULE);
}

// Подсказка внизу экрана: мелкий шрифт, по центру.
void drawSwipeHint(lgfx::LGFX_Device& d, const char* text, int y,
                   uint16_t color = UI_LABEL) {
  d.setTextColor(color, TFT_BLACK);
  d.drawString(text, SCREEN_CENTER_X, y, 1);
}

// Пара «мелкая серая подпись / крупное значение» по центру экрана: одинаковый
// приём на экранах ELM Monitor и Phone Monitor.
void drawField(lgfx::LGFX_Device& d, const char* label, const char* value,
               int labelY, int valueY, uint16_t valueColor) {
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString(label, SCREEN_CENTER_X, labelY, 1);
  d.setTextColor(valueColor, TFT_BLACK);
  d.drawString(value, SCREEN_CENTER_X, valueY, 2);
}

// Тип BLE-адреса: неизвестен до первого advertisement.
const char* addrTypeText(bool typeKnown, uint8_t addrType) {
  return !typeKnown ? "?" : (addrType == 0 ? "Public" : "Random");
}

// Время соединения в формате «м:сс».
void formatUptimeSec(uint32_t sec, char* buf, size_t len) {
  snprintf(buf, len, "UP %u:%02u", (unsigned)(sec / 60), (unsigned)(sec % 60));
}

// Сведения об уже подключённом адаптере. Вместо списка сканирования показываем
// имя, адрес, тип адреса, протокол и время соединения.
void draw_connected_info(lgfx::LGFX_Device& d, const ElmConnectedInfo& info,
                         uint32_t upSec) {
  char buf[64];
  d.setTextDatum(middle_center);

  snprintf(buf, sizeof(buf), "%.22s", info.name);
  drawField(d, "NAME", buf, 104, 122, TFT_WHITE);
  drawField(d, "ADDRESS", info.address, 144, 162, TFT_WHITE);
  drawField(d, "PROTOCOL", info.proto, 184, 202, TFT_GREEN);

  char up[16];
  formatUptimeSec(upSec, up, sizeof(up));
  if (info.rssi > -127) {
    snprintf(buf, sizeof(buf), "%s  %d dBm  %s", addrTypeText(info.typeKnown, info.addrType),
             info.rssi, up);
  } else {
    snprintf(buf, sizeof(buf), "%s  RSSI --  %s", addrTypeText(info.typeKnown, info.addrType),
             up);
  }
  d.setTextColor(UI_SUBTLE, TFT_BLACK);
  d.drawString(buf, SCREEN_CENTER_X, 226, 1);
}

// Обрезать строку по фактической ширине глифов. Font2 пропорциональный, поэтому
// число символов ничего не говорит о ширине ("WWW" вдвое шире "iii"). Разрез
// посреди многобайтового UTF-8-символа дал бы мусорные глифы, поэтому отступ до
// границы символа.
void fit_text(lgfx::LGFX_Device& d, const char* src, char* dst, size_t cap,
              int maxWidth, const lgfx::IFont* font) {
  if (!cap) return;
  size_t len = strlen(src);
  if (len + 1 > cap) len = cap - 1;
  for (;;) {
    size_t cut = len;
    // Не резать многобайтовый UTF-8: отступаем до его начала, иначе в конце
    // строки окажется половина символа и шрифт нарисует мусор.
    while (cut > 0 && ((unsigned char)src[cut] & 0xC0) == 0x80) cut--;
    if (cut == 0) {
      // Пустую строку не отдаём: ячейка без текста выглядит как сбой отрисовки.
      // Оставляем первый символ целиком, даже если он шире maxWidth.
      size_t first = 1;
      while (first < len && ((unsigned char)src[first] & 0xC0) == 0x80) first++;
      if (first + 1 > cap) first = cap - 1;
      memcpy(dst, src, first);
      dst[first] = '\0';
      return;
    }
    memcpy(dst, src, cut);
    dst[cut] = '\0';
    if (d.textWidth(dst, font) <= maxWidth) return;
    len = cut - 1;
  }
}

// Что видно на экране ELM Monitor: состояние попытки, данные активного
// адаптера или список найденных устройств. Всё, что рисуется, лежит здесь —
// differ и paint смотрят на один объект, а не читают elm_*() по второму разу.
struct ElmView {
  uint8_t status = 0;       // ElmStatus числом
  bool linked = false;
  bool phoneHolds = false;  // радио у ANCS
  bool busy = false;        // идёт попытка: вместо текста мигают точки
  int8_t dotPhase = -1;
  uint32_t upSec = 0;       // время линка: меняется раз в секунду
  char statusText[48] = {};
  ElmConnectedInfo info{};
  uint8_t count = 0;        // строк списка найденных устройств
  ElmScanEntry entries[ELM_LIST_COUNT] = {};
};

// Сравнение без фазы точек: по нему видно, что кадр отличается только
// миганием, и тогда перерисовывается одна полоса, а не весь экран (~50 мс).
bool sameElmViewExceptDots(const ElmView& a, const ElmView& b) {
  if (a.status != b.status || a.linked != b.linked ||
      a.phoneHolds != b.phoneHolds || a.busy != b.busy || a.upSec != b.upSec ||
      strcmp(a.statusText, b.statusText) != 0 || a.count != b.count)
    return false;
  if (a.linked)
    return strcmp(a.info.name, b.info.name) == 0 &&
           strcmp(a.info.address, b.info.address) == 0 &&
           strcmp(a.info.proto, b.info.proto) == 0 &&
           a.info.rssi == b.info.rssi && a.info.addrType == b.info.addrType &&
           a.info.typeKnown == b.info.typeKnown;
  for (uint8_t i = 0; i < a.count; i++) {
    if (a.entries[i].rssi != b.entries[i].rssi ||
        a.entries[i].compatible != b.entries[i].compatible ||
        strcmp(a.entries[i].name, b.entries[i].name) != 0 ||
        strcmp(a.entries[i].address, b.entries[i].address) != 0)
      return false;
  }
  return true;
}

bool sameElmView(const ElmView& a, const ElmView& b) {
  return a.dotPhase == b.dotPhase && sameElmViewExceptDots(a, b);
}

// Собрать view. Статусный текст склеивается здесь, а не в рисовании: address
// подключения (connectTarget) — часть состояния экрана, и differ обязан видеть
// его изменение.
ElmView elm_view(uint32_t now) {
  ElmView v;
  const ElmStatus st = elm_status();
  v.status = (uint8_t)st;
  v.linked = elm_get_connected(v.info);
  v.phoneHolds = elm_is_paused();
  const String text = v.linked ? String("CONNECTED")
                               : (v.phoneHolds ? String("PHONE HOLDS RADIO")
                                               : elm_status_text(st));
  snprintf(v.statusText, sizeof(v.statusText), "%s", text.c_str());
  v.busy = !v.linked && !v.phoneHolds && elm_busy(st);
  v.dotPhase = v.busy ? busyDotPhase(now) : -1;
  if (v.linked)
    v.upSec = (now - v.info.sinceMs) / 1000;
  else
    v.count = (uint8_t)elm_get_found(v.entries, ELM_LIST_COUNT);
  return v;
}

// Полноэкранный экран подключения. Весь контент держится внутри вписанной
// окружности. До подключения — статус и список найденных BLE-устройств с цветом
// по уровню RSSI. После подключения — данные активного ELM; новый поиск только
// по тапу Scan.
void draw_elm_screen(const ElmView* prev, const ElmView& v) {
  auto& d = g();

  // Изменилась только фаза точек — перерисовываем полосу, текст не трогаем.
  if (prev && prev->dotPhase >= 0 && v.dotPhase >= 0 &&
      prev->dotPhase != v.dotPhase && sameElmViewExceptDots(*prev, v)) {
    drawBusyDotsOnly(v.dotPhase);
    flushDirty();
    return;
  }

  // Круглый экран: у верхнего и нижнего краёв доступная ширина меньше.
  // Держим всё внутри вписанной окружности (радиус ~175 от центра 180,180).
  screenHeader(d, "ELM", 34, 2);

  const ElmStatus st = (ElmStatus)v.status;
  const ElmConnectedInfo& info = v.info;
  const bool linked = v.linked;
  const bool phoneHolds = v.phoneHolds;
  const uint16_t statusColor = elm_link_color(linked, st);
  if (v.busy) {
    drawBusyLine(d, v.statusText, 62, statusColor, v.dotPhase);
  } else {
    hideBusyLine();
    d.setTextDatum(lgfx::middle_center);
    d.setTextColor(phoneHolds ? TFT_ORANGE : statusColor, TFT_BLACK);
    d.drawString(v.statusText, SCREEN_CENTER_X, 62, 2);
  }

  drawRule(d, 84);

  if (linked) {
    draw_connected_info(d, info, v.upSec);
  }
  else if (phoneHolds)
  {
    d.setTextColor(UI_SUBTLE, TFT_BLACK);
    d.drawString("ANCS owns the radio", SCREEN_CENTER_X, 150, 2);
    d.drawString("OBD polling is stopped while", SCREEN_CENTER_X, 182, 1);
    d.drawString("the phone holds the radio", SCREEN_CENTER_X, 200, 1);
    d.setTextColor(UI_LABEL, TFT_BLACK);
    d.drawString("Tap To ELM to switch back", SCREEN_CENTER_X, 232, 1);
  }
  else
  {
    const size_t n = v.count;
    if (n == 0) {
      d.setTextColor(UI_LABEL, TFT_BLACK);
      d.drawString("No BLE devices yet", SCREEN_CENTER_X, 164, 2);
      d.drawString("Keep ELM nearby", SCREEN_CENTER_X, 192, 2);
    } else {
      for (size_t i = 0; i < n; i++) {
        const ElmScanEntry& e = v.entries[i];
        const int y0 = ELM_LIST_Y + (int)i * ELM_LIST_PITCH;
        uint16_t bg = e.compatible ? UI_OK_BG : UI_FRAME;
        d.fillRoundRect(ELM_LIST_X, y0, ELM_LIST_W, ELM_LIST_ROW_H, 5, bg);

        // Имя на всю ширину строки; обрезка по измеренной ширине Font2, потому
        // что шрифт пропорциональный и число символов ничего не говорит о том,
        // влезет строка или нет. Место под RSSI с единицами оставляем заранее.
        char name[40];
        fit_text(d, e.name, name, sizeof(name), ELM_LIST_W - 100, &fonts::Font2);
        d.setTextDatum(middle_left);
        d.setTextColor(TFT_WHITE, bg);
        d.drawString(name, ELM_LIST_X + 10, y0 + 9, 2);

        // Короткий MAC (последние 8 символов) меньшим шрифтом на второй строке.
        const char* shortAddr = e.address;
        size_t len = strlen(shortAddr);
        if (len > 8) shortAddr += len - 8;
        d.setTextColor(UI_LABEL, bg);
        d.drawString(shortAddr, ELM_LIST_X + 10, y0 + 21, 1);

        char rssi[12];
        snprintf(rssi, sizeof(rssi), "%d dBm", e.rssi);
        d.setTextDatum(middle_right);
        d.setTextColor(e.rssi > -70 ? TFT_GREEN : TFT_ORANGE, bg);
        d.drawString(rssi, ELM_LIST_X + ELM_LIST_W - 10, y0 + 14, 2);
      }
    }
  }

  // Кнопка внизу, под списком: сверху она отнимала место у строк, а сам список
  // и есть главное на этом экране.
  d.setTextDatum(middle_center);
  d.drawRoundRect(ELM_SCAN_BTN.x, ELM_SCAN_BTN.y, ELM_SCAN_BTN.w, ELM_SCAN_BTN.h, 6, UI_DIM);
  d.setTextColor(UI_SUBTLE, TFT_BLACK);
  d.drawString(phoneHolds ? "To ELM" : "Scan", SCREEN_CENTER_X,
               ELM_SCAN_BTN.y + ELM_SCAN_BTN.h / 2, 2);

  flush();
}

// Встроенные шрифты LovyanGFX покрывают только латиницу, а iPhone присылает
// кириллицу. Текст переводится в транслитерацию: кириллица -> латиница,
// типографские символы -> ASCII, всё прочее (эмодзи и пр.) пропускается.
void latinSafe(char *dst, size_t cap, const char *src)
{
  // Русский алфавит: заглавные 0x0410..0x042F, строчные на 0x20 больше.
  // Базовый блок покрывает и болгарский/сербский; отдельные буквы — ниже.
  static const char *const kLower[32] = {
      "a", "b", "v", "g", "d", "e", "zh", "z", "i", "y", "k", "l",
      "m", "n", "o", "p", "r", "s", "t", "u", "f", "kh", "ts", "ch",
      "sh", "shch", "", "y", "", "e", "yu", "ya"};
  static const char *const kUpper[32] = {
      "A", "B", "V", "G", "D", "E", "Zh", "Z", "I", "Y", "K", "L",
      "M", "N", "O", "P", "R", "S", "T", "U", "F", "Kh", "Ts", "Ch",
      "Sh", "Shch", "", "Y", "", "E", "Yu", "Ya"};
  size_t j = 0;
  if (src)
  {
    for (size_t i = 0; src[i];)
    {
      const unsigned char c = (unsigned char)src[i];
      uint32_t cp = 0;
      size_t len = 1;
      if (c < 0x80)
      {
        cp = c;
      }
      else if ((c & 0xE0) == 0xC0 && (src[i + 1] & 0xC0) == 0x80)
      {
        cp = ((uint32_t)(c & 0x1F) << 6) | (src[i + 1] & 0x3F);
        len = 2;
      }
      else if ((c & 0xF0) == 0xE0 && (src[i + 1] & 0xC0) == 0x80 &&
               (src[i + 2] & 0xC0) == 0x80)
      {
        cp = ((uint32_t)(c & 0x0F) << 12) | ((uint32_t)(src[i + 1] & 0x3F) << 6) |
             (src[i + 2] & 0x3F);
        len = 3;
      }
      else if ((c & 0xF8) == 0xF0 && (src[i + 1] & 0xC0) == 0x80 &&
               (src[i + 2] & 0xC0) == 0x80 && (src[i + 3] & 0xC0) == 0x80)
      {
        cp = ((uint32_t)(c & 0x07) << 18) | ((uint32_t)(src[i + 1] & 0x3F) << 12) |
             ((uint32_t)(src[i + 2] & 0x3F) << 6) | (src[i + 3] & 0x3F);
        len = 4;
      }
      else
      {
        i++; // битый байт вне UTF-8 — пропускаем
        continue;
      }
      i += len;

      const char *rep = nullptr;
      char one[2] = {0, 0};
      if (cp < 0x80)
      {
        if (cp >= 0x20 && cp < 0x7F)
        {
          one[0] = (char)cp;
          rep = one;
        }
        else if (cp == '\t' || cp == '\n' || cp == '\r')
        {
          rep = " ";
        }
      }
      else if (cp >= 0x0430 && cp <= 0x044F)
      {
        rep = kLower[cp - 0x0430];
      }
      else if (cp >= 0x0410 && cp <= 0x042F)
      {
        rep = kUpper[cp - 0x0410];
      }
      else
      {
        switch (cp)
        {
        // Буквы вне базового блока: ё и украинско-белорусско-сербские.
        case 0x0401:
          rep = "Yo";
          break;
        case 0x0451:
          rep = "yo";
          break;
        case 0x0404:
          rep = "Ye";
          break;
        case 0x0454:
          rep = "ye";
          break;
        case 0x0406:
          rep = "I";
          break;
        case 0x0456:
          rep = "i";
          break;
        case 0x0407:
          rep = "Yi";
          break;
        case 0x0457:
          rep = "yi";
          break;
        case 0x040E:
          rep = "U";
          break;
        case 0x045E:
          rep = "u";
          break;
        case 0x0490:
          rep = "G";
          break;
        case 0x0491:
          rep = "g";
          break;
        case 0x0402:
          rep = "Dj";
          break;
        case 0x0452:
          rep = "dj";
          break;
        case 0x0408:
          rep = "J";
          break;
        case 0x0458:
          rep = "j";
          break;
        case 0x0409:
          rep = "Lj";
          break;
        case 0x0459:
          rep = "lj";
          break;
        case 0x040A:
          rep = "Nj";
          break;
        case 0x045A:
          rep = "nj";
          break;
        case 0x040B:
          rep = "C";
          break;
        case 0x045B:
          rep = "c";
          break;
        case 0x0455:
          rep = "dz";
          break;
        case 0x040F:
          rep = "Dz";
          break;
        case 0x045F:
          rep = "dz";
          break;
        // Типографика, обычная в сообщениях и названиях.
        case 0x00A0:
          rep = " ";
          break;
        case 0x00AB:
        case 0x00BB:
        case 0x201C:
        case 0x201D:
          rep = "\"";
          break;
        case 0x2018:
        case 0x2019:
          rep = "'";
          break;
        case 0x2013:
        case 0x2014:
          rep = "-";
          break;
        case 0x2026:
          rep = "...";
          break;
        case 0x2116:
          rep = "No";
          break;
        case 0x2192:
          rep = "->";
          break;
        // Латиница с диакритикой: базовые буквы без диакритики.
        case 0x00C0: case 0x00C1: case 0x00C2: case 0x00C3: case 0x00C5:
        case 0x0100: case 0x0102: case 0x0104:
          rep = "A";
          break;
        case 0x00E0: case 0x00E1: case 0x00E2: case 0x00E3: case 0x00E5:
        case 0x0101: case 0x0103: case 0x0105:
          rep = "a";
          break;
        case 0x00C6:
          rep = "AE";
          break;
        case 0x00E6:
          rep = "ae";
          break;
        case 0x00C7: case 0x0106: case 0x0108: case 0x010A: case 0x010C:
          rep = "C";
          break;
        case 0x00E7: case 0x0107: case 0x0109: case 0x010B: case 0x010D:
          rep = "c";
          break;
        case 0x00D0: case 0x010E: case 0x0110:
          rep = "D";
          break;
        case 0x00F0: case 0x010F: case 0x0111:
          rep = "d";
          break;
        case 0x00C8: case 0x00C9: case 0x00CA: case 0x00CB:
        case 0x0112: case 0x0114: case 0x0116: case 0x0118: case 0x011A:
          rep = "E";
          break;
        case 0x00E8: case 0x00E9: case 0x00EA: case 0x00EB:
        case 0x0113: case 0x0115: case 0x0117: case 0x0119: case 0x011B:
          rep = "e";
          break;
        case 0x011C: case 0x011E: case 0x0120: case 0x0122:
          rep = "G";
          break;
        case 0x011D: case 0x011F: case 0x0121: case 0x0123:
          rep = "g";
          break;
        case 0x0124: case 0x0126:
          rep = "H";
          break;
        case 0x0125: case 0x0127:
          rep = "h";
          break;
        case 0x00CC: case 0x00CD: case 0x00CE: case 0x00CF:
        case 0x0128: case 0x012A: case 0x012C: case 0x012E: case 0x0130:
          rep = "I";
          break;
        case 0x00EC: case 0x00ED: case 0x00EE: case 0x00EF:
        case 0x0129: case 0x012B: case 0x012D: case 0x012F: case 0x0131:
          rep = "i";
          break;
        case 0x0134:
          rep = "J";
          break;
        case 0x0135:
          rep = "j";
          break;
        case 0x0136:
          rep = "K";
          break;
        case 0x0137: case 0x0138:
          rep = "k";
          break;
        case 0x0139: case 0x013B: case 0x013D: case 0x013F: case 0x0141:
          rep = "L";
          break;
        case 0x013A: case 0x013C: case 0x013E: case 0x0140: case 0x0142:
          rep = "l";
          break;
        case 0x00D1: case 0x0143: case 0x0145: case 0x0147: case 0x014A:
          rep = "N";
          break;
        case 0x00F1: case 0x0144: case 0x0146: case 0x0148: case 0x0149:
        case 0x014B:
          rep = "n";
          break;
        case 0x00D2: case 0x00D3: case 0x00D4: case 0x00D5: case 0x00D6:
        case 0x00D8: case 0x014C: case 0x014E: case 0x0150: case 0x01A0:
        case 0x01A2:
          rep = "O";
          break;
        case 0x00F2: case 0x00F3: case 0x00F4: case 0x00F5: case 0x00F6:
        case 0x00F8: case 0x014D: case 0x014F: case 0x0151: case 0x01A1:
        case 0x01A3:
          rep = "o";
          break;
        case 0x0152:
          rep = "OE";
          break;
        case 0x0153:
          rep = "oe";
          break;
        case 0x0154: case 0x0156: case 0x0158:
          rep = "R";
          break;
        case 0x0155: case 0x0157: case 0x0159:
          rep = "r";
          break;
        case 0x015A: case 0x015C: case 0x015E: case 0x0160:
          rep = "S";
          break;
        case 0x015B: case 0x015D: case 0x015F: case 0x0161:
          rep = "s";
          break;
        case 0x0162: case 0x0164: case 0x0166:
          rep = "T";
          break;
        case 0x0163: case 0x0165: case 0x0167:
          rep = "t";
          break;
        case 0x00D9: case 0x00DA: case 0x00DB: case 0x00DC:
        case 0x0168: case 0x016A: case 0x016C: case 0x016E: case 0x0170:
        case 0x0172: case 0x01AF:
          rep = "U";
          break;
        case 0x00F9: case 0x00FA: case 0x00FB: case 0x00FC:
        case 0x0169: case 0x016B: case 0x016D: case 0x016F: case 0x0171:
        case 0x0173: case 0x01B0:
          rep = "u";
          break;
        case 0x0174:
          rep = "W";
          break;
        case 0x0175:
          rep = "w";
          break;
        case 0x00DD: case 0x0176: case 0x0178:
          rep = "Y";
          break;
        case 0x00FD: case 0x00FF: case 0x0177:
          rep = "y";
          break;
        case 0x0179: case 0x017B: case 0x017D:
          rep = "Z";
          break;
        case 0x017A: case 0x017C: case 0x017E:
          rep = "z";
          break;
        case 0x00DE:
          rep = "Th";
          break;
        case 0x00FE:
          rep = "th";
          break;
        case 0x00DF:
          rep = "ss";
          break;
        // Вьетнамский блок Latin Extended Additional (U+1EA0..U+1EF9):
        // таблица построена по базовой букве, тон отбрасывается.
        case 0x1EA0: case 0x1EA2: case 0x1EA4: case 0x1EA6: case 0x1EA8:
        case 0x1EAA: case 0x1EAC: case 0x1EAE: case 0x1EB0: case 0x1EB2:
        case 0x1EB4: case 0x1EB6:
          rep = "A";
          break;
        case 0x1EA1: case 0x1EA3: case 0x1EA5: case 0x1EA7: case 0x1EA9:
        case 0x1EAB: case 0x1EAD: case 0x1EAF: case 0x1EB1: case 0x1EB3:
        case 0x1EB5: case 0x1EB7:
          rep = "a";
          break;
        case 0x1EB8: case 0x1EBA: case 0x1EBC: case 0x1EBE: case 0x1EC0:
        case 0x1EC2: case 0x1EC4: case 0x1EC6:
          rep = "E";
          break;
        case 0x1EB9: case 0x1EBB: case 0x1EBD: case 0x1EBF: case 0x1EC1:
        case 0x1EC3: case 0x1EC5: case 0x1EC7:
          rep = "e";
          break;
        case 0x1EC8: case 0x1ECA:
          rep = "I";
          break;
        case 0x1EC9: case 0x1ECB:
          rep = "i";
          break;
        case 0x1ECC: case 0x1ECE: case 0x1ED0: case 0x1ED2: case 0x1ED4:
        case 0x1ED6: case 0x1ED8:
          rep = "O";
          break;
        case 0x1ECD: case 0x1ECF: case 0x1ED1: case 0x1ED3: case 0x1ED5:
        case 0x1ED7: case 0x1ED9:
          rep = "o";
          break;
        case 0x1EDA: case 0x1EDC: case 0x1EDE: case 0x1EE0: case 0x1EE2:
          rep = "O";
          break;
        case 0x1EDB: case 0x1EDD: case 0x1EDF: case 0x1EE1: case 0x1EE3:
          rep = "o";
          break;
        case 0x1EE4: case 0x1EE6: case 0x1EE8: case 0x1EEA: case 0x1EEC:
        case 0x1EEE: case 0x1EF0:
          rep = "U";
          break;
        case 0x1EE5: case 0x1EE7: case 0x1EE9: case 0x1EEB: case 0x1EED:
        case 0x1EEF: case 0x1EF1:
          rep = "u";
          break;
        case 0x1EF2: case 0x1EF4: case 0x1EF6: case 0x1EF8:
          rep = "Y";
          break;
        case 0x1EF3: case 0x1EF5: case 0x1EF7: case 0x1EF9:
          rep = "y";
          break;
        default:
          break; // эмодзи и прочее — пропускаем
        }
      }
      if (!rep)
        continue;
      for (const char *p = rep; *p; p++)
      {
        if (j + 1 >= cap)
          goto done;
        dst[j++] = *p;
      }
    }
  }
done:
  dst[j] = '\0';
}

// Цвет строки статуса ANCS: зелёный при линке, серый при выключенном режиме,
// оранжевый во всех промежуточных состояниях.
uint16_t ancs_link_color(bool linked, AncsStatus st) {
  if (linked) return TFT_GREEN;
  return st == AncsStatus::Off ? UI_LABEL : TFT_ORANGE;
}

// Идёт попытка поднять линк: рядом со статусом телефона крутятся точки.
bool ancs_busy(AncsStatus st) {
  return st == AncsStatus::Scanning || st == AncsStatus::Connecting ||
         st == AncsStatus::WaitRadio;
}

const char *ancs_status_text(AncsStatus s)
{
  switch (s)
  {
  case AncsStatus::WaitRadio:
    return "WAITING FOR RADIO";
  case AncsStatus::Advertising:
    return "ADVERTISING";
  case AncsStatus::Scanning:
    return "SEARCHING PHONE";
  case AncsStatus::Connecting:
    return "CONNECTING";
  case AncsStatus::Linked:
    return "ANCS LINKED";
  default:
    return "PHONE OFF";
  }
}

// Что видно на экране навигации. Единственный источник — пакет NV| от
// ScooterNav (docs/ancs.md): манёвр, расстояние до него, скорость, прогресс и
// остаток маршрута приходят готовыми, разбор делает src/nav.cpp. Всё, что
// рисуется, лежит здесь — differ сравнивает те же поля, которые попадут на
// панель.
//
// Остальные уведомления шторки экран не показывает вовсе: прибор в дороге
// отвечает на один вопрос — куда и сколько, а текст чужого сообщения только
// сбивает. Пока пакета нет (навигация не запущена), экран остаётся пустым с
// подсказкой, что делать.
struct NavView {
  uint8_t status = 0;   // AncsStatus числом
  bool linked = false;
  int8_t dotPhase = -1; // фаза точек внизу, -1 — без точек
  bool haveGuide = false;
  uint8_t maneuver = 0;  // NavManeuver числом
  uint32_t dist_m = 0;
  uint16_t speed = 0;
  uint8_t progress = 0;
  uint32_t remain_m = 0;
  bool stale = false;  // пакет давно не обновлялся: цифры гаснут до серого
};

bool sameNavViewExceptDots(const NavView& a, const NavView& b) {
  if (a.status != b.status || a.linked != b.linked || a.haveGuide != b.haveGuide ||
      a.stale != b.stale)
    return false;
  if (a.haveGuide &&
      (a.maneuver != b.maneuver || a.dist_m != b.dist_m || a.speed != b.speed ||
       a.progress != b.progress || a.remain_m != b.remain_m))
    return false;
  return true;
}

bool sameNavView(const NavView& a, const NavView& b) {
  return a.dotPhase == b.dotPhase && sameNavViewExceptDots(a, b);
}

// Сколько подсказка терпит молчание навигатора, прежде чем погаснуть.
//
// Порог заведомо большой, и не только потому, что пакеты идут не чаще 1 Гц.
// Навигатор не отправляет пакет, если он не изменился (docs/ancs.md, F-45),
// поэтому на светофоре или в пробке поток замолкает на минуты при живом
// маршруте: расстояние не меняется — пакета нет. Короткий порог гасил бы
// подсказку ровно тогда, когда она нужнее всего. Реальный признак конца
// навигации — `Removed` от навигатора, он гасит подсказку сразу (applyNote());
// серый цвет здесь страхует только от «приложение умерло молча».
constexpr uint32_t NAV_STALE_MS = 45000;

// Собрать view экрана навигации. Разбор NV|-пакета живёт в src/nav.cpp: экран
// только копирует готовые поля. Нет пакета — нет подсказки: показывать вместо
// неё текст последнего уведомления из шторки нельзя, иначе чужие сообщения
// проскакивают на экран вместо навигации.
NavView nav_view(uint32_t now) {
  NavView v;
  const AncsStatus st = ancs_status();
  v.status = (uint8_t)st;
  AncsPhoneInfo info;
  v.linked = ancs_get_connected(info);
  (void)info;  // имя телефона в статусе не нужно: там PHONE ON
  // Индикатор PHONE внизу мигает, пока линк не поднялся и ANCS не выключен:
  // точки рисуются во всех промежуточных состояниях, включая рекламу.
  v.dotPhase = (!v.linked && st != AncsStatus::Off) ? busyDotPhase(now) : -1;

  NavGuidance g = {};
  if (nav_get(g)) {
    v.haveGuide = true;
    v.maneuver = (uint8_t)g.maneuver;
    v.dist_m = g.dist_m;
    // Скорость приводится к тому, что рисуется: табло общее с Dash и знает
    // только 0…99. Без этого differ видел бы разницу между 104 и 105 км/ч, при
    // которых кадр одинаков (обе дают 99), и перерисовывал бы табло зря.
    v.speed = g.speed_kmh > SPEED_GAUGE_MAX ? SPEED_GAUGE_MAX : g.speed_kmh;
    v.progress = g.progress;
    v.remain_m = g.remain_m;
    v.stale = (uint32_t)(now - g.atMs) > NAV_STALE_MS;
  }
  return v;
}

// --- Экран навигации -------------------------------------------------------
// Компоновка (круг 360x360, рабочая окружность r≈175 от центра 180,180):
//
//            NAV                        <- заголовок
//   ┌────────────────────┬─────────────┐
//   │    ↱               │             │  <- стрелка манёвра слева,
//   │                    │    042      │     скорость справа
//   │   150 m            │   km/h      │  <- расстояние под стрелкой
//   ├────────────────────┴─────────────┤
//   │  ██████████░░░░░░░░░░░░░░  37%   │  <- прогресс маршрута
//   │      LEFT 2.4 km                 │  <- остаток до финиша
//   └──────────────────────────────────┘
//              PHONE ON
//
// Манёвр и расстояние — самая важная пара в дороге, поэтому они в левой
// половине и крупно; скорость из пакета навигатора справа, семисегментным
// рендером, как на Dash и Drag. Ниже — полоса прогресса и остаток: «сколько
// ещё ехать» одним взглядом. Статус телефона остаётся внизу, как был.

// Геометрия. Раскладка повторяет компоновку экрана:
//   заголовок NAV (y=34), манёвр словом (y=72), линия 90,
//   слева значок манёвра 96x96 (центр y=148) и расстояние (y=220), справа
//   табло скорости (центр y=152) и «km/h» (y=206),
//   полоса прогресса с процентами (y=246), остаток маршрута (y=274),
//   линия 294, статус телефона (y=312), подсказка свайпа (y=338).
// Левая и правая половины — по центру экрана: 90 и 270.
//
// Высоты подобраны по кругу: на y=250 свободная ширина — около 320 px, поэтому
// полоса 170 px с процентами (Font2 без масштаба, до 33 px у «100%») занимает
// 170+8+33 = 211 и уверенно помещается рядом с осью экрана.
constexpr int NAV_LEFT_CX = SCREEN_CENTER_X / 2;                    // 90
constexpr int NAV_RIGHT_CX = SCREEN_CENTER_X + SCREEN_CENTER_X / 2; // 270
constexpr int NAV_MANEUV_Y = 148;   // центр значка манёвра
constexpr int NAV_DIST_Y = 220;     // центр строки расстояния до манёвра
constexpr int NAV_DIST_SIZE = 2;    // Font2 в два раза: «12.4 km» ≈ 98 px в половину
constexpr int NAV_SPEED_Y = 152;    // центр табло скорости
constexpr int NAV_UNIT_Y = 206;     // подпись km/h под табло
constexpr int NAV_BAR_Y = 246;      // полоса прогресса
constexpr int NAV_BAR_H = 10;
constexpr int NAV_BAR_W = 170;
constexpr int NAV_PCT_GAP = 8;      // зазор между полосой и процентами
constexpr int NAV_REMAIN_Y = 274;   // остаток маршрута под полосой
constexpr int NAV_RULE_TOP = 90;    // разделитель под словом манёвра
constexpr int NAV_RULE_BOTTOM = 294; // разделитель над статусом телефона
constexpr int NAV_STATUS_Y = 312;
constexpr int NAV_HINT_Y = 338;

// Значок манёвра: синий скруглённый квадрат с белой стрелкой внутри. Стрелки в
// масках нарисованы на весь кадр 96x96 (максимум 86x85 пикселей чернил), поэтому
// под подложку их надо уменьшить, а не просто положить сверху: иначе белое
// закрасило бы весь значок и синего фона не осталось бы видно.
constexpr int NAV_BADGE_W = 96;                  // сторона подложки
constexpr int NAV_BADGE_R = 20;                  // радиус скругления
constexpr int NAV_BADGE_ARROW = 66;              // стрелка внутри значка
constexpr uint16_t NAV_BADGE_BG = 0x1C7F;        // синий фон значка
constexpr uint16_t NAV_BADGE_INK = 0xFFFF;       // белая стрелка на синем

// Табло скорости на Nav — то же, что на Dash, только меньше: разряды 40x68,
// сегмент 7 px. Форма одна (два разряда и "km/h"), поэтому отрисовка общая —
// draw_speed_gauge() из блока Dash. В правой половине табло должно читаться
// боковым зрением, но спорить размером со стрелкой манёвра ему незачем.
constexpr int NAV_DIGIT_W = 40;
constexpr int NAV_DIGIT_H = 68;
constexpr int NAV_SEG_T = 7;
constexpr int NAV_DIGIT_GAP = 10;
constexpr SpeedGauge NAV_SPEED_GAUGE = {
    NAV_RIGHT_CX,
    NAV_SPEED_Y - NAV_DIGIT_H / 2,
    NAV_DIGIT_W,
    NAV_DIGIT_H,
    NAV_SEG_T,
    NAV_DIGIT_GAP,
    NAV_UNIT_Y - (NAV_SPEED_Y - NAV_DIGIT_H / 2) - NAV_DIGIT_H,  // 20
    2};

const char* const* nav_arrow_rows(uint8_t maneuver)
{
  switch ((NavManeuver)maneuver)
  {
  case NavManeuver::Right:    return NAV_ARROW_RIGHT;
  case NavManeuver::Left:     return NAV_ARROW_LEFT;
  case NavManeuver::Straight: return NAV_ARROW_STRAIGHT;
  case NavManeuver::Uturn:    return NAV_ARROW_UTURN;
  case NavManeuver::Arrive:   return NAV_ARROW_ARRIVE;
  }
  return nullptr;
}

// Расстояние до манёвра: до 999 м в метрах, до 10 км — километры с одной
// десятой, дальше — целые километры. Один знак после запятой осмыслен только
// там, где он различим на приборе; «245.3 km» — это лишний разряд, который
// ещё и не влезает в половину экрана.
// Прибытие (A с расстоянием 0) — не «0 m», а «NOW»: пакет NV|A|0|… штатный и
// означает, что до финиша не осталось пути.
void format_nav_dist(uint32_t m, char* out, size_t len)
{
  if (m < 1000)
    snprintf(out, len, "%u m", (unsigned)m);
  else if (m < 10000)
    snprintf(out, len, "%.1f km", (double)m / 1000.0);
  else
    snprintf(out, len, "%u km", (unsigned)((m + 500) / 1000));
}

// Остаток маршрута — та же единица, что у расстояния до манёвра, но с подписью
// слева, чтобы строка читалась как «осталось всего»: "LEFT 2.4 km".
void format_nav_remain(uint32_t m, char* out, size_t len)
{
  char dist[16];
  format_nav_dist(m, dist, sizeof(dist));
  snprintf(out, len, "LEFT %s", dist);
}

// Подсказка манёвра словом: пакет передаёт только код, а на экране нужно
// направление для того, кто смотрит на прибор, а не на телефон. Стрелка
// повторяет то же самое крупно, поэтому слово мелкое и служебное.
const char* nav_maneuver_text(uint8_t maneuver)
{
  switch ((NavManeuver)maneuver)
  {
  case NavManeuver::Right:    return "TURN RIGHT";
  case NavManeuver::Left:     return "TURN LEFT";
  case NavManeuver::Straight: return "STRAIGHT";
  case NavManeuver::Uturn:    return "U-TURN";
  case NavManeuver::Arrive:   return "ARRIVE";
  }
  return "";
}

// Значок манёвра: синий скруглённый квадрат с белой стрелкой. Подложка — не
// украшение: белая стрелка на чёрном экране сливалась с белыми цифрами скорости,
// а цветной значок сразу отделяет «куда ехать» от «с какой скоростью». Радиус
// скругления повторяет пропорцию плиток интерфейса (22 из 104), поэтому значок
// читается как элемент того же набора, а не как случайный прямоугольник.
void draw_nav_badge(lgfx::LGFX_Device& d, int cx, int cy, const char* const* rows,
                    bool dim)
{
  const int x = cx - NAV_BADGE_W / 2;
  const int y = cy - NAV_BADGE_W / 2;
  // Устаревшая подсказка гаснет целиком: синяя плитка, оставшаяся яркой, врала
  // бы о живых данных сильнее, чем посеревшая стрелка.
  const uint16_t bg = dim ? UI_FRAME : NAV_BADGE_BG;
  const uint16_t ink = dim ? UI_DIM : NAV_BADGE_INK;
  d.fillRoundRect(x, y, NAV_BADGE_W, NAV_BADGE_W, NAV_BADGE_R, bg);
  if (rows)
    draw_icon_mask_scaled(d, cx, cy, NAV_ARROW_W, NAV_ARROW_H, NAV_BADGE_ARROW,
                          rows, ink);
}

// Полоса прогресса маршрута: пройденная часть горит цветом активных цифр,
// оставшаяся — тёмная рамка. Рамка рисуется всегда, чтобы полоса не «прыгала»
// при 0 % и 100 %.
//
// Полоса стоит ровно по центру экрана: это главный индикатор «сколько пройдено»,
// и его середина должна совпадать с осью прибора, а не с серединой пары
// «полоса + проценты». Проценты рисуются следом справа и на центр не влияют:
// иначе при смене разрядности (37% -> 100%) полоса уезжала бы с оси.
void draw_nav_progress(lgfx::LGFX_Device& d, uint8_t progress, bool dim,
                       const char* pct)
{
  const int barX = SCREEN_CENTER_X - NAV_BAR_W / 2;
  d.drawRoundRect(barX, NAV_BAR_Y, NAV_BAR_W, NAV_BAR_H, NAV_BAR_H / 2, UI_DIM);
  const int innerX = barX + 2;
  const int innerW = NAV_BAR_W - 4;
  const int fillW = innerW * (int)progress / 100;
  if (fillW > 0)
    d.fillRoundRect(innerX, NAV_BAR_Y + 2, fillW, NAV_BAR_H - 4, (NAV_BAR_H - 4) / 2,
                    dim ? UI_DIM : TFT_WHITE);
  // Проценты — Font2 без масштаба: их ширина уже посчитана textWidth(), а
  // третий аргумент drawString() — индекс шрифта, а не масштаб (см. расстояние).
  const int pctW = d.textWidth(pct, &fonts::Font2);
  d.setTextColor(dim ? UI_DIM : UI_SUBTLE, TFT_BLACK);
  d.drawString(pct, barX + NAV_BAR_W + NAV_PCT_GAP + pctW / 2,
               NAV_BAR_Y + NAV_BAR_H / 2, &fonts::Font2);
}

// Экран навигации пассивен: ни подключение, ни отключение телефона отсюда не
// делаются — только показ подсказки навигатора и статус радио внизу. Управление
// радио — в окне Phone Monitor.
void draw_nav_screen(const NavView* prev, const NavView& v)
{
  auto &d = g();

  // Изменилась только фаза точек внизу — перерисовываем полосу, а не кадр.
  if (prev && prev->dotPhase >= 0 && v.dotPhase >= 0 &&
      prev->dotPhase != v.dotPhase && sameNavViewExceptDots(*prev, v)) {
    drawBusyDotsOnly(v.dotPhase);
    flushDirty();
    return;
  }

  const AncsStatus st = (AncsStatus)v.status;
  const bool linked = v.linked;
  char buf[48];

  // Заголовок как на About и на Drag/Trip: шрифт Font2 size 2, а не крупные
  // цифры. Слово MOD ставит Nav в один ряд с замерами — экран показывает режим,
  // а не отдельную величину, и крупный заголовок тут только спорил со стрелкой.
  screenHeader(d, "NAV MOD", 34, 2);

  // Вторая строка — направление манёвра словом. Она же служит подписью к
  // стрелке: крупная иконка и мелкое слово повторяют друг друга намеренно —
  // стрелка читается сразу, слово уточняет разворот и прибытие.
  d.setTextColor(UI_SUBTLE, TFT_BLACK);
  d.drawString(v.haveGuide ? nav_maneuver_text(v.maneuver) : "", SCREEN_CENTER_X, 72, 2);
  drawRule(d, NAV_RULE_TOP);

  if (v.haveGuide)
  {
    // Цвет подсказки: белый, пока пакеты идут, серый — если навигатор замолчал
    // дольше NAV_STALE_MS. Устаревшее значение не должно выглядеть живым.
    const uint16_t main = v.stale ? UI_DIM : TFT_WHITE;
    const uint16_t muted = v.stale ? UI_DIM : UI_SUBTLE;

    // Левая половина — значок манёвра и расстояние до него.
    draw_nav_badge(d, NAV_LEFT_CX, NAV_MANEUV_Y, nav_arrow_rows(v.maneuver),
                   v.stale);

    char dist[16];
    if (v.maneuver == (uint8_t)NavManeuver::Arrive && v.dist_m == 0)
      snprintf(dist, sizeof(dist), "NOW");
    else
      format_nav_dist(v.dist_m, dist, sizeof(dist));
    // Расстояние — первое, что нужно водителю, поэтому оно крупное. Это Font2 в
    // два раза, а не Font4: в Font4 нет '.', 'k', 'm' и '/', поэтому «12.4 km»
    // нарисовалось бы с пропусками. Третий аргумент drawString() — индекс шрифта
    // (fontdata[]), а не масштаб, поэтому размер задаётся setTextSize().
    // «245.3 km» в size 2 — это 114 px из ~150 доступных в половине.
    d.setTextSize(NAV_DIST_SIZE);
    d.setTextColor(main, TFT_BLACK);
    d.drawString(dist, NAV_LEFT_CX, NAV_DIST_Y, &fonts::Font2);
    d.setTextSize(1);

    // Правая половина — скорость из пакета навигатора. Табло то же, что на
    // главном экране (draw_speed_gauge): диапазон 0…99, оба разряда видны
    // всегда, у 0…9 десятки погашены. Устаревшая подсказка гасит и цифры, и
    // подпись.
    draw_speed_gauge(NAV_SPEED_GAUGE, v.speed, main, UI_FRAME);
    draw_speed_label(NAV_SPEED_GAUGE, muted);

    // Прогресс маршрута и остаток до финиша.
    snprintf(buf, sizeof(buf), "%u%%", (unsigned)v.progress);
    draw_nav_progress(d, v.progress, v.stale, buf);

    char remain[32];
    format_nav_remain(v.remain_m, remain, sizeof(remain));
    d.setTextColor(main, TFT_BLACK);
    d.drawString(remain, SCREEN_CENTER_X, NAV_REMAIN_Y, 2);
  }
  else
  {
    // Пакета NV| нет: навигация в ScooterNav не запущена либо пакет ещё не
    // дошёл. Уведомления шторки здесь не показываются — см. комментарий к
    // NavView. Подсказка зависит от линка: без телефона идти в PHONE, с
    // телефоном — запускать маршрут.
    d.setTextColor(UI_DIM, TFT_BLACK);
    const char* line1 = linked ? "no navigation yet" : "phone not connected";
    const char* line2 = linked ? "start a route in ScooterNav" : "open PHONE to connect";
    d.drawString(line1, SCREEN_CENTER_X, 168, 2);
    d.drawString(line2, SCREEN_CENTER_X, 196, 1);
  }

  drawRule(d, NAV_RULE_BOTTOM, 60, 240);

  // Статус телефона внизу: два состояния — отключён и подключён. Промежуточные
  // (реклама, подключение) показываются точками, пока линк не поднялся.
  const uint16_t statusColor = ancs_link_color(linked, st);
  d.setTextColor(statusColor, TFT_BLACK);
  if (linked)
  {
    hideBusyLine();
    d.drawString("PHONE ON", SCREEN_CENTER_X, NAV_STATUS_Y, 2);
  }
  else if (st == AncsStatus::Off)
  {
    hideBusyLine();
    d.drawString("PHONE OFF", SCREEN_CENTER_X, NAV_STATUS_Y, 2);
  }
  else
  {
    drawBusyLine(d, "PHONE", NAV_STATUS_Y, TFT_ORANGE,
                 v.dotPhase < 0 ? 0 : v.dotPhase);
  }

  drawSwipeHint(d, "SWIPE UP - PHONE", NAV_HINT_Y);

  flush();
}

// Что видно в окне подключения к телефону: режим ANCS, состояние линка и данные
// телефона. Точки мигают только пока идёт попытка — их фаза тоже часть view.
struct PhoneView {
  bool on = false;        // режим ANCS включён
  uint8_t status = 0;     // AncsStatus числом
  bool linked = false;
  bool busy = false;
  int8_t dotPhase = -1;
  uint32_t upSec = 0;     // время линка
  size_t notes = 0;
  AncsPhoneInfo info{};
  char name[48] = {};     // транслитерация имени: iPhone присылает кириллицу
};

bool samePhoneViewExceptDots(const PhoneView& a, const PhoneView& b) {
  return a.on == b.on && a.status == b.status && a.linked == b.linked &&
         a.busy == b.busy && a.upSec == b.upSec && a.notes == b.notes &&
         strcmp(a.name, b.name) == 0 &&
         strcmp(a.info.address, b.info.address) == 0 &&
         a.info.mtu == b.info.mtu && a.info.addrType == b.info.addrType &&
         a.info.typeKnown == b.info.typeKnown;
}

bool samePhoneView(const PhoneView& a, const PhoneView& b) {
  return a.dotPhase == b.dotPhase && samePhoneViewExceptDots(a, b);
}

PhoneView phone_view(uint32_t now) {
  PhoneView v;
  const AncsStatus st = ancs_status();
  v.on = ancs_is_enabled();
  v.status = (uint8_t)st;
  v.linked = ancs_get_connected(v.info);
  v.busy = v.on && !v.linked && ancs_busy(st);
  v.dotPhase = v.busy ? busyDotPhase(now) : -1;
  if (v.linked) {
    v.upSec = (now - v.info.sinceMs) / 1000;
    v.notes = ancs_note_count();
    latinSafe(v.name, sizeof(v.name), v.info.name);
  }
  return v;
}

// Окно подключения к телефону — модальный экран: кнопка Connect/Disconnect и
// состояние линка. Только здесь ANCS просит радио у ELM.
void draw_phone_screen(const PhoneView* prev, const PhoneView& v)
{
  auto &d = g();

  // Изменились только мигающие точки — перерисовываем их полосу, а не весь
  // экран: полный кадр здесь стоит ~50 мс, а фаза меняется каждые 260 мс.
  if (prev && prev->dotPhase >= 0 && v.dotPhase >= 0 &&
      prev->dotPhase != v.dotPhase && samePhoneViewExceptDots(*prev, v)) {
    drawBusyDotsOnly(v.dotPhase);
    flushDirty();
    return;
  }

  const AncsStatus st = (AncsStatus)v.status;
  const bool on = v.on;
  const AncsPhoneInfo& info = v.info;
  const bool linked = v.linked;

  screenHeader(d, "PHONE", 38, 4);

  const uint16_t statusColor = ancs_link_color(linked, st);
  if (v.busy)
  {
    // Единственный признак «процесс жив» на этом экране: текст меняется редко,
    // а точки идут по общему индикатору.
    drawBusyLine(d, ancs_status_text(st), 74, statusColor, v.dotPhase);
  }
  else
  {
    hideBusyLine();
    d.setTextColor(statusColor, TFT_BLACK);
    d.drawString(on ? ancs_status_text(st) : "ANCS DISABLED", SCREEN_CENTER_X, 74, 2);
  }

  char buf[48];
  if (!on)
  {
    // Выключено: одна кнопка Connect — включает режим, включает рекламу и
    // подключается к сохранённому телефону (если он есть в NVS).
    d.drawRoundRect(PHONE_BTN.x, PHONE_BTN.y, PHONE_BTN.w, PHONE_BTN.h, 6, UI_DIM);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString("Connect", SCREEN_CENTER_X, PHONE_BTN.y + PHONE_BTN.h / 2, 2);
    d.setTextColor(UI_LABEL, TFT_BLACK);
    d.drawString("ELM327 will be disconnected", SCREEN_CENTER_X, 146, 1);
    d.drawString("Pair the phone in iOS Bluetooth", SCREEN_CENTER_X, 164, 1);
    d.drawString("settings first", SCREEN_CENTER_X, 180, 1);
  }
  else
  {
    // Включено: одна кнопка Disconnect — возвращает радио адаптеру.
    d.drawRoundRect(PHONE_BTN.x, PHONE_BTN.y, PHONE_BTN.w, PHONE_BTN.h, 6, UI_DIM);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString("Disconnect", SCREEN_CENTER_X, PHONE_BTN.y + PHONE_BTN.h / 2, 2);
  }
  drawRule(d, 128);

  if (linked)
  {
    drawField(d, "NAME", v.name, 148, 166, TFT_WHITE);
    drawField(d, "ADDRESS", info.address, 190, 208, TFT_WHITE);

    char up[16];
    formatUptimeSec(v.upSec, up, sizeof(up));
    d.setTextColor(UI_SUBTLE, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%s  MTU %u  %s",
             addrTypeText(info.typeKnown, info.addrType), (unsigned)info.mtu, up);
    d.drawString(buf, SCREEN_CENTER_X, 232, 1);

    // Кольцо ANCS хранит не всю шторку, а только записи, прошедшие фильтр
    // приемника (в этом приборе — подсказки навигатора), поэтому подпись
    // называет их именно так: «notifications» обещало бы счётчик всей шторки,
    // а чужие уведомления в кольцо не попадают и здесь не считаются.
    d.setTextColor(UI_LABEL, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%u nav note%s in ring", (unsigned)v.notes,
             v.notes == 1 ? "" : "s");
    d.drawString(buf, SCREEN_CENTER_X, 254, 1);
  }
  else if (on)
  {
    // Без подключения: прибор рекламируется, iPhone подключается сам из
    // «Настройки → Bluetooth». Список найденных телефонов не показываем —
    // поиск по рекламе оставлен как диагностика по USB ('nav scan').
    d.setTextColor(UI_LABEL, TFT_BLACK);
    d.drawString("Advertising - pair from phone", SCREEN_CENTER_X, 176, 2);
    d.drawString("iPhone: Settings - Bluetooth -", SCREEN_CENTER_X, 198, 1);
    d.drawString("tap SmartDash and allow notifications", SCREEN_CENTER_X, 214, 1);
  }
  else
  {
    d.setTextColor(UI_DIM, TFT_BLACK);
    d.drawString("Tap Connect to start ANCS", SCREEN_CENTER_X, 180, 1);
  }

  drawRule(d, 288);
  drawSwipeHint(d, on ? "Tap Disconnect to free radio" : "ELM327 keeps the radio now", 308);
  drawSwipeHint(d, "SWIPE DOWN - BACK", 322);

  flush();
}

// "3.10" = 3 с 10 сотых. Для замеров длиннее 100 с — минуты через ':'.
// padSec — дополнить секунды до двух разрядов ("05.35") для поля фиксированной
// ширины: в таблице отметок ведущий ноль не нужен.
void format_cs(uint32_t cs, char* buf, size_t len, bool padSec = false) {
  if (cs >= 10000) {
    snprintf(buf, len, "%u:%02u.%02u", (unsigned)(cs / 6000),
             (unsigned)((cs % 6000) / 100), (unsigned)(cs % 100));
  } else if (padSec) {
    snprintf(buf, len, "%02u.%02u", (unsigned)(cs / 100), (unsigned)(cs % 100));
  } else {
    snprintf(buf, len, "%u.%02u", (unsigned)(cs / 100), (unsigned)(cs % 100));
  }
}

// Сохраняем последний и лучший замер. В общий журнал пишем только итог; все
// сэмплы уже лежат в отдельном CSV заезда.
void saveDragResult() {
  DragResult r = drag_result();
  String line = drag_serialize(r);
  storage_save_drag_last(line);

  // Лучший результат хранится отдельно по целям: время 0-60 не должно
  // считаться рекордом 0-100. Прерванный замер в рекорды не идёт.
  if (r.abort == DragAbort::None) {
    String best = storage_get_drag_best(r.target);
    if (best.length() == 0 || drag_serialized_total(line) < drag_serialized_total(best)) {
      storage_save_drag_best(r.target, line);
    }
  }
  storage_log("DRAG %s", line.c_str());
}

// Экран замера: состояние, живой таймер и таблица отметок 10..100 км/ч.
// Полная перерисовка идёт не чаще 100 мс (`DragScreen::frame`): таблица и
// сегментная строка стоят дороже, чем differ по отдельным полям, поэтому
// разбивать кадр на прямоугольники здесь не нужно.
// Что видно на экране замера: состояние автомата, текущая (или максимальная)
// скорость, время, отметки и признак «данных ещё не было». Единственный вход в
// рисование: differ сравнивает те же поля, которые попадут на панель.
struct DragView {
  uint8_t state = 0;    // DragState числом
  uint8_t abort = 0;    // DragAbort: по нему текст и цвет прерванного заезда
  uint32_t cs = 0;      // время на табло: текущее или пиковое после финиша
  int speed = 0;        // км/ч на табло
  bool haveData = false;  // false — строка скорости вся серая
  bool has[DRAG_MAX_SPLITS] = {};
  uint16_t split_cs[DRAG_MAX_SPLITS] = {};
  uint16_t delta_cs[DRAG_MAX_SPLITS] = {};
};

bool sameDragView(const DragView& a, const DragView& b) {
  if (a.state != b.state || a.abort != b.abort || a.cs != b.cs ||
      a.speed != b.speed || a.haveData != b.haveData)
    return false;
  for (int i = 0; i < DRAG_MAX_SPLITS; i++)
    if (a.has[i] != b.has[i] || a.split_cs[i] != b.split_cs[i] ||
        a.delta_cs[i] != b.delta_cs[i])
      return false;
  return true;
}

void draw_drag_screen(const DragView& v) {
  auto& d = g();
  const DragState st = (DragState)v.state;

  // Заголовок экрана фиксированный: цель заранее не выбирается, а достигнутая
  // скорость выводится вместе со временем в основной строке ниже.
  screenHeader(d, "DRAG MOD", 24, 2);

  const char* stateText = "IDLE";
  uint16_t stateColor = UI_LABEL;
  switch (st) {
    case DragState::Waiting:  stateText = "WAIT IDLE RPM"; stateColor = TFT_ORANGE; break;
    case DragState::Armed:    stateText = "ARMED - GO!";   stateColor = TFT_GREEN;  break;
    case DragState::Running:  stateText = "RUNNING";       stateColor = TFT_GREEN;  break;
    case DragState::Finished: stateText = "DONE";          stateColor = TFT_CYAN;   break;
    case DragState::Aborted:
      stateText = drag_abort_text((DragAbort)v.abort);
      stateColor = TFT_RED;
      break;
    default: break;
  }
  d.setTextColor(stateColor, TFT_BLACK);
  d.drawString(stateText, SCREEN_CENTER_X, 48, 2);

  // В одной строке и текущая (или максимальная) скорость, и время: "055 - 05.35".
  // Слева всегда три разряда, справа четыре (для замеров >99 с — минуты через ':').
  char tbuf[16];
  format_cs(v.cs, tbuf, sizeof(tbuf), true);
  char lineBuf[32];
  snprintf(lineBuf, sizeof(lineBuf), "%03d - %s", v.speed, tbuf);
  const uint16_t off = UI_DIM;
  const uint16_t on = st == DragState::Aborted ? TFT_RED : TFT_WHITE;
  const bool idle = st == DragState::Waiting || st == DragState::Armed;
  draw_seg_line(d, lineBuf, SCREEN_CENTER_X, 90, on, off, !v.haveData, idle);

  // Три равные колонки по 72 px, текст выровнен по центру каждой.
  // Таблица 216 px с полями по 72 px слева и справа — симметрия по центру экрана.
  constexpr int TABLE_LEFT = 72;
  constexpr int TABLE_WIDTH = 216;
  constexpr int COL_W = 72;
  constexpr int COL_SPEED_X = TABLE_LEFT + COL_W / 2;
  constexpr int COL_TIME_X = TABLE_LEFT + COL_W * 3 / 2;
  constexpr int COL_SPLIT_X = TABLE_LEFT + COL_W * 5 / 2;
  constexpr int TABLE_HEADER_Y = 130;
  constexpr int TABLE_FIRST_ROW_Y = 150;

  d.setTextDatum(middle_center);
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString("KM/H", COL_SPEED_X, TABLE_HEADER_Y, 1);
  d.drawString("TIME", COL_TIME_X, TABLE_HEADER_Y, 1);
  d.drawString("SPLIT", COL_SPLIT_X, TABLE_HEADER_Y, 1);
  d.drawFastHLine(TABLE_LEFT, TABLE_HEADER_Y + 10, TABLE_WIDTH, UI_RULE);

  for (int i = 0; i < DRAG_MAX_SPLITS; i++) {
    int k = (i + 1) * DRAG_SPLIT_STEP;
    int y = TABLE_FIRST_ROW_Y + i * 17;

    // Следующая недостигнутая отметка подсвечивается, чтобы было видно цель.
    bool next = st == DragState::Running && !v.has[i] && (i == 0 || v.has[i - 1]);
    uint16_t color = v.has[i] ? (next ? TFT_GREEN : TFT_WHITE) : (next ? TFT_ORANGE : UI_DIM);

    char buf[12];
    snprintf(buf, sizeof(buf), "%d", k);
    d.setTextColor(color, TFT_BLACK);
    d.drawString(buf, COL_SPEED_X, y, 2);

    if (v.has[i]) {
      format_cs(v.split_cs[i], buf, sizeof(buf));
      d.drawString(buf, COL_TIME_X, y, 2);
      format_cs(v.delta_cs[i], buf, sizeof(buf));
      d.drawString(buf, COL_SPLIT_X, y, 2);
    } else {
      d.drawString("--.--", COL_TIME_X, y, 2);
      d.drawString("--.--", COL_SPLIT_X, y, 2);
    }
  }

  d.setTextDatum(middle_center);
  drawSwipeHint(d, "DOUBLE TAP - RESET", 328);
  drawSwipeHint(d, "SWIPE L/R - DASH", 348);
  flush();
}

// Собрать view экрана замера. Источник — автомат и последний снимок: рисование
// ничего не решает, поэтому «что видно» и «что сравниваем» — один объект.
DragView drag_view() {
  DragView v;
  const DragState st = drag_state();
  const DragResult r = drag_result();
  v.state = (uint8_t)st;
  v.abort = (uint8_t)r.abort;

  if (st == DragState::Running) v.cs = drag_elapsed_cs();
  // После финиша оставляем максимум скорости и момент его достижения.
  else if (st == DragState::Finished || st == DragState::Aborted) v.cs = r.peak_cs;

  // До первого сэмпла на Drag не показываем последнее значение с Dash как живое.
  v.speed = dragSampleSeen ? cur.speed_kmh : 0;
  if (st == DragState::Finished || st == DragState::Aborted) v.speed = r.peak_speed;

  // Готовый заезд сохраняется на экране даже после sim off/потери ELM.
  const bool haveResult =
      (st == DragState::Finished || st == DragState::Aborted) && r.peak_speed > 0;
  v.haveData = dragSampleSeen || haveResult;

  for (int i = 0; i < DRAG_MAX_SPLITS; i++) {
    v.has[i] = r.has[i];
    v.split_cs[i] = r.split_cs[i];
    v.delta_cs[i] = r.delta_cs[i];
  }
  return v;
}

// --- Экран поездки (Trip) --------------------------------------------------
// Компоновка под круглый экран 360x360:
//
//             TRIP MOD
//            018.1 km          <- пробег, золотом, seven-segment
//   ─────────────────────     <- разделитель
//    104      58      6.2
//   MAX km/h  AVG km/h  AVG L/100km
//    0:21          5241
//  ENGINE TIME    MAX RPM
//    108°        14.1
//  MAX COOLANT  MIN VOLTS
//       HOLD TO RESET
//     SWIPE L/R - DASH
//
// Первая строка — три колонки: скорость и расход нужны чаще всего; время
// двигателя и обороты — вторая строка, температура и напряжение — третья.
// Заголовок постоянный, «нет данных» видно по прочеркам вместо чисел. Уровня
// топлива и заряда в OBD у Dunk нет, поэтому вместо выдуманного остатка бака
// внизу подсказка про свайпы.
//
// Пробег набран тем же процедурным seven-segment рендером, что скорость на Dash
// и таймер на Drag (draw_seg_digit()). Остальные значения идут обычными шрифтами
// LovyanGFX: на TRIP важна плотность — семь значений в три строки влезают только
// так. Font4 (26 px) для значений и Font0 (6x8) для подписей.
// #D4A448 в RGB565 — 0xD529 (213,165,74).
constexpr uint16_t TRIP_GOLD = 0xD529;
constexpr uint16_t TRIP_RED = TFT_RED;      // перегрев/просадка, как на Dash
// Колонки. В первой строке их три, в остальных — две: три делят экран ровно
// (72 / 180 / 288, средняя под пробегом), нижние ряды стоят по 116 и 243.
constexpr int TRIP_COL_1 = 72;
constexpr int TRIP_COL_2 = 180;
constexpr int TRIP_COL_3 = 288;
constexpr int TRIP_COL_L = 116;
constexpr int TRIP_COL_R = 243;
// Ряды сетки. Шаг 56 px, подпись — на 22 px ниже значения (Font4 занимает
// 26 px, Font0 — 8 px).
constexpr int TRIP_ROW1_Y = 140;
constexpr int TRIP_ROW1_LABEL_Y = 162;
constexpr int TRIP_ROW2_Y = 194;
constexpr int TRIP_ROW2_LABEL_Y = 216;
constexpr int TRIP_ROW3_Y = 248;
constexpr int TRIP_ROW3_LABEL_Y = 270;
// Подсказки под сеткой. Между подписью последнего ряда (270) и «HOLD TO RESET»
// остаётся 28 px — больше, чем между рядами, иначе подсказка читалась бы как
// ещё одна подпись сетки.
constexpr int TRIP_HOLD_Y = 308;
constexpr int TRIP_SWIPE_Y = 328;
// Удержание для сброса: короче срабатывало бы от случайного касания.
constexpr uint32_t TRIP_HOLD_MS = 1200;
// Порог, после которого подсказка начинает реагировать («KEEP HOLDING»).
// Меньше порога сброса, иначе текст менялся бы ровно в момент отпускания.
// 400 мс — дольше обычного тапа.
constexpr uint32_t TRIP_HOLD_HINT_MS = 400;
// Допуск смещения пальца за время удержания. Больше TAP_MAX_SHIFT (24): за
// 1.2 с рука сдвигается, но это ещё не свайп.
constexpr int TRIP_HOLD_SHIFT = 40;

// Состояние удержания на экране поездки. Сброс срабатывает на отпускании,
// поэтому подсказка ведёт палец в три шага: Idle — обычный текст, Hint —
// «держи дальше», Ready — «можно отпускать». Считается по текущему положению
// пальца: увести палец в сторону — значит передумать.
enum class TripHold { Idle, Hint, Ready };

// Пробег — тот же процедурный seven-segment рендер, что таймер на экране замера:
// цифра 24×36, сегмент 4 px, шаг 3 px, знакоместо точки 12 px. Поле постоянной
// ширины — четыре разряда и точка между третьим и четвёртым: до 100 км
// показываются километры и десятые («018.1»), дальше целые километры («9999»).
// Точка занимает своё знакоместо и в целом режиме, иначе группа цифр прыгала бы
// вбок на первой же сотне.
constexpr int TRIP_SEG_W = 24;
constexpr int TRIP_SEG_H = 36;
constexpr int TRIP_SEG_T = 4;
constexpr int TRIP_SEG_GAP = 3;    // как у разрядов таймера на Drag
constexpr int TRIP_SEG_DOT = 12;   // знакоместо точки, как у '.' в draw_seg_line
constexpr int TRIP_SEG_Y = 75;     // центр цифр по вертикали

// Разряды и режим поля. Ведущие нули не выбрасываются: под ними остаются серые
// нули, поэтому поле одной ширины и не читается как пустое. Золотом горит первая
// ненулевая цифра и всё правее неё; при нулевом счётчике горит разряд десятых.
// Пробег — процедурный seven-segment: сотни метров, то есть ровно то, что
// видно. Десятые километра — младший разряд, поэтому метры в рисование не
// попадают и кадр не перерисовывается от невидимых изменений.
void drawTripDistance(lgfx::LGFX_Device& d, uint32_t dist100, int centerX) {
  uint8_t digit[4];
  bool tenths;
  if (dist100 < 1000u) {
    const uint32_t kms = dist100 / 10u;   // 0…99
    digit[0] = 0;                         // сотни всегда нуль: поле не уже
    digit[1] = (uint8_t)((kms / 10u) % 10u);
    digit[2] = (uint8_t)(kms % 10u);
    digit[3] = (uint8_t)(dist100 % 10u);
    tenths = true;
  } else {
    uint32_t kms = dist100 / 10u;
    if (kms > 9999u) kms = 9999u;   // переполнение снимает уже накопитель
    digit[0] = (uint8_t)((kms / 1000u) % 10u);
    digit[1] = (uint8_t)((kms / 100u) % 10u);
    digit[2] = (uint8_t)((kms / 10u) % 10u);
    digit[3] = (uint8_t)(kms % 10u);
    tenths = false;
  }

  // Ведущие нули рисуются серым нулём: поле всегда одной ширины и не читается
  // как «пусто». Горит первая ненулевая цифра и всё правее неё, а в режиме
  // десятых ещё и единицы километров: без них нулевой пробег выглядел бы как
  // «.0». В режиме целых километров целая часть — все четыре разряда.
  const int lastIntDigit = tenths ? 2 : 3;
  int firstInk = lastIntDigit;
  for (int i = 0; i < lastIntDigit; ++i) {
    if (digit[i] != 0) {
      firstInk = i;
      break;
    }
  }

  static const char* const units = "km";
  constexpr int UNIT_GAP = 8;
  // Поле центрируется по цифрам, а не по группе с подписью: цифры — это
  // показание, и они должны стоять ровно под заголовком, как скорость на Dash.
  const int fieldW = 4 * TRIP_SEG_W + 3 * TRIP_SEG_GAP + TRIP_SEG_DOT;
  const int left = centerX - fieldW / 2;
  const int top = TRIP_SEG_Y - TRIP_SEG_H / 2;
  constexpr int STEP = TRIP_SEG_W + TRIP_SEG_GAP;

  for (int i = 0; i < 4; ++i) {
    const int x = left + i * STEP + (i == 3 ? TRIP_SEG_DOT : 0);
    const bool leadZero = i < firstInk && digit[i] == 0;
    draw_seg_digit(d, x, top, TRIP_SEG_W, TRIP_SEG_H, TRIP_SEG_T,
                   leadZero ? 0 : digit[i], leadZero ? UI_LABEL : TRIP_GOLD,
                   UI_DIM);
  }
  if (tenths) {
    // Точка по нижней кромке цифр, как '.' в draw_seg_line. Цвет всегда
    // золотой: она стоит между целой частью и десятыми, а десятые — последний
    // разряд поля, то есть ведущим нулём быть не могут.
    d.fillCircle(left + 3 * STEP + TRIP_SEG_DOT / 2,
                 top + TRIP_SEG_H - TRIP_SEG_T / 2, TRIP_SEG_T / 2, TRIP_GOLD);
  }

  // «km» обычным шрифтом и серым, как подписи сетки: единицы — не показание.
  // По нижней кромке цифр: чернила Font2 занимают строки 3…14 из 16, поэтому
  // центр строки на 6 px выше низа цифр.
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.setTextDatum(lgfx::middle_left);
  d.drawString(units, left + fieldW + UNIT_GAP, top + TRIP_SEG_H - 6, &fonts::Font2);
  d.setTextDatum(lgfx::middle_center);
}

// Время работы двигателя: «0:21» — минуты и секунды. После часа — «1:02:03».
void formatTripTime(uint32_t ms, char* out, size_t len) {
  const uint32_t total_s = ms / 1000u;
  const uint32_t s = total_s % 60u;
  const uint32_t m = (total_s / 60u) % 60u;
  const uint32_t h = total_s / 3600u;
  if (h) {
    snprintf(out, len, "%u:%02u:%02u", (unsigned)h, (unsigned)m, (unsigned)s);
  } else {
    snprintf(out, len, "%u:%02u", (unsigned)m, (unsigned)s);
  }
}

// Что сейчас видно на экране поездки. Счётчики меняются на каждом сэмпле
// (пробег — по метрам), поэтому сравнивается именно видимое изображение:
// десятая километра, секунда времени, любой из максимумов и состояние
// подсказки сброса. Это и ключ перерисовки, и единственный вход в рисование —
// отдельного набора условий больше нет (docs/UI_DEV.md).
struct TripView {
  uint32_t dist100;  // пробег в сотнях метров — то, что видно на экране
  uint32_t seconds;  // время двигателя
  uint16_t max_speed;
  uint16_t max_rpm;
  int16_t max_coolant;
  uint16_t min_volt_dv;
  uint16_t fuel_x10;    // видимый расход; 0, пока он не показывается
  bool fuelMissing;     // «--» вместо числа: нет данных или мало расстояния
  uint8_t avg_speed;
  uint8_t hold;         // TripHold как число: 0/1/2
};

// Источник данных (ELM/симуляция/нет связи) в view не входит: на экране его не
// видно, а «нет данных» выражается прочерками; иначе кадр перерисовывался бы при
// каждом переподключении адаптера.
TripView trip_view(const TripStats& st, TripHold hold) {
  TripView v;
  v.dist100 = st.distance_m / 100u;
  v.seconds = st.engine_ms / 1000u;
  v.max_speed = st.max_speed;
  v.max_rpm = st.max_rpm;
  v.max_coolant = st.max_coolant;
  v.min_volt_dv = st.min_volt_dv;
  // Меньше 100 м с известным расходом на экране выглядит как «--», поэтому всё
  // это в view одно состояние: иначе кадр перерисовывался бы от каждой десятой
  // литра, пока значение ещё не показывается.
  v.fuelMissing = st.fuel_dist_m < 100u || !st.hasFuel;
  v.fuel_x10 = v.fuelMissing ? 0 : st.avg_l100_x10;
  v.avg_speed = st.avg_speed;
  v.hold = (uint8_t)hold;
  return v;
}

bool sameTripView(const TripView& a, const TripView& b) {
  return a.dist100 == b.dist100 && a.seconds == b.seconds &&
         a.max_speed == b.max_speed && a.max_rpm == b.max_rpm &&
         a.max_coolant == b.max_coolant && a.min_volt_dv == b.min_volt_dv &&
         a.fuel_x10 == b.fuel_x10 && a.fuelMissing == b.fuelMissing &&
         a.avg_speed == b.avg_speed && a.hold == b.hold;
}

// Значения сетки. Номера kind общие с tripValueMissing() и таблицей TRIP_CELLS:
// 0 — время, 1 — средняя скорость, 2 — максимальная, 3 — максимальные обороты,
// 4 — температура, 5 — напряжение, 6 — средний расход.
// Скорости целые км/ч без единиц, они в подписи; вольты и расход — с одной
// десятой, как на Dash.
void formatTripValue(int kind, const TripView& v, char* out, size_t len) {
  switch (kind) {
    case 0: formatTripTime(v.seconds * 1000u, out, len); break;
    case 1: snprintf(out, len, "%u", (unsigned)v.avg_speed); break;
    case 2: snprintf(out, len, "%u", (unsigned)v.max_speed); break;
    // Обороты — просто числом, без разделителя тысяч: в плотной сетке запятая
    // читалась бы как десятичный разделитель.
    case 3: snprintf(out, len, "%u", (unsigned)v.max_rpm); break;
    case 4: snprintf(out, len, "%d", (int)v.max_coolant); break;
    case 6:
      snprintf(out, len, "%u.%u", (unsigned)(v.fuel_x10 / 10u),
               (unsigned)(v.fuel_x10 % 10u));
      break;
    default:  // 5 — MIN VOLTS
      snprintf(out, len, "%u.%u", (unsigned)(v.min_volt_dv / 10),
               (unsigned)(v.min_volt_dv % 10));
      break;
  }
}

// Значение ещё не накоплено: прочерк вместо нуля. Ноль как «максимум» выглядит
// как показание, а не как отсутствие данных.
bool tripValueMissing(int kind, const TripView& v) {
  switch (kind) {
    case 4: return v.max_coolant <= COOLANT_NO_DATA;
    case 5: return v.min_volt_dv == 0;
    case 0: return v.seconds == 0;
    // Расход неизвестен, пока не набралось 100 м с известным расходом или пока
    // ЭБУ вообще не отдаёт 015E/0110. Ноль при известном расходе — честное
    // «0.0»: двигатель работал, машина не ехала.
    case 6: return v.fuelMissing;
    default:
      return v.seconds == 0 && v.max_rpm == 0 && v.dist100 == 0;
  }
}

TripHold tripHoldState() {
  if (screen() != ui::Id::Trip || !touch.pressed) return TripHold::Idle;
  const int32_t dx = touch.x - touch.startX;
  const int32_t dy = touch.y - touch.startY;
  const int32_t adx = dx < 0 ? -dx : dx;
  const int32_t ady = dy < 0 ? -dy : dy;
  if (adx >= TRIP_HOLD_SHIFT || ady >= TRIP_HOLD_SHIFT) return TripHold::Idle;
  const uint32_t held = millis() - touch.startedAt;
  if (held >= TRIP_HOLD_MS) return TripHold::Ready;
  return held >= TRIP_HOLD_HINT_MS ? TripHold::Hint : TripHold::Idle;
}

// Одна ячейка сетки: что за показатель, где стоит и как подписан. Таблица вместо
// двух вложенных циклов, потому что строки разной длины (3 + 2 + 2): раскладка
// читается целиком, а не собирается из i % 2 и i / 2.
struct TripCell {
  int kind;         // индекс в formatTripValue()/tripValueMissing()
  int x;            // центр колонки
  int y;            // центр значения
  int labelY;       // центр подписи
  const char* text; // подпись
};

// Порядок строк — «что нужнее в дороге»: скорость и расход сверху, время
// двигателя и пиковые обороты под ними, температура и питание внизу.
constexpr TripCell TRIP_CELLS[] = {
    {2, TRIP_COL_1, TRIP_ROW1_Y, TRIP_ROW1_LABEL_Y, "MAX km/h"},
    {1, TRIP_COL_2, TRIP_ROW1_Y, TRIP_ROW1_LABEL_Y, "AVG km/h"},
    {6, TRIP_COL_3, TRIP_ROW1_Y, TRIP_ROW1_LABEL_Y, "AVG L/100km"},
    {0, TRIP_COL_L, TRIP_ROW2_Y, TRIP_ROW2_LABEL_Y, "ENGINE TIME"},
    {3, TRIP_COL_R, TRIP_ROW2_Y, TRIP_ROW2_LABEL_Y, "MAX RPM"},
    {4, TRIP_COL_L, TRIP_ROW3_Y, TRIP_ROW3_LABEL_Y, "MAX COOLANT"},
    {5, TRIP_COL_R, TRIP_ROW3_Y, TRIP_ROW3_LABEL_Y, "MIN VOLTS"},
};

void draw_trip_screen(const TripView& v) {
  auto& d = g();
  const TripHold hold = (TripHold)v.hold;

  // Заголовок постоянный, как «DRAG MOD» на экране замера: MOD — от «mode».
  screenHeader(d, "TRIP MOD", 24, 2);

  // Пробег — процедурный seven-segment того же размера, что таймер на экране
  // замера (см. drawTripDistance()). Центр 75: цифры идут 57…93, то есть по
  // 17 px до заголовка (он доходит до 40) и до разделителя на 110 — число стоит
  // ровно посередине оставшейся полосы.
  drawTripDistance(d, v.dist100, SCREEN_CENTER_X);

  drawRule(d, 110, 70, 220);

  for (const TripCell& cell : TRIP_CELLS) {
    char val[16];
    uint16_t color = TFT_WHITE;
    if (tripValueMissing(cell.kind, v)) {
      snprintf(val, sizeof(val), "--");
      color = UI_LABEL;
    } else {
      formatTripValue(cell.kind, v, val, sizeof(val));
      // Красный только там, где он значит проблему: перегрев и просадка
      // питания по тем же порогам, что иконки на главном экране.
      if (cell.kind == 4 && v.max_coolant > gSettings.coolantHigh) color = TRIP_RED;
      if (cell.kind == 5 &&
          v.min_volt_dv < (uint16_t)lroundf(gSettings.voltLow * 10.0f))
        color = TRIP_RED;
    }
    d.setTextColor(color, TFT_BLACK);
    d.drawString(val, cell.x, cell.y, &fonts::Font4);
    // Знак «°» у температуры — цветом значения, как на Dash: он часть числа, а
    // не подписи. Font4 рисует отдельный символ градуса как «?», поэтому кружок
    // дорисовывается вручную справа от цифр.
    if (cell.kind == 4 && !tripValueMissing(4, v)) {
      const int w = d.textWidth(val, &fonts::Font4);
      d.drawCircle(cell.x + w / 2 + 5, cell.y - 9, 4, color);
      d.drawCircle(cell.x + w / 2 + 5, cell.y - 9, 3, color);
    }
    d.setTextColor(UI_LABEL, TFT_BLACK);
    d.drawString(cell.text, cell.x, cell.labelY, 1);
  }

  // Сброс — удержанием, поэтому подсказка стоит под данными, а не кнопкой:
  // случайное касание не должно обнулять поездку. Пока палец на экране, текст
  // проходит три состояния, чтобы 1.2 с ожидания не выглядели как «экран не
  // отвечает»: сначала приглашение, потом «держи дальше», и только когда
  // отпускание уже сбросит — «отпускай».
  static const char* const holdText[3] = {"HOLD TO RESET", "KEEP HOLDING", "RELEASE NOW"};
  const bool holdReady = hold == TripHold::Ready;
  d.setTextColor(holdReady ? TFT_ORANGE : UI_LABEL, TFT_BLACK);
  d.drawString(holdText[(int)hold], SCREEN_CENTER_X, TRIP_HOLD_Y, 1);
  drawSwipeHint(d, "SWIPE L/R - DASH", TRIP_SWIPE_Y, UI_DIM);

  flush();
}

// --- Экран диагностики -----------------------------------------------------
// Компоновка повторяет приборную панель:
//   - в центре окружность радиусом 90 — статус DTC;
//   - вокруг неё 9 секторов с показателями; в каждом блок «подпись / значение»
//     стоит горизонтально, подпись мелкая серая сверху, значение крупнее и
//     цветное под ней;
//   - по внешнему периметру сектора — толстая дуга, длина которой соответствует
//     значению в своём диапазоне;
//   - нижний слот кольца (52° внизу, между COOLANT и VOLT) отдан подсказкам:
//     состояние связи с ELM и напоминание про свайп.
// Кольцо неравномерное: верхний сектор оборотов шире остальных (44°), чтобы
// пятизначное «12000» в Font4 влезало между кругом и дугой. Подсказкам нужен
// ещё более широкий слот. Поэтому нижний слот занимает 52°, обороты — 44°, а
// оставшиеся 264° делятся поровну между восемью метриками (по 33°).
// Статика (окружность и приглушённые дуги) рисуется один раз; при изменении
// значения перерисовываются только его блок и его дуга. Профиль опроса
// включается только пока экран открыт, а сам DTC приходит раз в 5 с из elmTask.

constexpr int DIAG_SECTOR_COUNT = 9;
constexpr float DIAG_HINT_DEG = 52.0f;    // нижний слот под подсказки
constexpr float DIAG_RPM_DEG = 44.0f;     // верхний сектор оборотов шире прочих
constexpr float DIAG_SEG_DEG = 33.0f;     // остальные восемь секторов
constexpr int DIAG_RPM_IDX = 4;           // индекс сектора оборотов в списке
// Кольцо начинается у левого края нижнего слота и идёт по часовой стрелке:
// левая половина снизу вверх (COOLANT, INTAKE, TPS, THROTL), сверху RPM,
// правая половина сверху вниз (SPEED, LOAD, ADV, VOLT), затем снова слот.
constexpr float DIAG_RING_START = 90.0f + DIAG_HINT_DEG * 0.5f;  // 116°
constexpr float DIAG_SEG_GAP = 6.0f;      // промежуток между дугами соседей
constexpr int DIAG_CENTER_R = 90;         // диаметр центральной окружности = 1/2 экрана
// Блок «подпись + значение» одного сектора. Значение — Font4 (26 px), подпись —
// Font0 (8 px). Высота 38 px = 8 + зазор 4 + 26, плюс 1 px стирания по краям.
// Ширина у каждого сектора своя: она берётся по худшему содержимому своего
// сектора (значение по максимуму шкалы или подпись, если она длиннее) плюс 2 px
// запаса, иначе широкий блок вылезал бы за сектор в дугу.
constexpr int DIAG_BLOCK_R = 125;
constexpr int DIAG_BLOCK_W[DIAG_SECTOR_COUNT] = {
    44,  // COOLANT  «215» / подпись COOLANT — по 42 px
    38,  // INTAKE   «-40» / подпись INTAKE
    44,  // TPS      «100» — 42 px
    44,  // THROTL   «100» — 42 px
    72,  // RPM      «12000» — 70 px
    44,  // SPEED    «100» / подпись SPEED
    44,  // LOAD     «100»
    59,  // ADV      «-10.5» — 57 px
    51,  // VOLT     «19.9» — 49 px
};
constexpr int DIAG_BLOCK_H = 38;
constexpr int DIAG_LABEL_DY = -15;        // подпись — над значением
constexpr int DIAG_VALUE_DY = 6;
// Дуга значения — по внешнему периметру. Наружный радиус упирается в край
// экрана (180 − 175 = 5 px), внутренний задаёт толщину 10 px.
constexpr int DIAG_ARC_R_IN = 165;
constexpr int DIAG_ARC_R_OUT = 175;
constexpr int DIAG_ARC_CAP = (DIAG_ARC_R_OUT - DIAG_ARC_R_IN) / 2;  // 5 — скругление концов
constexpr uint8_t DIAG_ARC_DIM = 22;      // яркость незаполненной части, %
// Подсказки в нижнем слоте: две строки по центру круга. Статус связи — Font2,
// напоминание про свайп — Font0. Обе опущены ниже центральной окружности, чтобы
// не задевать блоки COOLANT/VOLT.
constexpr int DIAG_HINT_Y1 = 126;         // смещение от центра: состояние связи
constexpr int DIAG_HINT_Y2 = 156;         // и напоминание про свайп

// Два байта DTC по SAE J2012: биты 15-14 — категория P/C/B/U, биты 13-12 —
// старший разряд номера, затем младшая полубайта старшего байта (биты 11-8) и
// целиком младший байт: 0x0133 -> P0133.
void formatDtcCode(uint16_t code, char* out, size_t len) {
  static const char kind[4] = {'P', 'C', 'B', 'U'};
  snprintf(out, len, "%c%X%X%02X", kind[(code >> 14) & 3],
           (code >> 12) & 3, (code >> 8) & 0xF, code & 0xFF);
}

// Начало и ширина сектора i. Кольцо идёт по часовой стрелке от левого края
// нижнего слота. Сектор оборотов шире остальных, поэтому его ширина берётся из
// DIAG_RPM_DEG.
float diagSectorFrom(int i) {
  float a = DIAG_RING_START;
  for (int k = 0; k < i; k++) a += (k == DIAG_RPM_IDX ? DIAG_RPM_DEG : DIAG_SEG_DEG);
  return a + DIAG_SEG_GAP * 0.5f;
}
float diagSectorTo(int i) {
  return diagSectorFrom(i) + (i == DIAG_RPM_IDX ? DIAG_RPM_DEG : DIAG_SEG_DEG) - DIAG_SEG_GAP;
}
float diagSectorCenter(int i) {
  return (diagSectorFrom(i) + diagSectorTo(i)) * 0.5f;
}

void diagPos(float deg, int r, int& x, int& y) {
  const float a = deg * (float)M_PI / 180.0f;
  x = SCREEN_CENTER_X + (int)lroundf(cosf(a) * (float)r);
  y = SCREEN_CENTER_Y + (int)lroundf(sinf(a) * (float)r);
}

const char* diagSectorLabel(int i) {
  static const char* const labels[DIAG_SECTOR_COUNT] = {
      "COOLANT", "INTAKE", "TPS", "THROTL", "RPM", "SPEED", "LOAD", "ADV", "VOLT"};
  return labels[i];
}

// Что сейчас видно на экране диагностики: по сектору — готовая строка, цвет и
// процент дуги, плюс состояние связи и картинка центра. Это одновременно ключ
// перерисовки и вход в рисование: differ сравнивает view, а не отдельный кэш,
// который надо не забыть обновить (docs/UI_DEV.md). Готовые строки здесь не
// случайно: экран диагностики перерисовывается посекторно, и сравнивать надо
// именно то, что попадёт на панель.
struct DiagView {
  char text[DIAG_SECTOR_COUNT][12] = {};
  uint16_t color[DIAG_SECTOR_COUNT] = {};  // цвет значения (у температуры/вольт — по порогам)
  uint8_t pct[DIAG_SECTOR_COUNT] = {};
  uint8_t link = 0;     // 0 — нет связи, 1 — ELM, 2 — симуляция
  uint8_t dtcKind = 0;  // как в diagDtcKind(): 1…5
  uint8_t dtcCount = 0; // сколько кодов показано/есть
  uint16_t dtcCodes[4] = {};
};

bool sameDiagView(const DiagView& a, const DiagView& b) {
  if (a.link != b.link || a.dtcKind != b.dtcKind || a.dtcCount != b.dtcCount)
    return false;
  for (int i = 0; i < DIAG_SECTOR_COUNT; i++)
    if (a.color[i] != b.color[i] || a.pct[i] != b.pct[i] ||
        strcmp(a.text[i], b.text[i]) != 0)
      return false;
  for (int i = 0; i < 4; i++)
    if (a.dtcCodes[i] != b.dtcCodes[i]) return false;
  return true;
}

// Дуга сектора со скруглёнными концами: fillArc концы не скругляет, кружки по
// краям дают «каплю», как на приборной панели, и убирают срез на стыке яркой и
// приглушённой частей. Секторы ADV и VOLT переходят через 360°; fillArc заливает
// меньший клин между двумя лучами, а сектор всегда уже 180°, поэтому обёртка
// через ноль ничего не ломает.
void diagArcSpan(float fromDeg, float toDeg, uint16_t color) {
  auto& d = g();
  if (toDeg <= fromDeg) return;
  d.fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_ARC_R_OUT, DIAG_ARC_R_IN,
            fromDeg, toDeg, color);
  const int rMid = (DIAG_ARC_R_IN + DIAG_ARC_R_OUT) / 2;
  int x, y;
  diagPos(fromDeg, rMid, x, y);
  d.fillCircle(x, y, DIAG_ARC_CAP, color);
  diagPos(toDeg, rMid, x, y);
  d.fillCircle(x, y, DIAG_ARC_CAP, color);
}

// Приглушённая дуга на весь сектор — фон для яркой части значения. При смене
// значения её перерисовывают, чтобы стереть старую яркую часть, когда показатель
// уменьшился.
//
// Перед заливкой кольцо сектора стирается чёрным на 1 px шире с обеих сторон:
// fillArc красит с допуском ±0.5 px, а кружки-капли по концам дуги достают до
// rIn − 0.5, поэтому яркая часть оставляет за пределами базы кайму в 1 px.
// Стирание расширено по углу на DIAG_ARC_CAP_DEG: половина капли выступает за
// конец дуги. Расширение меньше свободной середины зазора (6° − 2.04° капли
// соседа), поэтому чужие концы не задеваются.
constexpr float DIAG_ARC_CAP_DEG =
    DIAG_ARC_CAP * 180.0f / ((float)M_PI * ((DIAG_ARC_R_IN + DIAG_ARC_R_OUT) * 0.5f));
constexpr float DIAG_ARC_ERASE_PAD_DEG = DIAG_ARC_CAP_DEG + 0.6f;

void diagArcBase(int i) {
  auto& d = g();
  const float from = diagSectorFrom(i);
  const float to = diagSectorTo(i);
  d.fillArc(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_ARC_R_OUT + 1, DIAG_ARC_R_IN - 1,
            from - DIAG_ARC_ERASE_PAD_DEG, to + DIAG_ARC_ERASE_PAD_DEG, TFT_BLACK);
  diagArcSpan(from, to, rpmColor(TFT_WHITE, DIAG_ARC_DIM));
}

// Статичный фон: чёрный экран, обводка центрального круга и приглушённые дуги
// всех секторов. Полностью покрывает экран, поэтому нужен полный кадр.
void draw_diag_static() {
  auto& d = g();
  d.fillScreen(TFT_BLACK);
  d.drawCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_CENTER_R, UI_RULE);
  for (int i = 0; i < DIAG_SECTOR_COUNT; i++) diagArcBase(i);
  ui::request_full_frame();
}

// Значение одного сектора: строка, доля для дуги и цвет. Диапазоны подобраны
// по рабочим значениям Honda Dunk; неподдерживаемый PID даёт прочерк и пустую
// дугу. Порядок case соответствует diagSectorLabel().
void diagSectorValue(int i, bool live, char* out, size_t len, float& frac,
                     uint16_t& color) {
  auto spans = [&](float v, float lo, float hi) {
    const float f = (v - lo) / (hi - lo);
    frac = f <= 0.0f ? 0.0f : (f >= 1.0f ? 1.0f : f);
  };
  frac = 0.0f;
  bool hasData = live;
  switch (i) {
    case 0:  // температура ОЖ
      color = temp_status_color(cur.coolant_c);
      hasData = live && cur.coolant_c > COOLANT_NO_DATA;
      if (!hasData) break;
      snprintf(out, len, "%d", cur.coolant_c);
      spans((float)cur.coolant_c, 0.0f, 120.0f);
      break;
    case 1:  // температура воздуха на входе
      // Пороги Diag, а не дашборда: на впуске норма ниже, чем в системе ОЖ.
      color = intake_status_color(cur.intake_c);
      hasData = live && cur.hasIntake;
      if (!hasData) break;
      snprintf(out, len, "%d", cur.intake_c);
      spans((float)cur.intake_c, -20.0f, 80.0f);
      break;
    case 2:  // абсолютное положение дроссельной заслонки
      color = TFT_ORANGE;
      hasData = live && cur.hasThrottle;
      if (!hasData) break;
      snprintf(out, len, "%d", (int)lroundf(cur.throttle));
      spans(cur.throttle, 0.0f, 100.0f);
      break;
    case 3:  // относительное положение дроссельной заслонки
      color = TFT_ORANGE;
      hasData = live && cur.hasThrottleRel;
      if (!hasData) break;
      snprintf(out, len, "%d", (int)lroundf(cur.throttle_rel));
      spans(cur.throttle_rel, 0.0f, 100.0f);
      break;
    case 4:  // обороты
      // Те же зоны, что на главном экране: зелёная, оранжевая, красная.
      color = rpm_zone_color(rpm_zone_index(cur.rpm));
      if (!live) break;
      snprintf(out, len, "%d", cur.rpm);
      spans((float)cur.rpm, 0.0f, (float)gSettings.rpmMax);
      break;
    case 5:  // скорость
      color = TFT_ORANGE;
      if (!live) break;
      snprintf(out, len, "%d", cur.speed_kmh);
      spans((float)cur.speed_kmh, 0.0f, 100.0f);
      break;
    case 6:  // расчётная нагрузка на двигатель
      color = TFT_ORANGE;
      hasData = live && cur.hasLoad;
      if (!hasData) break;
      snprintf(out, len, "%d", (int)lroundf(cur.engine_load));
      spans(cur.engine_load, 0.0f, 100.0f);
      break;
    case 7:  // угол опережения зажигания
      color = TFT_ORANGE;
      hasData = live && cur.hasTiming;
      if (!hasData) break;
      snprintf(out, len, "%.1f", cur.timing_adv);
      spans(cur.timing_adv, -10.0f, 45.0f);
      break;
    default:  // напряжение
      color = volt_status_color(cur.volt);
      hasData = live && cur.volt > 0.0f;
      if (!hasData) break;
      snprintf(out, len, "%.1f", cur.volt);
      spans(cur.volt, 8.0f, 16.0f);
      break;
  }
  if (!hasData) {
    snprintf(out, len, "--");
    color = UI_LABEL;
  }
}

// Центральный блок: статус сохранённых кодов (Mode 03) и состояние связи.
// Возвращает ключ картинки, чтобы вызывающий сравнил его с нарисованным.
// dtcLive = есть реальный адаптер: симуляция Mode 03 не эмулирует, поэтому в ней
// центр честно показывает DTC N/A, а не вечное «ждём ответ».
uint8_t diagDtcKind(bool dtcLive, bool haveDtc, const ElmDtcInfo& dtc) {
  if (!dtcLive) return 1;                                       // DTC N/A
  if (!haveDtc || dtc.state == ElmDtcState::Unknown) return 2;  // ждём первый ответ
  if (dtc.state == ElmDtcState::NoData ||
      (dtc.state == ElmDtcState::Ok && dtc.count == 0))
    return 3;                                                   // кодов нет
  if (dtc.state == ElmDtcState::Ok) return 4;                   // коды найдены
  return 5;                                                     // адаптер не ответил
}

// Источник DTC для центра. В симуляции Mode 03 ответить нечем, поэтому
// подменённый снимок важнее реального; вне неё работает обычный путь.
bool diagTakeDtc(ElmDtcInfo& out) {
  if (sim_is_dtc_overridden()) return sim_get_dtc(out);
  return elm_get_dtc(out);
}

void draw_diag_center(const DiagView& v) {
  auto& d = g();
  const uint8_t kind = v.dtcKind;

  d.fillCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_CENTER_R - 1, TFT_BLACK);
  d.drawCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_CENTER_R, UI_RULE);
  addDirtyRect(SCREEN_CENTER_X - DIAG_CENTER_R, SCREEN_CENTER_Y - DIAG_CENTER_R,
               DIAG_CENTER_R * 2 + 1, DIAG_CENTER_R * 2 + 1);
  d.setTextDatum(middle_center);

  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString("STORED DTC", SCREEN_CENTER_X, SCREEN_CENTER_Y - 46, 1);

  // Строки короткие намеренно: длинная фраза в Font2 не влезает в круг вместе с
  // двумя рядами кодов. Состояние связи вынесено в нижний слот кольца.
  const char* dtcText;
  uint16_t dtcColor;
  switch (kind) {
    case 1:  dtcText = "DTC N/A";    dtcColor = UI_LABEL; break;
    case 2:  dtcText = "WAIT...";    dtcColor = TFT_ORANGE;       break;
    case 3:  dtcText = "NO CODES";   dtcColor = TFT_GREEN;        break;
    case 4:  dtcText = "DTC FOUND";  dtcColor = TFT_RED;          break;
    default: dtcText = "NO ANSWER";  dtcColor = TFT_ORANGE;       break;
  }
  d.setTextColor(dtcColor, TFT_BLACK);
  d.drawString(dtcText, SCREEN_CENTER_X, SCREEN_CENTER_Y - 20, 2);

  // Коды — сеткой 2×2 под статусом, тем же шрифтом Font2. Что не влезло,
  // показывает счётчик. Непарный последний код центрируется.
  const uint8_t shown = (kind == 4) ? (v.dtcCount > 4 ? 4 : v.dtcCount) : 0;
  for (uint8_t i = 0; i < shown; i++) {
    char code[8];
    formatDtcCode(v.dtcCodes[i], code, sizeof(code));
    const bool rowEnds = (i + 1 >= shown);           // последний код в наборе
    const bool oddRow = ((i / 2) * 2 + 2 > shown);   // в его ряду только один
    int x;
    if (rowEnds && oddRow) x = SCREEN_CENTER_X;      // одинокий — по центру
    else x = (i % 2 == 0) ? SCREEN_CENTER_X - 34 : SCREEN_CENTER_X + 34;
    const int y = SCREEN_CENTER_Y + (i < 2 ? 14 : 36);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString(code, x, y, 2);
  }
  if (shown && v.dtcCount > shown) {
    char buf[16];
    snprintf(buf, sizeof(buf), "+%u MORE", (unsigned)(v.dtcCount - shown));
    d.setTextColor(UI_LABEL, TFT_BLACK);
    // Отступ от нижнего ряда кодов: нижняя точка строки (+66) остаётся внутри
    // круга r=90.
    d.drawString(buf, SCREEN_CENTER_X, SCREEN_CENTER_Y + 62, 1);
  }
}

// Блок одного сектора: подпись сверху, значение под ней. Позиция фиксирована,
// поэтому при смене значения достаточно стереть прямоугольник целиком — так не
// остаётся хвостов от более длинного прошлого числа.
void draw_diag_block(int i, const char* text, uint16_t color) {
  auto& d = g();
  int x, y;
  diagPos(diagSectorCenter(i), DIAG_BLOCK_R, x, y);
  const int w = DIAG_BLOCK_W[i];
  const int bx = x - w / 2;
  const int by = y - DIAG_BLOCK_H / 2;
  d.fillRect(bx - 1, by - 1, w + 2, DIAG_BLOCK_H + 2, TFT_BLACK);
  addDirtyRect(bx - 1, by - 1, w + 2, DIAG_BLOCK_H + 2);
  d.setTextDatum(middle_center);
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString(diagSectorLabel(i), x, y + DIAG_LABEL_DY, 1);
  d.setTextColor(color, TFT_BLACK);
  // Font4 (26 px) крупнее встроенного Font2; Font2 ×2 не подходит — «12000» в
  // нём занимает 80 px и не влезает между кругом и дугой.
  d.drawString(text, x, y + DIAG_VALUE_DY, 4);
}

// Нижний слот кольца: состояние связи с адаптером и напоминание про свайп.
// Дуги у него нет, поэтому он не входит в цикл показателей. Стирается только
// прямоугольник самого текста: по краям слота стоят блоки COOLANT/VOLT.
void draw_diag_hints(uint8_t link) {
  auto& d = g();
  const int y1 = SCREEN_CENTER_Y + DIAG_HINT_Y1;
  const int y2 = SCREEN_CENTER_Y + DIAG_HINT_Y2;

  const char* linkText = link == 2 ? "SIMULATION" : (link == 1 ? "ELM OK" : "ELM OFFLINE");
  const uint16_t linkColor =
      link == 2 ? TFT_ORANGE : (link == 1 ? TFT_GREEN : UI_LABEL);
  static const char* const swipeText = "SWIPE L/R - DASH";

  // Ширины считаются по худшему случаю: статус меняется ("ELM OK" короче
  // "ELM OFFLINE"), и стирать надо по самой длинной строке, иначе останется хвост.
  const int wStatus = d.textWidth("ELM OFFLINE", &fonts::Font2);
  const int hStatus = d.fontHeight(&fonts::Font2);
  const int wSwipe = d.textWidth(swipeText, &fonts::Font0);
  const int hSwipe = d.fontHeight(&fonts::Font0);

  auto erase = [&](int centerX, int centerY, int w, int h) {
    const int x = centerX - w / 2 - 2;
    const int y = centerY - h / 2 - 2;
    d.fillRect(x, y, w + 4, h + 4, TFT_BLACK);
    addDirtyRect(x, y, w + 4, h + 4);
  };
  erase(SCREEN_CENTER_X, y1, wStatus, hStatus);
  erase(SCREEN_CENTER_X, y2, wSwipe, hSwipe);

  d.setTextDatum(middle_center);
  d.setTextColor(linkColor, TFT_BLACK);
  d.drawString(linkText, SCREEN_CENTER_X, y1, &fonts::Font2);
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString(swipeText, SCREEN_CENTER_X, y2, &fonts::Font0);
}

// Собрать view экрана диагностики: ровно то, что видно. Источник данных
// (адаптер, симуляция, DTC) спрашивается здесь один раз, чтобы ключ и рисование
// не разошлись.
DiagView diag_view() {
  DiagView v;
  const bool simMode = sim_is_active();
  const bool linked = elm_is_connected();
  const bool live = simMode || linked;
  v.link = simMode ? 2 : (linked ? 1 : 0);
  // DTC приходит только от реального адаптера (Mode 03). В симуляции ответа
  // нет, поэтому центр показывает "DTC N/A" — если только состояние не задано
  // вручную командой "sim dtc ...", тогда оно считается живым.
  const bool dtcLive = linked || sim_is_dtc_overridden();

  for (int i = 0; i < DIAG_SECTOR_COUNT; i++) {
    float frac;
    diagSectorValue(i, live, v.text[i], sizeof(v.text[i]), frac, v.color[i]);
    v.pct[i] = (uint8_t)lroundf(frac * 100.0f);
  }

  ElmDtcInfo dtc;
  const bool haveDtc = diagTakeDtc(dtc);
  v.dtcKind = diagDtcKind(dtcLive, haveDtc, dtc);
  v.dtcCount = v.dtcKind == 4 ? dtc.count : 0;
  for (uint8_t i = 0; i < 4; i++)
    v.dtcCodes[i] = i < v.dtcCount ? dtc.codes[i] : (uint16_t)0;
  return v;
}

// Нарисовать экран по view. prev == nullptr — кадр с нуля: сначала статика, затем
// всё остальное. Иначе каждый сектор, подсказки и центр обновляются только при
// изменении своего куска картинки: снимок OBD приходит 10 раз в секунду, а
// меняется в нём обычно одно-два значения.
void draw_diag_screen(const DiagView* prev, const DiagView& v) {
  const bool fresh = prev == nullptr;
  if (fresh) draw_diag_static();

  for (int i = 0; i < DIAG_SECTOR_COUNT; i++) {
    if (fresh || strcmp(prev->text[i], v.text[i]) != 0 ||
        prev->color[i] != v.color[i]) {
      draw_diag_block(i, v.text[i], v.color[i]);
    }

    if (fresh || prev->pct[i] != v.pct[i]) {
      // Сначала приглушённая дуга на весь сектор, затем яркая на долю значения:
      // так уменьшение значения не оставляет старых пикселей.
      const float a0 = diagSectorFrom(i);
      const float a1 = diagSectorTo(i);
      diagArcBase(i);
      diagArcSpan(a0, a0 + (a1 - a0) * ((float)v.pct[i] / 100.0f), v.color[i]);
      // Дуга с каплями выходит за углы сектора на радиус капли, поэтому
      // «грязный» прямоугольник считается по расширенным границам — ровно тем
      // же, что и стирание в diagArcBase(), иначе на панели останется кайма.
      markRingDirty(a0 - DIAG_ARC_ERASE_PAD_DEG, a1 + DIAG_ARC_ERASE_PAD_DEG,
                    DIAG_ARC_R_IN - DIAG_ARC_CAP, DIAG_ARC_R_OUT + DIAG_ARC_CAP,
                    DIAG_ARC_CAP + 1);
    }
  }

  // Подсказки в нижнем слоте зависят только от состояния связи.
  if (fresh || prev->link != v.link) draw_diag_hints(v.link);

  // Центр — по «ключу картинки»: статус, число кодов и сами коды.
  bool centerChanged = fresh || prev->dtcKind != v.dtcKind ||
                       prev->dtcCount != v.dtcCount;
  if (!centerChanged) {
    for (uint8_t i = 0; i < 4; i++)
      if (prev->dtcCodes[i] != v.dtcCodes[i]) centerChanged = true;
  }
  if (centerChanged) draw_diag_center(v);

  flushDirty();
}

// --- Экран «Об устройстве» -------------------------------------------------
// Данные устройства (название и модель), идентификация платы, дата сборки,
// состояние карты и кнопка WEB. Настройки правятся только в веб-форме.

// Что видно на About: строки платы/дисплея постоянны, а меняются карта и кнопка
// WEB (она же показывает состояние переключения радио).
struct AboutView {
  bool webOn = false;
  bool webBusy = false;
  bool webRequested = false;  // true — включаем, false — выключаем
  bool sdReady = false;
  char sdLabel[16] = {};
  char webLine[40] = {};      // SSID или "WEB DISABLED"
};

bool sameAboutView(const AboutView& a, const AboutView& b) {
  return a.webOn == b.webOn && a.webBusy == b.webBusy &&
         a.webRequested == b.webRequested && a.sdReady == b.sdReady &&
         strcmp(a.sdLabel, b.sdLabel) == 0 &&
         strcmp(a.webLine, b.webLine) == 0;
}

AboutView about_view() {
  AboutView v;
  v.webOn = web_is_enabled();
  v.webBusy = web_is_busy();
  v.webRequested = web_is_requested();
  v.sdReady = storage_sd_ready();
  snprintf(v.sdLabel, sizeof(v.sdLabel), "%s", storage_sd_label().c_str());
  snprintf(v.webLine, sizeof(v.webLine), "%s",
           v.webOn ? web_ap_ssid().c_str() : "WEB DISABLED");
  return v;
}

void draw_about_screen(const AboutView& v) {
  auto& d = g();
  screenHeader(d, "ABOUT", 34, 2);
  d.setTextColor(TFT_GREEN, TFT_BLACK);
  d.drawString("SmartDash", SCREEN_CENTER_X, 68, 2);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString(gSettings.model, SCREEN_CENTER_X, 96, 2);
  drawRule(d, 120);

  static const char* labels[] = {"BOARD", "DISPLAY", "BUILD", "STORAGE"};
  d.setTextDatum(middle_left);
  d.setTextColor(UI_SUBTLE, TFT_BLACK);
  for (int i = 0; i < 4; i++) d.drawString(labels[i], 58, 136 + i * 28, 1);
  d.setTextDatum(middle_right);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString("JC3636W518C", 302, 136, 1);
  d.drawString("360x360 ST77916", 302, 164, 1);
  d.drawString(__DATE__ " " __TIME__, 302, 192, 1);
  // Строка карты: без неё непонятно, почему журналы пустые. NO CARD — красный,
  // как и признак проблемы; рабочая карта — обычный белый.
  d.setTextColor(v.sdReady ? TFT_WHITE : 0xF800, TFT_BLACK);
  d.drawString(v.sdLabel, 302, 220, 1);

  drawRule(d, 244);
  d.setTextDatum(middle_center);
  d.setTextColor(UI_LABEL, TFT_BLACK);
  d.drawString(v.webLine, SCREEN_CENTER_X, 264, 1);

  // Единственный интерактивный элемент экрана: радио включается только по тапу.
  // Поднятие AP занимает сотни мс и делается в отдельной задаче, поэтому есть
  // промежуточное состояние — иначе кажется, что тап не сработал.
  const uint16_t btnBg =
      v.webBusy ? UI_BUSY_BG : (v.webOn ? UI_OK_BG : UI_DIM);
  d.fillRoundRect(WEB_BTN.x, WEB_BTN.y, WEB_BTN.w, WEB_BTN.h, 8, btnBg);
  d.setTextColor(v.webBusy ? TFT_BLACK : (v.webOn ? TFT_GREEN : TFT_BLACK), btnBg);
  const char* btnText =
      v.webBusy ? (v.webRequested ? "WEB STARTING..." : "WEB STOPPING...")
                : (v.webOn ? "WEB ON - TAP TO DISABLE" : "WEB OFF - TAP TO ENABLE");
  d.drawString(btnText, WEB_BTN.x + WEB_BTN.w / 2, WEB_BTN.y + WEB_BTN.h / 2, 1);

  drawSwipeHint(d, "SWIPE UP - BACK", 340);
  flush();
}

// Тап-зоны: на ELM — Scan/список, на Phone — Connect/Disconnect, на About —
// только кнопка WEB. Дашборд, Nav, Drag и Diag тапы игнорируют: навигация
// свайпом, а случайное касание не должно меняться радио. Листания уведомлений
// на Nav больше нет: экран показывает одну подсказку навигатора.
void handle_tap(int32_t x, int32_t y) {
  if (screen() == ui::Id::About) {
    if (WEB_BTN.contains(x, y)) {
      web_set_enabled(!web_is_enabled());
      // Кнопка рисуется по view: достаточно попросить экран собрать кадр заново,
      // и он сам увидит «WEB STARTING...» в этом же такте.
      ui::screen_for(ui::Id::About).invalidate();
    }
    return;
  }
  if (screen() == ui::Id::PhoneConnect)
  {
    const bool on = ancs_is_enabled();
    if (PHONE_BTN.contains(x, y))
    {
      if (on)
      {
        // «Disconnect» возвращает радио адаптеру: режим снимает подписки и
        // запускает обычный цикл ELM.
        ancs_set_enabled(false);
      }
      else
      {
        // «Connect» включает режим и подключается к сохранённому телефону из
        // NVS; если телефон не спарен — просто ждёт в рекламе.
        ancs_set_enabled(true);
        ancs_connect_saved();
      }
      // Кадр соберётся сам: экран сравнит view и увидит новый режим.
      ui::screen_for(ui::Id::PhoneConnect).invalidate();
    }
    return;
  }

  if (screen() != ui::Id::ElmConnect) return;

  if (ELM_SCAN_BTN.contains(x, y)) {
    if (elm_is_paused())
    {
      // Радио держит телефон: тап по Scan переключает обратно на ELM327.
      ancs_set_enabled(false);
      ui::screen_for(ui::Id::ElmConnect).invalidate();
      return;
    }
    connectTarget = "";
    elm_start_scan();
    // Текст статуса берётся из connectTarget и elm_status(): differ поймает
    // это сам, invalidate() нужен только чтобы список стёрся сразу.
    ui::screen_for(ui::Id::ElmConnect).invalidate();
    return;
  }
  // Подключённый адаптер показывается как информация: тапы по области списка
  // игнорируются. Для смены устройства есть кнопка Scan.
  if (elm_is_connected()) return;
  const int row = elm_list_row_at(x, y);
  if (row >= 0) {
    ElmScanEntry entries[ELM_LIST_COUNT];
    size_t n = elm_get_found(entries, ELM_LIST_COUNT);
    if (row < (int)n) {
      connectTarget = entries[row].address;
      elm_connect(connectTarget);
      ui::screen_for(ui::Id::ElmConnect).invalidate();
    }
  }
}

// Двойной тап по экрану замера: прервать заезд и вернуть автомат в ожидание
// холостых, не оставляя незавершённый CSV.
void resetDragRun() {
  storage_drag_reset();
  drag_begin();
  dragSampleSeen = false;
  elm_set_race_mode(elm_is_connected());
  lastDragState = drag_state();
  storage_log("DRAG RESET");
  // Кадр соберётся в этом же такте: poll_touch() идёт до вызова экрана в
  // ui_loop(), а invalidate() сдвигает отсчёт таймера и сбрасывает drawn-копию.
  ui::screen_for(ui::Id::Drag).invalidate();
}

// Удержание на экране поездки: палец больше TRIP_HOLD_MS в любой точке экрана
// сбрасывает счётчики. Отдельного тап-обработчика нет.
void resetTripRun() {
  trip_reset();
  // Кадр перерисуется в этом же такте: poll_touch() идёт до вызова экрана в
  // ui_loop(), а invalidate() заставляет его собрать view заново. Отдельный
  // немедленный кадр дал бы вторую полную передачу 252 КБ по QSPI.
  ui::screen_for(ui::Id::Trip).invalidate();
}

// Опрос CST816S. Свайп >=60 px за 1 с:
//   вверх с Dash — ELM Monitor, вниз с Dash — About;
//   вверх с Nav — Phone Monitor, вниз с Nav игнорируется;
//   вниз с ELM Monitor и Phone Monitor — назад, вверх с About — Dash;
//   влево — вперёд по карусели Dash → Trip → Drag → Diag → Nav → Dash, вправо — назад.
//   С Drag/Diag/Nav вертикальные свайпы игнорируются, на модалках карусели нет.
// Диагонали — тоже.
void poll_touch() {
  int32_t x = 0, y = 0;
  uint_fast8_t count = display_get().getTouch(&x, &y);

  if (count > 0) {
    if (!touch.pressed) {
      touch.pressed = true;
      touch.swipeHandled = false;
      touch.startX = x;
      touch.startY = y;
      touch.startedAt = millis();
    }
    touch.x = x;
    touch.y = y;

    // Определяем свайп сразу после превышения порога, пока палец ещё движется:
    // ожидание отпускания добавляет заметную задержку.
    if (!touch.swipeHandled) {
      int32_t dx = x - touch.startX;
      int32_t dy = y - touch.startY;
      int32_t adx = dx < 0 ? -dx : dx;
      int32_t ady = dy < 0 ? -dy : dy;
      uint32_t now = millis();
      // Новый переход не начинается, пока кадр едет: задний спрайт сейчас
      // наполовину виден, и подготовка в него была бы видна глазом.
      if (now - touch.startedAt < 1000 && now - touch.lastClick > 150 &&
          carousel.phase == CarouselAnim::Phase::Idle) {
        ui::Id target = screen();
        bool vertical = ady >= SWIPE_MIN_PX && ady > adx * SWIPE_RATIO;
        bool horizontal = adx >= SWIPE_MIN_PX && adx > ady * SWIPE_RATIO &&
                          screen() != ui::Id::ElmConnect && screen() != ui::Id::About &&
                          screen() != ui::Id::PhoneConnect;

        if (vertical && dy < 0 && screen() == ui::Id::Dash) {
          target = ui::Id::ElmConnect;
        } else if (vertical && dy > 0 && screen() == ui::Id::Dash) {
          target = ui::Id::About;
        }
        else if (vertical && dy < 0 && screen() == ui::Id::Nav)
        {
          target = ui::Id::PhoneConnect;
        }
        else if (vertical && dy < 0 && screen() == ui::Id::About)
        {
          target = ui::Id::Dash;
        }
        else if (vertical && dy > 0 && screen() == ui::Id::ElmConnect)
        {
          target = screenState.elmReturn;
        }
        else if (vertical && dy > 0 && screen() == ui::Id::PhoneConnect)
        {
          target = screenState.phoneReturn;
        }
        else if (horizontal)
        {
          // Свайп влево (dx < 0) листает карусель вперёд, вправо — назад.
          target = carouselMainScreen(screen(), dx < 0);
        }

        if (target != screen()) {
          touch.swipeHandled = true;
          touch.lastClick = now;
          SD_LOG("[UI] swipe %d,%d -> screen %d\n", (int)dx, (int)dy, (int)target);
          // Переход внутри карусели проигрывается анимацией: кадр едет вбок.
          // Если анимация для этого перехода не положена (модальный экран,
          // About), экран меняется сразу.
          const int dir = dx < 0 ? 1 : -1;  // влево — следующий приезжает справа
          if (!carouselBegin(screen(), target, dir)) {
            switchScreen(target);
          }
        }
      }
    }
    return;
  }

  if (!touch.pressed) return;
  touch.pressed = false;

  if (touch.swipeHandled) return;

  uint32_t now = millis();
  int32_t dx = touch.x - touch.startX;
  int32_t dy = touch.y - touch.startY;
  int32_t adx = dx < 0 ? -dx : dx;
  int32_t ady = dy < 0 ? -dy : dy;

  const bool isTap = now - touch.startedAt < 800 && adx < TAP_MAX_SHIFT &&
                     ady < TAP_MAX_SHIFT;
  // Двойной тап распознаётся по паре подряд идущих тапов не дальше 400 мс и
  // в той же половине экрана. Серию собирает только Drag (сброс замера): на
  // остальных экранах тап одиночный.
  const bool secondTap = touch.lastTapAt && now - touch.lastTapAt <= 400;
  // Удержание на Trip. Сброс выполняется на отпускании, а не в момент порога:
  // так палец сначала видит подсказку RELEASE NOW, а увести палец в сторону до
  // отпускания — значит передумать. Условие пересчитывается по конечному
  // положению пальца, поэтому «отмена» работает буквально.
  if (screen() == ui::Id::Trip && now - touch.startedAt >= TRIP_HOLD_MS &&
      adx < TRIP_HOLD_SHIFT && ady < TRIP_HOLD_SHIFT) {
    // Касание не должно заодно засчитаться тапом и попасть в серию двойных.
    touch.lastTapAt = 0;
    touch.lastClick = now;
    SD_LOGln("[UI] trip reset (hold)");
    resetTripRun();
    return;
  }
  if (isTap && screen() != ui::Id::Drag) touch.lastTapAt = 0;
  if (isTap && screen() == ui::Id::Drag && secondTap) {
    // Второй тап за 400 мс — сброс замера. Третий не продолжает серию.
    touch.lastTapAt = 0;
    touch.lastClick = now;
    SD_LOGln("[UI] drag reset (double tap)");
    resetDragRun();
    return;
  }
  if (isTap) touch.lastTapAt = now;
  if (isTap && now - touch.lastClick > 250) {
    touch.lastClick = now;
    SD_LOG("[UI] tap %d,%d\n", (int)touch.x, (int)touch.y);
    handle_tap(touch.x, touch.y);
  }
}

// Пин BOOT — резервная кнопка: с модального экрана (ELM/About) уходит
// на дашборд, иначе делает один шаг вперёд по карусели
// (Dash→Trip→Drag→Diag→Nav→Dash).
void poll_button() {
  static bool last = true;
  bool level = digitalRead(BTN_PIN) == LOW;
  if (level && !last && millis() - touch.lastClick > 250) {
    touch.lastClick = millis();
    SD_LOGln("[UI] button press");
    bool modal = screen() == ui::Id::ElmConnect || screen() == ui::Id::About ||
                 screen() == ui::Id::PhoneConnect;
    ui::Id target = modal ? ui::Id::Dash : otherMainScreen(screen());
    switchScreen(target);
  }
  last = level;
}

// --- Анимация карусели -----------------------------------------------------
// Переход проигрывается после того, как свайп распознан: кадр уезжает вбок за
// 220 мс, следующий приезжает на его место. Пока кадр смещён, панель
// собирается из двух спрайтов: переднего (уезжающий экран) и заднего
// (приезжающий). Шов идёт по offset, и каждый спрайт выводится только своей
// видимой половиной.
//
// Задний экран готовится целиком до начала движения: иначе второй экран
// пришлось бы рисовать уже на глазах.

// Собрать сдвинутый кадр: механика двух спрайтов и обрезка видимых половин
// живёт в композиторе (ui_compositor.cpp). Здесь остаётся только текущее
// смещение анимации.
void carouselDraw() { ui::carousel_blit(display_get(), carousel.offset); }

// Сбросить состояние отрисовки: следующий кадр соберётся с нуля. Вызывается
// перед отрисовкой кадра в задний спрайт и после обмена спрайтов: экраны
// перестают «знать», что нарисовано, потому что рисуют уже в другом буфере.
void resetDrawCaches() {
  // Полоса точек больше не описывает панель: экран будет собран заново.
  hideBusyLine();
  for (uint8_t i = 0; i < (uint8_t)ui::Id::Count; i++)
    ui::screen_for((ui::Id)i).invalidate();
}

// Вход на экран кроме отрисовки включает побочные эффекты: Drag начинает замер
// и включает race-режим, Diag включает опрос DTC. Такие кадры нельзя держать
// в кэше заднего спрайта: повторный вход обязан выполнить эффекты заново.
bool screenHasEntryEffects(ui::Id s) { return ui::screen_for(s).entryEffects(); }

// Подготовить второй экран в заднем спрайте. Состояние экрана не меняется:
// рисуем «как будто» мы уже на нём. Кэши виджетов при этом портятся (draw_*
// пишут в них то, что попало в задний спрайт), поэтому перед отрисовкой их
// сбрасывают, а после — сбрасывают ещё раз, уже под передний.
void carouselPrepare(ui::Id to) {
  if (!ui::compositor_ready()) return;
  carousel.backDrawn = false;
  // Кадр уже лежит в заднем спрайте (обратный свайп после предыдущего) — он
  // снят с этого же экрана и не устарел, если прошло немного времени.
  // Перерисовка Dash стоит 41 мс, и делать её на старте анимации незачем.
  // Экраны с побочными эффектами входа кэшировать нельзя.
  if (!screenHasEntryEffects(to) && carousel.backValid && carousel.backScreen == to &&
      millis() - carousel.backAt <= CAROUSEL_CACHE_MS) {
    return;
  }
  resetDrawCaches();

  // Кадр собирается в задний спрайт и молчит: flush()/flushDirty() из draw_*
  // на панель не попадут, её выведет carouselDraw() после подготовки.
  ui::begin_frame(ui::back_canvas(), true, true);
  drawScreenFrame(to);
  ui::target_front();
  carousel.backDrawn = true;
  if (!screenHasEntryEffects(to)) {
    carousel.backValid = true;
    carousel.backScreen = to;
    carousel.backAt = millis();
  } else {
    // Готовый кадр есть, но повторно войти на экран без эффектов нельзя.
    carousel.backValid = false;
  }
}

// Начать переход. Возвращает false, если анимация для этого перехода не
// положена: крутится только карусель (Dash, Trip, Drag, Diag, Nav); модальные
// экраны и About едут вбок.
bool carouselBegin(ui::Id from, ui::Id to, int dir) {
  if (!ui::screen_for(from).inCarousel() || !ui::screen_for(to).inCarousel() ||
      !ui::compositor_ready())
    return false;

  // Сначала побочные эффекты ухода со старого экрана, потом отрисовка нового:
  // иначе drag_cancel() снял бы режим race уже после того, как Diag его включил.
  applyScreenState(to, false);
  carouselPrepare(to);
  carousel.from = from;
  carousel.to = to;
  carousel.dir = dir;
  carousel.offset = 0;
  carousel.lastDrawn = 0;
  carousel.moveStart = millis();
  carousel.phase = CarouselAnim::Phase::Moving;
  return true;
}

// Шаг анимации перехода. Возвращает true, пока кадр ещё едет.
bool carouselStep() {
  if (carousel.phase != CarouselAnim::Phase::Moving) return false;
  const uint32_t now = millis();
  const uint32_t dt = now - carousel.moveStart;
  const int32_t target = carousel.dir > 0 ? -SCREEN_WIDTH : SCREEN_WIDTH;
  if (dt >= CAROUSEL_MOVE_MS) {
    carousel.offset = target;
  } else {
    // ease-in-out: трогается мягко и так же мягко встаёт на место. Линейный
    // проезд на 360 px читается как рывок в начале и удар в конце.
    const float t = (float)dt / (float)CAROUSEL_MOVE_MS;
    const float k = t < 0.5f ? 2.0f * t * t
                             : 1.0f - 2.0f * (1.0f - t) * (1.0f - t);
    carousel.offset = (int32_t)lroundf((float)target * k);
  }

  if (carousel.offset == target) {
    // Доехали. Меняем спрайты местами: приезжавший экран становится передним,
    // и обычный путь снова работает без швов.
    ui::swap_canvases();
    carousel.offset = 0;
    carouselDraw();          // показать новый экран целиком
    // В заднем спрайте остался кадр, с которого уехали: обратный свайп покажет
    // его без подготовки. Свежесть отсчитываем отсюда.
    // Экраны с побочными эффектами входа кэшировать нельзя: повторный вход в
    // Drag обязан снова вызвать drag_begin().
    carousel.backScreen = carousel.from;
    carousel.backValid = !screenHasEntryEffects(carousel.from);
    carousel.backAt = now;
    // Кэши описывают задний экран, только если его перерисовывали. При
    // попадании в кэш они относятся к уехавшему экрану, который стал задним,
    // поэтому кэши сбрасываются, чтобы передний перерисовался.
    if (!carousel.backDrawn) resetDrawCaches();
    carousel.backDrawn = false;
    carousel.phase = CarouselAnim::Phase::Idle;
    return false;
  }

  // Кадр выводим только при заметном сдвиге, а не каждый такт: два обрезанных
  // вывода стоят ~18 мс, и на такте 2 мс это съело бы всю UI-задачу.
  if (carousel.offset != carousel.lastDrawn) {
    carousel.lastDrawn = carousel.offset;
    carouselDraw();
  }
  return true;
}

// Нарисовать кадр одного экрана в текущий спрайт. Анимации карусели нужно
// нарисовать второй экран заранее, в задний спрайт, ещё до начала движения.
// Побочных эффектов входа здесь больше нет: их выполняет enter() при переходе.
// tick() вызывается, потому что экран рисует не «живое состояние», а свою view:
// без сборки кадр взялся бы из прошлого захода или из нулей. Снимка нет —
// haveSample = false, поэтому автомат замера этот вызов не сдвинет.
void drawScreenFrame(ui::Id s) {
  const ui::Frame frame{cur, false, millis()};
  ui::Screen& scr = ui::screen_for(s);
  scr.tick(frame);
  scr.frame(frame);
}

// Побочные эффекты перехода и сброс кэшей — без отрисовки: анимация карусели
// применяет состояние отдельно от рисования кадра, а вход на экран (drag_begin,
// режимы ELM) выполняется один раз и в известном порядке.
// Порядок важен: leave(prev) → enter(next) → подготовка кадра. Иначе
// drag_cancel() снял бы режим race уже после того, как Diag его включил.
void applyScreenState(ui::Id next, bool resetCaches) {
  if (screen() == next) return;
  const ui::Id prev = screen();
  if (next == ui::Id::ElmConnect) screenState.elmReturn = prev;
  if (next == ui::Id::PhoneConnect) screenState.phoneReturn = prev;
  screenState.cur = next;
  // Серия двойного тапа живёт внутри одного экрана: тап, которым ушли с Drag,
  // не должен «доклеиться» к тапу на About или ELM.
  touch.lastTapAt = 0;

  ui::screen_for(prev).leave(next);
  ui::screen_for(next).enter(prev);

  if (!resetCaches) return;
  resetDrawCaches();
}

// Сбросить анимацию, если она шла: спрайты и состояние экрана должны совпадать.
void carouselCancel() {
  carousel.phase = CarouselAnim::Phase::Idle;
  carousel.offset = 0;
  carousel.lastDrawn = 0;
}

void switchScreen(ui::Id next) {
  if (screen() == next) return;
  carouselCancel();
  applyScreenState(next, true);
  drawScreenFrame(screen());
}

// --- Экраны ----------------------------------------------------------------
// Каждый экран держит свою view (то, что видно) и нарисованную копию. view
// собирается в tick(), frame() сравнивает её с нарисованной и красит разницу;
// нет разницы — нет и кадра. Классы зовут draw_*(), принимающие view.
//
// tick() получает каждый такт: экран замера обязан видеть сэмплы и в те такты,
// когда кадр не выводится, иначе таймер и отметки скорости «замрут». Тяжёлые
// экраны (ELM, Phone, About) собирают view по дешёвому ключу, а не каждый такт.

class DashScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Dash; }
  // Пока идёт стартовая анимация, кадр собирается целиком: виджеты мигают
  // поверх полного кадра, и кусками было бы дороже.
  bool allowsPartial() const override { return sweep_done; }
  void invalidate() override { drawnValid_ = false; }
  void tick(const ui::Frame& f) override {
    // Сглаживание идёт каждый такт, а не только по новым снимкам: иначе
    // стрелка дёргалась бы на «пропущенных» тактах.
    view_ = dash_view(f.now, !drawnValid_);
  }
  void frame(const ui::Frame&) override {
    // Ничего не изменилось — кадр не выводится вовсе. Разница по одному полю
    // (например, точке статуса) уже перерисовывается кусками внутри.
    if (drawnValid_ && sameDashView(drawn_, view_)) return;
    draw_dash_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  DashView view_{};
  DashView drawn_{};
  bool drawnValid_ = false;
};

class TripScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Trip; }
  void invalidate() override { drawnValid_ = false; }
  void tick(const ui::Frame&) override {
    // Подсказка сброса меняется по времени удержания, поэтому view строится на
    // каждом такте, а не только когда пришёл снимок.
    view_ = trip_view(trip_stats(), tripHoldState());
  }
  void frame(const ui::Frame&) override {
    // Перерисовка по изменению видимого изображения, а не по таймеру.
    if (drawnValid_ && sameTripView(drawn_, view_)) return;
    draw_trip_screen(view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  TripView view_{};    // что видно сейчас
  TripView drawn_{};   // что нарисовано: compare и paint говорят об одном
  bool drawnValid_ = false;
};

class DragScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Drag; }
  bool entryEffects() const override { return true; }
  void enter(ui::Id) override {
    drag_begin();
    dragSampleSeen = false;
    elm_set_race_mode(elm_is_connected());
    lastDragState = drag_state();
    lastDragDraw = millis();
    drawnValid_ = false;
  }
  void leave(ui::Id) override {
    // Уходим с экрана посреди заезда: закрываем CSV и сохраняем итог.
    const DragState st = drag_state();
    if (st == DragState::Armed || st == DragState::Running) {
      storage_drag_finish(0, "", true, "Cancelled");
      const String line = drag_serialize(drag_result());
      storage_save_drag_last(line);
      storage_log("DRAG %s,CANCELLED", line.c_str());
    }
    drag_cancel();
    elm_set_race_mode(false);
    dragSampleSeen = false;
    drawnValid_ = false;
  }
  void invalidate() override {
    drawnValid_ = false;
    // Сброс замера (двойной тап) обязан отразиться в этом же такте: ограничение
    // 100 мс только уменьшает частоту кадров в Running, откладывать сброс ему
    // нечего.
    lastDragDraw = millis() - repaintMs();
  }
  // Частота кадра в Running: таймер тикает каждые 10 мс, но таблица и
  // сегментная строка дороже differ по прямоугольникам, поэтому строку
  // обновляем не чаще 100 мс. Вне Running кадр нужен только при смене картинки.
  static constexpr uint32_t repaintMs() { return 100; }

  void tick(const ui::Frame& f) override;
  void frame(const ui::Frame& f) override {
    if (drawnValid_) {
      // Ничего не изменилось: кадр не нужен вовсе.
      if (sameDragView(drawn_, view_)) return;
      // Пока автомат ведёт заезд, таблица и строка времени обновляются не чаще
      // 100 мс: каждый сэмпл меняет только доли секунды.
      if (drag_state() == DragState::Running &&
          f.now - lastDragDraw < repaintMs())
        return;
    }
    lastDragDraw = f.now;
    draw_drag_screen(view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  DragView view_{};
  DragView drawn_{};
  bool drawnValid_ = false;
};

class DiagScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Diag; }
  bool entryEffects() const override { return true; }
  void enter(ui::Id) override {
    // Race и diag взаимно исключаются в elmTask: race важнее для замера.
    elm_set_diag_mode(true);
    // В спрайте лежит предыдущий экран, поэтому следующий кадр собирается с
    // нуля: статика и все значения, иначе секторы лягут на чужие пиксели.
    drawnValid_ = false;
  }
  void leave(ui::Id) override {
    // DTC опрашивается только пока экран открыт; уходя, сбрасываем список.
    elm_set_diag_mode(false);
    // Кадр в спрайте устарел: вернувшись, экран обязан собраться заново.
    drawnValid_ = false;
  }
  void invalidate() override { drawnValid_ = false; }
  void tick(const ui::Frame&) override {
    // Держим флаг включённым: если ELM инициализировался уже после входа на
    // экран, профиль применится на ближайшем такте elmTask.
    elm_set_diag_mode(true);
    // Снимок OBD приходит не каждый такт, поэтому view строится и здесь.
    view_ = diag_view();
  }
  void frame(const ui::Frame&) override {
    // Полный кадр по расписанию не нужен: изменения находит сравнение view, а
    // DTC входит в view, поэтому новый код перерисует центр сразу.
    if (drawnValid_ && sameDiagView(drawn_, view_)) return;
    draw_diag_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  DiagView view_{};    // что видно сейчас
  DiagView drawn_{};   // что нарисовано: compare и paint говорят об одном
  bool drawnValid_ = false;
};

// Экраны телефона и ELM Monitor обновляются при изменении view, а не по
// таймеру: точки «идёт попытка» стали полем view, а полный кадр здесь стоит
// ~50 мс, поэтому по расписанию его собирать незачем. Период ниже — частота
// пересборки view (RSSI и список скана), а не кадра: кадр по-прежнему только
// когда картинка изменилась.
constexpr uint32_t ELM_REFRESH_MS = 600;
class ElmScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::ElmConnect; }
  bool inCarousel() const override { return false; }
  bool entryEffects() const override { return true; }
  void enter(ui::Id) override {
    connectTarget = "";
    drawnValid_ = false;
    // Строка статуса могла содержать адрес прошлой цели: view нужно собрать заново.
    built_ = false;
    // RSSI живого линка опрашиваем только пока экран открыт: HCI-команда встаёт
    // в очередь рядом с запросами OBD и на главном экране лишняя. Поиск и
    // подключение живут в elmTask и продолжаются при любой навигации: открытие
    // экрана не сбрасывает состояние сканера.
    elm_set_rssi_watch(true);
  }
  void leave(ui::Id) override {
    // Уровень сигнала нужен только на этом экране.
    elm_set_rssi_watch(false);
    drawnValid_ = false;
    built_ = false;
  }
  void invalidate() override {
    drawnValid_ = false;
    built_ = false;
  }
  void tick(const ui::Frame& f) override {
    // Дешёвый ключ, как у Nav: сборка ElmView тянет снимок списка под
    // portENTER_CRITICAL и собирает String для статуса, а tick() зовётся сотни
    // раз в секунду. Пересобираем по смене статуса/линка/фазы, раз в секунду
    // (время линка) и раз в ELM_REFRESH_MS — чтобы поймать RSSI и новые
    // устройства в списке скана. Это прежняя частота кадра на этом экране.
    const ElmStatus st = elm_status();
    const bool linked = elm_is_connected();
    const bool holds = elm_is_paused();
    const int8_t phase =
        (!linked && !holds && elm_busy(st)) ? busyDotPhase(f.now) : -1;
    const uint32_t upSec = linked ? f.now / 1000 : 0;
    if (built_ && st == status_ && linked == linked_ && holds == holds_ &&
        upSec == upSec_ && f.now - builtAt_ < ELM_REFRESH_MS) {
      // Изменилась только фаза точек: список скана и данные линка не трогаем.
      view_.dotPhase = phase;
      dotPhase_ = phase;
      return;
    }
    view_ = elm_view(f.now);
    built_ = true;
    builtAt_ = f.now;
    status_ = st;
    linked_ = linked;
    holds_ = holds;
    dotPhase_ = phase;
    upSec_ = upSec;
  }
  void frame(const ui::Frame&) override {
    if (drawnValid_ && sameElmView(drawn_, view_)) return;
    draw_elm_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  ElmView view_{};
  ElmView drawn_{};
  bool drawnValid_ = false;
  bool built_ = false;
  uint32_t builtAt_ = 0;
  ElmStatus status_ = ElmStatus::Idle;
  bool linked_ = false;
  bool holds_ = false;
  int8_t dotPhase_ = -1;
  uint32_t upSec_ = 0;
};

class NavScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Nav; }
  void invalidate() override { drawnValid_ = false; }
  void leave(ui::Id) override {
    // Состояния листания больше нет: экран каждый раз собирается заново по
    // текущей подсказке, а кэш кадра при возврате не нужен.
    drawnValid_ = false;
    built_ = false;
  }
  void tick(const ui::Frame& f) override {
    // View строится не каждый такт: tick() зовётся сотни раз в секунду, а
    // подсказка меняется не чаще раза в секунду. Дешёвый ключ — версия
    // подсказки (растёт на каждый принятый пакет и на её сброс) и состояние линка.
    const AncsStatus st = ancs_status();
    AncsPhoneInfo info;
    const bool linked = ancs_get_connected(info);
    const uint32_t gver = nav_version();
    // Фаза точек меняется сама по времени, поэтому её тоже надо заметить, иначе
    // полоса «PHONE» замрёт. Сама фаза — дешёвое поле: если изменилась только
    // она, копировать поля подсказки заново незачем.
    const int8_t phase =
        (!linked && st != AncsStatus::Off) ? busyDotPhase(f.now) : -1;
    // Возраст подсказки — тоже часть картинки (цифры гаснут), поэтому раз в
    // NAV_STALE_MS/8 view пересобирается даже без новых пакетов: сравнение с
    // drawn_ тогда само заметит переход «живое → устаревшее».
    const bool staleTick = (f.now - staleCheckedAt_) >= NAV_STALE_MS / 8;
    if (built_ && !staleTick && gver == guideVer_ && st == status_ && linked == linked_) {
      view_.dotPhase = phase;
      dotPhase_ = phase;
      return;
    }
    staleCheckedAt_ = f.now;
    view_ = nav_view(f.now);
    built_ = true;
    guideVer_ = gver;
    status_ = st;
    linked_ = linked;
    dotPhase_ = phase;
  }
  // Перерисовка по изменению изображения, а не по таймеру: подсказка и статус
  // входят в view, поэтому differ видит их сам.
  void frame(const ui::Frame&) override {
    if (drawnValid_ && sameNavView(drawn_, view_)) return;
    draw_nav_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  NavView view_{};
  NavView drawn_{};
  bool drawnValid_ = false;
  bool built_ = false;  // view_ собран хотя бы раз
  uint32_t guideVer_ = 0;
  AncsStatus status_ = AncsStatus::Off;
  bool linked_ = false;
  uint32_t staleCheckedAt_ = 0;
  int8_t dotPhase_ = -1;
};

class PhoneScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::PhoneConnect; }
  bool inCarousel() const override { return false; }
  void invalidate() override {
    drawnValid_ = false;
    built_ = false;
  }
  void tick(const ui::Frame& f) override {
    // Те же дешёвые ворота, что у Elm: phone_view() транслитерирует имя и берёт
    // снимок ANCS, а tick() зовётся сотни раз в секунду. Ключ — статус, линк,
    // режим и версия уведомлений + время линка раз в секунду.
    const AncsStatus st = ancs_status();
    const bool on = ancs_is_enabled();
    const uint32_t ver = ancs_notes_version();
    const int8_t phase = (on && st != AncsStatus::Linked && ancs_busy(st))
                             ? busyDotPhase(f.now)
                             : -1;
    const uint32_t upSec = f.now / 1000;
    if (built_ && st == status_ && on == on_ && ver == ver_ && upSec == upSec_) {
      // Изменилась только фаза точек: имя и снимок ANCS переспрашивать не надо.
      view_.dotPhase = phase;
      dotPhase_ = phase;
      return;
    }
    view_ = phone_view(f.now);
    built_ = true;
    status_ = st;
    on_ = on;
    ver_ = ver;
    dotPhase_ = phase;
    upSec_ = upSec;
  }
  void frame(const ui::Frame&) override {
    if (drawnValid_ && samePhoneView(drawn_, view_)) return;
    draw_phone_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  PhoneView view_{};
  PhoneView drawn_{};
  bool drawnValid_ = false;
  bool built_ = false;
  AncsStatus status_ = AncsStatus::Off;
  bool on_ = false;
  uint32_t ver_ = 0;
  int8_t dotPhase_ = -1;
  uint32_t upSec_ = 0;
};

// About — событийный экран, но и он собирается по view: строки STORAGE и кнопки
// WEB меняются без действий пользователя (карта, старт/стоп радио). Период —
// только частота пересборки view: кадр выводится, когда картинка изменилась.
constexpr uint32_t ABOUT_REFRESH_MS = 1000;

class AboutScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::About; }
  bool inCarousel() const override { return false; }
  void invalidate() override {
    drawnValid_ = false;
    built_ = false;  // тап по кнопке WEB должен отразиться сразу
  }
  void tick(const ui::Frame& f) override {
    // about_view() зовёт storage_sd_label() (SD_MMC.cardSize()) и собирает две
    // строки. Карта и радио меняются редко, а тап по кнопке сам инвалидирует
    // экран, поэтому пересобираем view по смене дешёвых признаков, а не каждый
    // такт.
    const bool webOn = web_is_enabled();
    const bool webBusy = web_is_busy();
    const bool sd = storage_sd_ready();
    if (built_ && webOn == webOn_ && webBusy == webBusy_ && sd == sd_ &&
        f.now - builtAt_ < ABOUT_REFRESH_MS)
      return;
    view_ = about_view();
    built_ = true;
    builtAt_ = f.now;
    webOn_ = webOn;
    webBusy_ = webBusy;
    sd_ = sd;
  }
  void frame(const ui::Frame&) override {
    if (drawnValid_ && sameAboutView(drawn_, view_)) return;
    draw_about_screen(view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  AboutView view_{};
  AboutView drawn_{};
  bool drawnValid_ = false;
  bool built_ = false;
  uint32_t builtAt_ = 0;
  bool webOn_ = false;
  bool webBusy_ = false;
  bool sd_ = false;
};

void DragScreen::tick(const ui::Frame& f) {
  // Профиль опроса следует за подключением: если ELM инициализировался уже
  // после входа на Drag, флаг race-mode иначе остался бы выключенным.
  elm_set_race_mode(true);
  // Экран замера работает только с реальными снимками (ELM или тест через
  // USB Serial): без данных автомат не двигается.
  if (f.haveSample && f.sample.t_ms != 0) {
    const VehicleSample& s = f.sample;
    dragSampleSeen = true;
    // Только новый снимок: повторная подача того же t_ms не двигает автомат
    // (время холостых не накапливается и пересечения отметок не считаются).
    const DragState before = drag_state();
    // «Есть связь» для автомата замера — по фасаду ELM, а не по снимку:
    // снимок с нулевыми значениями приходит и при живом линке, и наоборот.
    drag_feed(s.t_ms, s.rpm, s.speed_kmh, elm_is_connected() || sim_is_active());
    // Все сэмплы от Armed до финиша идут в отдельный CSV заезда; в общий
    // ELM-журнал попадает только итог.
    if (before == DragState::Armed || before == DragState::Running) {
      storage_drag_sample(s.t_ms, s.t_tx_ms, s.t_rx_ms, s.rpm, s.speed_kmh,
                          before == DragState::Armed ? "ARM" : "RUN");
    }
  }

  DragState st = drag_state();
  if (st != lastDragState) {
    if (st == DragState::Armed && lastDragState == DragState::Waiting) {
      storage_drag_begin(drag_result().target, f.sample.t_ms);
    }
    if (st == DragState::Aborted && drag_result().abort == DragAbort::NoLaunch) {
      // Разгазовка на месте: ни одной отметки не пройдено. Удаляем начатый
      // CSV и возвращаемся к ожиданию холостых без записи в NVS и журнал.
      storage_drag_reset();
      drag_begin();
      dragSampleSeen = false;
      st = drag_state();
    } else if (st == DragState::Finished || st == DragState::Aborted) {
      DragResult r = drag_result();
      String splits;
      for (int i = 0; i < DRAG_MAX_SPLITS; i++) {
        if (i) splits += "|";
        splits += r.has[i] ? String(r.split_cs[i]) : String("-1");
      }
      storage_drag_finish(r.total_cs, splits.c_str(), st == DragState::Aborted,
                          drag_abort_text(r.abort));
      saveDragResult();
    }
    lastDragState = st;
    // Кадр соберётся в этом же такте: differ увидит новый state в view.
    lastDragDraw = f.now - repaintMs();
  }

  // View строится после подачи сэмпла: таймер и отметки должны отражать тот
  // снимок, который автомат только что принял.
  view_ = drag_view();
}

}  // namespace

// Таблица экранов. Порядок обязан совпадать с ui::Id: static_assert ниже не даст
// им разъехаться, а обращение идёт по индексу, без поиска.
namespace ui {
namespace {

DashScreen dashScreen;
TripScreen tripScreen;
DragScreen dragScreen;
DiagScreen diagScreen;
NavScreen navScreen;
AboutScreen aboutScreen;
ElmScreen elmScreen;
PhoneScreen phoneScreen;

ui::Screen* const kScreens[] = {
    &dashScreen, &tripScreen, &dragScreen, &diagScreen,
    &navScreen, &aboutScreen, &elmScreen, &phoneScreen,
};

}  // namespace

static_assert(sizeof(kScreens) / sizeof(kScreens[0]) == (size_t)Id::Count,
              "таблица экранов должна совпадать с ui::Id");

ui::Screen& screen_for(Id id) { return *kScreens[(size_t)id]; }

}  // namespace ui

// Выделить спрайт и сбросить экраны, чтобы первый же кадр собрался с нуля.
void ui_init() {
  pinMode(BTN_PIN, INPUT_PULLUP);
  apply_rotation();  // первый кадр рисуется в нужной ориентации
  ui::compositor_init();

  cur = {};
  ui::drop_frame();
  last_sweep_ms = millis();
  sweep_step = 0;
  sweep_done = !gSettings.bootAnim;
  if (sweep_done) {
    // Анимация отключена: сразу показываем нули.
    cur.rpm = 0;
    cur.speed_kmh = 0;
    cur.coolant_c = 0;
    cur.volt = 0.0f;
  }
  settingsRedrawPending = false;
  lastDragState = DragState::Disabled;
  dragSampleSeen = false;
  // Все экраны начинают с чистого листа: в спрайтах ещё ничего нет.
  for (uint8_t i = 0; i < (uint8_t)ui::Id::Count; i++)
    ui::screen_for((ui::Id)i).invalidate();
}

// Веб-форма сохранила новые значения. Обработка идёт в ui_loop(), чтобы не
// рисовать из обработчика HTTP и не гнать полный кадр на каждое поле формы.
void ui_settings_changed() { settingsRedrawPending = true; }

void ui_web_state_changed() { ui::screen_for(ui::Id::About).invalidate(); }

// Основной тик UI. Порядок важен: сначала ввод может сменить экран, затем
// отрисовывается активный. Данные от реального ELM останавливают анимацию.
void ui_loop() {
  uint32_t now = millis();
  uint32_t t = micros();

  // Настройки пришли из веба: сбрасываем кэши виджетов и статики дашборда.
  // Полный кадр нужен, потому что изменились риски и зоны дуги.
  if (settingsRedrawPending) {
    settingsRedrawPending = false;
    apply_rotation();
    ui::request_full_frame();
    // Выключение анимации действует сразу, включение — после перезагрузки.
    if (!gSettings.bootAnim) sweep_done = true;
    // Изменились шкала, зоны дуги и подписи: перерисоваться обязан любой экран,
    // а не только тот, что открыт сейчас.
    for (uint8_t i = 0; i < (uint8_t)ui::Id::Count; i++)
      ui::screen_for((ui::Id)i).invalidate();
  }
  perf_add(PERF_UI_SETUP, micros() - t);

  // Тестовый режим имитирует подключённый адаптер: стартовая анимация
  // останавливается, индикатор "ELM OK" загорается.
  const bool sim = sim_is_active();
  const bool connected = elm_is_connected() || sim;

  // Забираем новый снимок до обработки ввода: экран замера получит сэмпл с
  // таймштампом, а дашборд — актуальные значения. Источник у снимка свой, но
  // канал один: sim публикует в ту же почту, что и elmTask, поэтому тестовый и
  // живой поток проходят через один и тот же код UI.
  VehicleSample sample;
  bool haveSample = vehicle_take(sample);
  if (haveSample) {
    cur = sample;
    // Поездка копится непрерывно, независимо от открытого экрана. Расход
    // приходит редко (раз в 5 с, медленный слот), флаг hasFuel отделяет «PID не
    // поддерживается» от честного нуля. Состояние линка — из фасада ELM, а не
    // из снимка: снимок приходит и тогда, когда связь только что пропала.
    trip_feed(cur.t_ms, cur.speed_kmh, cur.rpm, cur.coolant_c, cur.volt, connected,
              cur.fuel_lph, cur.hasFuel, cur.fuel_ms,
              cur.engine_load, cur.hasLoad, cur.load_ms);
  }
  // Раз в 30 с счётчики уходят в NVS: писать пробег в флеш чаще нельзя.
  trip_tick(now);

  // Подсказка навигатора собирается из кольца уведомлений ANCS здесь же, в
  // UI-задаче: разбор идёт только при смене версии кольца, поэтому в тихие
  // такты это одно сравнение. lib/ancs о формате пакета ничего не знает.
  nav_track(now);

  t = micros();
  const ui::Id screenBeforeInput = screen();
  poll_touch();
  poll_button();
  // Радио у телефона («ELM OFF»): Trip, Drag и Diag без OBD бессмысленны, а
  // свайпами обратно на них не попасть. Если экран открыт в этот момент, уводим
  // его на Dash.
  if (radioHeldByPhone() && (screen() == ui::Id::Trip || screen() == ui::Id::Drag ||
                             screen() == ui::Id::Diag)) {
    storage_log("UI screen: phone holds radio, leave %s",
                screen() == ui::Id::Trip ? "trip"
                                         : (screen() == ui::Id::Drag ? "drag" : "diag"));
    switchScreen(ui::Id::Dash);
  }
  perf_add(PERF_UI_INPUT, micros() - t);

  t = micros();
  // Снимок взят до обработки ввода. На входе в Drag он ещё с дашборда: такой
  // сэмпл мог бы сразу прервать замер (ELM LOST) или испортить интерполяцию.
  if (screen() == ui::Id::Drag && screenBeforeInput != ui::Id::Drag) haveSample = false;

  // Подключившийся ELM прерывает анимацию: дальше значения приходят из OBD.
  // Отмечаем конец анимации, чтобы вернуться к частичному выводу кадра.
  if (connected && !sweep_done) sweep_done = true;

  // На Drag, Diag и Trip стартовая анимация не нужна: там свои данные или ELM.
  if (screen() != ui::Id::Drag && screen() != ui::Id::Diag && screen() != ui::Id::Trip &&
      !connected && !sweep_done &&
      now - last_sweep_ms >= SWEEP_INTERVAL_MS) {
    last_sweep_ms = now;

    int s = sweep_step;
    int half = SWEEP_STEPS / 2;

    // RPM: 0 -> текущий максимум шкалы -> 0.
    cur.rpm = (s <= half) ? (gSettings.rpmMax * s / half)
                          : (gSettings.rpmMax * (SWEEP_STEPS - s) / half);
    // Скорость: 99 -> 0.
    cur.speed_kmh = 99 * (SWEEP_STEPS - s) / SWEEP_STEPS;
    // Температура: 99 -> 0 шагами по 5 градусов.
    cur.coolant_c = 99 - min(s * 5 / 2, 99);
    // Напряжение: 16.0 -> 0 шагами по 0.5 В.
    float volt = 16.0f - s * 0.5f;
    cur.volt = volt > 0.0f ? volt : 0.0f;

    if (s >= SWEEP_STEPS) {
      sweep_done = true;
      cur.rpm = 0;
      cur.speed_kmh = 0;
      cur.coolant_c = 0;
      cur.volt = 0.0f;
    } else {
      sweep_step++;
    }
  }

  // Состояние связи живёт в фасаде ELM, а не в снимке, поэтому переход
  // «был линк → линка нет» обрабатывается здесь:
  //  - накопитель поездки обязан сбросить интервал, иначе следующий снимок
  //    начислит пробег по последней скорости за всё время простоя;
  //  - автомат замера должен прервать заезд как LinkLost, иначе он остался бы в
  //    Running и CSV закрылся бы только при возврате на экран.
  const bool linkWas = linkWasConnected;
  linkWasConnected = connected;
  if (linkWas && !connected) {
    trip_feed(0, 0, 0, COOLANT_NO_DATA, 0.0f, false);
    if (screen() == ui::Id::Drag) drag_feed(0, 0, 0, false);
  }

  // Радио перешло к телефону: OBD молчит, и прошлые значения показывать нельзя —
  // иначе нулевой тахометр выглядит как потерянный адаптер.
  const bool phoneHolds = elm_is_paused() && !sim;
  if (phoneHolds != phoneHoldsRadio)
  {
    phoneHoldsRadio = phoneHolds;
    if (phoneHolds)
    {
      cur = VehicleSample();
      ui::request_full_frame();
      storage_log("UI dash cleared: radio held by phone");
    }
  }

  // Анимация карусели: пока кадр едет, обычная отрисовка экрана не нужна — на
  // панель уходят две видимые половины спрайтов. Данные продолжают копиться,
  // поэтому после фиксации экран актуален.
  if (carousel.phase != CarouselAnim::Phase::Idle) {
    carouselStep();
    perf_add(PERF_UI_DRAW, micros() - t);
    return;
  }

  // Экран получает каждый такт, независимо от того, будет ли кадр: подача
  // сэмплов в автомат замера и режимы ELM обязаны работать и в «тихие» такты.
  // frame() сам решает, что показать: собрать view, сравнить с нарисованным и
  // покрасить разницу. Отдельного due() больше нет.
  ui::Screen& active = ui::screen_for(screen());
  const ui::Frame frame{cur, haveSample, now};
  active.tick(frame);
  active.frame(frame);
  perf_add(PERF_UI_DRAW, micros() - t);
}

// Отладочный переход по имени экрана — для проверки скриншотом. Делает то же,
// что свайп: switchScreen перерисовывает статику и инвалидирует кэши виджетов.
bool ui_show_screen(const char *name)
{
  if (!name)
    return false;
  static const struct
  {
    const char *key;
    ui::Id screen;
  } map[] = {
      {"dash", ui::Id::Dash},
      {"trip", ui::Id::Trip},
      {"drag", ui::Id::Drag},
      {"diag", ui::Id::Diag},
      {"nav", ui::Id::Nav},
      {"phone", ui::Id::PhoneConnect},
      {"elm", ui::Id::ElmConnect},
      {"about", ui::Id::About},
  };
  for (const auto &m : map)
  {
    if (strcmp(name, m.key) == 0)
    {
      switchScreen(m.screen);
      return true;
    }
  }
  return false;
}

const uint8_t *ui_framebuffer(int *width, int *height)
{ // Спрайты создаются один раз в ui_init() и живут в PSRAM. Вызов допустим только
  // из UI-задачи: так кадр не меняется во время чтения. Отдаётся видимый
  // (передний) буфер.
  LGFX_Sprite* front = ui::front_canvas();
  if (!ui::compositor_ready() || !front) return nullptr;
  if (width) *width = SCREEN_WIDTH;
  if (height) *height = SCREEN_HEIGHT;
  return static_cast<const uint8_t*>(front->getBuffer());
}
