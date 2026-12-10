/*
 * Отрисовка дашборда и обработка ввода.
 *
 * Компоновка рассчитана на круглую панель 360x360:
 *   - внешняя дуга : сплошной индикатор RPM, радиусы 160..176, 150°..390°;
 *                   неактивная часть окрашена приглушённым цветом зоны,
 *                   на горящем конце — красная полоска
 *   - внутренняя шкала: риски каждые 1000 об/мин, подписи каждые 2000, радиусы 138..150
 *   - центр        : семисегментная скорость 0..99 км/ч
 *   - низ          : температура, напряжение и статус ELM
 *
 * Если доступен полноэкранный 16-битный спрайт в PSRAM, весь вывод идёт в него.
 * За кадр перерисовываются только изменившиеся виджеты, затем спрайт один раз
 * выводится на панель — это убирает разрывы и мерцание. Статичная геометрия
 * шкалы рисуется только при инициализации или после выхода из экрана ELM Monitor.
 */
#include "ui.h"

#include <math.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <esp_heap_caps.h>

#include "battery_icon.h"
#include "ancs.h"
#include "config.h"
#include "display.h"
#include "dragrace.h"
#include "elm327.h"
#include "font_digits.h"
#include "perf.h"
#include "segment_digits.h"
#include "settings.h"
#include "sim.h"
#include "snowflake_icon.h"
#include "storage.h"
#include "temp_icon.h"
#include "trip.h"
#include "web.h"

namespace {

// Внешняя дуга индикатора. Центр (180,180); старт 150° ставит ноль внизу слева,
// разворот 240° заканчивается внизу справа. Дуга намеренно сплошная: ранние
// сегментированные варианты конфликтовали с рисками и выглядели шумно.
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

// Блок скорости. "km/h" рисуется один раз в статике; при изменении значения
// перекрашиваем только прямоугольник цифр, а не всю центральную область.
// Оба разряда (десятки и единицы) существуют всегда: у значений 0..9 старший
// разряд остаётся погашенным, но его сегменты видны как часть индикатора.
constexpr int SPEED_DIGIT_W = 56;
constexpr int SPEED_DIGIT_H = 96;
constexpr int SPEED_SEG_T = 10;
constexpr int SPEED_SPACING = 14;
constexpr int SPEED_Y0 = SCREEN_CENTER_Y - 56;
constexpr int SPEED_CLEAR_X = 110;
constexpr int SPEED_CLEAR_Y = 118;
constexpr int SPEED_CLEAR_W = 140;
constexpr int SPEED_CLEAR_H = 104;  // до y=221; подпись km/h начинается с y=225

// ЖК-блок в стиле Honda Dunk: окно 206x56 (на 3 пикселя шире и выше с каждой
// стороны), утопленное в чёрную рамку и поднятое выше подписи скорости.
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
// центру переходит в основной оранжевый. Снаружи серой тени нет — на чёрном
// фоне она читалась бы как лишняя рамка.
constexpr int LCD_VIGNETTE_W = 4;
constexpr uint16_t LCD_VIGNETTE[LCD_VIGNETTE_W] = {
  0x6A40, 0x9B40, 0xC440, 0xED00  // #6B4900 → #ECA100
};
constexpr int LCD_RADIUS = 6;
// Габарит цифр нижнего блока; сами сегменты заданы масками в
// tools/segment-digit-mask.txt (получаются 20×28 пикселей).
constexpr int LCD_DIGIT_W = 20;
constexpr int LCD_DIGIT_H = 28;

// Цвета варианта LED: активный сегмент — как у статуса ELM, погашенный —
// такой же тёмно-серый, как у цифр скорости.
constexpr uint16_t LED_SEG_ON_COLOR = TFT_ORANGE;
constexpr uint16_t LED_SEG_OFF_COLOR = 0x1082;

// Красная зона иконки батареи зафиксирована на 11 В (см. docs/SMARTDASH_DEV.md).
constexpr float LED_BATT_RED_V = 11.0f;

// Статус ELM выводится сразу под ЖК-окном (дуга RPM проходит по верхней
// половине, поэтому под окном свободно).
constexpr int STATUS_CLEAR_X = 110;
constexpr int STATUS_CLEAR_Y = 328;
constexpr int STATUS_CLEAR_W = 140;
constexpr int STATUS_CLEAR_H = 18;
constexpr int STATUS_Y = 336;  // между нижним краем ЖК (315) и краем экрана (360)

// Полноэкранные back-буферы. PSRAM разгружает внутреннюю ОЗУ от кадра ~252 КБ;
// pushSprite() — единственная прямая запись в панель за кадр.
//
// Буферов два, потому что анимация карусели показывает сразу два экрана —
// уезжающий и приезжающий. Копировать 252 КБ в момент жеста нельзя: это те же
// 6–8 мс, которых в кадре нет. Поэтому кадры «пинг-понгуют»: frontSprite — то,
// что видно на панели, backSprite — куда заранее рисуется следующий экран.
// Обмен — указателями, а не объектами: у LGFX_Sprite внутри свои буферы, и
// переставлять их местами значило бы копировать кадр.
LGFX_Sprite canvasA(&display_get());
LGFX_Sprite canvasB(&display_get());
LGFX_Sprite* frontSprite = nullptr;
LGFX_Sprite* backSprite = nullptr;
bool canvas_ok = false;

// Спрайт, в который рисует g(). Обычно frontSprite; пока готовится второй экран
// карусели — backSprite.
LGFX_Sprite* drawSprite = nullptr;

// Кадр собирается в задний спрайт: flush()/flushDirty() не должны попадать на
// панель раньше времени, иначе анимация начнётся с мигания.
bool frameSilent = false;

// Частичный вывод нельзя отдавать построчно из PSRAM: на этой QSPI-панели
// такой путь даёт битые пиксели. Копируем полосу «грязного» прямоугольника в
// небольшой бустер внутренней DMA-памяти и отдаём её одним блоком — тем же
// путём, которым работает полный кадр.
constexpr int PARTIAL_SLICE_H = 32;
uint16_t* partialBuf = nullptr;

// Отложенные области спрайта, которые нужно вывести на панель. Обычно их 1–3:
// дуга RPM, блок скорости, нижняя строка. Полный кадр — только при смене экрана.
// Худший кадр экрана Diag — 9 блоков, 9 дуг, центр и две строки подсказок:
// 21 прямоугольник. При переполнении addDirtyRect() включает полный кадр (252 КБ
// по QSPI), поэтому запас должен покрывать все элементы разом.
constexpr uint8_t DIRTY_RECT_MAX = 24;
struct DirtyRect { int16_t x, y, w, h; };
DirtyRect dirtyRects[DIRTY_RECT_MAX];
uint8_t dirtyRectCount = 0;
bool needFullFlush = false;

DashData cur;       // Последние значения (анимация или ELM), только UI-задача
DashData drawn;     // Что сейчас нарисовано в спрайте
bool dirty = true;  // Хотя бы один виджет отличается от drawn

// Инерция стрелки тахометра: дуга рисуется по сглаженному значению, а не по
// сырому cur.rpm. Падение медленнее роста — как у механической стрелки.
// Сглаживание идёт каждый тик UI, а не только по новым снимкам: после резкого
// падения оборотов стрелка плавно возвращается к цели в течение ~0.6 с.
constexpr float RPM_TAU_UP_MS = 250.0f;
constexpr float RPM_TAU_DOWN_MS = 600.0f;
float shownRpm = 0.0f;
uint32_t lastRpmSmoothMs = 0;
bool static_drawn = false;

// Snapshot из BLE-задачи. Он копируется под мьютексом и забирается в ui_loop(),
// чтобы cur не менялся прямо во время отрисовки (и чтобы был таймштамп сэмпла).
// Именно мьютекс, а не portMUX: DashData может вырасти, и цена копирования не
// должна превращаться во время с выключенными прерываниями на BLE-ядре.
DashData latest;
bool haveLatest = false;
SemaphoreHandle_t dataMutex = nullptr;

// Одноразовая стартовая анимация вместо бесконечного демо. Идёт, только пока ELM
// не подключён; 40 шагов × 100 мс ≈ 4 секунды, затем все значения остаются нулями.
constexpr uint32_t SWEEP_INTERVAL_MS = 100;
constexpr int SWEEP_STEPS = 40;
uint32_t last_sweep_ms = 0;
int sweep_step = 0;
bool sweep_done = false;

enum class Screen
{
  Dash,
  Trip,
  ElmConnect,
  Drag,
  Diag,
  Nav,
  About,
  PhoneConnect
};
// Текущий экран и точки возврата модальных окон. Менять только через
// switchScreen(), читать — через screen(): случайное присваивание «на месте»
// разъехалось бы с отрисовкой и сбросом кэшей.
struct ScreenState {
  Screen cur = Screen::Dash;
  Screen elmReturn = Screen::Dash;  // куда вернуться при свайпе вниз с ELM
  Screen phoneReturn = Screen::Nav; // то же для окна подключения к телефону
};
ScreenState screenState;

Screen screen() { return screenState.cur; }

// Радио держит телефон: `elm_set_paused(true)` от ANCS, на дашборде это индикатор
// «ELM OFF». Смотрим именно на паузу, а не на AncsStatus::Linked: пока телефон
// переподключается (ANCS уходит в Advertising/Connecting), линка ещё нет, а
// радио по-прежнему не у адаптера. С Linked экраны Drag/Diag на время такого
// реконнекта снова становились доступны — без данных и с пустым экраном.
// Тестовый режим `sim` радио не паузит, но если телефон уже занял его, сценарии
// drag/dash всё равно должны уметь открыть свои экраны.
bool radioHeldByPhone() { return elm_is_paused() && !sim_is_active(); }

// Навигация разделена по осям и по текущему экрану (ELM/About/Phone — модальные):
//   с Dash: вверх — ELM Monitor, вниз — About;
//   с Nav: вверх — Phone Monitor, вниз игнорируется;
//   горизонтальная карусель: Dash → Trip → Drag → Diag → Nav → Dash;
//     свайп влево — вперёд по карусели, свайп вправо — назад;
//     BOOT всегда крутит вперёд, с модального экрана уходит на Dash;
//   с ELM Monitor и Phone Monitor: вниз — вернуться туда, откуда пришли;
//   с About: вверх — Dash;
//   на Trip/Drag/Diag/Nav вертикальные свайпы игнорируются: на Drag это прервало
//   бы замер, на Trip долгое нажатие — сброс поездки, на Diag и Nav открывать
//   по вертикали нечего.
// Пока радио у телефона (индикатор «ELM OFF»), карусель сжимается до Dash ↔ Nav:
// Trip, Drag и Diag без OBD показывать нечего.
Screen carouselMainScreen(Screen s, bool forward) {
  if (radioHeldByPhone()) {
    // Из Dash в любую сторону — Nav, из Nav назад — Dash. Со «лишнего» экрана
    // (Trip/Drag/Diag) уводим на Dash: он не должен оставаться доступным.
    if (s == Screen::Dash) return Screen::Nav;
    return Screen::Dash;
  }
  if (s == Screen::Dash)
    return forward ? Screen::Trip : Screen::Nav;
  if (s == Screen::Trip) return forward ? Screen::Drag : Screen::Dash;
  if (s == Screen::Drag) return forward ? Screen::Diag : Screen::Trip;
  if (s == Screen::Diag)
    return forward ? Screen::Nav : Screen::Drag;
  if (s == Screen::Nav)
    return forward ? Screen::Dash : Screen::Diag;
  return Screen::Dash;  // модальные экраны в карусели не участвуют
}

// Кнопка BOOT: один шаг вперёд по той же карусели.
Screen otherMainScreen(Screen s) {
  return carouselMainScreen(s, true);
}

void switchScreen(Screen next);  // определено ниже, после draw_* и saveDragResult

// Анимация карусели: определена ниже вместе с draw_*, но нужна poll_touch()
// и ui_loop(), которые стоят раньше.
bool carouselBegin(Screen from, Screen to, int dir);
void carouselDraw();
template <typename T> void carouselDrawTo(T& disp);
void carouselPrepare(Screen to);
bool carouselStep();
void applyScreenState(Screen next, bool resetCaches);
void drawScreenFrame(Screen s);
void resetDrawCaches();

// Состояние экрана замера разгона. Цель фиксированная: замер завершается по
// сбросу оборотов, а результат пишется по реально достигнутой скорости.
uint32_t lastDragDraw = 0;
bool dragScreenDirty = true;
DragState lastDragState = DragState::Disabled;
bool dragSampleSeen = false;  // был ли хотя бы один сэмпл именно на экране Drag

// Экран поездки: полный кадр стоит 252 КБ по QSPI, поэтому перерисовка идёт не
// по таймеру, а по изменению видимого изображения (ключ — TripDrawKey ниже).
bool tripScreenDirty = true;

// Экран диагностики обновляется редко: DTC приходит раз в 5 с, остальные
// значения — те же снимки OBD, что и на Dash. Полный кадр раз в 250 мс.
uint32_t lastDiagDraw = 0;
bool diagScreenDirty = true;
// Три точки «поиска» сменяются каждые 260 мс. Та же фаза используется для точек
// в заголовке ELM Monitor; drawn_dot_phase нужен для частичной перерисовки.
constexpr uint32_t DOT_PERIOD_MS = 260;
uint32_t last_dot_ms = 0;
int dot_phase = 0;
int drawn_dot_phase = -1;

uint32_t last_elm_draw = 0;
bool elm_screen_dirty = true;
String connectTarget;

// Экран навигации и окно подключения к телефону обновляются раз в 600 мс, как
// ELM Monitor: полный кадр сюда идёт по данным из BLE-задачи, а не по каждому
// тачу. radioCleared помнит, что Dash уже переведён в «нет данных» на время,
// пока радио держит телефон.
uint32_t last_nav_draw = 0;
bool navScreenDirty = true;
uint32_t last_phone_draw = 0;
bool phoneScreenDirty = true;
bool phoneHoldsRadio = false; // elm_is_paused() в прошлом такте
AncsStatus lastAncsStatus = AncsStatus::Off;
size_t lastNotes = 0;
uint32_t lastNotesVersion = 0;
size_t lastFound = 0;
// Состояние экрана Nav: какое уведомление показано и следит ли экран за
// свежим. Живёт только в UI-задаче, поэтому мьютекс не нужен. Связанные поля
// меняются вместе, поэтому это структура с методами, а не набор глобальных
// переменных, которые можно рассинхронизировать.
struct NavContext {
  size_t sel = 0;   // 0 — самое свежее, растёт к старым
  uint32_t uid = 0; // UID выбранной записи
  bool uidValid = false;
  // Режим слежения: пока пользователь не листал, всегда показывается позиция 0,
  // и приход новых уведомлений сразу выводит их на экран. Без него навигация
  // по UID держала бы экран на записи, свежей в момент открытия: подгрузка
  // шторки (на живом iPhone приходило до 67 событий) оставляла пользователя
  // на случайной записи из середины. Любое листание выключает режим, двойной
  // тап по правому краю включает снова.
  bool follow = true;

  // Сброс при входе/выходе с экрана: снова самое свежее и слежение.
  void reset() {
    sel = 0;
    uid = 0;
    uidValid = false;
    follow = true;
  }

  // Экран следует за свежим: позиция 0, UID не запоминается. Иначе записанный
  // UID заставил бы экран «прилипнуть» к записи, которая была свежей в момент
  // отрисовки.
  void followFresh() {
    sel = 0;
    follow = true;
    uidValid = false;
  }

  // Закрепить просмотр на позиции pos: UID запоминается, чтобы новые
  // уведомления и удаления из середины списка не сдвигали открытое сообщение.
  void pin(size_t pos) {
    sel = pos;
    follow = false;
    AncsNote picked;
    if (ancs_get_note(picked, sel)) {
      uid = picked.uid;
      uidValid = true;
    } else {
      uidValid = false;
    }
  }
};
NavContext nav;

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
  uint32_t lastTapAt = 0;   // для двойного тапа (Drag — сброс, Nav — край списка)
  bool lastTapLeft = false; // половина экрана предыдущего тапа (левая = true)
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
  Screen from = Screen::Dash;   // экран в frontSprite
  Screen to = Screen::Dash;     // экран в backSprite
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
  Screen backScreen = Screen::Dash;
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

// Экран About показывает только данные устройства и кнопку WEB; все остальные
// настройки правятся в веб-форме. web_loop() выставляет флаг, ui_loop()
// инвалидирует кэши и перерисовывает экран (в частности, новую модель).
bool settingsRedrawPending = false;
// Радио WEB переключается в своей задаче; по этому флагу About перерисовывает
// кнопку, когда состояние действительно изменилось.
bool aboutRedrawPending = false;
// Состояние карты, которое уже нарисовано на About: смена флага sdReady должна
// перерисовать строку STORAGE, не дожидаясь действий пользователя.
bool aboutSdShown = false;
int appliedRotation = -1;  // уже применённый к панели поворот, градусы

// Линейное преобразование RPM в угол с ограничением по текущей шкале.
float rpm_angle(int rpm) {
  rpm = constrain(rpm, 0, gSettings.rpmMax);
  return RPM_ARC_START + RPM_ARC_SWEEP * ((float)rpm / (float)gSettings.rpmMax);
}

// Цель отрисовки: спрайт, если он создан; иначе панель напрямую.
lgfx::LGFX_Device& g() {
  if (!canvas_ok) return display_get();
  return drawSprite ? (lgfx::LGFX_Device&)*drawSprite
                    : (lgfx::LGFX_Device&)*frontSprite;
}

// Поворот меняет MADCTL панели и адресацию спрайта, поэтому применяется только
// здесь — в UI-задаче — и всегда сопровождается полной перерисовкой кадра.
void apply_rotation() {
  if (appliedRotation == gSettings.rotation) return;
  appliedRotation = gSettings.rotation;
  display_set_rotation(appliedRotation);
  dirtyRectCount = 0;
  needFullFlush = true;
}

// Полный вывод кадра: используется при смене экрана и после перерисовки статики.
// Все отложенные «грязные» прямоугольники при этом уже не нужны.
void flush() {
  dirtyRectCount = 0;
  needFullFlush = false;
  if (!canvas_ok) return;
  if (frameSilent) return;  // кадр собирается для анимации, на панель рано
  display_get().clearClipRect();  // полный кадр не должен попасть под старый clip
  frontSprite->pushSprite(0, 0);
}

// Частичный вывод. Прямоугольник задаётся в координатах спрайта; clipRect на
// панели заставляет pushSprite() отдать только его, а не весь кадр 360×360.
// За счёт этого одно изменение оборотов передаёт не 252 КБ, а обычно 1–5 КБ.
void addDirtyRect(int x, int y, int w, int h) {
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

// Вывести один «грязный» прямоугольник одним DMA-блоком. Источник — внутренняя
// память, поэтому LovyanGFX не идёт построчным CPU-путем из PSRAM (он давал
// битые сектора на дуге). Ширина буфера равна ширине передаваемой полосы,
// как и у полного кадра, — это проверенный путь.
void partialFlushRect(const DirtyRect& r) {
  if (!partialBuf) { needFullFlush = true; return; }
  auto& disp = display_get();
  const uint16_t* src = static_cast<const uint16_t*>(frontSprite->getBuffer());
  for (int y = r.y; y < r.y + r.h; y += PARTIAL_SLICE_H) {
    const int rows = min(PARTIAL_SLICE_H, r.y + r.h - y);
    for (int row = 0; row < rows; ++row) {
      memcpy(partialBuf + row * r.w, src + (y + row) * SCREEN_WIDTH + r.x,
             (size_t)r.w * sizeof(uint16_t));
    }
    disp.pushImageDMA(r.x, y, r.w, rows, partialBuf);
  }
}

void flushDirty() {
  if (!canvas_ok) { dirtyRectCount = 0; needFullFlush = false; return; }
  // Кадр собирается в задний спрайт для анимации: на панель его выведет
  // carouselDraw(), когда оба экрана будут готовы.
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
  // Экран диагностики тоже отдаётся кусками: у него своя статика и он никогда
  // не рисует стартовую анимацию, а полный кадр на каждый снимок OBD — это
  // 252 КБ по QSPI вместо нескольких КБ изменившихся секторов.
  const bool partialOk = sweep_done || screen() == Screen::Diag;
  if (needFullFlush || !partialOk || !partialBuf) { flush(); return; }
  if (dirtyRectCount == 0) return;

  for (uint8_t i = 0; i < dirtyRectCount; i++) partialFlushRect(dirtyRects[i]);
  dirtyRectCount = 0;
}

// Три точки по центру cx. Активна ровно одна — простая анимация «работает»
// без рамки и вращающегося индикатора.
void draw_status_dots(lgfx::LGFX_Device& d, int cx, int y, uint16_t active, uint16_t inactive, int phase) {
  for (int i = 0; i < 3; i++) {
    bool lit = (i == phase);
    d.fillCircle(cx + (i - 1) * 14, y, lit ? 4 : 3, lit ? active : inactive);
  }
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

// Ограничивающий прямоугольник участка дуги. Учитываем ОБА радиуса кольца:
// оценка только по наружному (176) теряет до 16 px у внутреннего края (160),
// из-за чего на панели оставались старые пиксели — «битые сектора» при анимации.
// Шаг 2° и запас 2 px; для небольшой дельты RPM это обычно 10–30 px.
void markArcDirty(float fromAngle, float toAngle) {
  if (toAngle < fromAngle) { const float t = fromAngle; fromAngle = toAngle; toAngle = t; }
  int minX = SCREEN_WIDTH, minY = SCREEN_HEIGHT, maxX = 0, maxY = 0;
  auto addPoint = [&](float deg) {
    const float a = deg * (float)M_PI / 180.0f;
    const float ca = cosf(a), sa = sinf(a);
    // Оба края кольца плюс выступ указателя; промежуточные радиусы внутри.
    for (int r : {RPM_MARKER_R_OUT, RPM_MARKER_R_IN}) {
      const int x = SCREEN_CENTER_X + (int)lroundf(ca * r);
      const int y = SCREEN_CENTER_Y + (int)lroundf(sa * r);
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
    }
  };
  addPoint(fromAngle);
  for (float a = ceilf(fromAngle / 2.0f) * 2.0f; a < toAngle; a += 2.0f) addPoint(a);
  addPoint(toAngle);
  addDirtyRect(minX - 2, minY - 2, maxX - minX + 5, maxY - minY + 5);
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

// Внешние зоны индикатора. Границы берутся из настроек: красная зона начинается
// через SETTINGS_RPM_ZONE_SPAN об/мин после redline.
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

// Граница оранжевой зоны: на столько об/мин красная начинается после redline.
int rpm_zone_mid() {
  return min(gSettings.rpmRedline + SETTINGS_RPM_ZONE_SPAN, gSettings.rpmMax);
}

// Номер зоны тахометра для текущих оборотов: 0 — зелёная, 1 — оранжевая,
// 2 — красная. Единственный источник порогов: и главный экран (через
// getRpmZones), и сектор RPM на Diag берут их отсюда, поэтому смена redline
// в настройках не может развести экраны.
int rpm_zone_index(int rpm) {
  if (rpm <= gSettings.rpmRedline) return 0;
  if (rpm < rpm_zone_mid()) return 1;
  return 2;
}

// Цвет зоны по её номеру в полную яркость.
uint16_t rpm_zone_color(int zone) {
  return zone == 0 ? TFT_GREEN : (zone == 1 ? TFT_ORANGE : TFT_RED);
}

void getRpmZones(RpmZone zones[3]) {
  zones[0] = {0, gSettings.rpmRedline, rpmColor(rpm_zone_color(0), RPM_ACTIVE_BRIGHTNESS),
              rpmColor(rpm_zone_color(0), RPM_IDLE_BRIGHTNESS)};
  zones[1] = {gSettings.rpmRedline, rpm_zone_mid(),
              rpmColor(rpm_zone_color(1), RPM_ACTIVE_BRIGHTNESS),
              rpmColor(rpm_zone_color(1), RPM_IDLE_BRIGHTNESS)};
  zones[2] = {rpm_zone_mid(), gSettings.rpmMax,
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

// Неактивная часть дуги [from, to] с разбивкой по зонам.
void drawRpmBgRange(int from, int to) {
  RpmZone zones[3];
  getRpmZones(zones);
  for (const auto& z : zones) {
    const int a = max(from, z.from);
    const int b = min(to, z.to);
    if (a < b) fillArcRange(a, b, z.bgColor);
  }
}

// Яркий участок [from, to] с разбивкой по зонам. Зоны считаются от текущих
// настроек, поэтому после их изменения статику нужно перерисовать целиком.
void drawRpmColorRange(int from, int to) {
  RpmZone zones[3];
  getRpmZones(zones);
  for (const auto& z : zones) {
    const int a = max(from, z.from);
    const int b = min(to, z.to);
    if (a < b) fillArcRange(a, b, z.color);
  }
}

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

// Блок скорости. Подпись "km/h" рисуется один раз в draw_static(), поэтому здесь
// перекрашивается только прямоугольник цифр. Оба разряда рисуются всегда: у значений
// 0..9 десяткам передаётся -1 — все сегменты гасятся, но индикатор остаётся видимым.
void draw_speed(int speed) {
  auto& d = g();
  speed = constrain(speed, 0, 99);

  const int totalW = SPEED_DIGIT_W * 2 + SPEED_SPACING;
  const int x0 = SCREEN_CENTER_X - totalW / 2;

  d.fillRect(SPEED_CLEAR_X, SPEED_CLEAR_Y, SPEED_CLEAR_W, SPEED_CLEAR_H, TFT_BLACK);
  addDirtyRect(SPEED_CLEAR_X, SPEED_CLEAR_Y, SPEED_CLEAR_W, SPEED_CLEAR_H);

  const uint16_t on = 0xFFFF;
  const uint16_t off = 0x1082;
  const int d1 = speed / 10;
  const int d2 = speed % 10;

  draw_seg_digit(d, x0, SPEED_Y0, SPEED_DIGIT_W, SPEED_DIGIT_H, SPEED_SEG_T,
                 d1 == 0 ? -1 : d1, on, off);
  draw_seg_digit(d, x0 + SPEED_DIGIT_W + SPEED_SPACING, SPEED_Y0, SPEED_DIGIT_W,
                 SPEED_DIGIT_H, SPEED_SEG_T, d2, on, off);
}

// ЖК-окно: скруглённая чёрная рамка, внутри — подсветка с лёгким затемнением
// у краёв по всему периметру. Снаружи ничего не рисуем, чтобы не было серой рамки.
void draw_lcd_frame(lgfx::LGFX_Device& d) {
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
  // Одинаковая тёмная кромка по всему периметру — затемнение не должно
  // обрываться снизу/справа, как это было со светлой гранью.
  d.drawRoundRect(ix, iy, iw, ih, ir, LCD_EDGE_DARK);
}

// Иконки нижнего блока рисуем из редактируемых текстовых масок:
// один '#' = один пиксель экрана, без масштабирования. Цвет задаёт вариант.
void draw_icon_mask(lgfx::LGFX_Device& d, int x, int y, int w, int h,
                    const char* const* rows, uint16_t color) {
  const int x0 = x - w / 2;
  const int y0 = y - h / 2;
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

// Цифры нижнего блока тоже рисуются из редактируемых текстовых масок:
// один '#' = один пиксель. Сначала выводим погашенную основу (все сегменты),
// затем поверх — горящие сегменты выбранной цифры.
void draw_digit_mask(lgfx::LGFX_Device& d, int x, int y, int w,
                     const char* const* rows, uint16_t color) {
  for (int row = 0; row < SEG_DIGIT_H; ++row) {
    const char* bits = rows[row];
    int run = -1;
    for (int col = 0; col <= w; ++col) {
      const bool ink = col < w && bits[col] == '#';
      if (ink && run < 0) run = col;
      if (!ink && run >= 0) {
        d.drawFastHLine(x + run, y + row, col - run, color);
        run = -1;
      }
    }
  }
}

constexpr uint16_t DRAG_SEG_OFF = 0x4208;  // неактивные сегменты, как строки таблицы

// Строка «055 - 05.35» на экране замера тем же процедурным seven-segment
// рендером, что и скорость на Dash, только мельче: цифра 24×36, сегмент 4 px.
// Разряды фиксированы: три под скорость, четыре под таймер. Все сегменты
// неактивного разряда серые; у разряда со значением сегменты цифры белые,
// остальные остаются серыми. Пока данных нет, серый весь индикатор. В ожидании
// активен только младший разряд скорости, таймер виден целиком: «0 - 0.00».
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
  // Содержимое осталось на прежних абсолютных координатах: рамка выросла
  // на 3 px во все стороны, поэтому верхний отступ стал 10 + 3 = 13.
  const int y = BOTTOM_Y + 13;
  // Маска каждой цифры хранится в tools/segment-digit-mask.txt и правится вручную,
  // как маски иконок. Размер разряда — 20×28; -1 гасит разряд.
  auto seg = [&](int x, int digit) {
    draw_digit_mask(d, x, y, SEG_DIGIT_W, SEG_DIGIT_BASE_ROWS, segOff);
    const int idx = digit >= 0 && digit <= 9 ? digit : SEG_DIGIT_BLANK;
    draw_digit_mask(d, x, y, SEG_DIGIT_W, SEG_DIGIT_ROWS[idx], segOn);
  };

  // Иконку сдвинули влево, чтобы перед двухразрядным числом поместился третий
  // разряд «1» — тот же семисегментный символ, что и у остальных цифр.
  // Отрицательную температуру показывает снежинка, цифры — абсолютное значение.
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
  // x=94 даёт шаг 24 px до десятков — такой же, как у остальных разрядов.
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
  // нижнему краю цифр: её последний ряд совпадает с нижним сегментом.
  draw_batt_icon(d, 198, y + LCD_DIGIT_H - BATTERY_ICON_H / 2, voltIconColor);
  // Напряжение показываем всегда: при отсутствии данных (volt <= 0.1, NaN,
  // отрицательное значение) выводим 0.0, а не погашенные разряды.
  const float shownVolt = isfinite(volt) && volt > 0.0f ? volt : 0.0f;
  const int tenths = constrain((int)lroundf(shownVolt * 10.0f), 0, 199);
  // Старший разряд — только «1», как у температуры: два правых вертикальных
  // сегмента всегда тусклые и загораются для 10.0…19.9 В.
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
void draw_elm_status(bool connected) {
  auto& d = g();
  if (connected) {
    d.setTextDatum(middle_center);
    d.setTextColor(TFT_GREEN, TFT_BLACK);
    d.drawString("ELM OK", SCREEN_CENTER_X, STATUS_Y, 2);
  }
  else if (elm_is_paused())
  {
    // Радио у телефона: адаптер не «потерян», а отдан сознательно. Без этой
    // ветки мигающие точки выглядели бы как вечный поиск мёртвого ELM.
    d.setTextDatum(middle_center);
    d.setTextColor(TFT_ORANGE, TFT_BLACK);
    d.drawString("ELM OFF", SCREEN_CENTER_X, STATUS_Y, 2);
  }
  else
  {
    d.setTextDatum(middle_right);
    d.setTextColor(TFT_ORANGE, TFT_BLACK);
    d.drawString("ELM", SCREEN_CENTER_X - 12, STATUS_Y, 2);
    draw_status_dots(d, SCREEN_CENTER_X + 18, STATUS_Y, TFT_ORANGE, 0x4208, dot_phase);
  }
}

// Цвета иконок в LED-варианте — по тем же порогам, что были в самом первом
// варианте нижней полосы (см. docs/SMARTDASH_DEV.md). Нет данных — светло-серый.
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

// Температура воздуха на входе для сектора Diag. Пороги не пользовательские, а
// рабочие для впуска Honda Dunk: до 15 °C воздух холодный (синий), 15…25 —
// норма (зелёный), выше 25 — перегрев впуска (красный). На главном экране этого
// показателя нет, поэтому границы живут здесь, а не в Settings.
constexpr int INTAKE_COOL_C = 15;
constexpr int INTAKE_HOT_C = 25;

uint16_t intake_status_color(int intake_c) {
  if (intake_c < INTAKE_COOL_C) return TFT_BLUE;
  if (intake_c <= INTAKE_HOT_C) return TFT_GREEN;
  return TFT_RED;
}

// Вариант 0 (по умолчанию): LCD — чёрные сегменты на оранжевой подсветке.
void draw_bottom_lcd(int coolant_c, float volt, bool connected) {
  auto& d = g();
  draw_lcd_frame(d);
  addDirtyRect(BOTTOM_X, BOTTOM_Y, BOTTOM_W, BOTTOM_H);
  d.fillRect(STATUS_CLEAR_X, STATUS_CLEAR_Y, STATUS_CLEAR_W, STATUS_CLEAR_H, TFT_BLACK);
  addDirtyRect(STATUS_CLEAR_X, STATUS_CLEAR_Y, STATUS_CLEAR_W, STATUS_CLEAR_H);

  draw_bottom_content(d, coolant_c, volt, TFT_BLACK, LCD_SEG_OFF_COLOR,
                      TFT_BLACK, TFT_BLACK, TFT_BLACK);
  draw_elm_status(connected);
}

// Вариант 1: LED — оранжевые активные сегменты на чёрном фоне, неактивные
// сегменты светло-серые. Иконки меняют цвет по порогам из docs/SMARTDASH_DEV.md.
// Вызывается только при SMARTDASH_BOTTOM_STYLE=1, поэтому помечена maybe_unused.
[[maybe_unused]] void draw_bottom_led(int coolant_c, float volt, bool connected) {
  auto& d = g();
  d.fillRect(BOTTOM_X, BOTTOM_Y, BOTTOM_W, BOTTOM_H, TFT_BLACK);
  addDirtyRect(BOTTOM_X, BOTTOM_Y, BOTTOM_W, BOTTOM_H);
  d.fillRect(STATUS_CLEAR_X, STATUS_CLEAR_Y, STATUS_CLEAR_W, STATUS_CLEAR_H, TFT_BLACK);
  addDirtyRect(STATUS_CLEAR_X, STATUS_CLEAR_Y, STATUS_CLEAR_W, STATUS_CLEAR_H);

  const uint16_t tColor = temp_status_color(coolant_c);
  const uint16_t vColor = volt_status_color(volt);
  draw_bottom_content(d, coolant_c, volt, LED_SEG_ON_COLOR, LED_SEG_OFF_COLOR,
                      tColor, vColor, LED_SEG_ON_COLOR);
  draw_elm_status(connected);
}

// Выбор варианта на этапе сборки: -DSMARTDASH_BOTTOM_STYLE=0/1.
void draw_bottom(int coolant_c, float volt, bool connected) {
#if SMARTDASH_BOTTOM_STYLE == 1
  draw_bottom_led(coolant_c, volt, connected);
#else
  draw_bottom_lcd(coolant_c, volt, connected);
#endif
}

// Однократный фон: чёрная заливка, тонкая внешняя окружность, не закрашенная дуга
// RPM, внутренняя шкала и подпись скорости. Динамические виджеты накладывает
// ui_show_dash(). Статику нужно вывести целиком — partial flush здесь не годится.
void draw_static() {
  auto& d = g();
  d.fillScreen(TFT_BLACK);
  d.drawCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, 179, 0x1082);
  draw_arc_bg();
  draw_rpm_scale();
  // Подпись скорости тем же шрифтом, что и статус ELM (Font2, без масштабирования).
  // Правый край совпадает с правым краем второго (младшего) разряда.
  const int speedRight = SCREEN_CENTER_X + (SPEED_DIGIT_W * 2 + SPEED_SPACING) / 2;
  d.setTextDatum(middle_right);
  d.setTextColor(0xC618, TFT_BLACK);
  d.drawString("km/h", speedRight, SPEED_Y0 + SPEED_DIGIT_H + 18, 2);
  d.setTextDatum(middle_center);

  // После полной перерисовки кэш виджетов недействителен: RPM рисуем целиком,
  // остальные — обычным сравнением с sentinel-значениями.
  drawn.rpm = -999;
  drawn.speed_kmh = -999;
  drawn.coolant_c = COOLANT_NO_DATA;
  drawn.volt = -999;
  drawn.connected = !cur.connected;
  drawn_dot_phase = -1;
  static_drawn = true;
  dirty = true;
  needFullFlush = true;
}

// Человекочитаемая строка статуса для ELM Monitor. Если задан конкретный адрес,
// он добавлен в текст — так проще понять, какое подключение не удалось.
// Слово ELM в строках не повторяется: заголовок экрана уже называется ELM.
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

// Сведения об уже подключённом адаптере. Вместо списка сканирования показываем
// имя, адрес, тип адреса, протокол и время соединения; searching-индикатор не нужен.
void draw_connected_info(lgfx::LGFX_Device& d, const ElmConnectedInfo& info) {
  char buf[64];
  d.setTextDatum(middle_center);

  d.setTextColor(0x8410, TFT_BLACK);
  d.drawString("NAME", SCREEN_CENTER_X, 104, 1);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  snprintf(buf, sizeof(buf), "%.22s", info.name);
  d.drawString(buf, SCREEN_CENTER_X, 122, 2);

  d.setTextColor(0x8410, TFT_BLACK);
  d.drawString("ADDRESS", SCREEN_CENTER_X, 144, 1);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString(info.address, SCREEN_CENTER_X, 162, 2);

  d.setTextColor(0x8410, TFT_BLACK);
  d.drawString("PROTOCOL", SCREEN_CENTER_X, 184, 1);
  d.setTextColor(TFT_GREEN, TFT_BLACK);
  d.drawString(info.proto, SCREEN_CENTER_X, 202, 2);

  const char* type = !info.typeKnown ? "?" : (info.addrType == 0 ? "Public" : "Random");
  const uint32_t upS = (millis() - info.sinceMs) / 1000;
  if (info.rssi > -127) {
    snprintf(buf, sizeof(buf), "%s  %d dBm  UP %u:%02u", type, info.rssi,
             (unsigned)(upS / 60), (unsigned)(upS % 60));
  } else {
    snprintf(buf, sizeof(buf), "%s  RSSI --  UP %u:%02u", type,
             (unsigned)(upS / 60), (unsigned)(upS % 60));
  }
  d.setTextColor(0xC618, TFT_BLACK);
  d.drawString(buf, SCREEN_CENTER_X, 226, 1);
}

// Обрезать строку по фактической ширине глифов. Font2 пропорциональный, поэтому
// число символов ничего не говорит о ширине ("WWW" вдвое шире "iii"). Разрез
// посреди многобайтового UTF-8-символа дал бы мусорные глифы, поэтому отступаем
// до границы символа.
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

// Полноэкранный экран подключения. Весь контент держится внутри вписанной окружности.
// До подключения — статус и список найденных BLE-устройств с цветом по уровню RSSI.
// После подключения — данные активного ELM; новый поиск только по тапу Scan.
void draw_elm_screen() {
  auto& d = g();
  ElmStatus st = elm_status();

  d.fillScreen(TFT_BLACK);
  d.setTextDatum(middle_center);

  // Круглый экран: у верхнего и нижнего краёв доступная ширина меньше.
  // Держим всё внутри вписанной окружности (радиус ~175 от центра 180,180).
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString("ELM", SCREEN_CENTER_X, 34, 2);

  ElmConnectedInfo info;
  const bool linked = elm_get_connected(info);
  // Пока ANCS держит радио, «поиска нет» — это не потеря адаптера, а отданный
  // канал. Без этой строки пустой тахометр выглядит как сдохший ELM327.
  const bool phoneHolds = elm_is_paused();
  uint16_t statusColor = linked ? TFT_GREEN :
                         (st == ElmStatus::Idle) ? 0x8410 : TFT_ORANGE;
  // Заголовок экрана уже называется ELM, поэтому в строке статуса слово не
  // повторяется.
  const String statusText = linked ? String("CONNECTED")
                                   : (phoneHolds ? String("PHONE HOLDS RADIO") : elm_status_text(st));
  d.setTextColor(phoneHolds ? TFT_ORANGE : statusColor, TFT_BLACK);
  d.drawString(statusText, SCREEN_CENTER_X, 62, 2);
  if (!linked && !phoneHolds && (st == ElmStatus::Scanning || st == ElmStatus::Connecting || st == ElmStatus::Initializing))
  {
    // Точки ставим сразу за текстом по его измеренной ширине: у края круга они
    // читались как отдельный индикатор, не связанный со строкой статуса. Первая
    // точка рисуется на 14 px левее центра группы, этот сдвиг учтён в отступе.
    const int textRight = SCREEN_CENTER_X + d.textWidth(statusText, &fonts::Font2) / 2;
    draw_status_dots(d, textRight + 34, 62, statusColor, 0x4208, dot_phase);
  }

  d.drawFastHLine(40, 84, 280, 0x2104);

  if (linked) {
    draw_connected_info(d, info);
  }
  else if (phoneHolds)
  {
    d.setTextColor(0xC618, TFT_BLACK);
    d.drawString("ANCS owns the radio", SCREEN_CENTER_X, 150, 2);
    d.drawString("OBD polling is stopped while", SCREEN_CENTER_X, 182, 1);
    d.drawString("the phone holds the radio", SCREEN_CENTER_X, 200, 1);
    d.setTextColor(0x8410, TFT_BLACK);
    d.drawString("Tap To ELM to switch back", SCREEN_CENTER_X, 232, 1);
  }
  else
  {
    ElmScanEntry entries[ELM_LIST_COUNT];
    size_t n = elm_get_found(entries, ELM_LIST_COUNT);
    if (n == 0) {
      d.setTextColor(0x8410, TFT_BLACK);
      d.drawString("No BLE devices yet", SCREEN_CENTER_X, 164, 2);
      d.drawString("Keep ELM nearby", SCREEN_CENTER_X, 192, 2);
    } else {
      for (size_t i = 0; i < n; i++) {
        const ElmScanEntry& e = entries[i];
        const int y0 = ELM_LIST_Y + (int)i * ELM_LIST_PITCH;
        uint16_t bg = e.compatible ? 0x0420 : 0x1082;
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
        d.setTextColor(0x8410, bg);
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
  d.drawRoundRect(ELM_SCAN_BTN.x, ELM_SCAN_BTN.y, ELM_SCAN_BTN.w, ELM_SCAN_BTN.h, 6, 0x4208);
  d.setTextColor(0xC618, TFT_BLACK);
  d.drawString(phoneHolds ? "To ELM" : "Scan", SCREEN_CENTER_X,
               ELM_SCAN_BTN.y + ELM_SCAN_BTN.h / 2, 2);

  flush();
}

// Встроенные шрифты LovyanGFX (f16/f32) покрывают только латиницу, а iPhone
// присылает кириллицу (тексты Яндекс Карт, контакты, имена приложений). Свой
// шрифт с кириллицей — отдельная задача этапа (docs/NAV_DEV.md), поэтому текст
// переводится в транслитерацию: кириллица -> латиница, типографские символы
// (« » — … №) -> ASCII, всё прочее (эмодзи и пр.) пропускается. Так вместо
// строки точек остаётся читаемый текст.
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
        // Латиница с диакритикой: вьетнамский, немецкий, французский, польский
        // и прочие. Без этого вьетнамское уведомление (а на живом iPhone
        // 2026-12-03 таких пришло семь) выводилось пустым: каждая буква с
        // диакритикой пропускалась как «эмодзи», и от текста оставались одни
        // пробелы. Таблица — базовые формы через NFD-подобное упрощение.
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
        // Вьетнамский блок Latin Extended Additional (U+1EA0..U+1EF9) плюс
        // отдельные U+0102/0103/0110/0111/0128/0129/0168..0171/01A0..01B0,
        // которые уже покрыты выше. Без этого блока вьетнамское уведомление
        // выводилось почти пустым: «Ổn Chế Giảm Sốc» превращалось в
        // «n Ch Gim Sc» — каждая буква с двумя диакритиками пропускалась.
        // Таблица построена по базовой букве, тон отбрасывается.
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

// Перенос строки по словам под ширину экрана. Возвращает, сколько байт
// исходной строки ушло в эту строку. Длинное слово (URL без пробелов) рубится
// посимвольно: иначе одна «строка» вылезает за край и обрезается панелью.
// Один помощник на оба места (тема и текст): две копии этого цикла уже
// расходились по константам.
size_t wrapTake(const char *s, size_t from, size_t total, size_t maxChars)
{
  size_t take = total - from;
  if (take <= maxChars)
    return take;
  take = maxChars;
  while (take > 0 && s[from + take] != ' ')
    take--;
  return take ? take : maxChars;
}

// Экран навигации. Он пассивен: ни подключение, ни отключение телефона отсюда не
// делаются — только показ последних уведомлений и статус радио внизу (тот же
// приём, что индикатор ELM на Dash). Управление радио — в окне Phone Monitor.
void draw_nav_screen()
{
  auto &d = g();
  const AncsStatus st = ancs_status();
  AncsPhoneInfo info;
  const bool linked = ancs_get_connected(info);
  (void)info; // имя телефона в статусе больше не показываем: там PHONE ON
  const size_t n = ancs_note_count();
  // Позиция просмотра восстанавливается по UID: в активном списке записи
  // сдвигаются, когда срабатывает Removed или приходит новое уведомление.
  // Если открытое сообщение закрыли, показываем самое свежее.
  //
  // В режиме слежения (nav.follow) UID не восстанавливается вовсе: список
  // приходит целиком при подключении, и «самое свежее» — это позиция 0, а не
  // та запись, что была первой в момент открытия экрана.
  if (nav.follow)
  {
    nav.sel = 0;
  }
  else if (n > 0 && nav.uidValid)
  {
    size_t pos = 0;
    nav.sel = ancs_note_pos(nav.uid, pos) ? pos : 0;
  }
  if (nav.sel >= n)
    nav.sel = n ? n - 1 : 0;

  d.fillScreen(TFT_BLACK);
  d.setTextDatum(middle_center);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString("NAV", SCREEN_CENTER_X, 38, 4);

  // Вторая строка — счётчик сообщений: первое число — позиция показанного
  // (1 — самое свежее, нумерация от новых к старым), второе — сколько
  // уведомлений сейчас активно в шторке телефона (закрытые с экрана уходят).
  char buf[48];
  char safe[48];
  snprintf(buf, sizeof(buf), "MESSAGE %u/%u", (unsigned)(n ? nav.sel + 1 : 0),
           (unsigned)n);
  d.setTextColor(0xC618, TFT_BLACK);
  d.drawString(buf, SCREEN_CENTER_X, 74, 2);
  d.drawFastHLine(40, 92, 280, 0x2104);

  if (n == 0)
  {
    d.setTextColor(0x4208, TFT_BLACK);
    d.drawString("phone notifications appear here", SCREEN_CENTER_X, 170, 1);
    d.drawString("open PHONE to connect", SCREEN_CENTER_X, 190, 1);
  }
  else
  {
    // nav.sel отсчитывается от конца: 0 — самое свежее. Буфер вырос до 99
    // записей, поэтому читаем ровно одно сообщение, а не копию целиком.
    AncsNote note;
    const size_t sel = nav.sel;
    if (!ancs_get_note(note, sel))
      return;
    // UID запоминаем только для закреплённого просмотра: в режиме слежения
    // экран и так показывает позицию 0, а записанный UID заставил бы его
    // «прилипнуть» к записи, которая была свежей в момент отрисовки.
    if (!nav.follow)
    {
      nav.uid = note.uid;
      nav.uidValid = true;
    }

    // Строка 1 — приложение (крупно, оранжевым), строка 2 — тема (крупно,
    // белым), дальше — блок текста сообщения с переносом по словам.
    //
    // Буфер должен вмещать самый длинный атрибут целиком: title/message
    // приходят по 255 байт (ANCS_ATTR_LEN), и раньше `char safe[48]` резал их
    // до 47 символов, а `%.16s` — ещё раз до 16. На экране это выглядело как
    // «тема и текст обрезаны» (живой iPhone 2026-12-03). Транслитерация может
    // удлинить строку (щ → shch), поэтому запас двойной.
    char safe[512];
    latinSafe(safe, sizeof(safe), note.app);
    d.setTextColor(0xC618, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%.20s", safe);
    d.drawString(buf, SCREEN_CENTER_X, 112, 2);

    // Тема: до двух строк. Ширина символа у Font2 при size 2 — 12 px, поэтому
    // 26 символов дают 312 px и оставляют поля по 24 px; 30 уже упирались
    // в край экрана. Длинное название переносится, а не обрезается. Если тема
    // уложилась в одну строку, вторая остаётся под текст — раскладка ниже
    // считается по фактическому числу строк темы.
    latinSafe(safe, sizeof(safe), note.title);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    int titleRows = 0;
    {
      char line[32];
      size_t from = 0;
      const size_t total = strlen(safe);
      for (int row = 0; row < 2 && from < total; row++)
      {
        const size_t take = wrapTake(safe, from, total, 26);
        snprintf(line, sizeof(line), "%.*s", (int)take, safe + from);
        d.drawString(line, SCREEN_CENTER_X, 134 + row * 18, 2);
        from += take;
        while (from < total && safe[from] == ' ')
          from++;
        titleRows++;
      }
    }
    const int textTop = 134 + titleRows * 18 + 12;
    d.drawFastHLine(40, textTop - 12, 280, 0x2104);
    // Текст сообщения: сколько строк осталось до линии статуса, по 26 символов
    // (Font2, шаг 16 px). Перенос по словам, длинное слово рубится
    // посимвольно. Не влезшее и неполные атрибуты — строкой ниже (мелким
    // шрифтом).
    if (note.message[0])
    {
      latinSafe(safe, sizeof(safe), note.message);
      char line[32];
      size_t from = 0;
      const size_t total = strlen(safe);
      int row = 0;
      // Сколько строк осталось до линии статуса (y=268): шаг 16 px. При одной
      // строке темы их шесть, при двух — пять.
      const int maxRows = (256 - textTop) / 16;
      while (from < total && row < maxRows)
      {
        const size_t take = wrapTake(safe, from, total, 26);
        snprintf(line, sizeof(line), "%.*s", (int)take, safe + from);
        d.setTextColor(TFT_WHITE, TFT_BLACK);
        d.drawString(line, SCREEN_CENTER_X, textTop + row * 16, 2);
        row++;
        from += take;
        while (from < total && safe[from] == ' ')
          from++; // пробел на стыке строк
      }
      if (from < total || !note.complete)
      {
        snprintf(buf, sizeof(buf), "%s%s", from < total ? "..." : "",
                 !note.complete ? " partial" : "");
        d.setTextColor(0x8410, TFT_BLACK);
        d.drawString(buf, SCREEN_CENTER_X, 258, 1);
      }
    }
    else
    {
      d.setTextColor(0x8410, TFT_BLACK);
      d.drawString("no text", SCREEN_CENTER_X, 180, 2);
      // Неполнота видна и без текста. Раньше маркер partial рисовался только
      // в ветке с непустым message, и заметка с непришедшими атрибутами
      // выглядела так же, как «атрибуты пришли пустыми» (превью выключены) —
      // а это разные диагнозы: первый про UID/Control Point, второй про
      // настройки iPhone.
      if (!note.complete)
        d.drawString("partial", SCREEN_CENTER_X, 200, 1);
    }
  }

  d.drawFastHLine(60, 268, 240, 0x2104);

  // Статус телефона внизу: два состояния — отключён и подключён. Промежуточные
  // (реклама, подключение) показываются точками, пока линк не поднялся.
  const uint16_t statusColor = linked                    ? TFT_GREEN
                               : (st == AncsStatus::Off) ? 0x8410
                                                         : TFT_ORANGE;
  d.setTextColor(statusColor, TFT_BLACK);
  if (linked)
  {
    d.drawString("PHONE ON", SCREEN_CENTER_X, 290, 2);
  }
  else if (st == AncsStatus::Off)
  {
    d.drawString("PHONE OFF", SCREEN_CENTER_X, 290, 2);
  }
  else
  {
    d.drawString("PHONE", SCREEN_CENTER_X - 20, 290, 2);
    draw_status_dots(d, SCREEN_CENTER_X + 22, 290, TFT_ORANGE, 0x4208, dot_phase);
  }

  d.setTextColor(0x8410, TFT_BLACK);
  d.drawString("TAP LEFT/RIGHT - MESSAGES", SCREEN_CENTER_X, 320, 1);
  d.drawString("SWIPE UP - PHONE", SCREEN_CENTER_X, 338, 1);

  flush();
}

// Окно подключения к телефону — модалка по образцу ELM Monitor: список найденных
// устройств, кнопки Scan и Stop/Disconnect. Только здесь ANCS просит радио у ELM.
void draw_phone_screen()
{
  auto &d = g();
  const AncsStatus st = ancs_status();
  const bool on = ancs_is_enabled();
  AncsPhoneInfo info;
  const bool linked = ancs_get_connected(info);

  d.fillScreen(TFT_BLACK);
  d.setTextDatum(middle_center);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString("PHONE", SCREEN_CENTER_X, 38, 4);

  const uint16_t statusColor = linked ? TFT_GREEN : (on ? TFT_ORANGE : 0x8410);
  d.setTextColor(statusColor, TFT_BLACK);
  d.drawString(on ? ancs_status_text(st) : "ANCS DISABLED", SCREEN_CENTER_X, 74, 2);
  if (on && !linked && (st == AncsStatus::Scanning || st == AncsStatus::Connecting || st == AncsStatus::WaitRadio))
  {
    draw_status_dots(d, 300, 74, statusColor, 0x4208, dot_phase);
  }

  char buf[48];
  char safe[48];
  if (!on)
  {
    // Выключено: одна кнопка Connect — включает режим, включает рекламу и
    // подключается к сохранённому телефону (если он есть в NVS).
    d.drawRoundRect(PHONE_BTN.x, PHONE_BTN.y, PHONE_BTN.w, PHONE_BTN.h, 6, 0x4208);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString("Connect", SCREEN_CENTER_X, PHONE_BTN.y + PHONE_BTN.h / 2, 2);
    d.setTextColor(0x8410, TFT_BLACK);
    d.drawString("ELM327 will be disconnected", SCREEN_CENTER_X, 146, 1);
    d.drawString("Pair the phone in iOS Bluetooth", SCREEN_CENTER_X, 164, 1);
    d.drawString("settings first", SCREEN_CENTER_X, 180, 1);
  }
  else
  {
    // Включено: одна кнопка Disconnect — возвращает радио адаптеру.
    d.drawRoundRect(PHONE_BTN.x, PHONE_BTN.y, PHONE_BTN.w, PHONE_BTN.h, 6, 0x4208);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString("Disconnect", SCREEN_CENTER_X, PHONE_BTN.y + PHONE_BTN.h / 2, 2);
  }
  d.drawFastHLine(40, 128, 280, 0x2104);

  if (linked)
  {
    latinSafe(safe, sizeof(safe), info.name);
    d.setTextColor(0x8410, TFT_BLACK);
    d.drawString("NAME", SCREEN_CENTER_X, 148, 1);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString(safe, SCREEN_CENTER_X, 166, 2);

    d.setTextColor(0x8410, TFT_BLACK);
    d.drawString("ADDRESS", SCREEN_CENTER_X, 190, 1);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString(info.address, SCREEN_CENTER_X, 208, 2);

    const char *type = !info.typeKnown ? "?" : (info.addrType == 0 ? "Public" : "Random");
    const uint32_t upS = (millis() - info.sinceMs) / 1000;
    d.setTextColor(0xC618, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%s  MTU %u  UP %u:%02u", type, (unsigned)info.mtu,
             (unsigned)(upS / 60), (unsigned)(upS % 60));
    d.drawString(buf, SCREEN_CENTER_X, 232, 1);

    const size_t total = ancs_note_count();
    d.setTextColor(0x8410, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%u notification%s captured", (unsigned)total,
             total == 1 ? "" : "s");
    d.drawString(buf, SCREEN_CENTER_X, 254, 1);
  }
  else if (on)
  {
    // Без подключения: прибор рекламируется, iPhone подключается сам из
    // «Настройки → Bluetooth». Список найденных телефонов не показываем —
    // поиск по рекламе оставлен как диагностика по USB ('nav scan').
    d.setTextColor(0x8410, TFT_BLACK);
    d.drawString("Advertising - pair from phone", SCREEN_CENTER_X, 176, 2);
    d.drawString("iPhone: Settings - Bluetooth -", SCREEN_CENTER_X, 198, 1);
    d.drawString("tap SmartDash and allow notifications", SCREEN_CENTER_X, 214, 1);
  }
  else
  {
    d.setTextColor(0x4208, TFT_BLACK);
    d.drawString("Tap Connect to start ANCS", SCREEN_CENTER_X, 180, 1);
  }

  d.drawFastHLine(40, 288, 280, 0x2104);
  d.setTextColor(0x8410, TFT_BLACK);
  d.drawString(on ? "Tap Disconnect to free radio" : "ELM327 keeps the radio now",
               SCREEN_CENTER_X, 308, 1);
  d.drawString("SWIPE DOWN - BACK", SCREEN_CENTER_X, 322, 1);

  flush();
}

// "3.10" = 3 с 10 сотых. Для замеров длиннее 100 с добавляем минуты.
void format_cs(uint32_t cs, char* buf, size_t len) {
  if (cs >= 10000) {
    snprintf(buf, len, "%u:%02u.%02u", (unsigned)(cs / 6000),
             (unsigned)((cs % 6000) / 100), (unsigned)(cs % 100));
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
// Полная перерисовка раз в 100 мс дешевле, чем отслеживание отдельных зон,
// и не мешает BLE-задаче (весь вывод идёт в спрайт на UI-ядре).
void draw_drag_screen() {
  auto& d = g();
  DragState st = drag_state();
  DragResult r = drag_result();

  d.fillScreen(TFT_BLACK);
  d.setTextDatum(middle_center);

  // Заголовок экрана фиксированный: цель заранее не выбирается, а достигнутая
  // скорость выводится вместе со временем в основной строке ниже.
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString("DRAG MOD", SCREEN_CENTER_X, 24, 2);

  const char* stateText = "IDLE";
  uint16_t stateColor = 0x8410;
  switch (st) {
    case DragState::Waiting:  stateText = "WAIT IDLE RPM"; stateColor = TFT_ORANGE; break;
    case DragState::Armed:    stateText = "ARMED - GO!";   stateColor = TFT_GREEN;  break;
    case DragState::Running:  stateText = "RUNNING";       stateColor = TFT_GREEN;  break;
    case DragState::Finished: stateText = "DONE";          stateColor = TFT_CYAN;   break;
    case DragState::Aborted:  stateText = drag_abort_text(r.abort); stateColor = TFT_RED; break;
    default: break;
  }
  d.setTextColor(stateColor, TFT_BLACK);
  d.drawString(stateText, SCREEN_CENTER_X, 48, 2);

  uint32_t shown_cs = 0;
  if (st == DragState::Running) shown_cs = drag_elapsed_cs();
  // После финиша оставляем максимум скорости и момент его достижения.
  else if (st == DragState::Finished || st == DragState::Aborted) shown_cs = r.peak_cs;
  // В одной строке и текущая (или максимальная) скорость, и время: "055 - 05.35".
  // Слева всегда три разряда, справа четыре (для замеров >99 с — минуты через ':').
  // До первого сэмпла на Drag не показываем последнее значение с Dash как живое.
  int shown_speed = dragSampleSeen ? cur.speed_kmh : 0;
  if (st == DragState::Finished || st == DragState::Aborted) shown_speed = r.peak_speed;
  char tbuf[16];
  if (shown_cs >= 10000) {
    format_cs(shown_cs, tbuf, sizeof(tbuf));
  } else {
    snprintf(tbuf, sizeof(tbuf), "%02u.%02u",
             (unsigned)(shown_cs / 100), (unsigned)(shown_cs % 100));
  }
  char lineBuf[32];
  snprintf(lineBuf, sizeof(lineBuf), "%03d - %s", shown_speed, tbuf);
  // Готовый заезд сохраняется на экране даже после sim off/потери ELM.
  const bool haveResult =
      (st == DragState::Finished || st == DragState::Aborted) && r.peak_speed > 0;
  const bool haveData = dragSampleSeen || haveResult;
  const uint16_t off = DRAG_SEG_OFF;
  const uint16_t on = st == DragState::Aborted ? TFT_RED : TFT_WHITE;
  const bool idle = st == DragState::Waiting || st == DragState::Armed;
  draw_seg_line(d, lineBuf, SCREEN_CENTER_X, 90, on, off, !haveData, idle);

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
  d.setTextColor(0x8410, TFT_BLACK);
  d.drawString("KM/H", COL_SPEED_X, TABLE_HEADER_Y, 1);
  d.drawString("TIME", COL_TIME_X, TABLE_HEADER_Y, 1);
  d.drawString("SPLIT", COL_SPLIT_X, TABLE_HEADER_Y, 1);
  d.drawFastHLine(TABLE_LEFT, TABLE_HEADER_Y + 10, TABLE_WIDTH, 0x2104);

  for (int i = 0; i < DRAG_MAX_SPLITS; i++) {
    int k = (i + 1) * DRAG_SPLIT_STEP;
    int y = TABLE_FIRST_ROW_Y + i * 17;

    // Следующая недостигнутая отметка подсвечивается, чтобы было видно цель.
    bool next = st == DragState::Running && !r.has[i] && (i == 0 || r.has[i - 1]);
    uint16_t color = r.has[i] ? (next ? TFT_GREEN : TFT_WHITE) : (next ? TFT_ORANGE : DRAG_SEG_OFF);

    char buf[12];
    snprintf(buf, sizeof(buf), "%d", k);
    d.setTextColor(color, TFT_BLACK);
    d.drawString(buf, COL_SPEED_X, y, 2);

    if (r.has[i]) {
      format_cs(r.split_cs[i], buf, sizeof(buf));
      d.drawString(buf, COL_TIME_X, y, 2);
      format_cs(r.delta_cs[i], buf, sizeof(buf));
      d.drawString(buf, COL_SPLIT_X, y, 2);
    } else {
      d.drawString("--.--", COL_TIME_X, y, 2);
      d.drawString("--.--", COL_SPLIT_X, y, 2);
    }
  }

  d.setTextDatum(middle_center);
  d.setTextColor(0x8410, TFT_BLACK);
  d.drawString("DOUBLE TAP - RESET", SCREEN_CENTER_X, 328, 1);
  d.drawString("SWIPE L/R - DASH", SCREEN_CENTER_X, 348, 1);
  flush();
}

// --- Экран поездки (Trip) --------------------------------------------------
// Компоновка выросла из внешнего референса (360x360, в репозиторий не входит), но
// переставлена под то, что реально нужно в дороге:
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
// Первая строка — три колонки, потому что скорость и расход нужны чаще всего и
// стоят рядом; время двигателя и обороты — вторая, температура и напряжение —
// третья. Бейджа источника (● DEMO / ELM OK) больше нет: заголовок экрана
// постоянный, как «DRAG MOD» на замере, а «нет данных» и так видно по прочеркам.
// Нижняя дуга с батареей заменена подсказкой про свайпы: уровня топлива/заряда
// в OBD у Dunk нет, а рисовать выдуманный остаток бака нельзя.
//
// Пробег набран тем же процедурным seven-segment рендером, что скорость на Dash
// и таймер на Drag (draw_seg_digit()): это единственное «приборное» число на
// экране, и оно держит тот же вид, что остальные показания прибора. Остальные
// значения идут обычными шрифтами LovyanGFX: на TRIP важен не «приборный» вид,
// а плотность — семь значений в три строки влезают только так. Font4 (26 px) для
// значений и Font0 (6x8) для подписей дают ту же плотность, что на картинке.
// #D4A448 из референса в RGB565 — 0xD529 (213,165,74). Простое усечение
// 0xD4A4 дало бы (213,149,32): в 565 зелёный занимает 6 бит, и промах на
// единицу младшего бита выглядит как −16 по зелёному, то есть оранжевый
// вместо золотого.
constexpr uint16_t TRIP_GOLD = 0xD529;
constexpr uint16_t TRIP_LABEL = 0x8410;     // подписи, как на Diag
constexpr uint16_t TRIP_RED = TFT_RED;      // перегрев/просадка, как на Dash
// Колонки. В первой строке их три, в остальных — две. Центры нижних рядов взяты
// с референса (там подписи занимают x≈77…155 и ≈214…273, то есть 116 и 243);
// три колонки делят экран ровно: 72 / 180 / 288, средняя под пробегом.
constexpr int TRIP_COL_1 = 72;
constexpr int TRIP_COL_2 = 180;
constexpr int TRIP_COL_3 = 288;
constexpr int TRIP_COL_L = 116;
constexpr int TRIP_COL_R = 243;
// Ряды сетки. Шаг 56 px, подпись — на 22 px ниже значения (Font4 занимает
// 26 px, Font0 — 8 px): между подписью ряда и значением следующего остаётся
// 18 px. Строки расхода больше нет — расход переехал в первую строку, поэтому
// сетка может дышать свободнее, чем в референсе.
constexpr int TRIP_ROW1_Y = 140;
constexpr int TRIP_ROW1_LABEL_Y = 162;
constexpr int TRIP_ROW2_Y = 194;
constexpr int TRIP_ROW2_LABEL_Y = 216;
constexpr int TRIP_ROW3_Y = 248;
constexpr int TRIP_ROW3_LABEL_Y = 270;
// Подсказки под сеткой. Между подписью последнего ряда (270) и «HOLD TO RESET»
// остаётся 28 px — заметно больше, чем между рядами, иначе подсказка читалась
// бы как ещё одна подпись сетки. Ниже 328 «SWIPE L/R - DASH» уже подходит к
// круглой маске: на y=328 ширина хорды 210 px при ширине текста 96.
constexpr int TRIP_HOLD_Y = 308;
constexpr int TRIP_SWIPE_Y = 328;
// Удержание для сброса. Короче 800 мс срабатывало бы от случайного касания,
// дольше — палец успевал бы устать и экран казался «неживым». 1200 мс.
constexpr uint32_t TRIP_HOLD_MS = 1200;
// Порог, после которого подсказка начинает реагировать («KEEP HOLDING»).
// Он меньше порога сброса намеренно: иначе текст менялся бы ровно в тот
// момент, когда палец уже можно отпускать, и все 1.2 с ожидания выглядели бы
// как «ничего не происходит». 400 мс — дольше обычного тапа, поэтому короткое
// касание подсказку не мигает.
constexpr uint32_t TRIP_HOLD_HINT_MS = 400;
// Допуск смещения пальца за время удержания. Больше TAP_MAX_SHIFT (24): за
// 1.2 с рука сдвигается, но это ещё не свайп.
constexpr int TRIP_HOLD_SHIFT = 40;

// Состояние удержания на экране поездки. Сброс срабатывает на отпускании,
// поэтому подсказка ведёт палец в три шага: Idle — обычный текст, Hint —
// «держи дальше», Ready — «можно отпускать». Считается по текущему положению
// пальца, а не защёлкивается: увести палец в сторону — значит передумать, и
// подсказка это сразу показывает.
enum class TripHold { Idle, Hint, Ready };

// Пробег — ровно тот же процедурный seven-segment рендер, что таймер на экране
// замера: цифра 24×36, сегмент 4 px, шаг между цифрами 3 px, знакоместо точки
// 12 px (как у '.' в draw_seg_line). Поле постоянной ширины — четыре разряда и
// точка между третьим и четвёртым: до 100 км показываются целые километры и
// десятые («018.1»), дальше целые километры («9999»). Точка занимает своё
// знакоместо и в целом режиме тоже, иначе группа цифр прыгала бы вбок на первой
// же сотне.
constexpr int TRIP_SEG_W = 24;
constexpr int TRIP_SEG_H = 36;
constexpr int TRIP_SEG_T = 4;
constexpr int TRIP_SEG_GAP = 3;    // как у разрядов таймера на Drag
constexpr int TRIP_SEG_DOT = 12;   // знакоместо точки, как у '.' в draw_seg_line
constexpr int TRIP_SEG_Y = 75;     // центр цифр по вертикали

// Разряды и режим поля. Ведущие нули не выбрасываются и не гаснут: под ними
// остаются серые нули, поэтому поле одной ширины и не читается как пустое
// (просто погашенные сегменты, как у разрядов таймера на Drag, дали бы «.9»
// вместо «000.9»). Золотом горит первая ненулевая цифра и всё правее неё; при
// нулевом счётчике не горит ничего, кроме десятых.
void drawTripDistance(lgfx::LGFX_Device& d, uint32_t meters, int centerX) {
  uint8_t digit[4];
  bool tenths;
  if (meters < 100000u) {
    const uint32_t kms = meters / 1000u;   // 0…99
    digit[0] = 0;                          // сотни всегда нуль: поле не уже
    digit[1] = (uint8_t)((kms / 10u) % 10u);
    digit[2] = (uint8_t)(kms % 10u);
    digit[3] = (uint8_t)((meters % 1000u) / 100u);
    tenths = true;
  } else {
    uint32_t kms = meters / 1000u;
    if (kms > 9999u) kms = 9999u;   // переполнение снимает уже накопитель
    digit[0] = (uint8_t)((kms / 1000u) % 10u);
    digit[1] = (uint8_t)((kms / 100u) % 10u);
    digit[2] = (uint8_t)((kms / 10u) % 10u);
    digit[3] = (uint8_t)(kms % 10u);
    tenths = false;
  }

  // Ведущие нули не гаснут совсем, а рисуются серым нулём: так поле всегда
  // одной ширины и не читается как «пусто» (погашенные сегменты дали бы «.9»
  // вместо «000.9»). Горит первая ненулевая цифра и всё правее неё, а в режиме
  // десятых ещё и младший разряд целой части — единицы километров: без них
  // нулевой пробег выглядел бы как «.0», а «0.4 км» — как «.4». В режиме целых
  // километров целая часть — все четыре разряда, поэтому там активен последний.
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
  // Поле центрируется по цифрам, а не по всей группе с подписью: цифры — это
  // показание, и они должны стоять ровно под заголовком, как скорость на Dash.
  // Иначе «km» шириной 14 px сдвигает всё поле на 11 px влево, и число
  // выглядит сбитым (заметно на глаз именно из-за симметрии с заголовком).
  const int fieldW = 4 * TRIP_SEG_W + 3 * TRIP_SEG_GAP + TRIP_SEG_DOT;
  const int left = centerX - fieldW / 2;
  const int top = TRIP_SEG_Y - TRIP_SEG_H / 2;
  constexpr int STEP = TRIP_SEG_W + TRIP_SEG_GAP;

  for (int i = 0; i < 4; ++i) {
    const int x = left + i * STEP + (i == 3 ? TRIP_SEG_DOT : 0);
    const bool leadZero = i < firstInk && digit[i] == 0;
    draw_seg_digit(d, x, top, TRIP_SEG_W, TRIP_SEG_H, TRIP_SEG_T,
                   leadZero ? 0 : digit[i], leadZero ? TRIP_LABEL : TRIP_GOLD,
                   DRAG_SEG_OFF);
  }
  if (tenths) {
    // Точка по нижней кромке цифр, как '.' в draw_seg_line. Цвет всегда
    // золотой: она стоит между целой частью и десятыми, а десятые — последний
    // разряд поля, то есть ведущим нулём быть не могут.
    d.fillCircle(left + 3 * STEP + TRIP_SEG_DOT / 2,
                 top + TRIP_SEG_H - TRIP_SEG_T / 2, TRIP_SEG_T / 2, TRIP_GOLD);
  }

  // «km» обычным шрифтом и серым, как подписи сетки: единицы — не показание.
  // Font2 (16 px), а не Font4: при тех же 24×36 у цифр подпись Font4 (26 px)
  // была почти в высоту цифры и спорила с показанием. По нижней кромке цифр:
  // чернила Font2 занимают строки 3…14 из 16, поэтому центр строки на 6 px
  // выше низа цифр.
  d.setTextColor(TRIP_LABEL, TFT_BLACK);
  d.setTextDatum(lgfx::middle_left);
  d.drawString(units, left + fieldW + UNIT_GAP, top + TRIP_SEG_H - 6, &fonts::Font2);
  d.setTextDatum(lgfx::middle_center);
}

// Время работы двигателя референс показывает как «0:21» — минуты и секунды
// с ведущим нулём в минутах. После часа — «1:02:03», чтобы не терять часы.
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

// Значения сетки. Номера kind общие с tripValueMissing() и таблицей TRIP_CELLS:
// 0 — время, 1 — средняя скорость, 2 — максимальная, 3 — максимальные обороты,
// 4 — температура, 5 — напряжение, 6 — средний расход.
// Скорости целые км/ч без единиц, они в подписи; вольты и расход — с одной
// десятой, как на Dash.
void formatTripValue(int kind, const TripStats& st, char* out, size_t len) {
  switch (kind) {
    case 0: formatTripTime(st.engine_ms, out, len); break;
    case 1: snprintf(out, len, "%u", (unsigned)st.avg_speed); break;
    case 2: snprintf(out, len, "%u", (unsigned)st.max_speed); break;
    // Обороты — просто числом, без разделителя тысяч: запятая в «5,241»
    // читалась как часть числа в плотной сетке (как десятичный разделитель у
    // вольт и расхода рядом), а на приборке такое разделение не принято.
    case 3: snprintf(out, len, "%u", (unsigned)st.max_rpm); break;
    case 4: snprintf(out, len, "%d", (int)st.max_coolant); break;
    case 6:
      snprintf(out, len, "%u.%u", (unsigned)(st.avg_l100_x10 / 10u),
               (unsigned)(st.avg_l100_x10 % 10u));
      break;
    default:  // 5 — MIN VOLTS
      snprintf(out, len, "%u.%u", (unsigned)(st.min_volt_dv / 10),
               (unsigned)(st.min_volt_dv % 10));
      break;
  }
}

// Значение ещё не накоплено: прочерк вместо нуля. Ноль как «максимум» выглядит
// как показание, а не как отсутствие данных. Пока не пришло ни одного сэмпла,
// прочерк у всех полей: поездка могла быть только что сброшена, но могла и не
// начаться — отличить это по нулям нельзя, а врать «0 км/ч» не нужно.
bool tripValueMissing(int kind, const TripStats& st) {
  switch (kind) {
    case 4: return st.max_coolant <= COOLANT_NO_DATA;
    case 5: return st.min_volt_dv == 0;
    case 0: return st.engine_ms == 0;
    // Расход неизвестен, пока не набралось 100 м с известным расходом или пока
    // ЭБУ вообще не отдаёт 015E/0110. Ноль при известном расходе — честное
    // «0.0»: двигатель работал, машина не ехала.
    case 6: return st.fuel_dist_m < 100u || !st.hasFuel;
    default:
      return st.engine_ms == 0 && st.max_rpm == 0 && st.distance_m == 0;
  }
}

// Ключ «что сейчас видно на экране». Счётчики меняются на каждом сэмпле
// (пробег — по метрам), а полный кадр стоит 252 КБ по QSPI: перерисовываем
// только когда изменилось само изображение, то есть видимая десятая километра,
// секунда времени или любой из максимумов.
struct TripDrawKey {
  uint32_t dist100;  // пробег в сотнях метров — то, что видно на экране
  uint32_t seconds;  // время двигателя
  uint16_t max_speed;
  uint16_t max_rpm;
  int16_t max_coolant;
  uint16_t min_volt_dv;
  uint16_t fuel_x10;
  bool hasFuel;      // прочерк меняется на число и при нулевом avg_l100_x10
  uint8_t avg_speed;
};

// Источник данных (ELM/симуляция/нет связи) в ключ не входит: на экране его
// больше не видно, а «нет данных» и так выражается прочерками. Иначе кадр
// перерисовывался бы при каждом переподключении адаптера впустую.
TripDrawKey trip_draw_key(const TripStats& st) {
  TripDrawKey k;
  k.dist100 = st.distance_m / 100u;
  k.seconds = st.engine_ms / 1000u;
  k.max_speed = st.max_speed;
  k.max_rpm = st.max_rpm;
  k.max_coolant = st.max_coolant;
  k.min_volt_dv = st.min_volt_dv;
  // Меньше 100 м с известным расходом на экране выглядит как «--», поэтому всё
  // это в ключе одно состояние: иначе кадр перерисовывался бы от каждой десятой
  // литра, пока значение ещё не показывается.
  k.fuel_x10 = st.fuel_dist_m < 100u ? 0 : st.avg_l100_x10;
  k.hasFuel = st.hasFuel;
  k.avg_speed = st.avg_speed;
  return k;
}

bool sameTripKey(const TripDrawKey& a, const TripDrawKey& b) {
  return a.dist100 == b.dist100 && a.seconds == b.seconds &&
         a.max_speed == b.max_speed && a.max_rpm == b.max_rpm &&
         a.max_coolant == b.max_coolant && a.min_volt_dv == b.min_volt_dv &&
         a.fuel_x10 == b.fuel_x10 && a.hasFuel == b.hasFuel &&
         a.avg_speed == b.avg_speed;
}

// Что нарисовано сейчас. Полный кадр — 252 КБ из PSRAM по QSPI, поэтому экран
// перерисовывается не по таймеру, а когда меняется видимое изображение; один
// лишний кадр нужен при входе, сбросе и смене состояния «держим для сброса».
TripDrawKey drawnTripKey;
bool drawnTripKeyValid = false;
TripHold drawnTripHold = TripHold::Idle;

TripHold tripHoldState() {
  if (screen() != Screen::Trip || !touch.pressed) return TripHold::Idle;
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

void draw_trip_screen() {
  auto& d = g();
  const TripStats st = trip_stats();
  const TripHold hold = tripHoldState();

  d.fillScreen(TFT_BLACK);
  d.setTextDatum(middle_center);

  // Заголовок постоянный, как «DRAG MOD» на экране замера: MOD — от «mode».
  // Бейджа источника (● DEMO / ELM OK / NO DATA) нет: он занимал строку ради
  // одного слова, а «нет данных» и так видно по прочеркам вместо чисел.
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString("TRIP MOD", SCREEN_CENTER_X, 24, 2);

  // Пробег — процедурный seven-segment того же размера, что таймер на экране
  // замера (см. drawTripDistance()). Центр 75: цифры идут 57…93, то есть по
  // 17 px до заголовка (он доходит до 40) и до разделителя на 110 — число стоит
  // ровно посередине оставшейся полосы.
  drawTripDistance(d, st.distance_m, SCREEN_CENTER_X);

  d.drawFastHLine(70, 110, 220, 0x2104);

  for (const TripCell& cell : TRIP_CELLS) {
    char val[16];
    uint16_t color = TFT_WHITE;
    if (tripValueMissing(cell.kind, st)) {
      snprintf(val, sizeof(val), "--");
      color = TRIP_LABEL;
    } else {
      formatTripValue(cell.kind, st, val, sizeof(val));
      // Красный только там, где он значит проблему: перегрев и просадка
      // питания по тем же порогам, что иконки на главном экране.
      if (cell.kind == 4 && st.max_coolant > gSettings.coolantHigh) color = TRIP_RED;
      if (cell.kind == 5 &&
          st.min_volt_dv < (uint16_t)lroundf(gSettings.voltLow * 10.0f))
        color = TRIP_RED;
    }
    d.setTextColor(color, TFT_BLACK);
    d.drawString(val, cell.x, cell.y, &fonts::Font4);
    // Знак «°» у температуры — цветом значения, как на Dash: он часть числа, а
    // не подписи. Font4 рисует отдельный символ градуса как «?», поэтому кружок
    // дорисовывается вручную справа от цифр.
    if (cell.kind == 4 && !tripValueMissing(4, st)) {
      const int w = d.textWidth(val, &fonts::Font4);
      d.drawCircle(cell.x + w / 2 + 5, cell.y - 9, 4, color);
      d.drawCircle(cell.x + w / 2 + 5, cell.y - 9, 3, color);
    }
    d.setTextColor(TRIP_LABEL, TFT_BLACK);
    d.drawString(cell.text, cell.x, cell.labelY, 1);
  }

  // Сброс — удержанием, поэтому подсказка стоит под данными, а не кнопкой:
  // случайное касание не должно обнулять поездку. Пока палец на экране, текст
  // проходит три состояния, чтобы 1.2 с ожидания не выглядели как «экран не
  // отвечает»: сначала приглашение, потом «держи дальше», и только когда
  // отпускание уже сбросит — «отпускай».
  static const char* const holdText[3] = {"HOLD TO RESET", "KEEP HOLDING", "RELEASE NOW"};
  const bool holdReady = hold == TripHold::Ready;
  d.setTextColor(holdReady ? TFT_ORANGE : TRIP_LABEL, TFT_BLACK);
  d.drawString(holdText[(int)hold], SCREEN_CENTER_X, TRIP_HOLD_Y, 1);
  d.setTextColor(0x4208, TFT_BLACK);
  d.drawString("SWIPE L/R - DASH", SCREEN_CENTER_X, TRIP_SWIPE_Y, 1);

  // Запоминаем, что попало в кадр: следующий такт сравнит с этим ключом и не
  // станет перерисовывать экран, пока значения не изменились.
  drawnTripKey = trip_draw_key(st);
  drawnTripKeyValid = true;
  drawnTripHold = hold;
  flush();
}

// --- Экран диагностики -----------------------------------------------------
// Компоновка повторяет приборную панель:
//   - в центре окружность диаметром в половину экрана (r=90) — статус DTC;
//   - вокруг неё 9 секторов с показателями; в каждом блок «подпись / значение»
//     стоит горизонтально, подпись мелкая серая сверху, значение крупнее и
//     цветное под ней;
//   - по внешнему периметру сектора — толстая дуга, длина которой соответствует
//     значению в своём диапазоне;
//   - нижний слот кольца (52° внизу, между COOLANT и VOLT) отдан подсказкам:
//     состояние связи с ELM и напоминание про свайп.
// Кольцо неравномерное: верхний сектор оборотов шире остальных (44°), чтобы
// пятизначное «12000» в Font4 влезало между кругом и дугой. Подсказкам нужен
// ещё более широкий слот: две строки текста не помещаются в узкий сектор.
// Поэтому нижний слот занимает 52°, обороты — 44°, а оставшиеся 264° делятся
// поровну между восемью метриками (по 33°). Сумма 44 + 52 + 8·33 = 360°, так
// что кольцо стыкуется без зазора и сдвига.
// Статика (окружность и приглушённые дуги) рисуется один раз; при изменении
// значения перерисовываются только его блок и его дуга. Полный кадр 252 КБ по
// QSPI на каждый такт опроса не нужен: блок — это прямоугольник, дуга — сектор.
// Профиль опроса включается только пока экран открыт (см. switchScreen), а сам
// DTC приходит раз в 5 с из elmTask.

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
// Ширина у каждого сектора своя: Font4 заметно шире Font2 (цифра 14 px против 8),
// и общая ширина по худшему случаю (`12000` — 70 px) вытолкнула бы узкие блоки
// за пределы сектора и в дугу. Поэтому берётся худшее содержимое своего сектора:
// значение по максимуму шкалы или подпись, если она длиннее, плюс 2 px запаса.
// Проверено расчётом: при R=125 углы блоков (с 1 px стирания) лежат в 91.7…159.4
// от центра — ни круг r=90, ни дуга с r=165 не задеваются, блоки не пересекаются.
// Самый тесный — ADV с «-10.5» (57 px): до дуги остаётся 4.6 px, потому что он
// стоит почти горизонтально и ширина блока ложится поперёк кольца.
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
// экрана: 180 − 175 = 5 px. Внутренний задаёт толщину: 175 − 165 = 10 px.
// Толщину снимаем только с внутренней стороны — наружный край остаётся на месте,
// иначе кольцо съезжает к центру и начинает давить на блоки с текстом.
constexpr int DIAG_ARC_R_IN = 165;
constexpr int DIAG_ARC_R_OUT = 175;
constexpr int DIAG_ARC_CAP = (DIAG_ARC_R_OUT - DIAG_ARC_R_IN) / 2;  // 5 — скругление концов
constexpr uint8_t DIAG_ARC_DIM = 22;      // яркость незаполненной части, %
constexpr uint16_t DIAG_DIM = 0x2104;     // обводка центрального круга
constexpr uint16_t DIAG_LABEL_COLOR = 0x8410;
// Подсказки в нижнем слоте: две строки по центру круга. Статус связи — Font2,
// он главнее; напоминание про свайп — Font0, оно служебное.
// Опущены ниже центра circle (r=90): строка статуса начинается через 26 px под
// его нижней точкой. Верхняя граница продиктована блоками COOLANT/VOLT: они
// заканчиваются на y = 292 вместе со стиранием, и до статуса остаётся 4 px.
// Ниже свайпа до края экрана ещё 18 px, поэтому слот не выглядит поджатым.
constexpr int DIAG_HINT_Y1 = 126;         // смещение от центра: состояние связи
constexpr int DIAG_HINT_Y2 = 156;         // и напоминание про свайп

// Два байта DTC по SAE J2012: биты 15-14 — категория P/C/B/U, биты 13-12 —
// старший разряд номера, затем младшая полубайта старшего байта (биты 11-8) и
// целиком младший байт. 0x0133 -> P0133, 0xC158 -> U0158.
void formatDtcCode(uint16_t code, char* out, size_t len) {
  static const char kind[4] = {'P', 'C', 'B', 'U'};
  snprintf(out, len, "%c%X%X%02X", kind[(code >> 14) & 3],
           (code >> 12) & 3, (code >> 8) & 0xF, code & 0xFF);
}

// Начало и ширина сектора i. Кольцо идёт по часовой стрелке от левого края
// нижнего слота (116°): сначала левая половина снизу вверх, затем верхний
// сектор оборотов, затем правая половина сверху вниз. Сектор оборотов шире
// остальных, поэтому ширина берётся из DIAG_RPM_DEG, а не из DIAG_SEG_DEG.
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

// Ограничивающий прямоугольник участка кольца rIn..rOut между двумя углами.
// Учитываются оба радиуса: по одному наружному внутренняя дуга выходит за
// границы и на панели остаются старые пиксели.
//
// padPx — запас в пикселях по всем сторонам. Кружки на концах дуги ( радиус
// DIAG_ARC_CAP) лежат перпендикулярно радиусу, поэтому расширять углы
// бесполезно: диск всё равно выходит за крайние точки выборки. Проще и
// надёжнее раздуть готовый прямоугольник на этот радиус.
void markRingDirty(float fromDeg, float toDeg, int rIn, int rOut, int padPx = 1) {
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
    for (float a = ceilf(fromDeg / 3.0f) * 3.0f; a < toDeg; a += 3.0f) add(a, r);
  }
  addDirtyRect(minX - padPx, minY - padPx,
               maxX - minX + 2 * padPx + 1, maxY - minY + 2 * padPx + 1);
}

// Что уже нарисовано в секторах и в центре. Сравнение идёт по готовой строке,
// проценту дуги и цвету: перерисовка нужна только когда картинка действительно
// меняется, а не на каждый снимок OBD.
struct DiagCache {
  bool valid = false;   // false — нарисовать всё заново
  char text[DIAG_SECTOR_COUNT][12] = {};
  uint16_t color[DIAG_SECTOR_COUNT] = {};   // цвет значения (у температуры/вольт — по порогам)
  uint8_t pct[DIAG_SECTOR_COUNT] = {};
  bool centerValid = false;
  bool hintValid = false;
  uint8_t hintLink = 0;   // состояние связи, для которого нарисованы подсказки
  uint8_t dtcKey = 0;   // 0 — не рисовалось, дальше diagDtcKind
  uint8_t dtcCount = 0;
  uint16_t dtcCodes[4] = {};
};
DiagCache diagCache;
bool diagStaticDrawn = false;

// Сброс кэша: экран перерисовать целиком. Нужен при входе на экран (в спрайте
// ещё лежит предыдущий экран) и после правки настроек — от них зависят цвета.
void diagInvalidate() {
  diagStaticDrawn = false;
  diagCache = DiagCache();
}

// Дуга сектора со скруглёнными концами. fillArc сам концы не скругляет, а
// кружки по краям дают «каплю», как на приборной панели, и убирают срез на
// стыке яркой и приглушённой частей.
// Сектор ADV переходит через 360° (361…388) и VOLT за ним (394…421); fillArc
// заливает меньший клин между двумя лучами, а сектор всегда уже 180°, поэтому
// обёртка через ноль ничего не ломает — fmod внутри fillEllipseArc даёт 1…28.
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

// Приглушённая дуга на весь сектор — фон для яркой части значения. Рисуется в
// статике; при смене значения её перерисовывают, чтобы стереть старую яркую
// часть, когда показатель уменьшился.
//
// Перед заливкой кольцо сектора стирается чёрным на 1 px шире с обеих сторон.
// Это не перестраховка: fillArc красит с допуском ±0.5 px, а кружки-капли по
// концам дуги достают до rIn − 0.5, поэтому яркая часть оставляет за пределами
// базы кайму в 1 px. База с теми же радиусами её не перекрывает, и на панели
// остаётся цветная точка (наблюдалось на COOLANT: 2 красных пикселя на
// r = 157.3 после уменьшения значения). Стирание идёт точно в угле сектора,
// капли соседей лежат за зазором DIAG_SEG_GAP, поэтому их не задевает.
//
// Стирание расширено по углу на DIAG_ARC_CAP_DEG: капля — круг радиусом 6 px,
// и её половина выступает за конец дуги (на SPEED после спада с 99 оставался
// зелёный пиксель на 322.5° при границе сектора 322°). Расширение 2.6° меньше
// свободной середины зазора (6° − 2.04° капли соседа), поэтому чужие концы
// не задеваются.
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
  d.drawCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_CENTER_R, DIAG_DIM);
  for (int i = 0; i < DIAG_SECTOR_COUNT; i++) diagArcBase(i);
  needFullFlush = true;
}

// Значение одного сектора: строка, доля для дуги и цвет. Диапазоны подобраны
// по рабочим значениям Honda Dunk; неподдерживаемый PID даёт прочерк и пустую
// дугу, а не ноль. Порядок case соответствует diagSectorLabel().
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
    color = DIAG_LABEL_COLOR;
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

void draw_diag_center(bool dtcLive) {
  auto& d = g();
  ElmDtcInfo dtc;
  const bool haveDtc = diagTakeDtc(dtc);
  const uint8_t kind = diagDtcKind(dtcLive, haveDtc, dtc);

  d.fillCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_CENTER_R - 1, TFT_BLACK);
  d.drawCircle(SCREEN_CENTER_X, SCREEN_CENTER_Y, DIAG_CENTER_R, DIAG_DIM);
  addDirtyRect(SCREEN_CENTER_X - DIAG_CENTER_R, SCREEN_CENTER_Y - DIAG_CENTER_R,
               DIAG_CENTER_R * 2 + 1, DIAG_CENTER_R * 2 + 1);
  d.setTextDatum(middle_center);

  d.setTextColor(DIAG_LABEL_COLOR, TFT_BLACK);
  d.drawString("STORED DTC", SCREEN_CENTER_X, SCREEN_CENTER_Y - 46, 1);

  // Строки короткие намеренно: в круг r=90 длинная фраза в Font2 не влезает —
  // 10 символов дают ~85 px при доступных 171, а вместе с двумя рядами кодов
  // (y=14 и y=36) центр становится тесным. Состояние связи вынесено в нижний
  // слот кольца, поэтому здесь его больше нет.
  const char* dtcText;
  uint16_t dtcColor;
  switch (kind) {
    case 1:  dtcText = "DTC N/A";    dtcColor = DIAG_LABEL_COLOR; break;
    case 2:  dtcText = "WAIT...";    dtcColor = TFT_ORANGE;       break;
    case 3:  dtcText = "NO CODES";   dtcColor = TFT_GREEN;        break;
    case 4:  dtcText = "DTC FOUND";  dtcColor = TFT_RED;          break;
    default: dtcText = "NO ANSWER";  dtcColor = TFT_ORANGE;       break;
  }
  d.setTextColor(dtcColor, TFT_BLACK);
  d.drawString(dtcText, SCREEN_CENTER_X, SCREEN_CENTER_Y - 20, 2);

  // Коды — сеткой 2×2 под статусом, тем же шрифтом Font2, что и статус: пять
  // символов занимают 39 px, а между колонками остаётся 29 px при допуске круга
  // ±82 px на этой высоте. Что не влезло, показывает счётчик.
  // Непарный последний код центрируется: иначе единственный код рисовался бы
  // в левой колонке (x = центр - 34) и выглядел прижатым к краю круга.
  const uint8_t shown = (kind == 4) ? (dtc.count > 4 ? 4 : dtc.count) : 0;
  for (uint8_t i = 0; i < shown; i++) {
    char code[8];
    formatDtcCode(dtc.codes[i], code, sizeof(code));
    const bool rowEnds = (i + 1 >= shown);           // последний код в наборе
    const bool oddRow = ((i / 2) * 2 + 2 > shown);   // в его ряду только один
    int x;
    if (rowEnds && oddRow) x = SCREEN_CENTER_X;      // одинокий — по центру
    else x = (i % 2 == 0) ? SCREEN_CENTER_X - 34 : SCREEN_CENTER_X + 34;
    const int y = SCREEN_CENTER_Y + (i < 2 ? 14 : 36);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString(code, x, y, 2);
  }
  if (shown && dtc.count > shown) {
    char buf[16];
    snprintf(buf, sizeof(buf), "+%u MORE", (unsigned)(dtc.count - shown));
    d.setTextColor(DIAG_LABEL_COLOR, TFT_BLACK);
    // Отступ от нижнего ряда кодов увеличен: при y=+54 (было) счётчик стоял
    // вплотную к нему — 6 px по краям глифов. При +62 зазор 14 px, а нижняя
    // точка строки (+66) остаётся внутри круга r=90 (радиус угла ~69).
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
  d.setTextColor(DIAG_LABEL_COLOR, TFT_BLACK);
  d.drawString(diagSectorLabel(i), x, y + DIAG_LABEL_DY, 1);
  d.setTextColor(color, TFT_BLACK);
  // Font4 (26 px): крупнее встроенного Font2 (16 px). Font2 ×2 не подходит —
  // «12000» в нём занимает 80 px и не влезает между кругом и дугой.
  d.drawString(text, x, y + DIAG_VALUE_DY, 4);
}

// Нижний слот кольца: состояние связи с адаптером и напоминание про свайп.
// Слот широкий (52°), но дуги у него нет — здесь текст, поэтому он и не входит
// в цикл показателей. Стирается только прямоугольник самого текста: полную
// ширину слота брать нельзя, по её краям стоят блоки COOLANT/VOLT, и заливка во
// всю ширину срезала бы им значения.
void draw_diag_hints(uint8_t link) {
  auto& d = g();
  const int y1 = SCREEN_CENTER_Y + DIAG_HINT_Y1;
  const int y2 = SCREEN_CENTER_Y + DIAG_HINT_Y2;

  const char* linkText = link == 2 ? "SIMULATION" : (link == 1 ? "ELM OK" : "ELM OFFLINE");
  const uint16_t linkColor =
      link == 2 ? TFT_ORANGE : (link == 1 ? TFT_GREEN : DIAG_LABEL_COLOR);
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
  d.setTextColor(DIAG_LABEL_COLOR, TFT_BLACK);
  d.drawString(swipeText, SCREEN_CENTER_X, y2, &fonts::Font0);
}

void draw_diag_screen() {
  if (!diagStaticDrawn) {
    draw_diag_static();
    diagStaticDrawn = true;
    diagCache = DiagCache();
  }

  const bool simMode = sim_is_active();
  const bool linked = elm_is_connected();
  const bool live = simMode || linked;
  const uint8_t link = simMode ? 2 : (linked ? 1 : 0);
  // DTC приходит только от реального адаптера (Mode 03). В симуляции ответа
  // нет, поэтому центр показывает "DTC N/A" — если только состояние не задано
  // вручную командой "sim dtc ...", тогда оно считается живым.
  const bool dtcLive = linked || sim_is_dtc_overridden();

  for (int i = 0; i < DIAG_SECTOR_COUNT; i++) {
    char text[12];
    uint16_t color;
    float frac;
    diagSectorValue(i, live, text, sizeof(text), frac, color);
    const uint8_t pct = (uint8_t)lroundf(frac * 100.0f);
    const float a0 = diagSectorFrom(i);
    const float a1 = diagSectorTo(i);

    if (!diagCache.valid || strcmp(text, diagCache.text[i]) != 0 ||
        color != diagCache.color[i]) {
      draw_diag_block(i, text, color);
      snprintf(diagCache.text[i], sizeof(diagCache.text[i]), "%s", text);
      diagCache.color[i] = color;
    }

    if (!diagCache.valid || pct != diagCache.pct[i]) {
      // Сначала приглушённая дуга на весь сектор, затем яркая на долю значения:
      // так уменьшение значения не оставляет старых пикселей.
      diagArcBase(i);
      diagArcSpan(a0, a0 + (a1 - a0) * ((float)pct / 100.0f), color);
      // Дуга с каплями выходит за углы сектора на радиус капли, поэтому
      // «грязный» прямоугольник считается по расширенным границам — ровно тем
      // же, что и стирание в diagArcBase(), иначе на панели останется кайма.
      markRingDirty(a0 - DIAG_ARC_ERASE_PAD_DEG, a1 + DIAG_ARC_ERASE_PAD_DEG,
                    DIAG_ARC_R_IN - DIAG_ARC_CAP, DIAG_ARC_R_OUT + DIAG_ARC_CAP,
                    DIAG_ARC_CAP + 1);
      diagCache.pct[i] = pct;
    }
  }

  // Подсказки в нижнем слоте зависят только от состояния связи, поэтому
  // перерисовываются при его смене и при полной перерисовке экрана.
  if (!diagCache.hintValid || diagCache.hintLink != link) {
    draw_diag_hints(link);
    diagCache.hintValid = true;
    diagCache.hintLink = link;
  }

  // Центр обновляется по «ключу картинки»: статус, число кодов, сами коды и
  // состояние связи. Обновление раз в 250 мс снимок не меняет, поэтому лишних
  // перерисовок круга не будет.
  ElmDtcInfo dtc;
  const bool haveDtc = diagTakeDtc(dtc);
  const uint8_t kind = diagDtcKind(dtcLive, haveDtc, dtc);
  const uint8_t count = kind == 4 ? dtc.count : 0;
  bool centerChanged = !diagCache.centerValid || diagCache.dtcKey != kind ||
                       diagCache.dtcCount != count;
  if (!centerChanged) {
    for (uint8_t i = 0; i < 4 && i < count; i++)
      if (diagCache.dtcCodes[i] != dtc.codes[i]) centerChanged = true;
  }
  if (centerChanged) {
    draw_diag_center(dtcLive);
    diagCache.centerValid = true;
    diagCache.dtcKey = kind;
    diagCache.dtcCount = count;
    for (uint8_t i = 0; i < 4; i++)
      diagCache.dtcCodes[i] = i < count ? dtc.codes[i] : (uint16_t)0;
  }

  diagCache.valid = true;
  flushDirty();
}

// --- Экран «Об устройстве» -------------------------------------------------
// Пришёл на смену экрану Settings: значения настроек больше не выводятся,
// править их можно только в веб-форме. Остались данные с бывшей заставки
// (название и модель), идентификация платы, дата сборки и кнопка WEB.

void draw_about_screen() {
  auto& d = g();
  const bool webOn = web_is_enabled();
  d.fillScreen(TFT_BLACK);
  d.setTextDatum(middle_center);

  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString("ABOUT", SCREEN_CENTER_X, 34, 2);
  d.setTextColor(TFT_GREEN, TFT_BLACK);
  d.drawString("SmartDash", SCREEN_CENTER_X, 68, 2);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString(gSettings.model, SCREEN_CENTER_X, 96, 2);
  d.drawFastHLine(40, 120, 280, 0x2104);

  static const char* labels[] = {"BOARD", "DISPLAY", "BUILD", "STORAGE"};
  d.setTextDatum(middle_left);
  d.setTextColor(0xC618, TFT_BLACK);
  for (int i = 0; i < 4; i++) d.drawString(labels[i], 58, 136 + i * 28, 1);
  d.setTextDatum(middle_right);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.drawString("JC3636W518C", 302, 136, 1);
  d.drawString("360x360 ST77916", 302, 164, 1);
  d.drawString(__DATE__ " " __TIME__, 302, 192, 1);
  // Строка карты: без неё непонятно, почему журналы пустые. NO CARD — красный,
  // как и признак проблемы; рабочая карта — обычный белый.
  const bool sdOn = storage_sd_ready();
  d.setTextColor(sdOn ? TFT_WHITE : 0xF800, TFT_BLACK);
  d.drawString(storage_sd_label().c_str(), 302, 220, 1);
  aboutSdShown = sdOn;

  d.drawFastHLine(40, 244, 280, 0x2104);
  d.setTextDatum(middle_center);
  d.setTextColor(0x8410, TFT_BLACK);
  d.drawString(webOn ? web_ap_ssid().c_str() : "WEB DISABLED", SCREEN_CENTER_X, 264, 1);

  // Единственный интерактивный элемент экрана: радио включается только по тапу.
  // Поднятие AP занимает сотни мс и делается в отдельной задаче, поэтому есть
  // промежуточное состояние — иначе кажется, что тап не сработал.
  const bool webBusy = web_is_busy();
  const uint16_t btnBg = webBusy ? 0x6A40 : (webOn ? 0x0420 : 0x4208);
  d.fillRoundRect(WEB_BTN.x, WEB_BTN.y, WEB_BTN.w, WEB_BTN.h, 8, btnBg);
  d.setTextColor(webBusy ? TFT_BLACK : (webOn ? TFT_GREEN : TFT_BLACK), btnBg);
  const char* btnText =
      webBusy ? (web_is_requested() ? "WEB STARTING..." : "WEB STOPPING...")
              : (webOn ? "WEB ON - TAP TO DISABLE" : "WEB OFF - TAP TO ENABLE");
  d.drawString(btnText, WEB_BTN.x + WEB_BTN.w / 2, WEB_BTN.y + WEB_BTN.h / 2, 1);

  d.setTextColor(0x8410, TFT_BLACK);
  d.drawString("SWIPE UP - BACK", SCREEN_CENTER_X, 340, 1);
  flush();
}

// Тап-зоны: на ELM — Scan/список, на Phone — Start/Scan/Stop/список, на About —
// только кнопка WEB. Дашборд, Drag, Diag и Nav тапы игнорируют: навигация свайпом,
// а случайное касание не должно менять радио.
// Двойной тап на Nav — прыжок к краю списка: справа самое свежее, слева самое
// старое. После прыжка вправо экран снова следит за свежим (новые уведомления
// сразу видны), после прыжка влево — стоит на старой записи.
void handle_nav_double_tap(int32_t x)
{
  const size_t n = ancs_note_count();
  if (n == 0)
    return;
  if (x < SCREEN_CENTER_X)
    nav.pin(n - 1);  // самое старое
  else
    nav.followFresh();  // самое свежее
  navScreenDirty = true;
  SD_LOG("[UI] nav double tap -> pos %u/%u follow=%d\n", (unsigned)nav.sel,
         (unsigned)n, (int)nav.follow);
}

void handle_tap(int32_t x, int32_t y) {
  if (screen() == Screen::About) {
    if (WEB_BTN.contains(x, y)) {
      web_set_enabled(!web_is_enabled());
      draw_about_screen();
    }
    return;
  }
  if (screen() == Screen::Nav)
  {
    // Листание истории уведомлений тапами по половинам экрана: тап слева —
    // предыдущее (более старое) сообщение, справа — следующее (к свежим).
    // Вертикальные свайпы оставлены для навигации между экранами.
    const size_t n = ancs_note_count();
    if (n == 0)
      return; // листать нечего
    // Одиночный тап — шаг на одно сообщение.
    if (x < SCREEN_CENTER_X)
    {
      if (nav.sel + 1 < n)
      {
        nav.sel++;
        navScreenDirty = true;
      }
    }
    else
    {
      if (nav.sel > 0)
      {
        nav.sel--;
        navScreenDirty = true;
      }
    }
    // Слежение выключается, пока выбрано не самое свежее, и включается, когда
    // пользователь дошёл до позиции 0: держать «закрепление» на первой записи
    // незачем, иначе следующие уведомления снова окажутся за кадром.
    // pin() заодно фиксирует UID выбранного соседнего сообщения, иначе
    // draw_nav_screen() вернул бы позицию к прежнему.
    if (nav.sel == 0)
      nav.followFresh();
    else
      nav.pin(nav.sel);
    return;
  }
  if (screen() == Screen::PhoneConnect)
  {
    const bool on = ancs_is_enabled();
    if (PHONE_BTN.contains(x, y))
    {
      if (on)
      {
        // «Disconnect» возвращает радио адаптеру: выключение режима снимает
        // подписки, отпускает elmTask и запускает обычный цикл ELM.
        ancs_set_enabled(false);
      }
      else
      {
        // «Connect» включает режим и подключается к сохранённому телефону
        // из NVS (если телефон не спарен — просто ждёт в рекламе).
        ancs_set_enabled(true);
        ancs_connect_saved();
      }
      phoneScreenDirty = true;
    }
    return;
  }

  if (screen() != Screen::ElmConnect) return;

  if (ELM_SCAN_BTN.contains(x, y)) {
    if (elm_is_paused())
    {
      // Радио держит телефон: тап по Scan переключает обратно на ELM327.
      ancs_set_enabled(false);
      elm_screen_dirty = true;
      return;
    }
    connectTarget = "";
    elm_start_scan();
    elm_screen_dirty = true;
    return;
  }
  // Подключённый адаптер показывается как информация, а не как список: тапы
  // по области списка игнорируются. Для смены устройства есть кнопка Scan.
  if (elm_is_connected()) return;
  const int row = elm_list_row_at(x, y);
  if (row >= 0) {
    ElmScanEntry entries[ELM_LIST_COUNT];
    size_t n = elm_get_found(entries, ELM_LIST_COUNT);
    if (row < (int)n) {
      connectTarget = entries[row].address;
      elm_connect(connectTarget);
      elm_screen_dirty = true;
    }
  }
}

// Двойной тап по экрану замера: прервать заезд и вернуть автомат в ожидание
// холостых, не оставляя в истории незавершённый CSV.
void resetDragRun() {
  storage_drag_reset();
  drag_begin();
  dragSampleSeen = false;
  elm_set_race_mode(elm_is_connected());
  lastDragState = drag_state();
  dragScreenDirty = true;
  storage_log("DRAG RESET");
  draw_drag_screen();
}

// Удержание на экране поездки: палец больше TRIP_HOLD_MS в любой точке экрана
// сбрасывает счётчики. Отдельного тап-обработчика нет: сброс — не то действие,
// которое стоит вешать на случайное короткое касание.
void resetTripRun() {
  trip_reset();
  // Кадр рисуется здесь же, и draw_trip_screen() оставляет актуальный
  // drawnTripKey: ui_loop() в этом такте увидит совпадение и не выведет второй
  // полный кадр (252 КБ по QSPI).
  draw_trip_screen();
}

// Опрос CST816S. Свайп >=60 px за 1 с:
//   вверх с Dash — ELM Monitor, вниз с Dash — About (бывший Settings);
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
        Screen target = screen();
        bool vertical = ady >= SWIPE_MIN_PX && ady > adx * SWIPE_RATIO;
        bool horizontal = adx >= SWIPE_MIN_PX && adx > ady * SWIPE_RATIO &&
                          screen() != Screen::ElmConnect && screen() != Screen::About &&
                          screen() != Screen::PhoneConnect;

        if (vertical && dy < 0 && screen() == Screen::Dash) {
          target = Screen::ElmConnect;
        } else if (vertical && dy > 0 && screen() == Screen::Dash) {
          target = Screen::About;
        }
        else if (vertical && dy < 0 && screen() == Screen::Nav)
        {
          target = Screen::PhoneConnect;
        }
        else if (vertical && dy < 0 && screen() == Screen::About)
        {
          target = Screen::Dash;
        }
        else if (vertical && dy > 0 && screen() == Screen::ElmConnect)
        {
          target = screenState.elmReturn;
        }
        else if (vertical && dy > 0 && screen() == Screen::PhoneConnect)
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
          // About), экран меняется сразу, как раньше.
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
  // в той же половине экрана: два тапа «слева, справа» — это листание, а не
  // прыжок к краю.
  const bool secondTap = touch.lastTapAt && now - touch.lastTapAt <= 400;
  const bool sameHalf = touch.lastTapLeft == (touch.startX < SCREEN_CENTER_X);
  // Удержание на Trip. Сброс выполняется на отпускании, а не в момент порога:
  // так палец сначала видит подсказку RELEASE NOW, а увести палец в сторону до
  // отпускания — значит передумать. Условие пересчитывается по конечному
  // положению пальца, поэтому «отмена» работает буквально.
  if (screen() == Screen::Trip && now - touch.startedAt >= TRIP_HOLD_MS &&
      adx < TRIP_HOLD_SHIFT && ady < TRIP_HOLD_SHIFT) {
    // Касание не должно заодно засчитаться тапом и попасть в серию двойных.
    touch.lastTapAt = 0;
    touch.lastTapLeft = false;
    touch.lastClick = now;
    SD_LOGln("[UI] trip reset (hold)");
    resetTripRun();
    return;
  }
  if (isTap && screen() != Screen::Drag && screen() != Screen::Nav) {
    touch.lastTapAt = 0;
    touch.lastTapLeft = false;
  }
  if (isTap && screen() == Screen::Drag && secondTap) {
    // Второй тап за 400 мс — сброс замера. Третий не продолжает серию.
    touch.lastTapAt = 0;
    touch.lastClick = now;
    SD_LOGln("[UI] drag reset (double tap)");
    resetDragRun();
    return;
  }
  if (isTap && screen() == Screen::Nav && secondTap && sameHalf) {
    // Nav: двойной тап — прыжок к краю списка. Одиночный тап листает по
    // одному, поэтому без этой ветки серия просто сдвинула бы экран на две
    // записи вместо перехода к самому свежему.
    touch.lastTapAt = 0;
    touch.lastClick = now;
    handle_nav_double_tap(touch.startX);
    return;
  }
  if (isTap) {
    touch.lastTapAt = now;
    touch.lastTapLeft = touch.startX < SCREEN_CENTER_X;
  }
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
    bool modal = screen() == Screen::ElmConnect || screen() == Screen::About ||
                 screen() == Screen::PhoneConnect;
    Screen target = modal ? Screen::Dash : otherMainScreen(screen());
    switchScreen(target);
  }
  last = level;
}

// --- Анимация карусели -----------------------------------------------------
// Переход проигрывается после того, как свайп распознан: кадр уезжает вбок за
// 220 мс, следующий приезжает на его место. Пока кадр смещён, панель
// собирается из двух спрайтов: переднего (уезжающий экран) и заднего
// (приезжающий). Шов идёт по offset, и каждый спрайт выводится только своей
// видимой половиной — невидимые пиксели по QSPI не гоняются.
//
// Ключевое: задний экран готовится ЦЕЛИКОМ до начала движения. Иначе в момент,
// когда кадр уже сдвинут, пришлось бы рисовать второй экран на глазах — это
// десятки миллисекунд, и анимация бы дёрнулась.

// Собрать сдвинутый кадр в произвольную цель. Передний кадр стоит в offset,
// задний — вплотную к нему с той стороны, откуда он приезжает: при off < 0
// справа (W+off), при off > 0 слева (off-W). Каждый выводится только своей
// видимой частью, поэтому за кадр уходят те же ~360 строк, что и у полного
// кадра, а не 720.
template <typename T>
void carouselDrawTo(T& disp) {
  const int32_t off = constrain(carousel.offset, -(int32_t)SCREEN_WIDTH,
                                (int32_t)SCREEN_WIDTH);
  disp.clearClipRect();
  if (off == 0) {
    frontSprite->pushSprite(&disp, 0, 0);
    return;
  }

  // Передний кадр: видимая часть [max(0,off), min(W, off+W)).
  const int32_t fx0 = max((int32_t)0, off);
  const int32_t fx1 = min((int32_t)SCREEN_WIDTH, off + SCREEN_WIDTH);
  if (fx1 > fx0) {
    disp.setClipRect(fx0, 0, fx1 - fx0, SCREEN_HEIGHT);
    frontSprite->pushSprite(&disp, off, 0);
  }

  // Задний кадр: вплотную к переднему.
  const int32_t backX = off > 0 ? off - SCREEN_WIDTH : SCREEN_WIDTH + off;
  const int32_t bx0 = max((int32_t)0, backX);
  const int32_t bx1 = min((int32_t)SCREEN_WIDTH, backX + SCREEN_WIDTH);
  if (bx1 > bx0) {
    disp.setClipRect(bx0, 0, bx1 - bx0, SCREEN_HEIGHT);
    backSprite->pushSprite(&disp, backX, 0);
  }
  disp.clearClipRect();
}

void carouselDraw() { carouselDrawTo<lgfx::LGFX_Device>(display_get()); }

// Сбросить кэши отрисовки: следующий кадр перерисуется с нуля.
void resetDrawCaches() {
  static_drawn = false;
  drawn.rpm = -999;
  drawn.speed_kmh = -999;
  drawn.coolant_c = COOLANT_NO_DATA;
  drawn.volt = -999;
  drawn.connected = !cur.connected;
  drawn_dot_phase = -1;
  dirty = true;
  tripScreenDirty = true;
  drawnTripKeyValid = false;
}

// Вход на экран кроме отрисовки включает побочные эффекты: Drag начинает замер
// и включает race-режим, Diag включает опрос DTC. Такие кадры нельзя держать
// в кэше заднего спрайта: повторный вход обязан выполнить эффекты заново.
bool screenHasEntryEffects(Screen s) {
  return s == Screen::Drag || s == Screen::Diag || s == Screen::ElmConnect;
}

// Подготовить второй экран в заднем спрайте. Состояние экрана не меняется:
// рисуем «как будто» мы уже на нём. Кэши виджетов при этом портятся (draw_*
// пишут в них то, что попало в задний спрайт), поэтому перед отрисовкой их
// сбрасывают, а после — сбрасывают ещё раз, уже под передний.
void carouselPrepare(Screen to) {
  if (!canvas_ok) return;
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

  drawSprite = backSprite;
  frameSilent = true;   // flush()/flushDirty() из draw_* не должны лезть на панель
  drawScreenFrame(to);
  frameSilent = false;
  drawSprite = nullptr;
  // После отрисовки кэши описывают уже задний экран.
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
// положена: крутится только карусель (Dash, Trip, Drag, Diag, Nav). Модальные
// экраны и About участвуют в навигации по вертикали, и ехать вбок им незачем.
bool carouselBegin(Screen from, Screen to, int dir) {
  auto inCarousel = [](Screen s) {
    return s == Screen::Dash || s == Screen::Trip || s == Screen::Drag ||
           s == Screen::Diag || s == Screen::Nav;
  };
  if (!inCarousel(from) || !inCarousel(to) || !canvas_ok) return false;

  // Сначала побочные эффекты ухода со старого экрана, потом отрисовка нового —
  // тот же порядок, что был в switchScreen(). Иначе, например, drag_cancel()
  // снял бы режим race уже после того, как Diag его включил.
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
    LGFX_Sprite* t = frontSprite;
    frontSprite = backSprite;
    backSprite = t;
    carousel.offset = 0;
    carouselDraw();          // показать новый экран целиком
    // В заднем спрайте остался кадр, с которого уехали: обратный свайп
    // покажет его без подготовки. Свежесть отсчитываем отсюда — на экране
    // он не показывался, а данные за время анимации почти не меняются.
    // Экраны с побочными эффектами входа кэшировать нельзя: повторный вход в
    // Drag обязан снова вызвать drag_begin().
    carousel.backScreen = carousel.from;
    carousel.backValid = !screenHasEntryEffects(carousel.from);
    carousel.backAt = now;
    // Кэши описывали задний экран, только если его перерисовывали. При
    // попадании в кэш они всё ещё от уехавшего — а он теперь в заднем
    // спрайте, значит кэши надо сбросить, чтобы передний перерисовался.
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

// Нарисовать кадр одного экрана в текущий спрайт вместе с побочными эффектами
// входа. Вынесено из switchScreen(): анимации карусели нужно нарисовать второй
// экран заранее, в задний спрайт, ещё до начала движения.
void drawScreenFrame(Screen s) {
  if (s == Screen::ElmConnect) {
    connectTarget = "";
    elm_screen_dirty = false;
    last_elm_draw = millis();
    // RSSI живого линка опрашиваем только пока экран открыт: HCI-команда встаёт
    // в очередь рядом с запросами OBD и на главном экране лишняя.
    elm_set_rssi_watch(true);
    // Поиск/подключение живут в elmTask и продолжаются при любой навигации:
    // открытие или закрытие экрана не должно сбрасывать состояние сканера.
    draw_elm_screen();
  } else if (s == Screen::Drag) {
    drag_begin();
    dragSampleSeen = false;
    elm_set_race_mode(elm_is_connected());
    lastDragState = drag_state();
    dragScreenDirty = false;
    lastDragDraw = millis();
    draw_drag_screen();
  } else if (s == Screen::Trip) {
    // Экран поездки не меняет профиль опроса: ему нужны те же обороты,
    // скорость, температура, напряжение и (реже) расход, что и главному экрану.
    // Кадр рисуется здесь же и оставляет актуальный drawnTripKey, поэтому
    // флаг valid не сбрасываем: иначе ui_loop() вывел бы второй полный кадр.
    tripScreenDirty = false;
    draw_trip_screen();
  } else if (s == Screen::Diag) {
    // Race и diag взаимно исключаются в elmTask: race важнее для замера.
    elm_set_diag_mode(true);
    diagScreenDirty = false;
    lastDiagDraw = millis();
    // В спрайте лежит предыдущий экран, поэтому статика и кэш значений
    // сбрасываются: иначе первый кадр Diag будет собран из чужих пикселей.
    diagInvalidate();
    draw_diag_screen();
  } else if (s == Screen::About) {
    draw_about_screen();
  } else if (s == Screen::Nav) {
    navScreenDirty = false;
    last_nav_draw = millis();
    draw_nav_screen();
  } else if (s == Screen::PhoneConnect) {
    phoneScreenDirty = false;
    last_phone_draw = millis();
    draw_phone_screen();
  } else {
    ui_show_dash();
  }
}

// Побочные эффекты перехода и сброс кэшей — без отрисовки. Вынесено, чтобы
// анимация карусели могла применить состояние отдельно от рисования кадра:
// второй экран готовится в задний спрайт заранее, а вход на него (drag_begin,
// режимы ELM) выполняется один раз и в известном порядке.
void applyScreenState(Screen next, bool resetCaches) {
  if (screen() == next) return;
  Screen prev = screen();
  if (next == Screen::ElmConnect && prev != Screen::ElmConnect) screenState.elmReturn = prev;
  if (next == Screen::PhoneConnect && prev != Screen::PhoneConnect)
    screenState.phoneReturn = prev;
  if (prev == Screen::Nav)
  {
    // При возврате на Nav — снова самое свежее и снова режим слежения:
    // пользователь уходил с экрана, «закреплённое» старое сообщение терять
    // смысла нет, а свежие за это время накопились.
    nav.reset();
  }
  screenState.cur = next;
  // Серия двойного тапа живёт внутри одного экрана: тап, которым ушли с Drag,
  // не должен через 300 мс «доклеиться» к тапу на Nav или About (там та же
  // пара означала бы сброс замера или кнопку WEB).
  touch.lastTapAt = 0;
  touch.lastTapLeft = false;

  if (prev == Screen::Drag) {
    // Уходим с экрана посреди заезда: закрываем CSV и сохраняем итог,
    // иначе NVS/журнал останутся с предыдущим заездом.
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
  }
  if (prev == Screen::Diag) {
    // DTC опрашиваем только пока экран открыт; уходя, сбрасываем старый список.
    elm_set_diag_mode(false);
    diagScreenDirty = true;
  }
  if (prev == Screen::ElmConnect) {
    // Уровень сигнала нужен только на этом экране: снимаем флаг, чтобы HCI не
    // опрашивал RSSI во время обычного опроса OBD на главном экране.
    elm_set_rssi_watch(false);
  }

  if (!resetCaches) return;
  touch.lastTapAt = 0;  // новая серия тапов после смены экрана
  resetDrawCaches();
}

// Сбросить анимацию, если она шла: спрайты и состояние экрана должны совпадать.
void carouselCancel() {
  carousel.phase = CarouselAnim::Phase::Idle;
  carousel.offset = 0;
  carousel.lastDrawn = 0;
}

void switchScreen(Screen next) {
  if (screen() == next) return;
  carouselCancel();
  applyScreenState(next, true);
  drawScreenFrame(screen());
}

}  // namespace

// Выделяем спрайт и заполняем кэш отрисовки невозможными значениями, чтобы первая
// же ui_show_dash() перерисовала все виджеты, включая видимый ноль скорости.
void ui_init() {
  if (!dataMutex) dataMutex = xSemaphoreCreateMutex();
  pinMode(BTN_PIN, INPUT_PULLUP);
  apply_rotation();  // первый кадр рисуется в нужной ориентации
  if (!canvas_ok) {
    // Оба спрайта одинаковы; панели важен только тот, что сейчас виден.
    canvasA.setPsram(true);
    canvasA.setColorDepth(16);
    canvasB.setPsram(true);
    canvasB.setColorDepth(16);
    frontSprite = &canvasA;
    backSprite = &canvasB;
    canvas_ok = canvasA.createSprite(SCREEN_WIDTH, SCREEN_HEIGHT) != nullptr &&
                canvasB.createSprite(SCREEN_WIDTH, SCREEN_HEIGHT) != nullptr;
    if (!canvas_ok) { frontSprite = backSprite = nullptr; }
  }
  if (!partialBuf) {
    partialBuf = static_cast<uint16_t*>(heap_caps_malloc(
        SCREEN_WIDTH * PARTIAL_SLICE_H * sizeof(uint16_t),
        MALLOC_CAP_DMA | MALLOC_CAP_8BIT));
  }

  cur = {};
  drawn = {};
  drawn.speed_kmh = -999;
  drawn.rpm = -999;
  drawn.coolant_c = COOLANT_NO_DATA;
  drawn.volt = -999;
  drawn.connected = !cur.connected;
  static_drawn = false;
  dirty = true;
  dirtyRectCount = 0;
  needFullFlush = false;
  last_sweep_ms = millis();
  sweep_step = 0;
  sweep_done = !gSettings.bootAnim;
  if (sweep_done) {
    // Анимация отключена: сразу показываем нули, как после её завершения.
    cur.rpm = 0;
    cur.speed_kmh = 0;
    cur.coolant_c = 0;
    cur.volt = 0.0f;
    cur.connected = false;
  }
  settingsRedrawPending = false;

  if (dataMutex) xSemaphoreTake(dataMutex, portMAX_DELAY);
  latest = {};
  haveLatest = false;
  if (dataMutex) xSemaphoreGive(dataMutex);
  lastDragDraw = 0;
  dragScreenDirty = true;
  lastDragState = DragState::Disabled;
  dragSampleSeen = false;
  tripScreenDirty = true;
  drawnTripKeyValid = false;
  drawnTripHold = TripHold::Idle;
  lastDiagDraw = 0;
  diagScreenDirty = true;
  diagInvalidate();
}

// Вызывается из BLE-задачи. Только сохраняет снимок под мьютексом; сама отрисовка
// остаётся на ядре UI, поэтому LGFX не используется из двух потоков.
void ui_set_data(const DashData& data) {
  if (dataMutex) xSemaphoreTake(dataMutex, portMAX_DELAY);
  latest = data;
  haveLatest = true;
  if (dataMutex) xSemaphoreGive(dataMutex);
}

// UI забирает только самый свежий снимок. cur меняется исключительно в ui_loop(),
// поэтому отрисовка не видит «полуобновлённых» значений.
bool ui_get_data(DashData& out) {
  if (dataMutex) xSemaphoreTake(dataMutex, portMAX_DELAY);
  if (!haveLatest) {
    if (dataMutex) xSemaphoreGive(dataMutex);
    return false;
  }
  out = latest;
  haveLatest = false;
  if (dataMutex) xSemaphoreGive(dataMutex);
  return true;
}

// Веб-форма сохранила новые значения. Обработка идёт в ui_loop(), чтобы не
// рисовать из обработчика HTTP и не гнать полный кадр на каждое поле формы.
void ui_settings_changed() { settingsRedrawPending = true; }

void ui_web_state_changed() { aboutRedrawPending = true; }

// Рендер по «грязным» виджетам. У каждого виджета своё сравнение с кэшем, чтобы
// при изменении только напряжения или точки статуса не перерисовывать дугу RPM.
// Готовый кадр уходит на панель не целиком, а только изменившимися кусками.
void ui_show_dash() {
  const bool freshStatic = !static_drawn;
  if (freshStatic) draw_static();

  // Сглаживание идёт каждый тик UI, а не только по новым снимкам: после резкого
  // падения оборотов стрелка плавно возвращается к цели в течение ~0.6 с.
  uint32_t rpmNow = millis();
  float targetRpm = constrain(cur.rpm, 0, gSettings.rpmMax);
  if (freshStatic || lastRpmSmoothMs == 0 || rpmNow - lastRpmSmoothMs > 1000) {
    shownRpm = targetRpm;
  } else {
    uint32_t dt = rpmNow - lastRpmSmoothMs;
    float tau = targetRpm >= shownRpm ? RPM_TAU_UP_MS : RPM_TAU_DOWN_MS;
    shownRpm += (targetRpm - shownRpm) * (1.0f - expf(-(float)dt / tau));
  }
  lastRpmSmoothMs = rpmNow;
  const int shownRpmInt = (int)lroundf(shownRpm);

  if (drawn.rpm != shownRpmInt) {
    // Sentinel означает свежую статику: дугу нужно перерисовать целиком.
    if (drawn.rpm < 0) draw_rpm(shownRpmInt);
    else update_rpm(drawn.rpm, shownRpmInt);
    drawn.rpm = shownRpmInt;
  }

  if (dirty) {
    // Сравниваем с тем же диапазоном, который реально рисуется: значение выше 99
    // от мусорного ответа OBD считалось бы «изменившимся» на каждом сэмпле, хотя
    // картинка не меняется.
    const int shownSpeed = constrain(cur.speed_kmh, 0, 99);
    if (drawn.speed_kmh != shownSpeed) {
      draw_speed(shownSpeed);
      drawn.speed_kmh = shownSpeed;
    }
    int phase = cur.connected ? -1 : dot_phase;
    // Блок показывает десятые доли вольта, поэтому сравниваем тоже десятые:
    // 13.84 -> 13.86 меняет цифру, но разница сырых float меньше 0.05.
    const int drawnVoltTenths = constrain((int)lroundf(drawn.volt * 10.0f), 0, 199);
    const int curVoltTenths = constrain((int)lroundf(cur.volt * 10.0f), 0, 199);
    if (drawn.coolant_c != cur.coolant_c || drawnVoltTenths != curVoltTenths ||
        drawn.connected != cur.connected || drawn_dot_phase != phase) {
      draw_bottom(cur.coolant_c, cur.volt, cur.connected);
      drawn.coolant_c = cur.coolant_c;
      drawn.volt = cur.volt;
      drawn.connected = cur.connected;
      drawn_dot_phase = phase;
    }
    dirty = false;
  }
  flushDirty();
}

// Основной тик UI. Порядок важен: сначала ввод может сменить экран, затем
// отрисовывается активный. Данные от реального ELM сразу останавливают анимацию.
void ui_loop() {
  uint32_t now = millis();
  uint32_t t = micros();

  // Настройки пришли из веба: сбрасываем кэши виджетов и статики дашборда.
  // Полный кадр нужен, потому что изменились риски/зоны дуги, а не только числа.
  if (settingsRedrawPending) {
    settingsRedrawPending = false;
    apply_rotation();
    static_drawn = false;
    drawn.rpm = -999;
    drawn.speed_kmh = -999;
    drawn.coolant_c = COOLANT_NO_DATA;
    drawn.volt = -999;
    drawn.connected = !cur.connected;
    drawn_dot_phase = -1;
    dirty = true;
    needFullFlush = true;
    // Выключение анимации действует сразу, включение — после перезагрузки.
    if (!gSettings.bootAnim) sweep_done = true;
    if (screen() == Screen::About) draw_about_screen();  // модель правится в вебе
    else if (screen() == Screen::ElmConnect) elm_screen_dirty = true;
    else if (screen() == Screen::Nav)
      navScreenDirty = true;
    else if (screen() == Screen::PhoneConnect)
      phoneScreenDirty = true;
    else if (screen() == Screen::Drag) dragScreenDirty = true;
    else if (screen() == Screen::Trip) tripScreenDirty = true;
    else if (screen() == Screen::Diag) {
      // От настроек зависят цвета и шкала RPM: экран собирается заново.
      diagInvalidate();
      diagScreenDirty = true;
    }
  }
  perf_add(PERF_UI_SETUP, micros() - t);

  // Тестовый режим имитирует подключённый адаптер: стартовая анимация
  // останавливается, индикатор "ELM OK" загорается как при реальном подключении.
  bool sim = sim_is_active();
  bool connected = elm_is_connected() || sim;

  // Забираем новый снимок до обработки ввода: экран замера получит сэмпл
  // с таймштампом, а дашборд — актуальные значения. В тестовом режиме
  // источник снимков — USB Serial, реальные данные от ELM не перебивают его.
  DashData sample;
  bool haveSample;
  if (sim) {
    haveSample = sim_get_data(sample);
    DashData ignored;
    ui_get_data(ignored);  // слить снимки BLE, пока идёт тест
  } else {
    haveSample = ui_get_data(sample);
  }
  if (haveSample) {
    cur = sample;
    dirty = true;
    // Поездка копится непрерывно, независимо от открытого экрана: счётчики не
    // должны обнуляться от того, что пользователь ушёл на Dash или Drag.
    // Расход приходит редко (раз в 5 с, медленный слот), флаг hasFuel отделяет
    // «PID не поддерживается» от честного нуля.
    trip_feed(cur.t_ms, cur.speed_kmh, cur.rpm, cur.coolant_c, cur.volt, cur.connected,
              cur.fuel_lph, cur.hasFuel, cur.fuel_ms,
              cur.engine_load, cur.hasLoad, cur.load_ms);
  }
  // Раз в 30 с счётчики уходят в NVS: пробег меняется на каждом сэмпле, и
  // писать его в флеш чаще нельзя.
  trip_tick(now);

  t = micros();
  const Screen screenBeforeInput = screen();
  poll_touch();
  poll_button();
  // Радио у телефона («ELM OFF»): Trip, Drag и Diag без OBD бессмысленны, а
  // свайпами обратно на них уже не попасть (carouselMainScreen()). Если экран
  // открыт в этот момент, уводим его на Dash. switchScreen() на том же экране
  // сразу выходит, поэтому проверка на каждом такте ничего не стоит.
  if (radioHeldByPhone() && (screen() == Screen::Trip || screen() == Screen::Drag ||
                             screen() == Screen::Diag)) {
    storage_log("UI screen: phone holds radio, leave %s",
                screen() == Screen::Trip ? "trip"
                                         : (screen() == Screen::Drag ? "drag" : "diag"));
    switchScreen(Screen::Dash);
  }
  perf_add(PERF_UI_INPUT, micros() - t);

  t = micros();
  // Снимок взят до обработки ввода. На входе в Drag он ещё с дашборда: такой
  // сэмпл мог бы сразу прервать замер (ELM LOST) или испортить интерполяцию.
  if (screen() == Screen::Drag && screenBeforeInput != Screen::Drag) haveSample = false;

  // Подключившийся ELM прерывает анимацию: дальше значения приходят из OBD.
  // Отмечаем конец анимации, чтобы вернуться к частичному выводу кадра.
  if (connected && !sweep_done) sweep_done = true;

  // На Drag, Diag и Trip стартовая анимация не нужна: там свои данные или ELM.
  if (screen() != Screen::Drag && screen() != Screen::Diag && screen() != Screen::Trip &&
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
    cur.connected = false;
    dirty = true;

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

  if ((!connected || screen() == Screen::ElmConnect) && screen() != Screen::Drag &&
      screen() != Screen::Diag && screen() != Screen::Trip &&
      now - last_dot_ms >= DOT_PERIOD_MS) {
    last_dot_ms = now;
    dot_phase = (dot_phase + 1) % 3;
    dirty = true;
  }

  // Радио перешло к телефону: OBD молчит, и прошлые значения показывать нельзя —
  // иначе нулевой тахометр выглядит как потерянный адаптер.
  const bool phoneHolds = elm_is_paused() && !sim;
  if (phoneHolds != phoneHoldsRadio)
  {
    phoneHoldsRadio = phoneHolds;
    if (phoneHolds)
    {
      cur = DashData();
      cur.connected = false;
      dirty = true;
      needFullFlush = true;
      storage_log("UI dash cleared: radio held by phone");
    }
    elm_screen_dirty = true;
  }

  // Экраны телефона перерисовываются по событию, а не каждый такт. Версия
  // списка меняется и при обновлении текста на месте (Modified), когда число
  // активных уведомлений остаётся прежним — по одному счётчику это не видно.
  const AncsStatus stNow = ancs_status();
  const size_t notesNow = ancs_note_count();
  const uint32_t notesVerNow = ancs_notes_version();
  const size_t foundNow = ancs_found_count();
  if (stNow != lastAncsStatus || notesNow != lastNotes || notesVerNow != lastNotesVersion ||
      foundNow != lastFound)
  {
    // Список изменился. Если открытое сообщение ещё активно, оно не должно
    // прыгать: draw_nav_screen() восстановит nav.sel по сохранённому UID и
    // сам вернётся к свежему, если запись закрыли.
    lastAncsStatus = stNow;
    lastNotes = notesNow;
    lastNotesVersion = notesVerNow;
    lastFound = foundNow;
    navScreenDirty = true;
    phoneScreenDirty = true;
  }

  // Анимация карусели: пока кадр едет, обычная отрисовка экрана не нужна —
  // на панель уходят две видимые половины спрайтов. Данные (trip_feed и
  // trip_tick выше) продолжают копиться, поэтому после фиксации экран уже
  // актуален.
  if (carousel.phase != CarouselAnim::Phase::Idle) {
    carouselStep();
    perf_add(PERF_UI_DRAW, micros() - t);
    return;
  }

  if (screen() == Screen::Drag) {
    // Профиль опроса должен следовать за подключением: если ELM инициализировался
    // уже после входа на Drag, флаг race-mode иначе остался бы выключенным.
    elm_set_race_mode(true);
    // Экран замера работает только с реальными снимками (ELM или тест через
    // USB Serial). Встроенной синтетики больше нет: она мешала проверять
    // настоящий автомат и создавала ложный «разгон» без подачи данных.
    if (haveSample && cur.t_ms != 0) {
      dragSampleSeen = true;
      // Только новый снимок: повторная подача того же t_ms не двигает автомат
      // (время холостых не накапливается и пересечения отметок не считаются).
      const DragState before = drag_state();
      drag_feed(cur.t_ms, cur.rpm, cur.speed_kmh, cur.connected);
      // Все сэмплы от Armed до финиша идут в отдельный CSV заезда, чтобы их
      // можно было разобрать через веб; в общий ELM-журнал они больше не пишутся.
      if (before == DragState::Armed || before == DragState::Running) {
        storage_drag_sample(cur.t_ms, cur.t_tx_ms, cur.t_rx_ms, cur.rpm, cur.speed_kmh,
                            before == DragState::Armed ? "ARM" : "RUN");
      }
    }

    DragState st = drag_state();
    if (st != lastDragState) {
      if (st == DragState::Armed && lastDragState == DragState::Waiting) {
        storage_drag_begin(drag_result().target, cur.t_ms);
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
      dragScreenDirty = true;
    }
    // Каждые 100 мс кадр нужен только пока идёт отсчёт: в ожидании, после финиша
    // и без данных экран статичен, а каждая перерисовка — это fillScreen, ~45
    // строк и полный вывод кадра из PSRAM.
    const bool ticking = st == DragState::Running;
    if (dragScreenDirty || (ticking && now - lastDragDraw >= 100)) {
      lastDragDraw = now;
      dragScreenDirty = false;
      draw_drag_screen();
    }
  } else if (screen() == Screen::Trip) {
    // Перерисовка по изменению видимого изображения, а не по таймеру: пока
    // счётчики не менялись, экран трогать не нужно. Отдельно ловится каждое из
    // трёх состояний удержания — подсказка про сброс меняет цвет и текст.
    const TripHold hold = tripHoldState();
    const TripDrawKey key = trip_draw_key(trip_stats());
    if (!drawnTripKeyValid || tripScreenDirty || hold != drawnTripHold ||
        !sameTripKey(key, drawnTripKey)) {
      tripScreenDirty = false;
      draw_trip_screen();
    }
  } else if (screen() == Screen::Diag) {
    // На всякий случай держим флаг включённым: если ELM инициализировался уже
    // после входа на экран, профиль применится на ближайшем такте elmTask.
    elm_set_diag_mode(true);
    if (diagScreenDirty || now - lastDiagDraw >= 250) {
      lastDiagDraw = now;
      diagScreenDirty = false;
      draw_diag_screen();
    }
  } else if (screen() == Screen::ElmConnect) {
    // Вывод всего экрана стоит ~50 мс; не делаем его на каждый шаг точек.
    if (elm_screen_dirty || now - last_elm_draw >= 600) {
      last_elm_draw = now;
      elm_screen_dirty = false;
      draw_elm_screen();
    }
  }
  else if (screen() == Screen::Nav)
  {
    if (navScreenDirty || now - last_nav_draw >= 600)
    {
      last_nav_draw = now;
      navScreenDirty = false;
      draw_nav_screen();
    }
  }
  else if (screen() == Screen::PhoneConnect)
  {
    if (phoneScreenDirty || now - last_phone_draw >= 600)
    {
      last_phone_draw = now;
      phoneScreenDirty = false;
      draw_phone_screen();
    }
  }
  else if (screen() == Screen::About)
  {
    // Статическая: draw_about_screen() вызывается при входе и смене настроек.
    // Кнопка WEB оживает отдельно — радио поднимается в своей задаче.
    // Строка STORAGE меняется сама, когда карту вставили или вынули: storage_loop()
    // перемонтирует её в фоне, поэтому сравниваем с тем, что нарисовано.
    if (aboutRedrawPending || storage_sd_ready() != aboutSdShown) {
      aboutRedrawPending = false;
      aboutSdShown = storage_sd_ready();
      draw_about_screen();
    }
  }
  else
  {
    ui_show_dash();
  }
  perf_add(PERF_UI_DRAW, micros() - t);
}

// Отладочный переход по имени экрана — для проверки новых экранов скриншотом.
// Делает ровно то же, что свайп: switchScreen перерисовывает статику и инвалидирует
// кэши виджетов.
bool ui_show_screen(const char *name)
{
  if (!name)
    return false;
  static const struct
  {
    const char *key;
    Screen screen;
  } map[] = {
      {"dash", Screen::Dash},
      {"trip", Screen::Trip},
      {"drag", Screen::Drag},
      {"diag", Screen::Diag},
      {"nav", Screen::Nav},
      {"phone", Screen::PhoneConnect},
      {"elm", Screen::ElmConnect},
      {"about", Screen::About},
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
  // из UI-задачи: так кадр гарантированно не меняется во время чтения.
  // Отдаётся видимый (передний) буфер: во время анимации на панели именно он.
  if (!canvas_ok || !frontSprite) return nullptr;
  if (width) *width = SCREEN_WIDTH;
  if (height) *height = SCREEN_HEIGHT;
  return static_cast<const uint8_t*>(frontSprite->getBuffer());
}
