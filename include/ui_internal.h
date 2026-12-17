#ifndef UI_INTERNAL_H
#define UI_INTERNAL_H

// Внутренний контракт модулей UI. Наружу (в остальную прошивку) торчит только
// include/ui.h и include/ui_screen.h, всё, что объявлено здесь, нужно файлам
// отрисовки между собой:
//
//   ui.cpp         — такт UI-задачи: снимок, ввод, карусель, таблица экранов;
//   ui_common.cpp  — общие примитивы: дуга RPM, сегменты, маски, нижний блок,
//                    индикатор «идёт попытка», заголовки и подписи экранов;
//   ui_<экран>.cpp — один экран целиком: его view, differ, paint и класс.
//
// Всё живёт в UI-задаче (loop() на core 1), поэтому общее состояние объявлено
// здесь как extern, а не спрятано за аксессорами: лишний вызов на такте 2 мс
// ничего не даёт. Правила архитектуры — docs/UI_DEV.md.

#include <stdint.h>
#include <string.h>

#include <LovyanGFX.hpp>

#include "blelink.h"
#include "ui_screen.h"
#include "vehicle_state.h"

namespace ui {
namespace internal {

// --- Общие цвета интерфейса ---
// Подписи и неактивные элементы, линии-разделители, погашенные сегменты статуса.
// Одинаковы на всех экранах.
constexpr uint16_t UI_LABEL = 0x8410;   // мелкие подписи и служебный текст
constexpr uint16_t UI_SUBTLE = 0xC618;  // вторичный текст: адреса, счётчики, кнопки
constexpr uint16_t UI_DIM = 0x4208;     // неактивные сегменты
constexpr uint16_t UI_RULE = 0x2104;    // линии-разделители
constexpr uint16_t UI_FRAME = 0x1082;   // рамка экрана, фон неактивных строк
constexpr uint16_t UI_OK_BG = 0x0420;   // тёмно-зелёный фон активного элемента
constexpr uint16_t UI_BUSY_BG = 0x6A40; // тёмно-янтарный фон занятого элемента

// Прямоугольник в координатах экрана: x/y — левый верхний угол, w/h — размер.
// Один и тот же объект используется и для отрисовки, и для тап-зоны, поэтому
// кнопка и её область нажатия не могут разъехаться при правке геометрии.
struct UiRect {
  int16_t x, y, w, h;
  bool contains(int32_t px, int32_t py) const {
    return px >= x && px <= x + w && py >= y && py <= y + h;
  }
};

// --- Табло скорости: одно на Dash и Nav ---
// Форма у табло одна — два семисегментных разряда и подпись "km/h" под ними,
// прижатая правым краем к правому краю младшего разряда. Отличаются только
// размеры и положение, поэтому геометрия приходит параметром, а не зашита в
// функцию: иначе на Nav появилась бы вторая копия отрисовки со своим размером
// разряда и своей подписью по центру, и правки пришлось бы делать дважды.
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

// --- Состояние UI-задачи ---
// Последний снимок OBD (анимация или ELM). Пишет только ui_loop(), читают
// экраны; публикует снимок производитель через vehicle_publish().
extern VehicleSample cur;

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
extern TouchInput touch;

// Порог жеста: свайп — от 60 px по одной оси и вдвое больше, чем по другой;
// тап — смещение меньше 24 px и удержание меньше 800 мс.
constexpr int SWIPE_MIN_PX = 60;
constexpr int SWIPE_RATIO = 2;
constexpr int TAP_MAX_SHIFT = 24;

// Текущий экран. Менять только через switchScreen() (ui.cpp), читать — так:
// случайное присваивание «на месте» разъехалось бы с отрисовкой и сбросом кэшей.
ui::Id screen();

// Уровень линка. Источник истины один — фасад ELM: снимок данных не носит копию
// connected, поэтому Dash не может показать «ELM OK», когда транспорта уже нет,
// и наоборот. Тестовый режим `sim` имитирует подключённый адаптер.
enum class LinkIndicator : uint8_t {
  Busy,  // адаптера нет, идёт поиск: зажигающиеся сегменты
  Ok,    // линк есть и инициализация завершена
  Off    // радио отдано телефону (elm_is_paused)
};
LinkIndicator linkIndicator();

// --- Отрисовка и вывод кадра ---
// Цель отрисовки: спрайт текущего кадра; без кадра — передний спрайт. Панель
// напрямую — только аварийный путь, когда PSRAM не хватило на спрайты.
lgfx::LGFX_Device& g();

// Обёртки экранов над композитором. flush() — кадр целиком (экраны, которые
// всегда рисуются с нуля), addDirtyRect() — накопить область, flushDirty() —
// вывести накопленное. Решение «полный кадр или кусками» принимает композитор
// по allowsPartial() экрана: экраны о выводе не думают.
void flush();
void addDirtyRect(int x, int y, int w, int h);
void flushDirty();

// --- Индикатор «идёт попытка» ---
// Фаза — поле view, а не скрытое состояние: экран считает её из времени такта
// (Frame::now), поэтому differ видит смену фазы как обычное поле картинки.
// Фаза — число зажжённых сегментов (0…3), -1 — индикатора нет.
int8_t busyPhaseAt(uint32_t now);
void drawBusyLine(lgfx::LGFX_Device& d, const char* text, int y, uint16_t color,
                  int phase, bool clearBackground = true);
void hideBusyLine();
void drawBusySegmentsOnly(int phase);

// --- Дуга RPM ---
// Угол из оборотов и цвета зон: единственный источник порогов для главного
// экрана и сектора RPM на Diag, поэтому смена красной зоны в настройках не
// может развести экраны.
float rpm_angle(int rpm);
void markRingDirty(float fromDeg, float toDeg, int rIn, int rOut, int padPx = 1,
                   float stepDeg = 3.0f);
void markArcDirty(float fromAngle, float toAngle);
// Масштабировать каждый канал RGB565 на percent без переноса битов между каналами.
constexpr uint16_t rpmColor(uint16_t c, uint8_t percent) {
  return (uint16_t)((((((c & 0xF800) >> 11) * percent / 100) << 11)) |
                    (((((c & 0x07E0) >> 5) * percent / 100) << 5)) |
                    ((((c & 0x001F) * percent / 100))));
}
int rpm_zone_index(int rpm);
uint16_t rpm_zone_color(int zone);
void draw_arc_bg();
void draw_rpm_scale();
void draw_rpm(int rpm);
void update_rpm(int oldRpm, int newRpm);

// --- Сегментные цифры, маски и табло ---
// Семисегментная цифра из скруглённых прямоугольников; draw_seg_line рисует
// строку вида «055 - 05.35» (экран замера).
void draw_seg_digit(lgfx::LGFX_Device& d, int x, int y, int w, int h, int t,
                    int digit, uint16_t on, uint16_t off);
void draw_seg_line(lgfx::LGFX_Device& d, const char* text, int centerX, int y,
                   uint16_t on, uint16_t off, bool inactive, bool idle);
void draw_speed_gauge(const SpeedGauge& s, int speed, uint16_t on, uint16_t off,
                      bool clearBackground = true);
void draw_speed_label(const SpeedGauge& s, uint16_t color, bool clearBackground = true);
// Иконка-маска 1:1, центрированная по точке (x, y).
void draw_icon_mask(lgfx::LGFX_Device& d, int x, int y, int w, int h,
                    const char* const* rows, uint16_t color);

// --- Нижний блок Dash ---
// Температура, напряжение и статус ELM. Линк и фаза сегментов приходят
// параметрами: они часть view, а не читаются заново в середине отрисовки.
void draw_bottom(int coolant_c, float volt, LinkIndicator link, int busyPhaseValue);
// Цвета иконок в LED-варианте — по порогам настроек.
uint16_t temp_status_color(int coolant_c);
uint16_t volt_status_color(float volt);
// Температура воздуха на входе для сектора Diag: на главном экране этого
// показателя нет, поэтому границы живут в модуле общей отрисовки.
uint16_t intake_status_color(int intake_c);

// --- Заголовки и текст экранов ---
// Заголовок экрана: чёрный фон, белая надпись по центру. Заливка стирает и
// группу сегментов, поэтому запись о ней больше не описывает панель.
void screenHeader(lgfx::LGFX_Device& d, const char* title, int y, int scale);
// Декоративная линия-разделитель на экранах (цвет общий для всех).
void drawRule(lgfx::LGFX_Device& d, int y, int x = 40, int w = 280);
// Подсказка внизу экрана: мелкий шрифт, по центру.
void drawSwipeHint(lgfx::LGFX_Device& d, const char* text, int y,
                   uint16_t color = UI_LABEL, bool clearBackground = true);
// Пара «мелкая серая подпись / крупное значение» по центру.
void drawField(lgfx::LGFX_Device& d, const char* label, const char* value,
               int labelY, int valueY, uint16_t valueColor);
// Обрезать строку по фактической ширине глифов: Font2 пропорциональный, и число
// символов ничего не говорит о ширине.
void fit_text(lgfx::LGFX_Device& d, const char* src, char* dst, size_t cap,
              int maxWidth, const lgfx::IFont* font);
// Тип BLE-адреса: неизвестен до первого advertisement.
const char* addrTypeText(bool typeKnown, uint8_t addrType);
// Время соединения в формате «м:сс».
void formatUptimeSec(uint32_t sec, char* buf, size_t len);

// --- Статус телефона ---
// Один набор строк и цветов на экраны навигации и подключения к телефону, чтобы
// «линк есть/нет/ждём» выглядело одинаково в обоих местах. Состояние приходит
// из канала с телефоном (lib/blelink): режим включён, реклама идёт, линк жив.
uint16_t link_status_color(bool linked, LinkStatus st);
bool link_busy(LinkStatus st);
const char* link_status_text(LinkStatus st);

// --- Стартовая анимация Dash ---
// Идёт только пока ELM не подключён: 40 шагов × 100 мс, затем все значения
// остаются нулями. Живёт в ui_dash.cpp: это анимация приборов, а не такта UI.
void boot_sweep_init(bool enabled);
bool boot_sweep_done();
void boot_sweep_finish();
void boot_sweep_tick(uint32_t now, bool allowed);

// --- Экраны ---
// Каждый экран держит свою view (то, что видно) и нарисованную копию. view
// собирается в tick(), frame() сравнивает её с нарисованной и красит разницу;
// нет разницы — нет и кадра. Объекты статические и живут всё время работы.
//
// tick() получает каждый такт: экран замера обязан видеть сэмплы и в те такты,
// когда кадр не выводится, иначе таймер и отметки скорости «замрут». Тяжёлые
// экраны (ELM, Phone, About) собирают view по дешёвому ключу, а не каждый такт.
Screen& dash_screen();
Screen& trip_screen();
Screen& drag_screen();
Screen& diag_screen();
Screen& nav_screen();
Screen& about_screen();
Screen& elm_screen();
Screen& phone_screen();

// Сброс состояния замера при старте прибора: автомат выключен, сэмплов ещё не
// было. Без этого DragScreen::invalidate() после загрузки сравнивал бы кадры с
// прошлой сессии.
void drag_screen_init();

// --- Ввод экранов ---
// Тап по кнопке своего экрана разбирает сам экран: он один знает свою геометрию
// и свои побочные эффекты. ui.cpp только выбирает, кому передать событие.
void elm_tap(int32_t x, int32_t y);
void phone_tap(int32_t x, int32_t y);
void about_tap(int32_t x, int32_t y);

// Удержание на Trip: сброс счётчиков выполняется на отпускании, поэтому
// распознавание жеста спрашивает экран, а исполняет ui.cpp — ему принадлежит
// защита от дребезга и серия двойных тапов.
bool trip_hold_reset_gesture(int32_t adx, int32_t ady, uint32_t heldMs);
void trip_reset_run();
void drag_reset_run();

}  // namespace internal
}  // namespace ui

#endif  // UI_INTERNAL_H
