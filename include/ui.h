#ifndef UI_H
#define UI_H

#include <Arduino.h>

// Снимок значений из BLE-задачи (или из стартовой анимации).
// Отрицательные значения температуры теперь реальные (°C); "нет данных" —
// отдельное значение COOLANT_NO_DATA, которое выводится как 0 °C. Напряжение
// при отсутствии данных показывается как 0.0.
constexpr int COOLANT_NO_DATA = -1000;

struct DashData {
  int speed_kmh = 0;          // 0..99 км/ч
  int rpm = 0;                // 0..RPM_MAX
  int coolant_c = COOLANT_NO_DATA;  // °C, COOLANT_NO_DATA = нет данных
  float volt = 0.0f;   // В, нет данных → 0.0
  // Расширенные PID для экрана диагностики (0104/010E/010F/0111/0145). Флаги has*
  // отделяют реальный ноль от «адаптер не ответил»: на неподдерживаемый PID
  // экран показывает прочерк, а не нулевое значение.
  float engine_load = 0.0f;  // расчётная нагрузка на двигатель, %
  float timing_adv = 0.0f;  // угол опережения зажигания, ° до ВМТ
  int intake_c = 0;         // температура воздуха на входе, °C
  float throttle = 0.0f;    // абсолютное положение дроссельной заслонки, %
  // Относительное положение дросселя (0145) — отдельный PID от абсолютного
  // 0111: у Honda это разные каналы, и их нули не совпадают.
  float throttle_rel = 0.0f;
  // Расход топлива для экрана TRIP: 015E (L/h) или, если ЭБУ его не отдаёт,
  // расчёт по 0110 (MAF, г/с). Флаг отделяет честный ноль от «данных нет», а
  // fuel_ms — момент реального ответа по расходу: снимок дашборда повторяет
  // последнее значение на каждом быстром сэмпле, и по одному hasFuel нельзя
  // понять, свежее оно или нет.
  float fuel_lph = 0.0f;
  uint32_t fuel_ms = 0;
  bool hasFuel = false;
  bool hasLoad = false;
  bool hasTiming = false;
  bool hasIntake = false;
  bool hasThrottle = false;
  bool hasThrottleRel = false;
  bool connected = false;
  // Время ответа OBD: t_ms — середина интервала запрос→ответ, tx/rx — его границы.
  // Для служебных снимков (сброс/статус) tx/rx = 0, t_ms = момент отправки.
  uint32_t t_ms = 0;
  uint32_t t_tx_ms = 0;
  uint32_t t_rx_ms = 0;
};

void ui_init();                              // Выделить спрайт, сбросить кэши и состояние анимации
void ui_set_data(const DashData& data);      // Вызывается из BLE-задачи, сохраняет snapshot
bool ui_get_data(DashData& out);             // Забрать новый snapshot в UI-задаче (без гонки за cur)
void ui_show_dash();                         // Перерисовать изменившиеся виджеты в спрайте
void ui_settings_changed();                  // Веб изменил настройки: обновить рендер
void ui_web_state_changed();                 // Радио WEB поднялось/опустилось: обновить About
void ui_loop();                              // Опрос ввода, анимация, тикер и рендер активного экрана

// Отладочный переход на экран по имени: dash / trip / drag / diag / nav / about /
// elm / phone (команда `view <name>` в USB Serial). Глагол не `screen`: тот уже
// занят как alias выгрузки кадра в screenshot_handle_line(). Нужен, чтобы снять
// новый экран через tools/screenshot.py без тапов пальцем.
bool ui_show_screen(const char* name);

// Прямой доступ к готовому кадру в PSRAM — только для отладки (выгрузка
// скриншота по USB). Вызывать можно только из UI-задачи: elmTask в спрайт
// не пишет, но и читать его из двух задач небезопасно. Возвращает nullptr,
// если спрайт не был создан. Размер — в пикселях, буфер — RGB565 по строкам.
const uint8_t* ui_framebuffer(int* width, int* height);

#endif
