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
void ui_show_search();                       // Текстовый экран "Searching ELM..."
void ui_show_dash();                         // Перерисовать изменившиеся виджеты в спрайте
void ui_show_elm_connect();                  // Открыть экран ELM Monitor (поиск идёт в фоне)
void ui_hide_elm_connect();                  // Вернуться на дашборд с полной перерисовкой
void ui_show_about();                        // Открыть экран «Об устройстве»
void ui_hide_about();                        // Вернуться с About на дашборд
void ui_settings_changed();                  // Веб изменил настройки: обновить рендер
void ui_loop();                              // Опрос ввода, анимация, тикер и рендер активного экрана

// Прямой доступ к готовому кадру в PSRAM — только для отладки (выгрузка
// скриншота по USB). Вызывать можно только из UI-задачи: elmTask в спрайт
// не пишет, но и читать его из двух задач небезопасно. Возвращает nullptr,
// если спрайт не был создан. Размер — в пикселях, буфер — RGB565 по строкам.
const uint8_t* ui_framebuffer(int* width, int* height);

#endif
