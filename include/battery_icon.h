#pragma once

// Иконка батареи на ЖК-дашборде. Генерируется tools/generate_battery.py
// из tools/battery-mask.txt; '#' — чёрный пиксель, '.' — пустой.
constexpr int BATTERY_ICON_W = 20;
constexpr int BATTERY_ICON_H = 12;
extern const char* const BATTERY_ICON_ROWS[BATTERY_ICON_H];
