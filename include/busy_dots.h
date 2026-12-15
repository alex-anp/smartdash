#pragma once

// Три сегмента индикатора «идёт попытка», нарисованные вручную в
// tools/busy-dots-mask.txt. Генерируется tools/generate_busy_dots.py;
// НЕ редактировать вручную. Один символ маски = один пиксель экрана.
constexpr int BUSY_DOTS_W = 23;
constexpr int BUSY_DOTS_H = 10;
constexpr int BUSY_DOTS_COUNT = 3;
// Вся группа целиком: погашенная основа под зажжённые сегменты.
extern const char* const BUSY_DOTS_ROWS[BUSY_DOTS_H];
// Сегмент сам по себе (в координатах всей группы), слева направо.
extern const char* const BUSY_DOTS_SEGMENT_ROWS[BUSY_DOTS_COUNT][BUSY_DOTS_H];
