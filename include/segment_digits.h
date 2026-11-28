#pragma once

// Цифры нижнего блока, нарисованные вручную в tools/segment-digit-mask.txt.
// Генерируется tools/generate_segment_digits.py; НЕ редактировать вручную.
constexpr int SEG_DIGIT_W = 20;
constexpr int SEG_DIGIT_H = 28;
// Индексы 0..9 — цифры, 10 — пустой разряд.
constexpr int SEG_DIGIT_COUNT = 10;
constexpr int SEG_DIGIT_BLANK = SEG_DIGIT_COUNT;
extern const char* const SEG_DIGIT_BASE_ROWS[SEG_DIGIT_H];
extern const char* const SEG_DIGIT_ROWS[SEG_DIGIT_COUNT + 1][SEG_DIGIT_H];
