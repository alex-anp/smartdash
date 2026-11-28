#!/usr/bin/env python3
"""Генератор семисегментных цифр нижнего блока из tools/segment-digit-mask.txt.

Редактируемый источник — секция DIGIT ALL: 28 строк по 20 символов
('#' — пиксель сегмента, '.' — фон). Цифры 0..9 и DIGIT BLANK пересчитываются
из неё по раскладке abcdefg, поэтому вручную их править не нужно: они
перезаписываются при каждом запуске генератора.

Запуск:
  python3 tools/generate_segment_digits.py            # пересобрать маски и C++
  python3 tools/generate_segment_digits.py --preview  # только показать маски
"""

from pathlib import Path
import sys

W, H = 20, 28
NAMES = ["ALL", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "BLANK"]
ROOT = Path(__file__).resolve().parents[1]
MASK_FILE = ROOT / "tools" / "segment-digit-mask.txt"
HEADER_FILE = ROOT / "include" / "segment_digits.h"
SOURCE_FILE = ROOT / "src" / "segment_digits.cpp"

# растяжка классических битов abcdefg: бит0=A(верх), бит1=B, ... бит6=G(середина)
SEG_BITS = {"A": 0x01, "B": 0x02, "C": 0x04, "D": 0x08,
            "E": 0x10, "F": 0x20, "G": 0x40}
DIGIT_BITS = [0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F, 0x00]

# Области сегментов в координатах ALL (строки/столбцы включительно). Границы
# намеренно с запасом: нарисованные цифры могут иметь скругления и перемычки.
SEG_REGIONS = {
    "A": (0, 3, 3, 16),
    "B": (3, 12, 16, 19),
    "C": (15, 24, 16, 19),
    "D": (24, 27, 3, 16),
    "E": (15, 24, 0, 3),
    "F": (3, 12, 0, 3),
    "G": (12, 15, 3, 16),
}

MASK_HEADER = [
    "# Редактируемая маска семисегментных цифр нижнего блока.",
    "# '#' — пиксель сегмента, '.' — фон. Один символ = один пиксель экрана.",
    "# Правим только DIGIT ALL; цифры 0..9 и BLANK генератор считает из него.",
    "# DIGIT ALL — погашенная основа (все семь сегментов).",
    "# После правки: python3 tools/generate_segment_digits.py",
    "",
]


def load_masks():
    masks = {}
    current = None
    for lineno, raw in enumerate(MASK_FILE.read_text().splitlines(), 1):
        line = raw.strip()
        # Строки маски тоже могут начинаться с '#', поэтому комментарий — только
        # '#' или '# ' (как в генераторе иконки батареи).
        if not line or line == "#" or line.startswith("# "):
            continue
        if line.startswith("DIGIT "):
            current = line[6:].strip()
            if current not in NAMES or current in masks:
                raise ValueError("строка %d: неизвестная или повторная секция %r" % (lineno, current))
            masks[current] = []
            continue
        if current is None:
            raise ValueError("строка %d: маска вне секции DIGIT: %r" % (lineno, line))
        if len(line) != W:
            raise ValueError("строка %d: маска должна быть шириной %d: %r" % (lineno, W, line))
        if any(c not in "#." for c in line):
            raise ValueError("строка %d: только '#' и '.': %r" % (lineno, line))
        masks[current].append(line)

    if len(masks.get("ALL", [])) != H:
        raise ValueError("DIGIT ALL: строк %d, нужно %d" % (len(masks.get("ALL", [])), H))
    return masks


def derive_digits(all_rows):
    segments = {}
    covered = set()
    for name, (r0, r1, c0, c1) in SEG_REGIONS.items():
        pixels = set()
        for r in range(r0, r1 + 1):
            for c in range(c0, c1 + 1):
                if all_rows[r][c] == "#":
                    pixels.add((r, c))
        segments[name] = pixels
        covered |= pixels

    ink = {(r, c) for r, row in enumerate(all_rows) for c, ch in enumerate(row) if ch == "#"}
    outside = ink - covered
    if outside:
        raise ValueError("DIGIT ALL: %d пикселей вне областей сегментов: %s"
                         % (len(outside), sorted(outside)[:10]))

    digits = {}
    for name, bits in zip([str(i) for i in range(10)] + ["BLANK"], DIGIT_BITS):
        lit = set()
        for seg, bit in SEG_BITS.items():
            if bits & bit:
                lit |= segments[seg]
        digits[name] = ["".join("#" if (r, c) in lit else "." for c in range(W))
                        for r in range(H)]
    return digits


def write_mask_file(masks):
    lines = list(MASK_HEADER)
    for name in NAMES:
        lines.append("DIGIT %s" % name)
        lines.extend(masks[name])
        lines.append("")
    MASK_FILE.write_text("\n".join(lines))


def preview(masks):
    for name in NAMES:
        print("DIGIT", name)
        for row in masks[name]:
            print(row)
        print()


def main():
    masks = load_masks()
    digits = derive_digits(masks["ALL"])
    masks.update(digits)

    if "--preview" in sys.argv:
        preview(masks)
        return

    write_mask_file(masks)

    header = [
        "#pragma once",
        "",
        "// Цифры нижнего блока, нарисованные вручную в tools/segment-digit-mask.txt.",
        "// Генерируется tools/generate_segment_digits.py; НЕ редактировать вручную.",
        "constexpr int SEG_DIGIT_W = %d;" % W,
        "constexpr int SEG_DIGIT_H = %d;" % H,
        "// Индексы 0..9 — цифры, 10 — пустой разряд.",
        "constexpr int SEG_DIGIT_COUNT = 10;",
        "constexpr int SEG_DIGIT_BLANK = SEG_DIGIT_COUNT;",
        "extern const char* const SEG_DIGIT_BASE_ROWS[SEG_DIGIT_H];",
        "extern const char* const SEG_DIGIT_ROWS[SEG_DIGIT_COUNT + 1][SEG_DIGIT_H];",
        "",
    ]
    HEADER_FILE.write_text("\n".join(header))

    source = [
        "/*",
        " * Семисегментные цифры нижнего блока. Нарисованы вручную в текстовой маске",
        " * tools/segment-digit-mask.txt (DIGIT ALL), остальные цифры посчитаны из неё.",
        " * НЕ редактировать вручную: правим маску и запускаем",
        " * `python3 tools/generate_segment_digits.py`.",
        " */",
        '#include "segment_digits.h"',
        "",
        "const char* const SEG_DIGIT_BASE_ROWS[SEG_DIGIT_H] = {",
    ]
    source.extend('  "%s",' % row for row in masks["ALL"])
    source.extend(["};", "", "const char* const SEG_DIGIT_ROWS[SEG_DIGIT_COUNT + 1][SEG_DIGIT_H] = {"])
    for name in [str(i) for i in range(10)] + ["BLANK"]:
        source.append("  {  // DIGIT %s" % name)
        source.extend('    "%s",' % row for row in digits[name])
        source.append("  },")
    source.extend(["};", ""])
    SOURCE_FILE.write_text("\n".join(source))

    print("wrote", MASK_FILE)
    print("wrote", HEADER_FILE)
    print("wrote", SOURCE_FILE)


if __name__ == "__main__":
    main()
