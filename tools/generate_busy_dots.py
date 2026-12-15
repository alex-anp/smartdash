#!/usr/bin/env python3
"""Генератор индикатора «идёт попытка» из tools/busy-dots-mask.txt.

Редактируемый источник — секция DOTS ALL: строки одинаковой ширины, '#' —
пиксель сегмента, '.' — фон. Маска рисуется 1:1, поэтому один символ — это
один пиксель экрана.

Внутри маски сегменты разделены пустыми столбцами, и генератор нарезает их сам:
каждая непрерывная группа столбцов с чернилами — отдельный сегмент. Порядок
нарезки — слева направо, и он же задаёт порядок зажигания на экране (сначала
низкий сегмент, затем средний, затем высокий). Пустые строки внутри маски
сохраняются: по ним выравнивается вся группа по высоте строки статуса.

Запуск:
  python3 tools/generate_busy_dots.py            # пересобрать маски и C++
  python3 tools/generate_busy_dots.py --preview  # только показать маски
"""

from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
MASK_FILE = ROOT / "tools" / "busy-dots-mask.txt"
HEADER_FILE = ROOT / "include" / "busy_dots.h"
SOURCE_FILE = ROOT / "src" / "busy_dots.cpp"

SEGMENTS = 3


def load_mask():
    rows = []
    for lineno, raw in enumerate(MASK_FILE.read_text().splitlines(), 1):
        line = raw.strip()
        # Строки маски тоже начинаются с '#', поэтому комментарий — только
        # '#' или '# ' (как в остальных генераторах масок).
        if not line or line == "#" or line.startswith("# "):
            continue
        if line == "DOTS ALL":
            if rows:
                raise ValueError("строка %d: повторная секция DOTS ALL" % lineno)
            continue
        if not rows and line.startswith("DOTS "):
            raise ValueError("строка %d: ожидалась секция DOTS ALL: %r" % (lineno, line))
        if any(c not in "#." for c in line):
            raise ValueError("строка %d: только '#' и '.': %r" % (lineno, line))
        rows.append(line)

    if not rows:
        raise ValueError("маска пуста: нужна секция DOTS ALL")
    width = len(rows[0])
    for i, row in enumerate(rows):
        if len(row) != width:
            raise ValueError("строка маски %d: ширина %d, нужно %d" % (i, len(row), width))
    return rows


def split_segments(rows):
    """Нарезать маску по пустым столбцам: каждая группа чернил — сегмент."""
    width = len(rows[0])
    groups = []
    inside = False
    for col in range(width):
        ink = any(row[col] == "#" for row in rows)
        if ink and not inside:
            groups.append([col, col])
            inside = True
        elif ink:
            groups[-1][1] = col
        else:
            inside = False

    if len(groups) != SEGMENTS:
        raise ValueError("в маске %d групп чернил, нужно %d: %s"
                         % (len(groups), SEGMENTS, groups))
    return groups


def segment_rows(rows, group):
    c0, c1 = group
    return ["".join(row[c] if c0 <= c <= c1 else "." for c in range(len(row)))
            for row in rows]


def preview(rows, groups):
    for i, (group, seg) in enumerate(zip(groups, [segment_rows(rows, g) for g in groups])):
        print("SEGMENT %d  columns %d..%d" % (i, group[0], group[1]))
        for row in seg:
            print(row)
        print()


def main():
    rows = load_mask()
    groups = split_segments(rows)
    if "--preview" in sys.argv:
        preview(rows, groups)
        return

    width = len(rows[0])
    height = len(rows)

    header = [
        "#pragma once",
        "",
        "// Три сегмента индикатора «идёт попытка», нарисованные вручную в",
        "// tools/busy-dots-mask.txt. Генерируется tools/generate_busy_dots.py;",
        "// НЕ редактировать вручную. Один символ маски = один пиксель экрана.",
        "constexpr int BUSY_DOTS_W = %d;" % width,
        "constexpr int BUSY_DOTS_H = %d;" % height,
        "constexpr int BUSY_DOTS_COUNT = %d;" % SEGMENTS,
        "// Вся группа целиком: погашенная основа под зажжённые сегменты.",
        "extern const char* const BUSY_DOTS_ROWS[BUSY_DOTS_H];",
        "// Сегмент сам по себе (в координатах всей группы), слева направо.",
        "extern const char* const BUSY_DOTS_SEGMENT_ROWS[BUSY_DOTS_COUNT][BUSY_DOTS_H];",
        "",
    ]
    HEADER_FILE.write_text("\n".join(header))

    source = [
        "/*",
        " * Три сегмента индикатора «идёт попытка». Нарисованы вручную в текстовой",
        " * маске tools/busy-dots-mask.txt. НЕ редактировать вручную: правим маску и",
        " * запускаем `python3 tools/generate_busy_dots.py`.",
        " */",
        '#include "busy_dots.h"',
        "",
        "const char* const BUSY_DOTS_ROWS[BUSY_DOTS_H] = {",
    ]
    source.extend('  "%s",' % row for row in rows)
    source.extend(["};", "", "const char* const BUSY_DOTS_SEGMENT_ROWS[BUSY_DOTS_COUNT][BUSY_DOTS_H] = {"])
    for i, group in enumerate(groups):
        source.append("  {  // SEGMENT %d, столбцы %d..%d" % (i, group[0], group[1]))
        source.extend('    "%s",' % row for row in segment_rows(rows, group))
        source.append("  },")
    source.extend(["};", ""])
    SOURCE_FILE.write_text("\n".join(source))

    print("wrote", HEADER_FILE)
    print("wrote", SOURCE_FILE)


if __name__ == "__main__":
    main()
