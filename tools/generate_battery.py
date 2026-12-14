#!/usr/bin/env python3
"""Генератор иконки батареи ЖК-дашборда из tools/battery-mask.txt.

Редактируемый источник — tools/battery-mask.txt: 12 строк по 20 символов
('#' — чёрный пиксель, '.' — пустой). Размер задан константами W, H ниже;
при изменении маски поправьте их и пересоберите генератор.
Правим пиксели в текстовом файле, запускаем `python3 tools/generate_battery.py`,
получаем пересобранные include/battery_icon.h и src/battery_icon.cpp.
`python3 tools/generate_battery.py --preview` показывает маску без пересборки.

Иконка рисуется в src/ui_common.cpp построчно через drawFastHLine(); во время работы
устройства текстовый файл не читается — в прошивке лежит сгенерированный массив.
"""

from pathlib import Path
import sys

W, H = 20, 12
ROOT = Path(__file__).resolve().parents[1]
MASK_FILE = ROOT / "tools" / "battery-mask.txt"
HEADER_FILE = ROOT / "include" / "battery_icon.h"
SOURCE_FILE = ROOT / "src" / "battery_icon.cpp"


def load_mask():
    rows = []
    for lineno, raw in enumerate(MASK_FILE.read_text().splitlines(), 1):
        line = raw.strip()
        if not line or line == "#" or line.startswith("# "):
            continue
        if len(line) != W:
            raise ValueError("строка %d: маска должна быть шириной %d: %r" % (lineno, W, line))
        if any(c not in "#." for c in line):
            raise ValueError("строка %d: только '#' и '.': %r" % (lineno, line))
        rows.append(line)

    if len(rows) != H:
        raise ValueError("строк masks: %d, нужно %d" % (len(rows), H))
    return rows


def preview(rows):
    for row in rows:
        print(row)


def main():
    rows = load_mask()
    if "--preview" in sys.argv:
        preview(rows)
        return

    header = [
        "#pragma once",
        "",
        "// Иконка батареи на ЖК-дашборде. Генерируется tools/generate_battery.py",
        "// из tools/battery-mask.txt; '#' — чёрный пиксель, '.' — пустой.",
        "constexpr int BATTERY_ICON_W = %d;" % W,
        "constexpr int BATTERY_ICON_H = %d;" % H,
        "extern const char* const BATTERY_ICON_ROWS[BATTERY_ICON_H];",
        "",
    ]
    HEADER_FILE.write_text("\n".join(header))

    source = [
        "/*",
        " * Иконка батареи на ЖК-дашборде, нарисованная вручную в текстовой маске",
        " * tools/battery-mask.txt. НЕ редактировать вручную: правим маску и",
        " * запускаем `python3 tools/generate_battery.py`.",
        " */",
        '#include "battery_icon.h"',
        "",
        "const char* const BATTERY_ICON_ROWS[BATTERY_ICON_H] = {",
    ]
    source.extend('  "%s",' % row for row in rows)
    source.extend(["};", ""])
    SOURCE_FILE.write_text("\n".join(source))

    print("wrote", HEADER_FILE)
    print("wrote", SOURCE_FILE)


if __name__ == "__main__":
    main()
