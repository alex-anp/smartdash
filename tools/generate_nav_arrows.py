#!/usr/bin/env python3
"""Генератор стрелок манёвра для экрана Nav из tools/nav-arrow-*.txt.

Рисование идёт построчно через drawFastHLine (как у temp/snowflake/battery),
поэтому маска — это картинка 1:1: '#' — пиксель стрелки, '.' — пусто.
Маски 56×56 — это размер стрелки внутри синего значка 80×80 на экране Nav
(сторона значка `NAV_BADGE_W` в src/ui_nav.cpp), поэтому рисуются без
масштабирования. Правится вручную: меняем пиксели в текстовом файле, запускаем

    python3 tools/generate_nav_arrows.py

и получаем пересобранные include/nav_arrows.h и src/nav_arrows.cpp.
Во время работы прибора текстовые файлы не читаются.

`--preview` печатает маски в консоль без пересборки заголовков.
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "include" / "nav_arrows.h"
SOURCE = ROOT / "src" / "nav_arrows.cpp"

# Код манёвра из пакета NV| -> файл маски. Имена констант попадают в
# include/nav_arrows.h как NAV_ARROW_<имя>; UI сопоставляет их с NavManeuver
# в nav_arrow_rows() (src/ui_nav.cpp), поэтому порядок здесь ни на что не влияет.
ARROWS = [
    ("RIGHT", "nav-arrow-right.txt"),
    ("LEFT", "nav-arrow-left.txt"),
    ("STRAIGHT", "nav-arrow-straight.txt"),
    ("UTURN", "nav-arrow-uturn.txt"),
    ("ARRIVE", "nav-arrow-arrive.txt"),
    ("SLIGHT_RIGHT", "nav-arrow-slight-right.txt"),
    ("SLIGHT_LEFT", "nav-arrow-slight-left.txt"),
    ("KEEP_RIGHT", "nav-arrow-keep-right.txt"),
    ("KEEP_LEFT", "nav-arrow-keep-left.txt"),
    ("EXIT_RIGHT", "nav-arrow-exit-right.txt"),
    ("EXIT_LEFT", "nav-arrow-exit-left.txt"),
    ("EXIT", "nav-arrow-exit.txt"),
    ("MERGE", "nav-arrow-merge.txt"),
    ("ROUNDABOUT", "nav-arrow-roundabout.txt"),
]


def load(name):
    path = ROOT / "tools" / name
    lines = [line.rstrip("\n") for line in path.read_text().splitlines()]
    while lines and not lines[0].strip():
        lines.pop(0)
    while lines and not lines[-1].strip():
        lines.pop()
    if not lines:
        raise SystemExit(f"{name}: empty mask")
    width = len(lines[0])
    if any(len(line) != width for line in lines):
        raise SystemExit(f"{name}: mask rows have different widths")
    if any(ch not in ".#" for line in lines for ch in line):
        raise SystemExit(f"{name}: mask may contain only '.' and '#'")
    return lines


def main():
    masks = [(name, load(fname)) for name, fname in ARROWS]
    width = len(masks[0][1][0])
    height = len(masks[0][1])
    for name, lines in masks:
        if len(lines) != height or len(lines[0]) != width:
            raise SystemExit(f"{name}: size differs from {masks[0][0]}")

    if "--preview" in sys.argv:
        for name, lines in masks:
            print(f"=== {name} {width}x{height}")
            for line in lines:
                print(line.replace(".", " ").replace("#", "#"))
        return

    decl = []
    rows = []
    for name, lines in masks:
        decl.append(f"extern const char* const NAV_ARROW_{name}[NAV_ARROW_H];")
        body = ",\n".join(f'    "{line}"' for line in lines)
        rows.append(f"const char* const NAV_ARROW_{name}[NAV_ARROW_H] = {{\n{body}\n}};")

    HEADER.write_text(f"""#ifndef NAV_ARROWS_H
#define NAV_ARROWS_H

// Стрелки манёвра экрана Nav. Сгенерировано tools/generate_nav_arrows.py
// из tools/nav-arrow-*.txt: 1 символ маски = 1 пиксель экрана.
constexpr int NAV_ARROW_W = {width};
constexpr int NAV_ARROW_H = {height};

{chr(10).join(decl)}

#endif
""")
    SOURCE.write_text('#include "nav_arrows.h"\n\n' + "\n\n".join(rows) + "\n")
    print(f"generated {len(masks)} arrows {width}x{height}")


if __name__ == "__main__":
    main()
