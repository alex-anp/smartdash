#!/usr/bin/env python3
"""Generate C arrays from tools/temp-mask.txt (one '#' = one display pixel)."""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MASK = ROOT / "tools" / "temp-mask.txt"
HEADER = ROOT / "include" / "temp_icon.h"
SOURCE = ROOT / "src" / "temp_icon.cpp"

lines = [line.rstrip("\n") for line in MASK.read_text().splitlines()]
if not lines:
    raise SystemExit("empty mask")
width = len(lines[0])
if any(len(line) != width for line in lines):
    raise SystemExit("mask rows have different widths")
if any(ch not in ".#" for line in lines for ch in line):
    raise SystemExit("mask may contain only '.' and '#'")
height = len(lines)

# Маска скопирована 1:1 из reference/temp_icon.ico (16x16) по альфа-каналу.

rows = ",\n".join(f'    "{line}"' for line in lines)
HEADER.write_text(f"""#ifndef TEMP_ICON_HEADER_H
#define TEMP_ICON_HEADER_H

// Сгенерировано из tools/temp-mask.txt: 1 символ маски = 1 пиксель экрана.
#define TEMP_ICON_W {width}
#define TEMP_ICON_H {height}

extern const char* const TEMP_ICON_ROWS[TEMP_ICON_H];

#endif
""")
SOURCE.write_text(f"""#include "temp_icon.h"

const char* const TEMP_ICON_ROWS[TEMP_ICON_H] = {{
{rows}
}};
""")
print(f"generated {width}x{height} temp icon")
