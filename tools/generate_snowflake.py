#!/usr/bin/env python3
"""Generate C arrays from tools/snowflake-mask.txt (one '#' = one display pixel)."""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MASK = ROOT / "tools" / "snowflake-mask.txt"
HEADER = ROOT / "include" / "snowflake_icon.h"
SOURCE = ROOT / "src" / "snowflake_icon.cpp"

lines = [line.rstrip("\n") for line in MASK.read_text().splitlines()]
if not lines:
    raise SystemExit("empty mask")
width = len(lines[0])
if any(len(line) != width for line in lines):
    raise SystemExit("mask rows have different widths")
if any(ch not in ".#" for line in lines for ch in line):
    raise SystemExit("mask may contain only '.' and '#'")
height = len(lines)

rows = ",\n".join(f'    "{line}"' for line in lines)
HEADER.write_text(f"""#ifndef SNOWFLAKE_ICON_HEADER_H
#define SNOWFLAKE_ICON_HEADER_H

// Сгенерировано из tools/snowflake-mask.txt: 1 символ маски = 1 пиксель экрана.
#define SNOWFLAKE_ICON_W {width}
#define SNOWFLAKE_ICON_H {height}

extern const char* const SNOWFLAKE_ICON_ROWS[SNOWFLAKE_ICON_H];

#endif
""")
SOURCE.write_text(f"""#include "snowflake_icon.h"

const char* const SNOWFLAKE_ICON_ROWS[SNOWFLAKE_ICON_H] = {{
{rows}
}};
""")
print(f"generated {width}x{height} snowflake icon")
