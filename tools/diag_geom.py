#!/usr/bin/env python3
"""Проверка компоновки кольца экрана Diag без платы.

Скрипт читает константы из `src/ui_diag.cpp` (DIAG_* и DIAG_BLOCK_W), повторяет
арифметику `diagSectorFrom()`/`diagSectorTo()` и проверяет раскладку:

  * сумма девяти секторов и нижнего слота равна 360°;
  * секторы идут по часовой стрелке и не перекрываются;
  * блоки «подпись / значение» не пересекаются между собой;
  * блоки не заходят в центральный круг r=90 и в дугу (DIAG_ARC_R_IN);
  * блоки не залезают на подсказки нижнего слота и на край экрана.

Константы не дублируются: их значения берутся из исходника, поэтому скрипт
ловит и ошибку в расчёте, и случайно испорченную таблицу ширин.

    python3 tools/diag_geom.py            # только проверки
    python3 tools/diag_geom.py --png      # плюс макет в tmp/diag_layout.png

Макет рисует PIL, если он установлен; без него --png просто пропускается.
"""
import math
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
UI_CPP = os.path.join(ROOT, "src", "ui_diag.cpp")

# Ширины глифов LovyanGFX, нужные для проверки: Font4 (значения) и Font0
# (подписи, 6 px на символ). Берутся из widtbl_f32 в Font32rle.h.
FONT4_DIGIT = 14
FONT4_MINUS = 8
FONT4_DOT = 7
FONT0_CHAR = 6

# Высота подсказок: Font2 (статус) и Font0 (свайп) вместе с запасом стирания.
HINT_STATUS_H = 16
HINT_SWIPE_H = 8
HINT_PAD = 4


def read_constants():
    src = open(UI_CPP, encoding="utf-8").read()
    want = [
        "DIAG_HINT_DEG", "DIAG_RPM_DEG", "DIAG_SEG_DEG", "DIAG_RPM_IDX",
        "DIAG_RING_START", "DIAG_SEG_GAP", "DIAG_CENTER_R", "DIAG_BLOCK_R",
        "DIAG_BLOCK_H", "DIAG_ARC_R_IN", "DIAG_ARC_R_OUT", "DIAG_HINT_Y1",
        "DIAG_HINT_Y2",
    ]
    const = {}
    for name in want:
        m = re.search(rf"constexpr\s+(?:int|float)\s+{name}\s*=\s*([^;]+);", src)
        if not m:
            sys.exit(f"не найдено объявление {name} в src/ui_diag.cpp")
        expr = m.group(1).strip()
        # DIAG_RING_START задан выражением — считаем его безопасно.
        expr = expr.replace("f", "")  # суффикс float
        const[name] = eval(expr, {}, const)  # noqa: S307 — только свои константы
    # 90 и 180 в экранных координатах: это SCREEN_CENTER_X/Y.
    m = re.search(r"constexpr\s+int\s+DIAG_SECTOR_COUNT\s*=\s*(\d+)", src)
    const["COUNT"] = int(m.group(1))
    m = re.search(r"DIAG_BLOCK_W\[[^\]]*\]\s*=\s*\{(.*?)\};", src, re.S)
    # Внутри инициализатора стоят комментарии с числами («215», «42 px») —
    # без них разбор поймал бы лишние значения.
    body = re.sub(r"//[^\n]*", "", m.group(1))
    const["BLOCK_W"] = [int(x) for x in re.findall(r"\b(\d+)\b", body)]
    if len(const["BLOCK_W"]) != const["COUNT"]:
        sys.exit("DIAG_BLOCK_W не совпадает по длине с DIAG_SECTOR_COUNT")
    return const


def main():
    c = read_constants()
    n = c["COUNT"]
    cx = cy = 180  # SCREEN_CENTER_X / SCREEN_CENTER_Y
    labels = [s.strip().strip('"') for s in
              re.search(r"labels\[DIAG_SECTOR_COUNT\]\s*=\s*\{(.*?)\};",
                        open(UI_CPP, encoding="utf-8").read(), re.S).group(1).split(",")]

    def width_of(i):
        return c["DIAG_RPM_DEG"] if i == c["DIAG_RPM_IDX"] else c["DIAG_SEG_DEG"]

    def sector_from(i):
        a = c["DIAG_RING_START"]
        for k in range(i):
            a += width_of(k)
        return a + c["DIAG_SEG_GAP"] / 2

    def sector_to(i):
        return sector_from(i) + width_of(i) - c["DIAG_SEG_GAP"]

    def center(i):
        return (sector_from(i) + sector_to(i)) / 2

    def block(i):
        a = math.radians(center(i))
        x = cx + round(c["DIAG_BLOCK_R"] * math.cos(a))
        y = cy + round(c["DIAG_BLOCK_R"] * math.sin(a))
        w = c["BLOCK_W"][i]
        half_h = c["DIAG_BLOCK_H"] // 2
        return (x - w // 2 - 1, y - half_h - 1, x + w // 2 + 1, y + half_h + 1)

    def rmin(box):
        return min(math.hypot(px - cx, py - cy)
                   for px in (box[0], box[2]) for py in (box[1], box[3]))

    def rmax(box):
        return max(math.hypot(px - cx, py - cy)
                   for px in (box[0], box[2]) for py in (box[1], box[3]))

    failures = []

    # 1. Полный оборот: секторы плюс нижний слот.
    total = c["DIAG_HINT_DEG"] + sum(sector_to(i) - sector_from(i) + c["DIAG_SEG_GAP"]
                                     for i in range(n))
    if abs(total - 360.0) > 0.01:
        failures.append(f"сумма кольца {total:.2f}°, ожидалось 360")

    # 2. Порядок по часовой стрелке без наложений.
    for i in range(n - 1):
        if sector_from(i + 1) <= sector_to(i):
            failures.append(f"{labels[i]} и {labels[i + 1]} перекрываются")

    # 3. Последний сектор не заходит в нижний слот.
    slot_left = c["DIAG_RING_START"]
    if sector_to(n - 1) > slot_left + 360.0 - c["DIAG_HINT_DEG"]:
        failures.append("последний сектор заходит в нижний слот")

    # 4. Блоки: пересечения, круг, дуга, край экрана, подсказки.
    inner_limit = c["DIAG_CENTER_R"]
    outer_limit = c["DIAG_ARC_R_IN"] - 1
    for i in range(n):
        a = block(i)
        for j in range(i + 1, n):
            b = block(j)
            if not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1]):
                failures.append(f"блоки {labels[i]} и {labels[j]} пересекаются")
        if rmin(a) - inner_limit < 0.5:
            failures.append(f"{labels[i]} заходит в центральный круг "
                            f"({rmin(a) - inner_limit:+.2f} px)")
        if outer_limit - rmax(a) < 0.5:
            failures.append(f"{labels[i]} заходит в дугу "
                            f"({outer_limit - rmax(a):+.2f} px)")
        if a[0] < 1 or a[1] < 1 or a[2] > 359 or a[3] > 359:
            failures.append(f"{labels[i]} выходит за край экрана")

    # Подсказки: прямоугольники текста по центру слота.
    status_top = cy + c["DIAG_HINT_Y1"] - HINT_STATUS_H // 2 - HINT_PAD
    swipe_top = cy + c["DIAG_HINT_Y2"] - HINT_SWIPE_H // 2 - HINT_PAD
    for i in range(n):
        if block(i)[3] >= status_top:
            failures.append(f"{labels[i]} залезает на статус связи "
                            f"(низ {block(i)[3]}, предел {status_top})")
        if block(i)[3] >= swipe_top:
            failures.append(f"{labels[i]} залезает на подсказку про свайп")
    if cy + c["DIAG_HINT_Y2"] + HINT_SWIPE_H // 2 + HINT_PAD > 359:
        failures.append("подсказка про свайп выходит за нижний край")

    # 5. Ширина блока вмещает худшее содержимое: подпись в Font0.
    for i in range(n):
        need = len(labels[i]) * FONT0_CHAR
        if c["BLOCK_W"][i] < need:
            failures.append(f"подпись {labels[i]} ({need} px) шире блока "
                            f"({c['BLOCK_W'][i]} px)")

    # Отчёт.
    print(f"кольцо: {n} секторов + слот {c['DIAG_HINT_DEG']:.0f}° = {total:.1f}°")
    for i in range(n):
        a = block(i)
        print(f"  {labels[i]:<8} {sector_from(i):6.1f}..{sector_to(i):6.1f} "
              f"центр {center(i):6.1f}  блок x{a[0]:3d}..{a[2]:3d} y{a[1]:3d}..{a[3]:3d}"
              f"  круг {rmin(a) - inner_limit:+5.1f} дуга {outer_limit - rmax(a):+5.1f}")

    if failures:
        print("\nОШИБКИ:")
        for f in failures:
            print(f"  - {f}")
        return 1

    print("\nвсе проверки пройдены")

    if "--png" in sys.argv:
        render(c, labels, center, block, sector_from, sector_to)
    return 0


def render(c, labels, center, block, sector_from, sector_to):
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        print("PIL не установлен — макет пропущен")
        return
    cx = cy = 180
    img = Image.new("RGBA", (360, 360), (0, 0, 0, 255))
    d = ImageDraw.Draw(img)
    d.ellipse([cx - c["DIAG_CENTER_R"], cy - c["DIAG_CENTER_R"],
               cx + c["DIAG_CENTER_R"], cy + c["DIAG_CENTER_R"]], outline=(33, 33, 33))
    # Заполненная часть дуги — половина сектора, чтобы было видно направление.
    for i in range(len(labels)):
        f, t = sector_from(i), sector_to(i)
        d.arc([cx - c["DIAG_ARC_R_OUT"], cy - c["DIAG_ARC_R_OUT"],
               cx + c["DIAG_ARC_R_OUT"], cy + c["DIAG_ARC_R_OUT"]],
              f, f + (t - f) * 0.5, fill=(255, 160, 0), width=13)
    for i, name in enumerate(labels):
        b = block(i)
        d.rectangle(b, outline=(0, 120, 0))   # область стирания блока
        d.text(((b[0] + b[2]) // 2, (b[1] + b[3]) // 2), name,
               fill=(220, 220, 220), anchor="mm")
    d.text((cx, cy + c["DIAG_HINT_Y1"]), "ELM OK", fill=(0, 255, 0), anchor="mm")
    d.text((cx, cy + c["DIAG_HINT_Y2"]), "SWIPE L/R - DASH", fill=(132, 132, 132),
           anchor="mm")
    out = os.path.join(ROOT, "tmp", "diag_layout.png")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    img.save(out)
    print(f"макет: {os.path.relpath(out, ROOT)}")


if __name__ == "__main__":
    sys.exit(main())
