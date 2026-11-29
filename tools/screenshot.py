#!/usr/bin/env python3
"""Скриншот экрана SmartDash по USB Serial -> PNG в tmp/scr/.

Запуск:
  ~/.platformio/penv/bin/python tools/screenshot.py [PORT] [OUT_DIR] [--rotate]

Если PORT не указан, берётся первый найденный USB-CDC порт платы
(/dev/cu.usbmodem* на macOS, /dev/ttyACM* или /dev/ttyUSB* на Linux).
OUT_DIR по умолчанию — tmp/scr/ в корне проекта.

По умолчанию кадр НЕ поворачивается: ROT в заголовке — только информация о
настройке панели, а координаты спрайта уже совпадают с тем, что видит пользователь.
Байты RGB565 в спрайте идут старшим первым, цвета дополнительно инвертировать
не нужно — аппаратная инверсия панели уже учтена драйвером. PNG сохраняется в RGBA:
всё, что выходит за круглую границу экрана, делает прозрачным (край сглажен на
1 px). --rotate нужен только чтобы сравнить кадр с сырой раскладкой панели.

На плате команда 'scr' выдаёт заголовок, RGB565-буфер 360x360 и CRC-32;
здесь поток ловится по маркерам, проверяется и собирается в обычный PNG
без внешних библиотек (достаточно pyserial).
"""

import argparse
import glob
import math
import os
import struct
import sys
import time
import zlib

import serial

START = b"__SMARTDASH_SCREENSHOT_V1__"
END = b"__SMARTDASH_SCREENSHOT_END__"
POLL_S = 0.005
TIMEOUT_S = 30.0


def find_port():
    candidates = []
    for pattern in ("/dev/cu.usbmodem*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        candidates.extend(glob.glob(pattern))
    if not candidates:
        raise SystemExit(
            "USB-CDC port not found; pass it explicitly, e.g. "
            "tools/screenshot.py /dev/cu.usbmodem1101"
        )
    return sorted(candidates)[0]


def read_until_prefix(s, prefix, deadline):
    buf = bytearray()
    while True:
        idx = buf.find(prefix)
        if idx >= 0:
            return bytes(buf[idx:])
        chunk = s.read(4096)
        if chunk:
            buf.extend(chunk)
        else:
            if time.monotonic() > deadline:
                raise TimeoutError("screenshot marker not received")
            time.sleep(POLL_S)
        if len(buf) > 1 << 20:
            raise RuntimeError("serial stream too long before screenshot marker")


def read_more(s, buf, need, deadline, what):
    while len(buf) < need:
        chunk = s.read(min(65536, need - len(buf)))
        if chunk:
            buf.extend(chunk)
        else:
            if time.monotonic() > deadline:
                raise TimeoutError(f"screenshot {what} not received")
            time.sleep(POLL_S)


def fields_of(text):
    fields = {}
    for token in text.split()[1:]:
        if "=" in token:
            key, value = token.split("=", 1)
            fields[key] = value
    return fields


def source_xy(x, y, w, h, rot):
    """Откуда взять пиксель для output(x, y) при повороте по часовой стрелке."""
    if rot == 0:
        return x, y
    if rot == 90:
        return y, h - 1 - x
    if rot == 180:
        return w - 1 - x, h - 1 - y
    return w - 1 - y, x  # 270


def png_chunk(tag, data):
    return (struct.pack(">I", len(data)) + tag + data +
            struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF))


def circle_alpha(x, y, w, h):
    """Прозрачность пикселя для круглого экрана; край сглажен на ~1 px."""
    radius = min(w, h) / 2.0
    dx = x + 0.5 - w / 2.0
    dy = y + 0.5 - h / 2.0
    coverage = radius + 0.5 - math.hypot(dx, dy)
    return max(0, min(255, int(coverage * 255)))


def save_png(path, payload, w, h, rot, rotate):
    raw = bytearray()
    for y in range(h):
        raw.append(0)  # фильтр PNG: None
        alpha_row = [circle_alpha(x, y, w, h) for x in range(w)]
        for x in range(w):
            sx, sy = source_xy(x, y, w, h, rot) if rotate else (x, y)
            off = (sy * w + sx) * 2
            # В буфере спрайта RGB565 лежит старшим байтом первым.
            pixel = (payload[off] << 8) | payload[off + 1]
            r = ((pixel >> 11) & 0x1F) * 255 // 31
            g = ((pixel >> 5) & 0x3F) * 255 // 63
            b = (pixel & 0x1F) * 255 // 31
            raw.extend((r, g, b, alpha_row[x]))

    png = b"\x89PNG\r\n\x1a\n"
    png += png_chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0))
    png += png_chunk(b"IDAT", zlib.compress(bytes(raw), 6))
    png += png_chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def capture(port):
    deadline = time.monotonic() + TIMEOUT_S
    s = serial.Serial(port, 115200, timeout=0)
    try:
        time.sleep(0.2)
        s.read_all()  # убрать баннер загрузки и старые ответы
        s.write(b"scr\n")

        header_bytes = read_until_prefix(s, START, deadline)
        nl = header_bytes.find(b"\n")
        tail = b""
        while nl < 0:
            tail = bytes(s.read(256))
            header_bytes += tail
            nl = header_bytes.find(b"\n")
            if nl < 0 and time.monotonic() > deadline:
                raise TimeoutError("screenshot header not terminated")
        header = header_bytes[:nl].decode("ascii", errors="replace")
        tail = header_bytes[nl + 1:]

        f = fields_of(header)
        w = int(f["W"])
        h = int(f["H"])
        rot = int(f["ROT"]) % 360
        length = int(f["LEN"])
        if int(f["BPP"]) != 16 or length != w * h * 2:
            raise RuntimeError(f"unexpected frame format: {header}")

        buf = bytearray(tail)
        read_more(s, buf, length, deadline, "pixels")
        payload = bytes(buf[:length])
        rest = bytearray(buf[length:])

        while END not in rest:
            chunk = s.read(256)
            if chunk:
                rest.extend(chunk)
            elif time.monotonic() > deadline:
                raise TimeoutError("screenshot end marker not received")
            else:
                time.sleep(POLL_S)
        end_at = rest.find(END)
        nl = rest.find(b"\n", end_at)
        while nl < 0:
            chunk = s.read(64)
            if chunk:
                rest.extend(chunk)
            elif time.monotonic() > deadline:
                raise TimeoutError("screenshot footer not terminated")
            else:
                time.sleep(POLL_S)
            nl = rest.find(b"\n", end_at)
        footer = bytes(rest[end_at:nl]).decode("ascii", errors="replace")

        crc = int(fields_of(footer)["CRC"], 16)
        actual = zlib.crc32(payload) & 0xFFFFFFFF
        if crc != actual:
            raise RuntimeError(f"CRC mismatch: header/footer {crc:08X}, data {actual:08X}")
        return payload, w, h, rot
    finally:
        s.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?")
    parser.add_argument("out", nargs="?")
    parser.add_argument("--rotate", action="store_true",
                        help="повернуть по ROT из заголовка (по умолчанию не поворачиваем)")
    args = parser.parse_args()

    port = args.port or find_port()
    project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out_dir = args.out or os.path.join(project_root, "tmp", "scr")
    os.makedirs(out_dir, exist_ok=True)

    payload, w, h, rot = capture(port)
    suffix = f"_{w}x{h}"
    if args.rotate:
        suffix += f"_rot{rot}"
    base = time.strftime("screen_%Y%m%d-%H%M%S") + suffix
    path = os.path.join(out_dir, base + ".png")
    index = 1
    while os.path.exists(path):
        path = os.path.join(out_dir, f"{base}_{index}.png")
        index += 1

    save_png(path, payload, w, h, rot, args.rotate)
    print(f"Saved {path} ({len(payload)} bytes"
          + (f", rot={rot}" if args.rotate else "") + ")")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, TimeoutError, RuntimeError) as exc:
        sys.exit(f"screenshot failed: {exc}")
