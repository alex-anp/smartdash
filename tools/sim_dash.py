#!/usr/bin/env python3
"""Симуляция главного Dash: разгон до максимума и перебор цветовых зон.

Запуск:
  ~/.platformio/penv/bin/python tools/sim_dash.py [PORT]

Если PORT не указан, берётся первый найденный USB-CDC порт платы
(/dev/cu.usbmodem* на macOS, /dev/ttyACM* или /dev/ttyUSB* на Linux).
Независимо от результата сценарий в конце выключает sim.
"""

import glob
import sys
import time

import serial

STEP = 0.1

RPM_IDLE = 1800
RPM_REV = 5000
RPM_MAX = 12000       # = RPM_MAX из include/config.h
SPEED_MAX = 99        # максимум семисегментного индикатора скорости

# Температура: <60 — голубой, 60..90 — зелёный, >90 — красный.
# Напряжение: <11 — красный, 11..12 — оранжевый, 12..15 — зелёный, >15 — красный.
ZONE_VALUES = (
    (45, 10.5),   # cyan / red
    (75, 11.5),   # green / orange
    (95, 13.8),   # red / green
    (105, 15.5),  # red / red
)
ZONE_HOLD = 15       # сэмплов на зону, ~1.5 с


def find_port():
    candidates = []
    for pattern in ("/dev/cu.usbmodem*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        candidates.extend(glob.glob(pattern))
    if not candidates:
        raise SystemExit(
            "USB-CDC port not found; pass it explicitly, e.g. "
            "tools/sim_dash.py /dev/cu.usbmodem1101"
        )
    return sorted(candidates)[0]


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    s = serial.Serial(port, 115200, timeout=0)
    time.sleep(0.2)
    s.read_all()

    sample = 0

    def command(line):
        s.write((line + "\n").encode())
        time.sleep(0.03)
        out = s.read_all().decode(errors="replace").strip()
        if out:
            print(out)

    def sim(rpm, spd):
        nonlocal sample
        coolant, volt = ZONE_VALUES[(sample // ZONE_HOLD) % len(ZONE_VALUES)]
        sample += 1
        s.write(
            f"sim rpm={int(rpm)} spd={int(spd)} "
            f"coolant={coolant} volt={volt:.1f}\n".encode()
        )
        s.read_all()  # обязательно: иначе буфер USB CDC заблокирует UI-задачу
        time.sleep(STEP)

    try:
        print(f"SIM on {port}; RPM -> {RPM_MAX}, SPEED -> {SPEED_MAX}")
        command("sim reset")

        # 1. Холостые
        print("idle")
        for _ in range(35):
            sim(RPM_IDLE, 0)

        # 2. Набор оборотов до 5000 при нулевой скорости
        print("rev")
        for i in range(1, 26):
            sim(RPM_IDLE + (RPM_REV - RPM_IDLE) * i / 25, 0)

        # 3. Разгон 0 -> 99 км/ч, обороты 5000 -> 12000
        print("accel")
        repeats = lambda spd: 3 if spd % 4 == 0 else 2
        samples = sum(repeats(spd) for spd in range(SPEED_MAX + 1))
        i = 0
        for spd in range(SPEED_MAX + 1):
            for _ in range(repeats(spd)):
                sim(RPM_REV + (RPM_MAX - RPM_REV) * i / (samples - 1), spd)
                i += 1

        # 4. Сброс 12000 -> 1800 об/мин, 99 -> 0 км/ч
        print("coast")
        for i in range(1, 46):
            sim(RPM_MAX + (RPM_IDLE - RPM_MAX) * i / 45, SPEED_MAX * (1 - i / 45))
    finally:
        try:
            command("sim off")
            command("sim status")
        finally:
            s.close()


if __name__ == "__main__":
    main()
