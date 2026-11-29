#!/usr/bin/env python3
"""Симуляция разгона для проверки автомата Drag без ELM327.

Запуск:
  ~/.platformio/penv/bin/python tools/sim_drag.py [PORT]

Если PORT не указан, берётся первый найденный USB-CDC порт платы
(/dev/cu.usbmodem* на macOS, /dev/ttyACM* или /dev/ttyUSB* на Linux).
Независимо от результата сценарий в конце выключает sim.
"""

import glob
import sys
import time

import serial

STEP = 0.1


def find_port():
    candidates = []
    for pattern in ("/dev/cu.usbmodem*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        candidates.extend(glob.glob(pattern))
    if not candidates:
        raise SystemExit(
            "USB-CDC port not found; pass it explicitly, e.g. "
            "tools/sim_drag.py /dev/cu.usbmodem1101"
        )
    return sorted(candidates)[0]


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    s = serial.Serial(port, 115200, timeout=0)
    time.sleep(0.2)
    s.read_all()

    def command(line):
        s.write((line + "\n").encode())
        time.sleep(0.03)
        out = s.read_all().decode(errors="replace").strip()
        if out:
            print(out)

    def sim(rpm, spd):
        s.write(f"sim rpm={int(rpm)} spd={int(spd)}\n".encode())
        s.read_all()  # обязательно: иначе буфер USB CDC заблокирует UI-задачу
        time.sleep(STEP)

    try:
        print(f"SIM on {port}")
        command("sim reset")

        # 1. Холостые
        print("idle")
        for _ in range(35):
            sim(1800, 0)

        # 2. Набор оборотов 1800 -> 5000 при нулевой скорости: таймер уже идёт
        print("rev")
        for i in range(1, 26):
            sim(1800 + (5000 - 1800) * i / 25, 0)

        # 3. Разгон 5000 -> 8700 об/мин, 0 -> 76 км/ч, по 2-3 повтора на каждый км/ч
        print("accel")
        repeats = lambda spd: 3 if spd % 4 == 0 else 2
        samples = sum(repeats(spd) for spd in range(77))
        i = 0
        for spd in range(77):
            for _ in range(repeats(spd)):
                sim(5000 + (8700 - 5000) * i / (samples - 1), spd)
                i += 1

        # 4. Сброс 8700 -> 1800 об/мин, 76 -> 0 км/ч
        print("coast")
        for i in range(1, 46):
            sim(8700 + (1800 - 8700) * i / 45, 76 * (1 - i / 45))
    finally:
        try:
            command("sim off")
            command("sim status")
        finally:
            s.close()


if __name__ == "__main__":
    main()
