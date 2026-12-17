#!/usr/bin/env python3
"""Симуляция подсказки навигатора через канал с телефоном.

Запуск:
  ~/.platformio/penv/bin/python tools/sim_nav.py [PORT]

Если PORT не указан, берётся первый найденный USB-CDC порт платы
(/dev/cu.usbmodem* на macOS, /dev/ttyACM* или /dev/ttyUSB* на Linux).

Сценарий фиксированный, без рандома: одна команда канала на строку с паузой
~300 мс, чтобы UI успевал перерисоваться. Команда подаётся `link cmd ...` —
это та же строка, которую приложение телефона пишет в характеристику CMD, так
что проверяется весь путь разбора, а не только экран.

Порядок проверяет экран целиком:

1. Пакеты NV| (единственный источник подсказки, docs/LINK_DEV.md): на экране
   меняются стрелка, расстояние, скорость, прогресс и остаток. Последний
   пакет — прибытие (A с расстоянием 0), после него `nav end` гасит подсказку.
2. Неизвестная команда (в канале её пришлёт чужое приложение): экран её
   игнорирует — в дороге нужен только манёвр. Кадр Nav не должен меняться.
"""

import glob
import sys
import time

import serial

PAUSE = 0.3

# Пакеты NV| от ScooterNav: манёвр, расстояние, скорость, прогресс, остаток.
GUIDE = [
    "NV|S|250|0|0|4800",
    "NV|R|150|42|37|2450",
    "NV|L|80|25|68|980",
    "NV|U|30|12|84|320",
    "NV|A|0|0|100|0",
    "NV|SR|120|45|40|1900",
    "NV|KL|100|40|45|1500",
    "NV|ER|90|35|50|1200",
    "NV|MG|300|60|60|900",
    "NV|RB|70|25|70|600",
]

# Строки, которые не являются пакетом навигатора: подсказку они трогать не
# должны. Кириллица и эмодзи проверяют, что разбор не путает UTF-8 с командой.
FOREIGN = [
    "hello from another app",
    "Через 200 м поверните направо",
    "NV|X|100|0|0|0",
    "NV|R|100",
]


def find_port():
    candidates = []
    for pattern in ("/dev/cu.usbmodem*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        candidates.extend(glob.glob(pattern))
    if not candidates:
        raise SystemExit(
            "USB-CDC port not found; pass it explicitly, e.g. "
            "tools/sim_nav.py /dev/ttyACM0"
        )
    return sorted(candidates)[0]


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    s = serial.Serial(port, 115200, timeout=0)
    time.sleep(0.2)
    s.read_all()

    def read_quiet(idle=0.25, limit=2.0):
        # Читаем, пока поток не замолчит: USB CDC отдаёт вывод порциями, а
        # разбор команд идёт в такте UI-задачи. Фиксированная пауза 0.05 с
        # обрывала ответ на середине, и вызывающий считал команду проглоченной.
        buf = bytearray()
        deadline = time.monotonic() + limit
        last = time.monotonic()
        while time.monotonic() < deadline:
            chunk = s.read(4096)
            if chunk:
                buf.extend(chunk)
                last = time.monotonic()
            elif time.monotonic() - last > idle:
                break
            else:
                time.sleep(0.01)
        return bytes(buf).decode(errors="replace").strip()

    def command(line):
        s.write((line + "\n").encode())
        out = read_quiet()
        if out:
            print(out)

    def cmd(text):
        command("link cmd " + text)
        time.sleep(PAUSE)

    try:
        print(f"SIM nav over channel {port}")
        # Канал должен быть включён: без него разбор команд не работает (кольцо
        # принадлежит режиму), а радио остаётся у ELM327.
        command("link on")
        command("link info")

        print("--- NV| packets (guidance screen)")
        for msg in GUIDE:
            cmd(msg)
            print(f"guide: {msg}")
        # Конец маршрута: приложение присылает команду, экран чистится.
        cmd("nav end")
        print("guide: nav end (navigation stopped)")

        print("--- foreign commands (ignored by the Nav screen)")
        for text in FOREIGN:
            cmd(text)
            print(f"ignored: {text}")

        # Разобранные пакеты видны в /elm.log строками NAVX, неизвестные
        # команды — LINK cmd unknown: без них «экран не обновился» не отличить
        # от «пакет не дошёл».
        command("link info")
        command("log")
    finally:
        try:
            # Радио возвращаем адаптеру, чтобы прибор остался в штатном режиме.
            command("link off")
            command("link info")
        finally:
            s.close()


if __name__ == "__main__":
    main()
