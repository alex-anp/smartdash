#!/usr/bin/env python3
"""Симуляция потока уведомлений для проверки экрана Nav и журнала /nav.log.

Запуск:
  ~/.platformio/penv/bin/python tools/sim_nav.py [PORT]

Если PORT не указан, берётся первый найденный USB-CDC порт платы
(/dev/cu.usbmodem* на macOS, /dev/ttyACM* или /dev/ttyUSB* на Linux).

Сценарий фиксированный (не рандомизируется): подача одного «уведомления» на
строку `nav note ...` с паузой ~300 мс, чтобы UI успевал перерисоваться.
Значения повторяют ожидаемый формат Яндекс Карт (docs/NAV_DEV.md): длинный
текст манёвра с кириллицей, короткая подсказка, дубликат, уведомление другого
приложения. Экран Nav при этом открыт: перерисовка срабатывает на изменении
ancs_note_count(), так что каждое сообщение видно на приборе.
"""

import glob
import sys
import time

import serial

PAUSE = 0.3

# Приложение, тема и тексты — как в ожидаемом дампе Яндекса; сообщения со
# стрелками в Unicode проверяют пропуск неизвестных символов в latinSafe().
NOTES = [
    ("com.yandex.maps", "Яндекс Карты", "Через 200 м поверните направо на Тверскую улицу"),
    ("com.yandex.maps", "Яндекс Карты", "Через 100 м продолжайте прямо по Тверской улице 🚗"),
    ("com.yandex.maps", "Яндекс Карты", "Двигайтесь прямо 2,5 км"),
    ("com.yandex.maps", "Яндекс Карты", "Через 400 м поверните налево на Никитский переулок"),
    ("com.yandex.maps", "Яндекс Карты", "Вы прибудете в пункт назначения"),
    ("com.apple.mobilephone", "Телефон", "+7 916 123-45-67"),
    ("com.yandex.maps", "Яндекс Карты", "Через 250 м выполните разворот"),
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

    def command(line):
        s.write((line + "\n").encode())
        time.sleep(0.05)
        out = s.read_all().decode(errors="replace").strip()
        if out:
            print(out)

    def note(app, title, msg):
        # Ретрай с ростом паузы: ancs_loop() потребляет буфер в своём такте, но
        # может быть занят (GATT-discovery живого телефона, выгрузка журнала) —
        # тогда команда отвечает "previous note not consumed yet". Без ретрая
        # живой прогон 2026-12-02 терял 5 заметок из 7.
        for attempt in range(8):
            s.write(f'nav note app="{app}" title="{title}" msg="{msg}"\n'.encode())
            # Обязательно читать ответ: иначе буфер USB CDC заполнится и
            # Serial.printf заблокирует UI-задачу.
            time.sleep(0.05)
            out = s.read_all().decode(errors="replace").strip()
            if "not consumed" in out:
                wait = 0.2 * (attempt + 1)
                print(f"busy, retry in {wait:.1f}s")
                time.sleep(wait)
                continue
            if out:
                print(out)
            break
        else:
            print(f"WARNING: note dropped: {app} | {msg}")
            return
        time.sleep(PAUSE)

    try:
        print(f"SIM nav on {port}")
        # Режим должен быть включён: publish() симуляции живёт в ancs_loop().
        command("nav on")
        command("nav info")

        for app, title, msg in NOTES:
            note(app, title, msg)
            print(f"note: {app} | {title} | {msg}")

        # Проверка выгрузки по USB: хвост журнала навигации.
        command("nav notelog")
    finally:
        try:
            # Радио возвращаем адаптеру, чтобы прибор остался в штатном режиме.
            command("nav off")
            command("nav info")
        finally:
            s.close()


if __name__ == "__main__":
    main()
