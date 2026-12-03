#!/usr/bin/env python3
"""Проверка кэша активных уведомлений на экране Nav (без телефона).

Запуск:
  ~/.platformio/penv/bin/python tools/sim_nav_cache.py [PORT]

Сценарий фиксированный и проверяет три свойства конвейера ancs.cpp:

  1. Added по новому UID добавляет запись и увеличивает счётчик MESSAGE N/M.
  2. Added/Modified по известному UID обновляет текст на месте — число
     записей не растёт (Яндекс Карты так повторяют подсказку с уменьшившимся
     расстоянием; раньше каждая такая доставка давала дубль в кольце).
  3. Removed гасит запись по UID: из списка она исчезает, счётчик M
     уменьшается, а в /nav.log остаётся и NAVS, и NAVD (история не теряется).

После каждого шага печатается `nav dump`: строки с пометкой (closed) —
закрытые уведомления, они лежат в кольце, но на экран не отдаются.
"""

import glob
import sys
import time

import serial

PAUSE = 0.3


def find_port():
    candidates = []
    for pattern in ("/dev/cu.usbmodem*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        candidates.extend(glob.glob(pattern))
    if not candidates:
        raise SystemExit(
            "USB-CDC port not found; pass it explicitly, e.g. "
            "tools/sim_nav_cache.py /dev/ttyACM0"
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
        return out

    def note(fields):
        # Повтор с ростом паузы: ancs_loop() потребляет буфер в своём такте и
        # может быть занят, тогда команда отвечает "previous note not consumed".
        for attempt in range(8):
            s.write(("nav note " + fields + "\n").encode())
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
            print(f"WARNING: note dropped: {fields}")
            return
        time.sleep(PAUSE)

    try:
        print(f"SIM nav cache {port}")
        command("nav on")
        command("nav info")

        # 1. Две активные подсказки — как pre-existing при подписке.
        note('app="Яндекс Карты" title="Яндекс Карты" msg="Через 800 м поверните направо"')
        note('app="Яндекс Карты" title="Яндекс Карты" msg="Через 200 м поверните налево"')
        command("nav dump")
        print("expect: notes: 2 (2 active)")

        # 2. Обновление первой подсказки по её UID: текст меняется на месте,
        #    количество активных остаётся прежним (дубля быть не должно).
        #    UID 1 — первый выданный симулятором (simNoteSeq стартует с 1).
        note('uid=1 ev=1 app="Яндекс Карты" title="Яндекс Карты" msg="Через 300 м поверните направо"')
        command("nav dump")
        print("expect: notes: 2 (2 active), uid=1 с новым текстом, без второй записи uid=1")

        # 3. Закрываем первое уведомление: из списка оно уходит, в кольце
        #    остаётся погашенным (closed) — /nav.log историю сохраняет.
        note('uid=1 ev=2')
        command("nav dump")
        print("expect: notes: 2 (1 active), uid=1 помечен (closed)")

        # 4. Новое уведомление другого приложения: снова 2 активных.
        note('app="Телефон" title="Телефон" msg="+7 916 123-45-67"')
        command("nav dump")
        print("expect: notes: 3 (2 active)")

        # 5. Removed по неизвестному UID: ничего не добавляет и не ломает
        #    счётчики (в списке такого уведомления не было).
        note('uid=999 ev=2')
        command("nav dump")
        print("expect: notes: 3 (2 active)")

        command("nav notelog")
    finally:
        try:
            command("nav off")
            command("nav info")
        finally:
            s.close()


if __name__ == "__main__":
    main()
