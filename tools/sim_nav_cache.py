#!/usr/bin/env python3
"""Проверка кэша активных уведомлений (кольцо ANCS, без телефона).

Запуск:
  ~/.platformio/penv/bin/python tools/sim_nav_cache.py [PORT]

Сценарий фиксированный и проверяет три свойства конвейера ancs.cpp:

  1. Added по новому UID добавляет запись — растёт число активных записей
     (`nav dump`, строка `notes:`; счётчика на экране больше нет с P4).
  2. Added/Modified по известному UID обновляет текст на месте — число
     записей не растёт (Яндекс Карты так повторяют подсказку с уменьшившимся
     расстоянием; раньше каждая такая доставка давала дубль в кольце).
  3. Removed гасит запись по UID: из списка она исчезает, а число активных
     уменьшается. Истории журнала уведомлений больше нет (тексты на карту не
     пишутся), поэтому проверяется только состояние кольца.

После каждого шага печатается `nav dump`: строки с пометкой (closed) —
закрытые уведомления, они лежат в кольце, но на экран не отдаются.
"""

import glob
import re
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

    def read_quiet(idle=0.25, limit=2.0):
        # Читаем, пока поток не замолчит: ancs_loop() разбирает команду в своём
        # такте, а USB CDC отдаёт вывод порциями. Фиксированная пауза 0.05 с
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
        return out

    def note(fields):
        # Повтор с ростом паузы: ancs_loop() забирает запрос в своём такте и
        # может быть занят, тогда ancs_inject_note() отвечает отказом и команда
        # печатает "previous note not consumed".
        # Повторять нужно именно ту же команду: она не была принята, поэтому
        # новый UID не выдавался и дубля в кольце не будет.
        for attempt in range(8):
            s.write(("nav note " + fields + "\n").encode())
            out = read_quiet()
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

    def uids():
        # UID выдаёт injectSeq (ancs_inject_note()), и он НЕ сбрасывается
        # между `nav on`/`nav off`:
        # после прошлого прогона первое уведомление получит вовсе не uid=1.
        # Поэтому адресуем по фактическому UID, прочитанному из дампа.
        dump = command("nav dump")
        return re.findall(r"uid=(\d+)", dump)

    def summary():
        # "ANCS notes: N (M active)" — печатает сам прибор.
        for line in command("nav dump").splitlines():
            if line.startswith("ANCS notes:"):
                return line.strip()
        return "?"

    try:
        print(f"SIM nav cache {port}")
        command("nav on")
        command("nav info")

        # 0. Кольцо могло остаться от прошлого прогона (выключение режима его не
        #    очищает). Гасим всё, что висит, чтобы счётчики ниже были о самом
        #    сценарии, а не о прошлом.
        for old in uids():
            note(f"uid={old} ev=2")
        print(f"after cleanup: {summary()}")

        # 1. Две активные подсказки — как pre-existing при подписке.
        note('app="Яндекс Карты" title="Яндекс Карты" msg="Через 800 м поверните направо"')
        note('app="Яндекс Карты" title="Яндекс Карты" msg="Через 200 м поверните налево"')
        print(f"after add: {summary()}")
        print("expect: notes: 2 (2 active)")

        first = uids()[0] if uids() else None
        if not first:
            print("FAIL: no uid in dump")
            return

        # 2. Обновление первой подсказки по её UID: текст меняется на месте,
        #    количество активных остаётся прежним (дубля быть не должно).
        note(f'uid={first} ev=1 app="Яндекс Карты" title="Яндекс Карты" '
             f'msg="Через 300 м поверните направо"')
        dump = command("nav dump")
        print(f"after update: {summary()}")
        print("expect: notes: 2 (2 active), "
              f"uid={first} с новым текстом, без второй записи uid={first}")
        print(f"  новый текст доехал: {'Через 300 м' in dump}")

        # 3. Закрываем первое уведомление: активных остаётся 1, а закрытая
        #    запись уходит в отдельную строку-счётчик "+ 1 closed".
        note(f"uid={first} ev=2")
        print(f"after remove: {summary()}")
        print("expect: notes: 2 (1 active), + 1 closed")

        # 4. Новое уведомление другого приложения: снова 2 активных.
        note('app="Телефон" title="Телефон" msg="+7 916 123-45-67"')
        print(f"after add 2: {summary()}")
        print("expect: notes: 3 (2 active)")

        # 5. Removed по неизвестному UID: ничего не добавляет и не ломает
        #    счётчики (в списке такого уведомления не было).
        note("uid=999 ev=2")
        print(f"after remove unknown: {summary()}")
        print("expect: notes: 3 (2 active)")

        # Диагностика пакетов — в /elm.log (строки NAVX/NAVS/NAVD без текстов).
        command("log")
    finally:
        try:
            command("nav off")
            command("nav info")
        finally:
            s.close()


if __name__ == "__main__":
    main()
