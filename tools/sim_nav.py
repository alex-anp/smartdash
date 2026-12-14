#!/usr/bin/env python3
"""Симуляция потока уведомлений для проверки экрана Nav.

Запуск:
  ~/.platformio/penv/bin/python tools/sim_nav.py [PORT]

Если PORT не указан, берётся первый найденный USB-CDC порт платы
(/dev/cu.usbmodem* на macOS, /dev/ttyACM* или /dev/ttyUSB* на Linux).

Сценарий фиксированный, без рандома: подача одного «уведомления» на строку
`nav note ...` с паузой ~300 мс, чтобы UI успевал перерисоваться.

Порядок проверяет экран целиком:

1. Пакеты NV| (единственный источник подсказки, docs/ancs.md): один и тот же UID
   обновляется событиями Modified — на экране меняются стрелка, расстояние,
   скорость, прогресс и остаток. Последний пакет — прибытие (A с расстоянием 0),
   после него Removed гасит подсказку.
2. Свободный текст (Яндекс Карты и прочая шторка): экран его игнорирует — в
   дороге нужен только манёвр. Уведомления шлются, чтобы убедиться, что кадр
   Nav не меняется и чужие сообщения не подменяют навигацию.
"""

import glob
import sys
import time

import serial

PAUSE = 0.3

# Пакеты NV| от ScooterNav: манёвр, расстояние, скорость, прогресс, остаток.
# UID один на всю сессию навигации — так делает живой навигатор, поэтому это
# одновременно проверка обновления записи на месте (Modified).
GUIDE_UID = 1
GUIDE = [
    "NV|S|250|0|0|4800",
    "NV|R|150|42|37|2450",
    "NV|L|80|25|68|980",
    "NV|U|30|12|84|320",
    "NV|A|0|0|100|0",
]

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

    def note(app, title, msg, uid=None, ev=None):
        # Ретрай с ростом паузы: ancs_loop() забирает запрос в своём такте, но
        # может быть занят (GATT-discovery живого телефона, выгрузка журнала) —
        # тогда ancs_inject_note() отвечает отказом и команда печатает
        # "previous note not consumed yet". Без ретрая часть заметок теряется
        # (разбор потерь — docs/NAV_DEV.md).
        extra = ""
        if uid is not None:
            extra += f" uid={uid}"
        if ev is not None:
            extra += f" ev={ev}"
        for attempt in range(8):
            s.write(f'nav note{extra} app="{app}" title="{title}" msg="{msg}"\n'.encode())
            # Обязательно читать ответ: иначе буфер USB CDC заполнится и
            # Serial.printf заблокирует UI-задачу. Ждём, пока поток замолчит:
            # ответ приходит на такте ancs_loop(), а не сразу за write().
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
            print(f"WARNING: note dropped: {app} | {msg}")
            return
        time.sleep(PAUSE)

    try:
        print(f"SIM nav on {port}")
        # Режим должен быть включён: подача уведомления живёт в ancs_loop().
        command("nav on")
        command("nav info")

        # 1. Основной путь: NV|-пакеты. Первый — Added, остальные — Modified по
        # тому же UID, как у живого навигатора.
        print("--- NV| packets (guidance screen)")
        app = "com.scooternav.app"
        title = "ScooterNav"
        for i, msg in enumerate(GUIDE):
            note(app, title, msg, uid=GUIDE_UID, ev=0 if i == 0 else 1)
            print(f"guide: {msg}")
        # Остановка навигации: навигатор убирает уведомление — экран чистится.
        note(app, title, "", uid=GUIDE_UID, ev=2)
        print("guide: removed (navigation stopped)")

        # 2. Свободный текст. Экран его не показывает: в дороге нужен только
        # манёвр, а чужие сообщения из шторки проскакивали на Nav вместо
        # навигации. Шлём их, чтобы проверить именно это — кадр не должен
        # меняться.
        print("--- free text (ignored by the Nav screen)")
        for app, title, msg in NOTES:
            note(app, title, msg)
            print(f"ignored: {app} | {title} | {msg}")

        # Разобранные пакеты видны в /elm.log строками NAVX: без них «экран не
        # обновился» не отличить от «пакет не дошёл».
        command("log")
    finally:
        try:
            # Радио возвращаем адаптеру, чтобы прибор остался в штатном режиме.
            command("nav off")
            command("nav info")
        finally:
            s.close()


if __name__ == "__main__":
    main()
