#!/usr/bin/env python3
"""Симуляция экрана Diag: перебор всех девяти показателей.

Запуск:
  ~/.platformio/penv/bin/python tools/sim_diag.py [PORT] [--seconds N]
  ~/.platformio/penv/bin/python tools/sim_diag.py --values
  ~/.platformio/penv/bin/python tools/sim_diag.py --hold=45   # один снимок, экран замирает

Отличие от `sim_dash.py`: тот подаёт только rpm/spd/coolant/volt (их виджетов
на главном экране). Здесь меняются все девять секторов Diag, включая пять
расширенных PID и относительный дроссель, иначе половина кольца стояла бы с
дефолтными значениями.

Каждый такт — одна строка `sim ...`, то есть один снимок; интервал между
строками и есть период опроса (см. docs/DIAG_DEV.md). Буфер USB CDC обязательно
вычитывается на каждом такте: без этого `Serial.printf()` на приборе блокирует
UI-задачу и портит интервалы.

Режим `--values` не включает симуляцию, а печатает одну строку со значениями
предельных углов — удобно вставить в `sim` руками.
"""

import glob
import sys
import time

import serial

STEP = 0.35          # интервал между снимками, с
DEFAULT_SECONDS = 0  # 0 — до Ctrl+C


def find_port():
    candidates = []
    for pattern in ("/dev/cu.usbmodem*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        candidates.extend(glob.glob(pattern))
    if not candidates:
        raise SystemExit(
            "USB-CDC port not found; pass it explicitly, e.g. "
            "tools/sim_diag.py /dev/ttyACM0"
        )
    return sorted(candidates)[0]


def fmt(rpm, spd, coolant, volt, load, adv, air, thr, rthr):
    return (f"sim rpm={int(rpm)} spd={int(spd)} coolant={int(coolant)} "
            f"volt={volt:.1f} load={int(load)} adv={adv:.1f} air={int(air)} "
            f"thr={int(thr)} rthr={int(rthr)}")


def sweep(t):
    """Значения девяти секторов как функции номера такта.

    Показатели идут разными периодами, чтобы за один проход были видны и
    заполненные, и пустые дуги, и смена цвета по порогам:

    * rpm     800…12000  — дуга от минимума до края, значение в Font4;
    * spd     0…99       — целые км/ч, как у OBD;
    * coolant 40…105     — голубой / зелёный / красный по порогам;
    * volt    10.5…15.5  — красный / оранжевый / зелёный;
    * load    0…100, adv −10…45, air −20…60, thr 0…100, rthr 0…100.
    """
    # Пилила по 60 тактов: 20 тактов рост, 40 спад — так видна и заливка,
    # и очистка дуги, и возврат значения к нулю.
    phase = t % 60
    k = phase / 20.0 if phase < 20 else (60 - phase) / 40.0

    rpm = 800 + (12000 - 800) * k
    spd = 99 * k
    load = 100 * k
    thr = 100 * k
    rthr = 100 * k
    # Остальные сдвинуты по фазе, чтобы не расти одновременно.
    coolant = 40 + 65 * ((t + 20) % 60) / 60.0
    volt = 10.5 + 5.0 * ((t + 40) % 60) / 60.0
    adv = -10.0 + 55.0 * ((t + 10) % 60) / 60.0
    air = -20 + 80 * ((t + 30) % 60) / 60.0
    return rpm, spd, coolant, volt, load, adv, air, thr, rthr


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    seconds = DEFAULT_SECONDS
    for a in sys.argv[1:]:
        if a.startswith("--seconds="):
            seconds = int(a.split("=", 1)[1])

    if "--values" in sys.argv:
        print(fmt(*sweep(10)))
        return

    port = args[0] if args else find_port()
    s = serial.Serial(port, 115200, timeout=0)
    time.sleep(0.2)
    s.read_all()

    def command(line):
        s.write((line + "\n").encode())
        time.sleep(0.03)
        out = s.read_all().decode(errors="replace").strip()
        if out:
            print(out)

    # --hold: подать один снимок и выйти, оставив картинку на экране. Симуляция
    # при этом остаётся включённой, поэтому прибор продолжает показывать
    # последние значения — так кадр можно снять отдельным вызовом
    # tools/screenshot.py (порт уже свободен).
    if any(a == "--hold" or a.startswith("--hold=") for a in sys.argv):
        hold_t = 0
        for a in sys.argv[1:]:
            if a.startswith("--hold="):
                hold_t = int(a.split("=", 1)[1])
        line = fmt(*sweep(hold_t))
        command("view diag")
        command(line)
        print(line)
        s.close()
        return

    try:
        print(f"SIM Diag on {port}; все девять секторов")
        command("view diag")
        command("sim reset")
        t = 0
        started = time.time()
        while not seconds or time.time() - started < seconds:
            line = fmt(*sweep(t))
            s.write((line + "\n").encode())
            s.read_all()  # обязательно: иначе буфер CDC заблокирует UI-задачу
            t += 1
            time.sleep(STEP)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            command("sim off")
            command("sim status")
            # Экран оставляем на Diag: после sim off он показывает прочерки,
            # что и должно быть видно без адаптера.
            print("SIM off")
        finally:
            s.close()


if __name__ == "__main__":
    main()
