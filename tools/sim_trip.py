#!/usr/bin/env python3
"""Симуляция поездки для экрана TRIP: разгон, ровный ход, торможение.

Запуск:
  ~/.platformio/penv/bin/python tools/sim_trip.py [PORT]

Если PORT не указан, берётся первый найденный USB-CDC порт платы
(/dev/cu.usbmodem* на macOS, /dev/ttyACM* или /dev/ttyUSB* на Linux).

Сценарий — 70 с (разгон 20 + ровный ход 40 + торможение 10):
  * 0…20 с   — разгон от 0 до 65 км/ч, ускорение 3.25 км/ч за секунду;
  * 20…60 с  — 65 км/ч ровно;
  * 60…70 с  — плавное торможение до нуля.

Два режима подачи расхода (флаг `--fuel=`):
  * `--fuel=measured` (по умолчанию) — в каждой строке приходит 015E (л/ч), как
    на ЭБУ, который отдаёт расход; ожидание 5.4 л/100 км;
  * `--fuel=model` — 015E не подаётся вовсе (`fuel=none`), как на живом Honda
    Dunk AF78: расход считает модель по нагрузке 0104 и оборотам, ожидание
    1.6 л/100 км (60 км/л).

Все показатели считаются из одного профиля скорости, а не задаются по
отдельности, поэтому цифры на экране согласованы между собой:

  * обороты привязаны к скорости как к передаче: 1800 на холостых,
    6800 на 65 км/ч; ниже 5 км/ч — сцепление, обороты падают к холостым;
  * расход (015E, л/ч): 0.35 л/ч холостых плюс нагрузка, растущая быстрее
    скорости, — на 65 км/ч выходит 3.65 л/ч, то есть 5.6 л/100 км. На разгоне
    смесь богаче (+0.5 л/ч), на торможении двигатель почти не потребляет;
  * температура плавно поднимается с 54 до 88 °C за первые 45 с;
  * напряжение стартует с 12.6 В (после запуска), за 8 с выходит на 14.1 В
    и слегка проседает на торможении — так `MIN VOLTS` показывает не первое
    же значение, а именно минимум.

Пробег по этому профилю — 0.99 км, время двигателя — 1:10, средняя
скорость — 51.1 км/ч, средний расход — 5.4 л/100 км, максимумы: 65 км/ч,
6800 об/мин, 88 °C, минимум 12.6 В.

Сценарий сам открывает экран (`view trip`) и обнуляет счётчики (`trip reset`):
жест удержания скрипту недоступен, а без сброса к результату прибавился бы
пробег прошлой поездки. В конце печатает `trip` с прибора и рядом — EXPECT с
расчётом по профилю: сверять надо глазами, автоматически скрипт ничего не
сравнивает. Независимо от результата сценарий выключает `sim`.
"""

import glob
import sys
import time

import serial

# Фазы, секунды. Сумма — 70 с; «поездка на минуту» здесь означает, что
# основная часть (ровный ход) занимает 40 с, а разгон и торможение добавляются
# к ней, чтобы переходные процессы были видны целиком.
T_ACCEL = 20.0
T_CRUISE = 40.0
T_BRAKE = 10.0
TOTAL = T_ACCEL + T_CRUISE + T_BRAKE

# Шаг подачи. 100 мс — как в остальных сценариях: достаточно, чтобы отработали
# все пороги, и не переполняет USB CDC (каждая строка читается сразу).
STEP = 0.1

SPEED_MAX = 65.0        # км/ч в конце разгона
KMH_PER_S = SPEED_MAX / T_ACCEL

RPM_IDLE = 1800
RPM_MAX = 6800          # на 65 км/ч
RPM_CLUTCH = 5.0        # ниже этой скорости обороты падают к холостым

COOLANT_START = 54
COOLANT_END = 88
COOLANT_RAMP = 45.0     # секунд до рабочей температуры

VOLT_CRANK = 12.6       # сразу после запуска
VOLT_RUN = 14.1
VOLT_RAMP = 8.0         # секунд до рабочего напряжения
VOLT_BRAKE_DIP = 0.3    # просадка к концу торможения

# Значения на экране, посчитанные по этому же профилю (см. docstring): с ними
# человек сверяет распечатку `trip` с прибора (скрипт её только печатает).
# dist_km — расчётный интеграл; на экране до 100 км видна одна десятая без
# округления, поэтому 0.99 км печатается как `000.9` (996 м), а не `001.0`.
EXPECT = {
    "dist_km": 0.99,
    "engine_s": 70,
    "avg_kmh": 51.1,
    "fuel_l100": 5.4,
    "max_spd": 65,
    "max_rpm": 6800,
    "max_coolant": 88,
    "min_volt": 12.6,
}

# Тот же профиль, но с `--fuel=model`: 015E не подаётся, расход считает модель по
# нагрузке 0104 (src/fuel_model.cpp) — как на живом Honda Dunk AF78. Значение
# пересчитано по профилю скорости и нагрузки; на железе выходит 1.6, потому что
# реальный темп USB-строк — 73 с вместо 70 (каждая строка ждёт чтения), и
# холостые с пробегом 0 разбавляют средний расход сильнее, чем в расчёте.
EXPECT_MODEL = {
    "dist_km": 0.99,
    "engine_s": 70,
    "avg_kmh": 51.1,
    "fuel_l100": 1.6,
    "max_spd": 65,
    "max_rpm": 6800,
    "max_coolant": 88,
    "min_volt": 12.6,
}


def find_port():
    candidates = []
    for pattern in ("/dev/cu.usbmodem*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        candidates.extend(glob.glob(pattern))
    if not candidates:
        raise SystemExit(
            "USB-CDC port not found; pass it explicitly, e.g. "
            "tools/sim_trip.py /dev/cu.usbmodem1101"
        )
    return sorted(candidates)[0]


def profile(t):
    """Состояние машины в момент t (с) — из одного профиля скорости."""
    if t < T_ACCEL:
        v = SPEED_MAX * t / T_ACCEL
        accel = KMH_PER_S
    elif t < T_ACCEL + T_CRUISE:
        v = SPEED_MAX
        accel = 0.0
    else:
        k = min((t - T_ACCEL - T_CRUISE) / T_BRAKE, 1.0)
        v = SPEED_MAX * (1.0 - k)
        accel = -KMH_PER_S

    # Обороты как у передачи: холостые на сцеплении, дальше линейно к максимуму.
    if v < RPM_CLUTCH:
        rpm = RPM_IDLE + (3200 - RPM_IDLE) * v / RPM_CLUTCH
    else:
        rpm = 3200 + (RPM_MAX - 3200) * (v - RPM_CLUTCH) / (SPEED_MAX - RPM_CLUTCH)

    # Расход: 0.35 л/ч холостых плюс нагрузка, растущая быстрее скорости; на
    # 65 км/ч выходит 3.65 л/ч, то есть ~5.6 л/100 км. На разгоне смесь богаче
    # (до +0.5 л/ч), на торможении двигатель почти не потребляет — это
    # принудительный холостой ход.
    if accel > 0:
        fuel = 0.35 + 3.30 * (v / SPEED_MAX) ** 1.6 + 0.50 * accel / KMH_PER_S
    elif accel < 0:
        fuel = 0.35 + 0.45 * (v / SPEED_MAX)
    else:
        fuel = 0.35 + 3.30 * (v / SPEED_MAX) ** 1.6

    coolant = min(COOLANT_END, COOLANT_START + (COOLANT_END - COOLANT_START) *
                  min(t / COOLANT_RAMP, 1.0))

    volt = min(VOLT_RUN, VOLT_CRANK + (VOLT_RUN - VOLT_CRANK) * min(t / VOLT_RAMP, 1.0))
    if t >= T_ACCEL + T_CRUISE:
        k = (t - T_ACCEL - T_CRUISE) / T_BRAKE
        volt -= VOLT_BRAKE_DIP * k

    # Остальные PID экрана Diag: нагрузка и дроссель растут на разгоне, угол
    # опережения на холостых больше, чем под нагрузкой.
    load = 12.0 + 55.0 * (v / SPEED_MAX) + max(0.0, 25.0 * accel / KMH_PER_S)
    load = min(load, 95.0)
    throttle = min(90.0, 8.0 + 45.0 * (v / SPEED_MAX) +
                   max(0.0, 30.0 * accel / KMH_PER_S))
    timing = 14.0 - 6.0 * (v / SPEED_MAX) - max(0.0, 3.0 * accel / KMH_PER_S)

    return rpm, v, fuel, coolant, volt, load, throttle, timing


def main():
    # Порт — первый аргумент, если он не похож на флаг. Раньше `sys.argv[1]`
    # брался как порт всегда, и документированный запуск `--fuel=model` без
    # порта уходил в serial.Serial("--fuel=model") и падал.
    mode = "measured"
    port = None
    for a in sys.argv[1:]:
        if a.startswith("--fuel="):
            mode = a.split("=", 1)[1]
        elif port is None:
            port = a
    if mode not in ("measured", "model"):
        raise SystemExit(f"unknown --fuel={mode}, expected measured|model")
    if port is None:
        port = find_port()
    s = serial.Serial(port, 115200, timeout=0)
    time.sleep(0.3)
    s.read_all()

    def command(line, pause=0.15):
        s.write((line + "\n").encode())
        time.sleep(pause)
        out = s.read_all().decode(errors="replace").strip()
        if out:
            print(out)
        return out

    def sim(values, include_fuel=True):
        (rpm, v, fuel, coolant, volt, load, throttle, timing) = values
        # include_fuel=False — проверка модели расхода: на живом Honda Dunk
        # 015E нет, и расход считается по нагрузке 0104 и оборотам.
        fuel_part = f"fuel={fuel:.2f} " if include_fuel else "fuel=none "
        s.write(
            (f"sim rpm={int(round(rpm))} spd={int(round(v))} "
             f"coolant={int(round(coolant))} volt={volt:.1f} {fuel_part}"
             f"load={load:.0f} thr={throttle:.0f} adv={timing:.1f}\n").encode()
        )
        s.read_all()  # обязательно: иначе буфер USB CDC заблокирует UI-задачу
        time.sleep(STEP)

    try:
        print(f"SIM {port}: 0->{SPEED_MAX:.0f} km/h за {T_ACCEL:.0f} с, "
              f"{T_CRUISE:.0f} с ровно, торможение {T_BRAKE:.0f} с ({TOTAL:.0f} с)")
        # mode=model — проверка модели расхода: 015E не подаётся вовсе (как на
        # живом Honda Dunk AF78), и расход считается по нагрузке 0104 и
        # оборотам. mode=measured — прежний сценарий с измеренным 015E.
        expect = EXPECT_MODEL if mode == "model" else EXPECT
        print(f"  fuel: {mode}")
        command("view trip")
        command("trip reset")
        command("fuel k=1.0")  # калибровка по умолчанию: цифры сверяются с EXPECT

        steps = int(round(TOTAL / STEP))
        prev_phase = None
        for i in range(steps):
            t = i * STEP
            phase = "accel" if t < T_ACCEL else (
                "cruise" if t < T_ACCEL + T_CRUISE else "brake")
            if i == 0 or phase != prev_phase:
                print(f"  {phase:6s} t={t:4.1f} s")
                prev_phase = phase
            sim(profile(t), include_fuel=(mode != "model"))

        # Последний такт цикла — t = TOTAL - STEP, то есть ещё 0.65 км/ч. Кадр,
        # снятый после сценария, показывал бы «1 км/ч» на стоящей машине, поэтому
        # добавляем ровно ноль: обороты холостых и нулевая скорость.
        sim(profile(TOTAL), include_fuel=(mode != "model"))
        print("Ожидалось:", expect)
        print("С прибора:")
        # Печатаем ДО `sim off`: после него нет валидного снимка, и `fuel`
        # честно покажет tier=off — ступень гасится при обрыве линка. Раньше
        # строка шла после выключения, и источник расхода в отчёте терялся.
        command("trip", 0.3)
        command("fuel", 0.3)
        command("sim off", 0.3)
    finally:
        try:
            command("sim off")
        finally:
            s.close()


if __name__ == "__main__":
    main()
