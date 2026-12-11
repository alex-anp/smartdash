/*
 * Оценка расхода топлива по косвенным PID.
 *
 * Нужна потому, что Honda Dunk AF78 не отдаёт ни 015E (л/ч), ни 0110 (MAF):
 * прошивка честно выключает измерение расхода и оставляет на экране TRIP
 * прочерк. При этом расчётная нагрузка 0104 и положения дросселя у этого ЭБУ
 * есть, а нагрузка по определению SAE J1979 — это отношение текущего расхода
 * воздуха к расходу на полном открытии дросселя при тех же оборотах.
 *
 * Отсюда двухступенчатая модель (подробности — в include/fuel_model.h):
 *   нагрузка:  fuel_lph = IDLE + COEF · (0104/100) · rpm
 *   скорость:  fuel_lph = max(IDLE, v · (ROLL + AERO·v²) / 100)
 *
 * Ступень выбирается по факту: пока в снимке есть валидная нагрузка, работает
 * первая; иначе вторая. Калибровочный множитель из NVS применяется к обеим и
 * меняет только цифру на экране.
 */
#include "fuel_model.h"

#include <Preferences.h>
#include <math.h>

#include "vehicle_state.h"  // COOLANT_NO_DATA: «температуры ещё нет»

namespace {

// Тот же namespace, что у настроек, адресов адаптера и счётчиков поездки.
const char* NS = "smartdash";
const char* KEY_CALIB = "fuel_k";  // тысячные доли, чтобы обойтись без float в NVS

// Множитель читает elmTask (при сборке снимка), пишет UI-задача (команда
// `fuel k=...`). Целое 16-битное слово на ESP32 читается и пишется атомарно,
// поэтому мьютекс не нужен: в худшем случае один снимок возьмёт старое значение.
volatile uint16_t calib = FUEL_CALIB_DEFAULT;

// --- Физика 49-кубового одноцилиндрового PGM-FI ---
// Объём 0.049 л, четырёхтактный: за оборот всасывается половина объёма.
// Наполнение на полном газу для одноцилиндрового мотора с настроенным впуском
// близко к единице (0.95), смесь на мощности богатая (12.8:1). Эти две цифры
// подобраны так, чтобы модель сошлась с паспортным расходом Honda Dunk
// (~50 км/л в WMTC), а не взяты «из книги»: точное наполнение неизвестно, и
// важнее попасть в реальную цифру, чем в табличное значение.
constexpr float DISPLACEMENT_L = 0.049f;
constexpr float VOLUMETRIC_EFF = 0.95f;
constexpr float AIR_G_PER_L = 1.184f;     // плотность воздуха при 25 °C
constexpr float AFR_POWER = 12.8f;        // богатая смесь на полном газу
constexpr float FUEL_G_PER_L = 745.0f;    // плотность бензина

// Литр воздуха за один оборот при полном наполнении.
constexpr float AIR_L_PER_REV = DISPLACEMENT_L * 0.5f * VOLUMETRIC_EFF;

// л/ч на 100 % нагрузки при 1000 об/мин: за час при 1000 об/мин проходит
// 60000 · AIR_L_PER_REV литров воздуха, делим на AFR и плотность бензина.
// Выходит ≈0.173 л/ч. В формуле ниже коэффициент умножается на обороты в
// тысячах, поэтому на 8000 об/мин и полном газе получается 1.57 л/ч — это
// сходится с паспортными ~1.3–1.5 л/ч у 50-кубовой техники на полной мощности.
constexpr float LOAD_COEF_LPH =
    AIR_L_PER_REV * 60000.0f * AIR_G_PER_L / (AFR_POWER * FUEL_G_PER_L);
// Обороты в тысячах: иначе коэффициент пришлось бы делить на 1000 на каждом
// сэмпле, а смысл константы — «на 1000 об/мин» — терялся бы в коде.
constexpr float RPM_PER_UNIT = 1000.0f;

// Расход на холостых, л/ч: мёртвое время форсунки не зависит от наполнения,
// поэтому без этого слагаемого «чистая физика» давала бы на холостых ~0.07 л/ч
// вместо реальных 0.15–0.25.
constexpr float IDLE_LPH = 0.18f;

// Скоростная ступень — дорожная нагрузка: сопротивление качению постоянно по
// скорости, аэродинамика растёт по кубу, поэтому л/100 км идут как ROLL + AERO·v².
// Константы подобраны так, чтобы на том же профиле (городской разгон, ровный ход,
// торможение) ступень давала тот же средний расход, что нагрузочная: на сценарии
// `sim_trip` обе выходят на ~1.6–1.7 л/100 км. Это важно, потому что ступень
// меняется не по желанию, а когда перестаёт приходить 0104 (на Drag медленные
// PID не опрашиваются), и цифра на экране не должна от этого прыгать.
//
// Ограничение: совпадение подобрано по смешанному профилю. На установившемся
// ходу ступени расходятся сильнее (45 км/ч: 0.47 против 0.66 л/ч), поэтому уход
// на скоростную посреди ровной езды сдвинет средний расход вверх. Выравнивать
// точнее смысла нет до калибровки по баку: обе ступени — оценка.
constexpr float SPEED_ROLL_L100 = 1.15f;
constexpr float SPEED_AERO_L100 = 0.000160f;

// Прогрев: до 60 °C смесь богаче, максимум на 40 % при 20 °C. Выше 60 °C
// поправки нет. Нижняя граница (1.5) не даёт «удвоить» расход на морозе.
constexpr float WARM_ENRICH_MAX = 0.40f;
constexpr float WARM_C_TO = 60.0f;

float warmMultiplier(int coolant_c) {
  if (coolant_c <= COOLANT_NO_DATA) return 1.0f;  // температуры ещё нет
  float t = (float)coolant_c;
  if (t > WARM_C_TO) t = WARM_C_TO;
  if (t < -40.0f) t = -40.0f;
  const float m = 1.0f + WARM_ENRICH_MAX * (WARM_C_TO - t) / WARM_C_TO;
  return m > 1.5f ? 1.5f : m;
}

float applyCalib(float lph) {
  return lph * (float)calib / (float)FUEL_CALIB_DEFAULT;
}

}  // namespace

void fuel_model_init() {
  Preferences p;
  p.begin(NS, true);
  uint16_t v = (uint16_t)p.getUInt(KEY_CALIB, FUEL_CALIB_DEFAULT);
  p.end();
  if (v < FUEL_CALIB_MIN) v = FUEL_CALIB_MIN;
  if (v > FUEL_CALIB_MAX) v = FUEL_CALIB_MAX;
  calib = v;
}

uint16_t fuel_model_calib() { return calib; }

void fuel_model_set_calib(uint16_t permille) {
  if (permille < FUEL_CALIB_MIN) permille = FUEL_CALIB_MIN;
  if (permille > FUEL_CALIB_MAX) permille = FUEL_CALIB_MAX;
  calib = permille;
  Preferences p;
  p.begin(NS, false);
  p.putUInt(KEY_CALIB, permille);
  p.end();
}

FuelModelTier fuel_model_tier(int rpm, bool hasLoad) {
  if (rpm <= 0) return FuelModelTier::Off;
  return hasLoad ? FuelModelTier::Load : FuelModelTier::Speed;
}

float fuel_model_lph(int rpm, int speed_kmh, bool hasLoad, float load_pct,
                     int coolant_c) {
  if (rpm <= 0) return 0.0f;  // двигатель заглушен: топливо не тратится

  float lph;
  if (hasLoad && isfinite(load_pct)) {
    // Нагрузка × обороты: масса воздуха (а с ней и топливо) пропорциональна
    // произведению. Нулевая нагрузка на работающем моторе — это холостой ход,
    // и его слагаемое IDLE остаётся честной оценкой.
    float load = load_pct;
    if (load < 0.0f) load = 0.0f;
    if (load > 100.0f) load = 100.0f;
    lph = IDLE_LPH +
          LOAD_COEF_LPH * (load / 100.0f) * ((float)rpm / RPM_PER_UNIT);
  } else {
    // Скоростная ступень. Максимум с IDLE нужен на трогании и в пробке:
    // формула даёт там около нуля, а мотор уже ест холостые.
    const float v = (float)(speed_kmh > 0 ? speed_kmh : 0);
    lph = v * (SPEED_ROLL_L100 + SPEED_AERO_L100 * v * v) / 100.0f;
    if (lph < IDLE_LPH) lph = IDLE_LPH;
    // Обороты без скорости (прогрев на месте) всё равно расходуют: стоянка с
    // работающим мотором не должна выглядеть как нулевой расход.
    if (v < 1.0f) lph = IDLE_LPH;
  }

  lph *= warmMultiplier(coolant_c);
  return applyCalib(lph);
}
