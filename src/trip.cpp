/*
 * Накопитель текущей поездки для экрана TRIP.
 *
 * Пробег не берётся из OBD (отдельного PID одометра у ELM327 нет) — он
 * интегрируется по времени из скорости 010D. Время между сэмплами считается по
 * DashData::t_ms (середина интервала запрос→ответ), поэтому плавающая пауза
 * адаптера и раздельные 010C/010D не искажают результат: интервал между
 * сэмплами уже содержит реальное время.
 *
 * Расход топлива приходит из 015E (л/ч) или из 0110 (MAF, пересчёт в л/ч) и по
 * тем же интервалам интегрируется в микролитры. На интегрирование расхода
 * редкость PID не влияет: л/ч между ответами считается постоянным, а полный
 * период опроса расхода (5 с) на порядок меньше времени поездки.
 *
 * Если ЭБУ не отдаёт ни 015E, ни 0110 (Honda Dunk AF78 — именно такой), расход
 * достраивается моделью по косвенным PID: сначала по нагрузке 0104 и оборотам,
 * а если нагрузка устарела (на Drag медленные PID не опрашиваются) — по
 * скорости и оборотам. Модель живёт в src/fuel_model.cpp; здесь только выбор
 * источника на каждом интервале, чтобы измерение всегда было приоритетнее
 * оценки.
 *
 * Все функции вызываются только из UI-задачи: ui_loop() кормит модуль новыми
 * снимками, poll_touch() сбрасывает поездку долгим нажатием, а draw_*() читает
 * готовый TripStats. Мьютекс поэтому не нужен, как и у dragrace.cpp.
 */
#include "trip.h"

#include <Preferences.h>
#include <math.h>

#include "config.h"
#include "fuel_model.h"
#include "storage.h"

namespace {

// Тот же namespace, что у настроек и адресов адаптера.
const char* NS = "smartdash";
// Ключи не длиннее 15 символов — ограничение NVS.
const char* KEY_DIST = "trip_dist";
const char* KEY_ENGINE = "trip_eng";
const char* KEY_MAX_SPD = "trip_max_spd";
const char* KEY_MAX_RPM = "trip_max_rpm";
const char* KEY_MAX_COOL = "trip_max_cool";
const char* KEY_MIN_VOLT = "trip_min_volt";
const char* KEY_FUEL = "trip_fuel_ml";
// Пробег только по тем интервалам, где расход был известен: знаменатель для
// среднего л/100 км. Отдельно от общего пробега — см. recalcDerived().
const char* KEY_FUEL_DIST = "trip_fuel_dist";
const char* KEY_HAS_FUEL = "trip_has_fuel";

// Как часто счётчики уходят в NVS. Каждое изменение писать нельзя: NVS —
// флеш, а пробег обновляется на каждом сэмпле. 30 с ограничивают потерю при
// резком обесточивании половиной минуты поездки.
constexpr uint32_t SAVE_PERIOD_MS = 30000;

// Предел поля пробега на экране: четыре семисегментных разряда после 100 км
// показывают целые километры, то есть максимум — 9999. Дальше счётчик не
// останавливается на этом числе, а обнуляется сам: поездка на 10000 км на этом
// приборе — это забытый сброс, а не поездка, и «9999» на экране было бы
// навсегда застывшим числом. Порог — ровно 10000 км, чтобы 9999 успело
// показаться (последний километр перед сбросом), а не сменилось сразу нулём.
constexpr uint32_t DIST_LIMIT_M = 10000000u;

// Пропуск дольше этого считаем разрывом данных (потеря связи, пауза радио,
// выход из меню): пробег за такой интервал не начисляем, иначе один скачок
// оборотов «нарисовал» бы километры, которых не было. Обычный интервал между
// снимками — единицы и десятки миллисекунд (быстрый слот 010C0D), а ответ
// медленного PID добавляет один интервал около секунды: это ещё нормальный
// такт, а не разрыв.
constexpr uint32_t MAX_SAMPLE_GAP_MS = 5000;

// Сколько живёт последнее значение расхода. Между ответами 015E (раз в 5 с)
// расход держится в кэше — на этом и построен интеграл. Но на экране Drag и во
// время замера медленные PID не опрашиваются вовсе, а прибор на этом экране
// можно и забыть: бесконечно держать последнее значение нельзя, иначе поездка
// часами набирала бы литры по расходу холостых с прошлого экрана. 12 с — больше
// двух периодов слота: пропуск одного-двух запросов интеграл не рвёт.
constexpr uint32_t FUEL_STALE_MS = 12000;

// Срок годности кэша нагрузки 0104. Нагрузка приходит тем же медленным слотом,
// что и расход, поэтому годность та же: пропуск пары запросов интеграл не рвёт, а
// после ухода на Drag (медленные PID не опрашиваются) модель сползает на
// скоростную ступень, где данные 010C/010D есть всегда.
constexpr uint32_t LOAD_STALE_MS = 12000;

TripStats stats;
uint32_t lastSampleMs = 0;   // t_ms предыдущего принятого сэмпла, 0 = нет
bool lastConnected = false;
// Последний валидный расход, л/ч. Между запросами 015E (раз в 5 с) значение
// держится в снимке, и интегрировать по нему правильно. Обрыв связи сбрасывает
// кэш — неизвестно, работает ли двигатель.
//
// Снимок дашборда повторяет последнее значение расхода на каждом быстром
// сэмпле, поэтому «свежесть» считается не по снимку: lastFuelAnswerMs хранит
// метку самого ответа (DashData::fuel_ms) и позволяет заметить новый ответ, а
// fuelStampMs — время сэмпла, который его принёс. Иначе кэш обновлялся бы 100
// раз в секунду и устаревшим не стал бы никогда, хотя на экране Drag медленные
// PID не опрашиваются вовсе.
float lastFuelLph = 0.0f;
bool fuelValid = false;
uint32_t lastFuelAnswerMs = 0;  // fuel_ms последнего учтённого ответа (0 = не было)
uint32_t fuelStampMs = 0;       // t_ms сэмпла, принёсшего этот ответ

// Кэш нагрузки 0104 и температуры для модели расхода. Живут по тому же правилу,
// что и расход: значение повторяется в каждом быстром снимке, поэтому свежесть
// считается по метке настоящего ответа (DashData::load_ms), а не по hasLoad.
float lastLoadPct = 0.0f;
bool loadValid = false;
uint32_t lastLoadAnswerMs = 0;
uint32_t loadStampMs = 0;
// Температура ОЖ для поправки на прогрев: приходит раз в 2–3 с, и между
// ответами держать последнюю правильнее, чем считать мотор холодным.
int lastCoolant = COOLANT_NO_DATA;
// Какая ступень модели реально начисляла в этой поездке — для строки `fuel`.
FuelModelTier lastTier = FuelModelTier::Off;
float lastModelLph = 0.0f;
bool persisted = true;       // счётчики не менялись с последней записи в NVS
uint32_t lastSaveMs = 0;

// Дробные остатки интегрирования. Целые метры и микролитры на одном сэмпле
// слишком крупны: при 20 км/ч и интервале 10 мс набегает 0.06 м, и округление
// вниз теряло бы весь пробег. Остаток переносится на следующий интервал,
// поэтому сумма не «худеет».
uint32_t distRemainder = 0;  // в тысячных долях метра
// Расход: сам накопитель (микролитры; в NVS уходит в миллилитрах) и дробная
// часть за последний интервал. Без остатка округление каждого интервала
// отдельно давало бы систематический сдвиг: при 3.2 л/ч и dt = 5 мс точное
// значение 4.4 мкл, а округление до целого — 4, то есть −10 % на каждом
// сэмпле, а не случайный шум.
uint64_t fuelUl = 0;
float fuelFrac = 0.0f;

int clampInt(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

void load() {
  Preferences p;
  p.begin(NS, true);
  stats.distance_m = p.getUInt(KEY_DIST, 0);
  stats.engine_ms = p.getUInt(KEY_ENGINE, 0);
  stats.max_speed = (uint16_t)p.getUInt(KEY_MAX_SPD, 0);
  stats.max_rpm = (uint16_t)p.getUInt(KEY_MAX_RPM, 0);
  const uint32_t cool = p.getUInt(KEY_MAX_COOL, 0xFFFFu);
  stats.max_coolant = cool == 0xFFFFu ? (int16_t)COOLANT_NO_DATA : (int16_t)(int32_t)cool;
  stats.min_volt_dv = (uint16_t)p.getUInt(KEY_MIN_VOLT, 0);
  stats.hasFuel = p.getUInt(KEY_HAS_FUEL, 0) != 0;
  stats.fuel_dist_m = p.getUInt(KEY_FUEL_DIST, 0);
  fuelUl = (uint64_t)p.getUInt(KEY_FUEL, 0) * 1000u;  // миллилитры → микролитры
  p.end();
}

// Пересчёт производных значений. Средняя скорость — пробег, делённый на время
// работы двигателя (в метрах и миллисекундах это сразу км/ч: 1 м/мс = 3600).
// Средний расход в десятых литра на 100 км: 0.1 л/100 км — это 100 мл на
// 100 км, то есть 1 мкл на метр. Значит x10 = мкл / метры напрямую, но метры
// берутся только из интервалов с известным расходом (fuel_dist_m), иначе
// знаменатель рос бы и там, где числитель не начислялся.
void recalcDerived() {
  if (stats.engine_ms == 0) {
    stats.avg_speed = 0;
  } else {
    const uint64_t v = (uint64_t)stats.distance_m * 3600u / stats.engine_ms;
    stats.avg_speed = (uint8_t)(v > 255 ? 255 : v);
  }
  // Пока по известному расходу не набралось 100 м, средний расход не
  // показываем: на первых метрах он скачет от одного сэмпла и не значит ничего.
  if (stats.fuel_dist_m < 100u || !stats.hasFuel || fuelUl == 0) {
    stats.avg_l100_x10 = 0;
  } else {
    const uint64_t x = fuelUl / stats.fuel_dist_m;
    stats.avg_l100_x10 = (uint16_t)(x > 999 ? 999 : x);
  }
}

// Обнуление всех счётчиков. Общая часть ручного сброса (удержание на экране,
// команда `trip reset`) и автоматического при переполнении поля пробега:
// отличается только строка в журнале.
void resetCounters(const char* event) {
  stats = TripStats();
  distRemainder = 0;
  fuelUl = 0;
  fuelFrac = 0.0f;
  lastSampleMs = 0;   // следующий сэмпл начнёт интервал заново
  lastConnected = false;
  lastFuelLph = 0.0f;
  fuelValid = false;
  lastFuelAnswerMs = 0;
  fuelStampMs = 0;
  lastLoadPct = 0.0f;
  loadValid = false;
  lastLoadAnswerMs = 0;
  loadStampMs = 0;
  lastCoolant = COOLANT_NO_DATA;
  lastTier = FuelModelTier::Off;
  lastModelLph = 0.0f;
  // Нули тоже нужно записать, иначе после перезагрузки вернётся старый пробег.
  persisted = false;
  trip_save();
  storage_log("%s", event);
}

}  // namespace

void trip_init() {
  stats = TripStats();
  distRemainder = 0;
  fuelUl = 0;
  fuelFrac = 0.0f;
  load();
  recalcDerived();
  persisted = true;
  lastSampleMs = 0;
  lastConnected = false;
  lastFuelLph = 0.0f;
  fuelValid = false;   // до первого ответа 015E или нагрузки начислять не по чему
  lastFuelAnswerMs = 0;
  fuelStampMs = 0;
  lastLoadPct = 0.0f;
  loadValid = false;
  lastLoadAnswerMs = 0;
  loadStampMs = 0;
  lastCoolant = COOLANT_NO_DATA;
  lastTier = FuelModelTier::Off;
  lastModelLph = 0.0f;
  lastSaveMs = millis();
}

void trip_feed(uint32_t t_ms, int speed_kmh, int rpm, int coolant_c, float volt,
               bool connected, float fuel_lph, bool hasFuel, uint32_t fuel_ms,
               float load_pct, bool hasLoad, uint32_t load_ms) {
  // Обрыв связи: значения прошлого соединения не начисляем и не продолжаем
  // интервал через разрыв — следующий сэмпл начнёт отсчёт заново.
  if (!connected) {
    lastSampleMs = 0;
    lastConnected = false;
    fuelValid = false;
    loadValid = false;
    // Ступень тоже гасим: без линка «расход сейчас» неизвестен, а `fuel`
    // показывал бы последнее живое значение (tier=load lph=0.61) как текущее.
    lastTier = FuelModelTier::Off;
    lastModelLph = 0.0f;
    return;
  }

  const int speed = clampInt(speed_kmh, 0, 255);
  const int revs = clampInt(rpm, 0, 65535);
  bool changed = false;

  if (lastConnected && lastSampleMs != 0 && t_ms > lastSampleMs) {
    const uint32_t dt = t_ms - lastSampleMs;
    // Долгий разрыв (BLE подвис, экран уходил в меню) — данных за этот
    // интервал нет и начислять нечего: лучше потерять полминуты пробега, чем
    // «нарисовать» километры по последней скорости. Максимумы с этого сэмпла
    // всё равно снимаем — они не интеграл.
    if (dt <= MAX_SAMPLE_GAP_MS) {
      // Пробег: скорость на интервале считаем постоянной и равной новому
      // сэмплу. Период опроса на порядок меньше времени разгона, ошибка в
      // пределах точности OBD. Метры: км/ч × мс / 3600.
      const uint32_t tick = (uint32_t)speed * dt + distRemainder;
      const uint32_t meters = tick / 3600u;
      distRemainder = tick % 3600u;
      if (meters) {
        stats.distance_m += meters;
        changed = true;
        if (stats.distance_m >= DIST_LIMIT_M) {
          // Поле кончилось — начинаем поездку заново. resetCounters() обнуляет
          // и lastSampleMs, а return пропускает обновление lastSampleMs ниже,
          // поэтому следующий сэмпл начнёт интервал с нуля и старые метры не
          // начислятся поверх нового счётчика.
          resetCounters("TRIP AUTO RESET");
          return;
        }
      }
      if (revs > 0) {
        stats.engine_ms += dt;
        changed = true;
      }

      // Топливо: л/ч × мс / 3.6 = микролитры. Считаем по тому же интервалу,
      // что и пробег, поэтому л/100 км — отношение двух интегралов, и
      // плавающий период опроса из результата сокращается.
      //
      // Источник выбирается здесь, на каждом интервале, по свежести:
      //   1. измеренный расход (015E/0110) — пока кэш не старше FUEL_STALE_MS;
      //   2. модель по нагрузке 0104 — пока свеж её ответ;
      //   3. модель по скорости — всегда доступна (010C/010D идут постоянно).
      // Измерение всегда приоритетнее оценки, поэтому прибор на машине, которая
      // отдаёт 015E, ничего не заметит от появления модели.
      //
      // Нулевые обороты — двигатель заглушен. Адаптер при этом может быть под
      // питанием и отдавать последний расход с прошлого запроса, поэтому без
      // этого условия стоянка с включённым зажиганием «съедала» бы топливо.
      // Устаревший кэш (на Drag медленные PID не опрашиваются) тоже не
      // начисляем: иначе часы на экране замера добавляли бы литры по расходу
      // холостых, снятому перед ним. Разница берётся знаковой: t_ms — середина
      // интервала запрос→ответ и может оказаться чуть раньше метки ответа,
      // тогда расхождение в пару миллисекунд не должно выглядеть как «час».
      const int32_t fuelAge = (int32_t)(t_ms - fuelStampMs);
      const bool fuelFresh =
          fuelValid && fuelStampMs != 0 && fuelAge <= (int32_t)FUEL_STALE_MS;
      // Нагрузка нужна модели и приходит по тому же медленному слоту, поэтому
      // срок годности тот же: пропуск пары запросов интеграл не рвёт, а после
      // ухода на Drag модель сползает на скоростную ступень.
      const int32_t loadAge = (int32_t)(t_ms - loadStampMs);
      const bool loadFresh =
          loadValid && loadStampMs != 0 && loadAge <= (int32_t)LOAD_STALE_MS;

      if (revs > 0) {
        float lph;
        FuelModelTier tier;
        if (fuelFresh) {
          // Измерение: 015E или MAF. Оно всегда точнее оценки, поэтому модель
          // даже не считается.
          lph = lastFuelLph;
          tier = FuelModelTier::Measured;
        } else {
          lph = fuel_model_lph(revs, speed, loadFresh, lastLoadPct, lastCoolant);
          tier = fuel_model_tier(revs, loadFresh);
        }
        lastTier = tier;
        lastModelLph = lph;

        // Дробную часть не выбрасываем: она переносится на следующий интервал
        // в fuelFrac, поэтому сумма не «худеет» на округлении.
        const float add = lph * (float)dt / 3.6f + fuelFrac;
        const uint64_t whole = (uint64_t)add;
        fuelFrac = add - (float)whole;
        fuelUl += whole;
        // Метры в знаменатель среднего расхода идут только отсюда, поэтому
        // fuel_dist_m не может обогнать числитель.
        stats.fuel_dist_m += meters;
        // «Грязно» — значит при следующем trip_tick() счётчики уйдут в NVS
        // (не чаще раза в 30 с). Ставить флаг на каждом сэмпле не страшно, а
        // пропустить изменение знаменателя нельзя: средний расход тогда
        // отставал бы от реального.
        if (whole || meters) changed = true;
      } else {
        // Двигатель заглушен: начислять нечего. Ступень сбрасывается, иначе
        // `fuel` и после остановки показывал бы последнюю живую — а это
        // выглядит как «расход сейчас», хотя мотор стоит.
        lastTier = FuelModelTier::Off;
        lastModelLph = 0.0f;
      }
    }
  }

  lastSampleMs = t_ms;
  lastConnected = true;

  // Свежий расход: запоминаем его как текущий. Ноль — тоже валидное значение
  // (принудительный холостой ход на торможении двигателем реально даёт 0 л/ч),
  // поэтому кэш обновляется и им: иначе на спуске с горы интеграл считался бы
  // по последнему положительному значению и завышал расход. Флаг hasFuel
  // навсегда включает расход в поездку (переживает перезагрузку), а fuelValid —
  // «значение известно сейчас» и сбрасывается обрывом связи.
  if (hasFuel && isfinite(fuel_lph) && fuel_lph >= 0.0f && fuel_lph < 100.0f) {
    lastFuelLph = fuel_lph;
    fuelValid = true;
    if (fuel_ms != 0 && fuel_ms != lastFuelAnswerMs) {
      lastFuelAnswerMs = fuel_ms;
      fuelStampMs = t_ms;
    }
    if (!stats.hasFuel) {
      stats.hasFuel = true;
      changed = true;
    }
  }

  // Кэш нагрузки для модели расхода. Свежесть — по load_ms, а не по hasLoad:
  // снимок повторяет последнее значение на каждом быстром сэмпле, и по флагу
  // кэш выглядел бы свежим сто раз в секунду (та же ловушка, что у расхода).
  if (hasLoad && isfinite(load_pct) && load_pct >= 0.0f && load_pct <= 100.0f) {
    lastLoadPct = load_pct;
    loadValid = true;
    if (load_ms != 0 && load_ms != lastLoadAnswerMs) {
      lastLoadAnswerMs = load_ms;
      loadStampMs = t_ms;
    }
  }

  // Температура для поправки на прогрев. Последняя известная держится между
  // ответами 0105: считать мотор холодным каждый раз, когда медленный слот
  // отдал напряжение вместо температуры, было бы неправильно.
  if (coolant_c > COOLANT_NO_DATA) lastCoolant = coolant_c;

  // Расход в этой поездке известен, если он либо измерен, либо посчитан
  // моделью: на экране вместо прочерка должно появиться число. Без работающего
  // мотора ступень Off, и флаг не взводится — так «0.0» не выдаётся за
  // показание на стоянке.
  if (!stats.hasFuel && lastTier != FuelModelTier::Off) {
    stats.hasFuel = true;
    changed = true;
  }

  if (speed > stats.max_speed) {
    stats.max_speed = (uint16_t)speed;
    changed = true;
  }
  if (revs > stats.max_rpm) {
    stats.max_rpm = (uint16_t)revs;
    changed = true;
  }
  // COOLANT_NO_DATA — это «адаптер не ответил», а не температура.
  if (coolant_c > COOLANT_NO_DATA && coolant_c > stats.max_coolant) {
    stats.max_coolant = (int16_t)coolant_c;
    changed = true;
  }
  if (isfinite(volt) && volt > 0.0f) {
    const int dv = clampInt((int)lroundf(volt * 10.0f), 0, 999);
    if (stats.min_volt_dv == 0 || dv < stats.min_volt_dv) {
      stats.min_volt_dv = (uint16_t)dv;
      changed = true;
    }
  }

  if (!changed) return;
  recalcDerived();
  persisted = false;
}

void trip_tick(uint32_t now_ms) {
  if (persisted) return;
  if (now_ms - lastSaveMs < SAVE_PERIOD_MS) return;
  trip_save();
}

void trip_save() {
  if (persisted) return;
  Preferences p;
  p.begin(NS, false);
  p.putUInt(KEY_DIST, stats.distance_m);
  p.putUInt(KEY_ENGINE, stats.engine_ms);
  p.putUInt(KEY_MAX_SPD, stats.max_speed);
  p.putUInt(KEY_MAX_RPM, stats.max_rpm);
  p.putUInt(KEY_MAX_COOL, stats.max_coolant <= COOLANT_NO_DATA
                              ? 0xFFFFu
                              : (uint32_t)(int32_t)stats.max_coolant);
  p.putUInt(KEY_MIN_VOLT, stats.min_volt_dv);
  p.putUInt(KEY_FUEL, (uint32_t)(fuelUl / 1000u));
  p.putUInt(KEY_FUEL_DIST, stats.fuel_dist_m);
  p.putUInt(KEY_HAS_FUEL, stats.hasFuel ? 1u : 0u);
  p.end();
  persisted = true;
  lastSaveMs = millis();
}

void trip_reset() { resetCounters("TRIP RESET"); }

TripStats trip_stats() { return stats; }

float trip_fuel_lph() { return lastModelLph; }

uint32_t trip_fuel_ml() { return (uint32_t)(fuelUl / 1000u); }

uint32_t trip_fuel_dist_m() { return stats.fuel_dist_m; }

const char* trip_fuel_tier_name() {
  switch (lastTier) {
    case FuelModelTier::Measured: return "measured";
    case FuelModelTier::Load: return "load";
    case FuelModelTier::Speed: return "speed";
    default: return "off";
  }
}
