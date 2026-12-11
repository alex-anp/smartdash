/*
 * Тестовый режим: имитация потока снимков OBD через USB Serial.
 *
 * Задача — проверить рендер дашборда на плате без подключённого адаптера.
 * Снимок уходит в UI точно таким же путём, как и данные из BLE-задачи: sim
 * публикует его в общую почту vehicle_state с источником SampleSource::Sim.
 * Поэтому все виджеты, дуга RPM и индикатор "ELM OK" работают с тестовыми
 * значениями так же, как с реальными.
 *
 * NimBLE и elmTask не трогаются: если адаптер подключён, его снимки в тестовом
 * режиме просто игнорируются и не перебивают картинку на экране — фильтр стоит
 * в vehicle_publish().
 */
#include "sim.h"

#include <Arduino.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"

namespace {

bool active = false;
VehicleSample simData;   // последние заданные значения

// Подменённый ответ Mode 03 для экрана Diag. В симуляции нечем ответить на
// запрос кодов, поэтому центр берёт этот снимок вместо реального.
bool dtcOverride = false;
// Пользователь задал расход явно (`fuel=...` или `fuel=none`). Иначе блок
// «заполнить недостающие поля» увидит hasFuel == false и снова включит
// измерение дефолтом 3.2 л/ч — модель по нагрузке через sim не проверить.
bool fuelExplicit = false;
// То же для нагрузки 0104: без флага `load=none` отменялся бы дефолтом 20 %.
bool loadExplicit = false;
ElmDtcInfo simDtc;

// Сколько кодов влезет в снимок — столько же, сколько принимает parseDtcReply().
constexpr uint8_t SIM_DTC_MAX = 8;

int clampInt(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
float clampFloat(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Разбор одного кода DTC. Принимается обычная запись (P0133) и голая
// hex-форма (0133). Код хранится как два байта: старшие два бита — категория
// P/C/B/U, дальше 14 бит номера. Печатается обратно formatDtcCode().
bool parseDtcCode(const char* s, uint16_t& out) {
  while (*s == ' ' || *s == '\t') ++s;
  uint16_t category = 0;
  switch (toupper((unsigned char)*s)) {
    case 'P': category = 0x0000; ++s; break;
    case 'C': category = 0x4000; ++s; break;
    case 'B': category = 0x8000; ++s; break;
    case 'U': category = 0xC000; ++s; break;
    default: break;  // без буквы — считаем hex-записью
  }

  uint16_t hex = 0;
  int digits = 0;
  while (digits < 4) {
    const char c = *s;
    int v;
    if (c >= '0' && c <= '9') v = c - '0';
    else if (c >= 'a' && c <= 'f') v = c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') v = c - 'A' + 10;
    else break;
    hex = (uint16_t)((hex << 4) | (uint16_t)v);
    ++s;
    ++digits;
  }
  if (digits == 0 || *s != '\0') return false;  // мусор после кода

  // Номер занимает 14 бит: биты 13-12 — старший разряд, как в ISO 14230.
  out = (uint16_t)(category | (hex & 0x3FFF));
  return true;
}

// Разбор списка кодов через запятую. Возвращает число принятых кодов.
uint8_t parseDtcList(const char* list, ElmDtcInfo& out) {
  out = ElmDtcInfo();
  out.state = ElmDtcState::Ok;
  out.updatedAtMs = millis();
  char buf[96];
  strncpy(buf, list, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';
  out.count = 0;
  for (char* t = strtok(buf, ","); t && out.count < SIM_DTC_MAX; t = strtok(NULL, ",")) {
    uint16_t code;
    if (parseDtcCode(t, code) && code != 0x0000 && code != 0xFFFF)
      out.codes[out.count++] = code;
  }
  if (out.count == 0) out.state = ElmDtcState::NoData;
  return out.count;
}

void defaults() {
  simData.speed_kmh = 0;
  simData.rpm = 1500;   // холостые
  simData.coolant_c = 85;
  simData.volt = 13.8f;
  // Расширенные PID экрана Diag.
  simData.engine_load = 20.0f;
  simData.timing_adv = 12.5f;
  simData.intake_c = 28;
  simData.throttle = 0.0f;
  simData.throttle_rel = 0.0f;
  // Расход топлива (015E), л/ч: чтобы на экране TRIP можно было проверить
  // средний расход без адаптера.
  simData.fuel_lph = 3.2f;
  simData.hasFuel = true;
  fuelExplicit = false;
  simData.hasLoad = true;
  loadExplicit = false;
  simData.hasTiming = true;
  simData.hasIntake = true;
  simData.hasThrottle = true;
  simData.hasThrottleRel = true;
}

// Отправить очередной снимок. Таймштампы такой же формы, как у ответа ELM:
// t_ms — середина интервала запрос→ответ.
void publish() {
  uint32_t t = millis();
  simData.t_tx_ms = t;
  simData.t_rx_ms = t + 20;
  simData.t_ms = t + 10;
  // Каждый снимок симуляции несёт свежий расход: в тестовом режиме медленного
  // слота нет, и без этой метки накопитель счёл бы расход устаревшим. То же с
  // нагрузкой 0104 — по ней накопитель считает расход моделью, когда адаптер
  // не отдаёт ни 015E, ни 0110.
  if (simData.hasFuel) simData.fuel_ms = t;
  if (simData.hasLoad) simData.load_ms = t;
  // Сначала объявляем себя главным источником: иначе первый же ответ адаптера
  // успел бы лечь в почту раньше и тест показывал бы живые данные.
  vehicle_set_source(SampleSource::Sim);
  vehicle_publish(simData, SampleSource::Sim);
  Serial.printf("SIM rpm=%d spd=%d coolant=%d volt=%.1f load=%d adv=%.1f air=%d thr=%d rthr=%d fuel=%.1f\n",
                simData.rpm, simData.speed_kmh, simData.coolant_c, simData.volt,
                (int)lroundf(simData.engine_load), simData.timing_adv, simData.intake_c,
                (int)lroundf(simData.throttle), (int)lroundf(simData.throttle_rel),
                (double)simData.fuel_lph);
}

bool lowerEq(const char* a, const char* b) {
  while (*a && *b) {
    if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
    ++a; ++b;
  }
  return *a == 0 && *b == 0;
}

// Первое слово во входной строке не заканчивается на NUL — сравниваем по длине.
bool verbIs(const char* s, size_t len, const char* word) {
  if (strlen(word) != len) return false;
  for (size_t i = 0; i < len; ++i) {
    if (tolower((unsigned char)s[i]) != tolower((unsigned char)word[i])) return false;
  }
  return true;
}

// Разбор одной пары "ключ=значение". Возвращает false для неизвестного поля.
bool setField(const char* tok) {
  const char* eq = strchr(tok, '=');
  if (!eq || eq == tok) return false;

  char key[12] = {0};
  size_t n = (size_t)(eq - tok);
  if (n >= sizeof(key)) n = sizeof(key) - 1;
  for (size_t i = 0; i < n; ++i) key[i] = (char)tolower((unsigned char)tok[i]);
  const char* val = eq + 1;

  if (strcmp(key, "rpm") == 0) {
    simData.rpm = clampInt(atoi(val), 0, RPM_MAX);
  } else if (strcmp(key, "spd") == 0 || strcmp(key, "speed") == 0) {
    simData.speed_kmh = clampInt(atoi(val), 0, 99);
  } else if (strcmp(key, "coolant") == 0 || strcmp(key, "temp") == 0) {
    simData.coolant_c = clampInt(atoi(val), -40, 199);
  } else if (strcmp(key, "volt") == 0) {
    simData.volt = clampFloat((float)atof(val), 0.0f, 20.0f);
  } else if (strcmp(key, "load") == 0) {
    // `load=none` выключает нагрузку 0104 — так проверяется скоростная ступень
    // модели расхода (на Drag медленные PID не опрашиваются, и 0104 стареет).
    if (strcmp(val, "none") == 0 || strcmp(val, "off") == 0) {
      simData.hasLoad = false;
      simData.engine_load = 0.0f;
    } else {
      simData.engine_load = clampFloat((float)atof(val), 0.0f, 100.0f);
      simData.hasLoad = true;
    }
    loadExplicit = true;
  } else if (strcmp(key, "adv") == 0 || strcmp(key, "timing") == 0) {
    simData.timing_adv = clampFloat((float)atof(val), -64.0f, 63.5f);
    simData.hasTiming = true;
  } else if (strcmp(key, "air") == 0 || strcmp(key, "intake") == 0) {
    simData.intake_c = clampInt(atoi(val), -40, 199);
    simData.hasIntake = true;
  } else if (strcmp(key, "thr") == 0 || strcmp(key, "throttle") == 0) {
    simData.throttle = clampFloat((float)atof(val), 0.0f, 100.0f);
    simData.hasThrottle = true;
  } else if (strcmp(key, "rthr") == 0) {
    // Относительное положение дросселя (PID 0145) — отдельное поле, чтобы
    // на экране были видны оба канала одновременно.
    simData.throttle_rel = clampFloat((float)atof(val), 0.0f, 100.0f);
    simData.hasThrottleRel = true;
  } else if (strcmp(key, "fuel") == 0) {
    // Расход топлива (015E, л/ч) для среднего расхода на экране TRIP.
    // `fuel=none` выключает измеренный расход — так проверяется модель по
    // нагрузке и скорости, то есть поведение на ЭБУ без 015E/0110.
    if (strcmp(val, "none") == 0 || strcmp(val, "off") == 0) {
      simData.hasFuel = false;
      simData.fuel_lph = 0.0f;
    } else {
      simData.fuel_lph = clampFloat((float)atof(val), 0.0f, 100.0f);
      simData.hasFuel = true;
    }
    fuelExplicit = true;
  } else {
    return false;
  }
  return true;
}

void help() {
  Serial.println("SIM: sim [rpm=3500 spd=60 coolant=88 volt=14.1 fuel=3.2 load=35 adv=12.5 air=28 thr=21 rthr=15]");
  Serial.println("SIM: sim 3500 60 88 14.1   (rpm spd coolant volt)");
  Serial.println("SIM: sim on|off|reset|status|help");
  Serial.println("SIM: sim dtc [wait|none|nodata|error|P0133,P0171,...]");
}

}  // namespace

bool sim_handle_line(const char* line) {
  // Быстрая проверка без изменения входной строки: нас интересуют только
  // строки, начинающиеся с "sim". Остальное остаётся обработчику 'log'.
  const char* p = line;
  while (*p == ' ' || *p == '\t') ++p;
  const char* start = p;
  while (*p && *p != ' ' && *p != '\t') ++p;
  size_t verbLen = (size_t)(p - start);
  if (!verbIs(start, verbLen, "sim") && !verbIs(start, verbLen, "s")) {
    return false;
  }

  char buf[128];
  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';

  char* tok[12];
  int n = 0;
  for (char* t = strtok(buf, " \t"); t && n < (int)(sizeof(tok) / sizeof(tok[0]));
       t = strtok(NULL, " \t")) {
    tok[n++] = t;
  }

  if (n == 1 || (n == 2 && lowerEq(tok[1], "on"))) {
    active = true;
    // Первое включение без reset: расширенные PID должны быть «живыми», иначе
    // на экране Diag останутся прочерки при поданных основных значениях.
    if (!simData.hasTiming && !simData.hasIntake && !simData.hasThrottle) {
      // Нагрузку не трогаем, если её выключили явно (`load=none`): это вход
      // скоростной ступени модели расхода, и дефолт 20 % её бы отменил.
      if (!loadExplicit) {
        simData.engine_load = 20.0f;
        simData.hasLoad = true;
      }
      simData.timing_adv = 12.5f;
      simData.intake_c = 28;
      simData.throttle = 0.0f;
      simData.throttle_rel = 0.0f;
      simData.hasTiming = true;
      simData.hasIntake = true;
      simData.hasThrottle = true;
      simData.hasThrottleRel = true;
    }
    // Расход для TRIP: без него средний л/100 км останется прочерком, хотя
    // остальные поля живые. 3.2 л/ч — примерно холостые Dunk. Явно заданный
    // `fuel=none` не перебиваем: иначе после `sim off` → `sim on` измерение
    // включалось бы снова и модель расхода нельзя было бы проверить.
    if (!simData.hasFuel && !fuelExplicit) {
      simData.fuel_lph = 3.2f;
      simData.hasFuel = true;
    }
    publish();
    return true;
  }
  if (n == 2 && lowerEq(tok[1], "off")) {
    active = false;
    // Без ELM после выключения симуляции новых снимков нет, и UI продолжал бы
    // показывать последний тестовый кадр. Возвращаем источник адаптеру и
    // подсовываем чистый снимок «нет данных» с источником None: он принимается
    // всегда и стирает последний кадр.
    vehicle_set_source(SampleSource::Elm);
    VehicleSample noData;
    vehicle_publish(noData, SampleSource::None);
    Serial.println("SIM off");
    return true;
  }
  if (n == 2 && lowerEq(tok[1], "reset")) {
    defaults();
    // reset возвращает и центр Diag: подмена DTC снимается, иначе после
    // "sim dtc error" экран оставался бы в этом состоянии непонятно почему.
    dtcOverride = false;
    simDtc = ElmDtcInfo();
    fuelExplicit = false;  // reset возвращает и дефолтный расход 3.2 л/ч
    loadExplicit = false;  // и дефолтную нагрузку 20 %
    active = true;
    publish();
    return true;
  }
  if (n == 2 && lowerEq(tok[1], "status")) {
    Serial.printf("SIM %s rpm=%d spd=%d coolant=%d volt=%.1f load=%d adv=%.1f air=%d thr=%d rthr=%d fuel=%.1f\n",
                  active ? "on" : "off", simData.rpm, simData.speed_kmh,
                  simData.coolant_c, simData.volt, (int)lroundf(simData.engine_load),
                  simData.timing_adv, simData.intake_c, (int)lroundf(simData.throttle),
                  (int)lroundf(simData.throttle_rel), (double)simData.fuel_lph);
    Serial.printf("SIM dtc override=%d state=%d n=%u\n", dtcOverride ? 1 : 0,
                  (int)simDtc.state, (unsigned)simDtc.count);
    return true;
  }
  if (n == 2 && lowerEq(tok[1], "help")) {
    help();
    return true;
  }

  // Состояние Mode 03 для центра экрана Diag.
  if (n >= 2 && lowerEq(tok[1], "dtc")) {
    if (n == 2) {  // без аргумента — показать текущее
      const char* st = simDtc.state == ElmDtcState::Unknown ? "wait"
                       : simDtc.state == ElmDtcState::NoData ? "nodata"
                       : simDtc.state == ElmDtcState::Error  ? "error"
                                                            : "codes";
      if (!dtcOverride) {
        Serial.println("SIM dtc не задан (центр покажет DTC N/A)");
        return true;
      }
      Serial.printf("SIM dtc %s n=%u", st, (unsigned)simDtc.count);
      for (uint8_t i = 0; i < simDtc.count; i++) {
        char code[8];
        const char kind[4] = {'P', 'C', 'B', 'U'};
        snprintf(code, sizeof(code), " %c%X%X%02X", kind[(simDtc.codes[i] >> 14) & 3],
                 (simDtc.codes[i] >> 12) & 3, (simDtc.codes[i] >> 8) & 0xF,
                 simDtc.codes[i] & 0xFF);
        Serial.print(code);
      }
      Serial.println();
      return true;
    }
    const char* arg = tok[2];
    if (lowerEq(arg, "wait") || lowerEq(arg, "unknown")) {
      simDtc = ElmDtcInfo();  // состояние Unknown -> "WAIT..."
    } else if (lowerEq(arg, "none") || lowerEq(arg, "nods")) {
      simDtc = ElmDtcInfo();
      simDtc.state = ElmDtcState::NoData;
      simDtc.updatedAtMs = millis();
    } else if (lowerEq(arg, "nodata")) {
      // Отдельно от "none": оба дают NO CODES, но это разные ответы адаптера
      // (43 без кодов против NO DATA). На экране выглядят одинаково.
      simDtc = ElmDtcInfo();
      simDtc.state = ElmDtcState::NoData;
      simDtc.updatedAtMs = millis();
    } else if (lowerEq(arg, "error")) {
      simDtc = ElmDtcInfo();
      simDtc.state = ElmDtcState::Error;
      simDtc.updatedAtMs = millis();
    } else {
      // Всё остальное — список кодов. Несколько аргументов тоже склеиваем,
      // чтобы работало и "sim dtc P0133 P0171".
      char list[96] = {0};
      for (int i = 2; i < n; i++) {
        if (i > 2) strncat(list, ",", sizeof(list) - strlen(list) - 1);
        strncat(list, tok[i], sizeof(list) - strlen(list) - 1);
      }
      const uint8_t got = parseDtcList(list, simDtc);
      if (got == 0) {
        Serial.println("SIM: no valid DTC in list");
        dtcOverride = false;
        return true;
      }
    }
    dtcOverride = true;
    active = true;  // чтобы значения секторов тоже были живыми
    publish();
    return true;
  }

  // Позиционная форма: sim <rpm> <spd> <coolant> <volt>.
  if (isdigit((unsigned char)tok[1][0]) || tok[1][0] == '-') {
    if (n < 5) {
      Serial.println("SIM: need rpm spd coolant volt");
      return true;
    }
    simData.rpm = clampInt(atoi(tok[1]), 0, RPM_MAX);
    simData.speed_kmh = clampInt(atoi(tok[2]), 0, 99);
    simData.coolant_c = clampInt(atoi(tok[3]), -40, 199);
    simData.volt = clampFloat((float)atof(tok[4]), 0.0f, 20.0f);
    if (!simData.hasLoad && !loadExplicit) { simData.engine_load = 20.0f; simData.hasLoad = true; }
    if (!simData.hasTiming) { simData.timing_adv = 12.5f; simData.hasTiming = true; }
    if (!simData.hasIntake) { simData.intake_c = 28; simData.hasIntake = true; }
    if (!simData.hasThrottle) { simData.throttle = 0.0f; simData.hasThrottle = true; }
    if (!simData.hasThrottleRel) { simData.throttle_rel = 0.0f; simData.hasThrottleRel = true; }
    if (!simData.hasFuel && !fuelExplicit) { simData.fuel_lph = 3.2f; simData.hasFuel = true; }
    active = true;
    publish();
    return true;
  }

  // Именованные поля в любом порядке: sim spd=40 rpm=5000.
  int changed = 0;
  for (int i = 1; i < n; ++i) {
    if (setField(tok[i])) ++changed;
  }
  if (changed == 0) {
    help();
    return true;
  }
  if (!simData.hasLoad && !loadExplicit) { simData.engine_load = 20.0f; simData.hasLoad = true; }
  if (!simData.hasTiming) { simData.timing_adv = 12.5f; simData.hasTiming = true; }
  if (!simData.hasIntake) { simData.intake_c = 28; simData.hasIntake = true; }
  if (!simData.hasThrottle) { simData.throttle = 0.0f; simData.hasThrottle = true; }
  if (!simData.hasThrottleRel) { simData.throttle_rel = 0.0f; simData.hasThrottleRel = true; }
  if (!simData.hasFuel && !fuelExplicit) { simData.fuel_lph = 3.2f; simData.hasFuel = true; }
  active = true;
  publish();
  return true;
}

bool sim_is_active() { return active; }

bool sim_is_dtc_overridden() { return active && dtcOverride; }

bool sim_get_dtc(ElmDtcInfo& out) {
  if (!active || !dtcOverride) return false;
  out = simDtc;
  return true;
}

