/*
 * USB Serial: разбор команд и их печать.
 *
 * Здесь только «человеческая» часть консоли — глаголы `log`, `trip`, `fuel`,
 * `view`, `sd`, подсказка и диспетчеризация в чужие обработчики (`sim`, `link`,
 * `scr`). Политика хранения (когда открывать журнал, что считать пропажей
 * карты, как ротировать) осталась в storage.cpp: консоль её только вызывает.
 *
 * Разрез сделан ради зависимостей. До него storage.cpp включал восемь
 * заголовков проекта (elm327, fuel_model, screenshot, settings, sim, trip,
 * ui) — все ради этого файла, и любая правка UI тянула пересборку хранилища.
 * Теперь хранилищу нужны только config.h и perf.h.
 *
 * Глагол `link ...` разбирает src/blelink_cli.cpp (blelink_cli_handle_line()), а
 * не этот файл и не lib/blelink: `link` — часть консоли прибора, а библиотека
 * должна знать только про BLE, кольца и характеристики. Готовые ветки
 * диспетчеризуются здесь, потому что поток Serial читается одним обработчиком —
 * иначе строки перехватывались бы пополам между двумя читателями Serial.
 */
#include "serial_cli.h"

#include <Arduino.h>

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <SD_MMC.h>
#include <esp_heap_caps.h>

#include "blelink_cli.h"
#include "elm327.h"
#include "fuel_model.h"
#include "nav_bg.h"
#include "nav_map.h"
#include "ota.h"
#include "screenshot.h"
#include "settings.h"
#include "sim.h"
#include "storage.h"
#include "trip.h"
#include "ui.h"

// Ответ на `logs`/`log on|off`: из терминала видно, пишется ли /elm.log.
static void printLogFlags() {
  Serial.printf("LOGS elm=%s (drag always on)\r\n", gSettings.logElm ? "on" : "off");
}

// Печать расхода в строке `trip`: источник (измерение или модель), текущие
// литры в час и накопленное. Без источника калибровку не с чем сверять —
// непонятно, «модель занижает» или «модель вообще не работает».
static void printFuelState() {
  Serial.printf("FUEL calib=%.3f tier=%s lph=%.2f total=%.1f ml dist=%lu m\n",
                fuel_model_calib() / 1000.0, trip_fuel_tier_name(),
                (double)trip_fuel_lph(), (double)(trip_fuel_ml()),
                (unsigned long)trip_fuel_dist_m());
  // Запись «на этом адаптере нет 015E/0110»: без неё не понять, почему прибор
  // сразу идёт на 0104 или, наоборот, каждый раз тратит ~30 с на перебор.
  const int proto = storage_get_fuel_no_pid_proto();
  Serial.printf("FUEL no_pid_elm=%s proto=%d\n",
                storage_get_fuel_no_pid_elm().c_str(), proto);
}

// Счётчики текущей поездки для сценариев симуляции: скрипт не может открыть
// экран глазами, а по этим строкам видно, что реально накопилось.
static void printTripStats() {
  const TripStats st = trip_stats();
  // Пробег печатается тем же правилом, что и на экране: до 100 км — три целых
  // разряда и десятая («000.9» для 996 м), дальше — целые километры («9999»).
  // Иначе 996 м выглядят в консоли как «1.00 km», а на экране как «000.9 km», и
  // сверка сценария идёт с расхождением. Десятая — это (м % 1000) / 100, а не
  // м / 100: второе дало бы десятки километров под видом десятых («009.9»).
  char dist[16];
  if (st.distance_m < 100000u) {
    snprintf(dist, sizeof(dist), "%03u.%u", (unsigned)(st.distance_m / 1000u),
             (unsigned)((st.distance_m % 1000u) / 100u));
  } else {
    snprintf(dist, sizeof(dist), "%u", (unsigned)(st.distance_m / 1000u));
  }
  // Средний расход — тоже как на экране: прочерк, пока он неизвестен.
  char fuel[16];
  if (st.fuel_dist_m < 100u || !st.hasFuel) {
    snprintf(fuel, sizeof(fuel), "--");
  } else {
    snprintf(fuel, sizeof(fuel), "%u.%u", (unsigned)(st.avg_l100_x10 / 10u),
             (unsigned)(st.avg_l100_x10 % 10u));
  }
  // Температура и напряжение — с теми же прочерками, что на экране: иначе
  // «нет данных» печаталось бы как `maxcool=-1000 minvolt=0.0`, и по строке
  // нельзя было бы отличить отсутствие сэмплов от настоящего нуля.
  char cool[8];
  if (st.max_coolant <= COOLANT_NO_DATA) {
    snprintf(cool, sizeof(cool), "--");
  } else {
    snprintf(cool, sizeof(cool), "%d", (int)st.max_coolant);
  }
  char volt[8];
  if (st.min_volt_dv == 0) {
    snprintf(volt, sizeof(volt), "--");
  } else {
    snprintf(volt, sizeof(volt), "%u.%u", (unsigned)(st.min_volt_dv / 10u),
             (unsigned)(st.min_volt_dv % 10u));
  }
  Serial.printf("TRIP dist=%s km (%lu m) time=%u:%02u:%02u avg=%u km/h "
                "maxspd=%u maxrpm=%u maxcool=%s minvolt=%s fuel=%s l/100km\n",
                dist, (unsigned long)st.distance_m,
                (unsigned)(st.engine_ms / 3600000u),
                (unsigned)((st.engine_ms / 60000u) % 60u),
                (unsigned)((st.engine_ms / 1000u) % 60u),
                (unsigned)st.avg_speed, (unsigned)st.max_speed,
                (unsigned)st.max_rpm, cool, volt, fuel);
}

// Неблокирующий разбор команд из USB Serial: verb [arg].
void serial_cli_loop() {
  // 512 байт: строка `sim` и будущие команды с UTF-8 (2 байта на символ)
  // укладываются с запасом, а 128-байтового буфера не хватало — строка
  // отбрасывалась молча, как «Unknown command».
  static char line[512];
  static size_t len = 0;

  // Пока идёт бинарная выгрузка кадра, пришедшие команды только мешают потоку:
  // читаем и выбрасываем их, чтобы не испортить сэмплы и контрольную сумму.
  if (screenshot_busy()) {
    while (Serial.available() > 0) (void)Serial.read();
    return;
  }

  // Пока идёт запись прошивки, команды не выполняются: они могут снова поднять
  // радио, открыть журнал или запустить фоновые задачи, которые OTA остановил.
  if (ota_is_busy()) {
    len = 0;
    while (Serial.available() > 0) (void)Serial.read();
    return;
  }

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (len == 0) continue;
      line[len] = '\0';
      len = 0;

      // Тестовый режим читает тот же поток, поэтому 'sim ...' разбирается
      // здесь, а не отдельным читателем Serial (иначе строки перехватывались
      // бы пополам между двумя обработчиками). Команды канала 'link ...' — там же.
      if (sim_handle_line(line)) continue;
      if (blelink_cli_handle_line(line)) continue;
      if (screenshot_handle_line(line)) continue;

      // `img <path> <w> <h>` — загрузка тестового JPEG фона с SD-карты без
      // телефона; `img clear` — погасить фон. Проверка раскладки на столе.
      // `navmap` — тестовая сцена без телефона: ломаная из 8 точек на север
      // и восток от центра, поза в начале, курс на север.
      if (strcmp(line, "navmap bd") == 0) {
        Serial.println(nav_map_debug_bd(557539000, 376208000)
                           ? "navmap: test buildings loaded"
                           : "navmap: bd failed");
        continue;
      }
      if (strcmp(line, "navmap bg") == 0) {
        Serial.println(nav_map_debug_bg(557539000, 376208000)
                           ? "navmap: test bg loaded"
                           : "navmap: bg failed");
        continue;
      }
      if (strcmp(line, "navmap") == 0) {
        static const int32_t lat[8] = {557539000, 557545000, 557552000, 557558000,
                                       557564000, 557570000, 557576000, 557582000};
        static const int32_t lon[8] = {376208000, 376210000, 376211000, 376210000,
                                       376212000, 376216000, 376220000, 376225000};
        Serial.println(nav_map_debug_scene(lat, lon, 8, lat[0], lon[0], 0.0f)
                           ? "navmap: test scene loaded"
                           : "navmap: failed");
        continue;
      }
      if (strncmp(line, "img ", 4) == 0) {
        if (strcmp(line, "img clear") == 0) {
          nav_bg_clear("console");
          Serial.println("img: cleared");
        } else {
          char path[64] = {0};
          int w = 0, h = 0;
          if (sscanf(line + 4, "%63s %d %d", path, &w, &h) == 3 && storage_sd_ready()) {
            File f = SD_MMC.open(path, "r");
            if (!f) {
              Serial.println("img: file not found");
            } else {
              const size_t len = (size_t)f.size();
              if (len == 0 || len > 48 * 1024) {
                f.close();
                Serial.println("img: empty or file too large");
              } else {
                uint8_t* buf = static_cast<uint8_t*>(
                    heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
                const size_t got = buf ? f.read(buf, len) : 0;
                f.close();
                if (got == 0) {
                  Serial.println("img: read failed");
                } else {
                  Serial.println(nav_bg_debug_submit(buf, got, w, h) ? "img: submitted"
                                                                     : "img: busy or bad size");
                }
                if (buf) heap_caps_free(buf);
              }
            }
          } else {
            Serial.println("usage: img <path> <w> <h> | img clear (needs SD card)");
          }
        }
        continue;
      }

      char verb[16] = {0};
      char arg[8] = {0};
      size_t vi = 0, ai = 0;
      bool inArg = false;
      for (char* p = line; *p; ++p) {
        if (*p == ' ' || *p == '\t') {
          if (vi) inArg = true;
          continue;
        }
        if (!inArg) {
          if (vi + 1 < sizeof(verb)) verb[vi++] = (char)tolower((unsigned char)*p);
        } else if (ai + 1 < sizeof(arg)) {
          arg[ai++] = (char)tolower((unsigned char)*p);
        }
      }

      if (strcmp(verb, "log") == 0 || strcmp(verb, "l") == 0) {
        // `log on|off` переключает запись, `log`/`log all` — выгрузка.
        if (strcmp(arg, "on") == 0 || strcmp(arg, "off") == 0) {
          settings_set_log_enabled(strcmp(arg, "on") == 0);
          printLogFlags();
        } else {
          storage_dump_log_serial(strcmp(arg, "all") == 0);
        }
      } else if (strcmp(verb, "logs") == 0) {
        if (strcmp(arg, "on") == 0 || strcmp(arg, "off") == 0) {
          settings_set_log_enabled(strcmp(arg, "on") == 0);
          printLogFlags();
        } else {
          printLogFlags();
        }
      } else if (strcmp(verb, "clear") == 0 || strcmp(verb, "c") == 0) {
        storage_clear_log();
        Serial.println("ELM log cleared");
      } else if (strcmp(verb, "view") == 0) {
        // Отладочный переход: нужен, чтобы снять новый экран скриншотом без тапов.
        // Глагол именно `view`: `screen` занят под alias выгрузки кадра в
        // screenshot_handle_line().
        if (ui_show_screen(arg)) {
          Serial.printf("view: %s\r\n", arg);
        } else {
          Serial.println("usage: view dash|trip|drag|diag|nav|phone|elm|about");
        }
      } else if (strcmp(verb, "trip") == 0) {
        // Счётчики поездки: `trip` — напечатать, `trip reset` — обнулить.
        // Нужно для сценариев симуляции: сброс жестом удержания скрипту
        // недоступен, а распечатка показывает, что реально накопилось в NVS,
        // без чтения экрана глазами.
        if (strcmp(arg, "reset") == 0) {
          trip_reset();
          Serial.println("trip: reset");
        } else {
          printTripStats();
        }
      } else if (strcmp(verb, "fuel") == 0) {
        // Калибровка и диагностика модели расхода (src/fuel_model.cpp).
        // `fuel k=1.34` — множитель из сверки по баку: залили полный, trip
        // reset, проехали D км, залили L литров, фактический 100·L/D поделили
        // на показанный прибором. `fuel` без аргумента печатает состояние.
        if (arg[0] == 'k' && arg[1] == '=') {
          // arg собран по одному символу, обрезан до 7 знаков и приведён к
          // нижнему регистру. Дробную часть из него не восстановить, поэтому
          // множитель читаем заново из исходной строки после '='.
          const char* eq = strchr(line, '=');
          const float k = eq ? (float)atof(eq + 1) : 1.0f;
          const uint16_t permille = (uint16_t)lroundf(k * 1000.0f);
          fuel_model_set_calib(permille);
          Serial.printf("fuel: calib=%.3f\n", fuel_model_calib() / 1000.0f);
        } else if (strcmp(arg, "reset") == 0) {
          // Сброс кэша «этот адаптер не отдаёт 015E/0110». Нужен после смены
          // адаптера или прошивки ЭБУ, чтобы перебор PID прошёл заново.
          // NVS чистим здесь, а сам автомат опроса возвращаем к началу через
          // elm_reset_fuel_poll(): без этого fuelPoll остался бы FUEL_OFF до
          // переподключения, и команда не давала бы того, что обещает.
          storage_save_fuel_no_pid_elm("");
          storage_save_fuel_no_pid_proto(0xFF);
          elm_reset_fuel_poll();
          Serial.println("fuel: no_pid cache cleared, poll reset");
        } else {
          printFuelState();
        }
      } else if (strcmp(verb, "boot") == 0) {
        // Почему прибор перезагрузился. Печатается без карты: причина живёт в
        // RTC-регистре, а не в журнале, и нужна ровно тогда, когда журнала нет.
        Serial.printf("BOOT reason=%s (%d)\r\n", storage_reset_reason_text(),
                      storage_reset_reason_code());
      } else if (strcmp(verb, "sd") == 0) {
        storage_dump_sd_state();
      } else if (strcmp(verb, "help") == 0 || strcmp(verb, "h") == 0) {
        Serial.println("Commands: log, log all, log on|off, clear, "
                       "sd - card state, boot - reset reason, "
                       "sim (rpm/spd/coolant/volt), sim off, trip [reset], "
                       "fuel [k=1.34|reset], link help, view <screen>, "
                       "scr - screenshot");
      } else {
        Serial.println("Unknown command. Type 'help'.");
      }
    } else if (len + 1 < sizeof(line)) {
      line[len++] = c;
    } else {
      len = 0;  // слишком длинная строка — сбрасываем
    }
  }
}
