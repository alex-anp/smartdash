/*
 * Wi-Fi точка доступа: веб-форма настроек, выгрузка журнала ELM и CSV заездов.
 *
 * Суффикс SSID берётся из efuse, чтобы несколько приборов рядом не конфликтовали
 * по имени. Форма /settings редактирует ту же структуру gSettings, что и рендер:
 * после сохранения вызывается ui_settings_changed(), и UI перерисовывает статику.
 * Captive portal: DNS отвечает адресом AP на любые имена, а системные проверки
 * интернета (/generate_204, /hotspot-detect.html и т.п.) редиректят на форму —
 * телефон сам открывает страницу после подключения к сети.
 * Журнал отдаётся порциями с microSD, чтобы не держать в памяти мегабайты
 * и не блокировать запись новых событий.
 */
#include "web.h"
#include "blelink.h"
#include "config.h"
#include "elm327.h"
#include "fuel_model.h"
#include "settings.h"
#include "storage.h"
#include "trip.h"
#include "ui.h"

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <esp_heap_caps.h>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <stdlib.h>

static WebServer server(80);
static DNSServer dnsServer;  // AsyncUDP внутри, processNextRequest() не нужен
static bool webRunning = false;
static String csrfToken;  // токен мутирующих запросов, меняется при каждом подъёме AP
static const size_t HTTP_TAIL_BYTES = 32 * 1024;

// Поднятие AP (WiFi.mode + softAP + DNS + listen) и его снятие занимают сотни
// миллисекунд. web_loop() вызывается из loop(), то есть из UI-задачи, а UI-задача
// не должна ждать радио (см. AGENTS.md), поэтому переключением занимается
// отдельная задача на core 0. Она меняет только радио: webRunning, csrfToken и
// NVS пишет UI-задача в web_loop() по флагу результата.
static volatile bool webBusy = false;
static volatile bool webDone = false;
static volatile bool webRan = false;
static volatile bool webWanted = false;
static volatile bool webWasRunning = false;
static TaskHandle_t webTask = nullptr;
// Переключение, заказанное во время текущей операции: применится после неё.
// Нужно, когда включение канала с телефоном отменяет ещё идущий подъём AP
// или наоборот.
static volatile bool webNextSet = false;
static volatile bool webNextEnabled = false;

String web_ap_ssid() {
  // Суффикс для конкретного устройства, например SmartDash-A1B2C3D4.
  return String(WIFI_AP_SSID) + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
}

namespace {

// Captive portal: Location обязательно абсолютным — запросы проверок приходят
// на host вроде connectivitycheck.gstatic.com, а не на IP прибора. Открываем
// корневую страницу, оттуда уже есть переходы в настройки и журнал.
void redirect_to_root() {
  String url = "http://" + WiFi.softAPIP().toString() + "/";
  server.sendHeader("Location", url, true);
  server.send(302, "text/plain", "");
}

// Ответ на POST по схеме PRG: код 303 возвращает браузер на GET-страницу,
// поэтому F5 не повторяет изменение.
void prgRedirect(const char* location) {
  server.sendHeader("Location", location);
  server.send(303, "text/plain", "OK");
}

String htmlEscape(const String& s) {
  String out;
  out.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); ++i) {
    switch (s[i]) {
      case '&': out += "&#38;"; break;
      case '<': out += "&#60;"; break;
      case '>': out += "&#62;"; break;
      case '"': out += "&#34;"; break;
      case '\'': out += "&#39;"; break;
      default: out += s[i];
    }
  }
  return out;
}

void ensureCsrfToken() {
  if (csrfToken.length()) return;
  char buf[17];
  snprintf(buf, sizeof(buf), "%08x%08x", (unsigned)esp_random(), (unsigned)esp_random());
  csrfToken = buf;
}

String csrfField() {
  ensureCsrfToken();
  return "<input type='hidden' name='csrf' value='" + htmlEscape(csrfToken) + "'>";
}

bool sameSecret(const String& a, const String& b) {
  if (a.length() != b.length()) return false;
  uint8_t diff = 0;
  for (size_t i = 0; i < a.length(); ++i) diff |= (uint8_t)(a[i] ^ b[i]);
  return diff == 0;
}

// Отказ в доступе: ответ 403 без тела страницы.
void sendForbidden() {
  server.send(403, "text/plain; charset=utf-8", "Forbidden");
}

// HTML-страницы не кэшируем: ссылки и CSS должны совпадать с текущей прошивкой.
void sendHtml(const String& html) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", html);
}

// Все мутации — только POST с токеном из формы, полученной с этой же страницы.
bool csrfValid() {
  return server.method() == HTTP_POST && csrfToken.length() && server.hasArg("csrf") &&
         sameSecret(server.arg("csrf"), csrfToken);
}

bool boolArg(const char* key) { return server.arg(key) == "1"; }

// Проверка CSRF и включение/выключение записи журнала /elm.log.
void handle_log_toggle(const char* redirectUri) {
  if (!csrfValid()) {
    sendForbidden();
    return;
  }
  const String action = server.arg("action");
  if (action != "on" && action != "off") {
    server.send(400, "text/plain; charset=utf-8", "Bad request");
    return;
  }
  settings_set_log_enabled(action == "on");
  prgRedirect(redirectUri);
}

// Потоковая отдача журнала порциями: целиком (?all=1) или последние
// HTTP_TAIL_BYTES. Чтение идёт с карты кусками, в памяти держится один буфер.
struct LogStream {
  size_t (*sizeFn)();                    // полный размер файла
  size_t (*tailStart)(size_t tailBytes); // начало хвоста
  void (*hold)(bool on);                 // запрет ротации
  const char* downName;                  // имя для ?dl=1
};

// Потоковая отдача содержимого порциями фиксированного размера: в памяти
// держится один буфер, а файл открыт один раз на всю выгрузку. Длина ответа
// неизвестна заранее (CONTENT_LENGTH_UNKNOWN).
void streamChunks(StorageReadStream* stream, size_t size, size_t start, const char* mime) {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, mime, "");
  char buf[1024];
  size_t pos = start;
  while (stream && pos < size) {
    size_t want = sizeof(buf);
    if (want > size - pos) want = size - pos;
    const size_t n = storage_stream_read(stream, buf, want);
    if (!n) break;
    server.sendContent(buf, n);
    pos += n;
  }
  storage_stream_close(stream);
  server.sendContent("");
}

void stream_log(const LogStream& log) {
  if (boolArg("dl")) {
    server.sendHeader("Content-Disposition",
                      String("attachment; filename=\"") + log.downName + "\"");
  }
  // Ротация во время выгрузки сдвинула бы границы prev/cur и оборвала чанки.
  // Размер и начало хвоста читаются уже под запретом ротации, иначе между
  // подсчётом и hold() файл успел бы перевернуться.
  log.hold(true);
  const size_t size = log.sizeFn();
  const size_t start = boolArg("all") ? 0 : log.tailStart(HTTP_TAIL_BYTES);
  StorageReadStream* stream = storage_log_stream_open(start, size);
  streamChunks(stream, size, start, "text/plain; charset=utf-8");
  log.hold(false);
}

// toInt() принимает "12abc" как 12 — здесь нужен строгий целочисленный разбор.
bool strictInt(const String& v, int& out) {
  if (!v.length()) return false;
  size_t i = 0;
  if (v[i] == '+' || v[i] == '-') ++i;
  if (i >= v.length()) return false;
  uint64_t n = 0;  // long на ESP32 — 32 бита, поэтому копим в 64-битном
  for (; i < v.length(); ++i) {
    if (v[i] < '0' || v[i] > '9') return false;
    n = n * 10 + (v[i] - '0');
    if (n > 1000000000ULL) return false;
  }
  out = (int)(v[0] == '-' ? -(int64_t)n : (int64_t)n);
  return true;
}

// Индекс заезда из query. Список меняется, поэтому индекс проверяется по
// текущему количеству файлов; вне диапазона — 404.
bool dragIndexArg(int& index) {
  return strictInt(server.arg("n"), index) && index >= 0 &&
         (size_t)index < storage_drag_count();
}

void sendDragNotFound() {
  server.send(404, "text/plain; charset=utf-8", "Drag run not found");
}

// Строгий разбор десятичного числа из поля формы. Клавиатура iOS в локали с
// запятой присылает "1,234" — это то же число, отвергать его нельзя.
bool decimalArg(const char* key, float& out) {
  if (!server.hasArg(key)) return false;
  String v = server.arg(key);
  v.trim();
  v.replace(',', '.');
  if (!v.length()) return false;
  char* end = nullptr;
  const float f = strtof(v.c_str(), &end);
  if (*end != '\0' || !isfinite(f)) return false;
  out = f;
  return true;
}

String numField(const char* key, const char* label, const String& value,
                const String& min, const String& max, const char* step,
                const char* unit, const char* inputmode = "numeric") {
  String h = "<label>";
  h += label;
  h += " <em>(";
  h += unit;
  h += ")</em></label><input type='number' name='";
  h += key;
  h += "' value='";
  h += htmlEscape(value);
  h += "' min='";
  h += min;
  h += "' max='";
  h += max;
  h += "' step='";
  h += step;
  h += "' inputmode='";
  h += inputmode;
  h += "' required>";
  return h;
}

// Раскрывающийся список: подпись, имя поля и набор значений. Выбранный пункт
// помечается `selected`, поэтому значение приходит из настроек.
struct SelectOption {
  int value;
  const char* text;
};

String selectField(const char* name, const char* label,
                   const SelectOption* opts, size_t count, int current) {
  String h = "<label>";
  h += label;
  h += "</label><select name='";
  h += name;
  h += "'>";
  for (size_t i = 0; i < count; i++) {
    h += "<option value='";
    h += String(opts[i].value);
    h += "'";
    if (current == opts[i].value) h += " selected";
    h += ">";
    h += opts[i].text;
    h += "</option>";
  }
  return h + "</select>";
}

// Переключатель ON/OFF — тот же список с двумя пунктами.
String onOffField(const char* name, const char* label, bool on) {
  static const SelectOption opts[] = {{1, "ON"}, {0, "OFF"}};
  return selectField(name, label, opts, 2, on ? 1 : 0);
}

// Плашка результата: ok — подтверждение, err — ошибка.
String noticeBox(const char* cls, const char* text) {
  return "<p class='" + String(cls) + "'>" + text + "</p>";
}

// Строка «Storage: … (microSD)» — одинакова на страницах журнала и заездов.
String storageHint() {
  return "<p class='hint'>Storage: " + htmlEscape(storage_sd_label()) +
         " (microSD)</p>";
}

// Начало POST-формы: CSRF-токен и скрытое поле action. Дополнительные поля
// (индекс заезда, имя файла) вызывающий добавляет к результату сам.
String postForm(const String& action, const char* value = nullptr) {
  String h = "<form method='post' action='" + action + "'>" + csrfField();
  if (value) h += "<input type='hidden' name='action' value='" + String(value) + "'>";
  return h;
}

// Кнопка отправки. confirm != nullptr — браузер спрашивает подтверждение.
String submitButton(const String& label, const char* cls = "btn",
                    const char* confirm = nullptr) {
  String h = "<button type='submit' class='" + String(cls) + "'";
  if (confirm) {
    h += " onclick=\"return confirm('";
    h += confirm;
    h += "')\"";
  }
  return h + ">" + label + "</button>";
}

// Ссылка-кнопка в общем стиле: class задаёт вид (btn / btn alt / btn danger).
String btnLink(const String& label, const String& href, const char* cls = "btn") {
  return "<a class='" + String(cls) + "' href='" + href + "'>" + label + "</a>";
}

// Общий каркас для всех страниц, чтобы корень, настройки и журнал выглядели одинаково.
String pageHead(const String& title) {
  String p = "<!doctype html><html lang='ru'><head><meta charset='utf-8'>"
             "<meta name='viewport' content='width=device-width,initial-scale=1'>"
             "<title>SmartDash - ";
  p += htmlEscape(title);
  p += "</title><style>"
       "body{background:#101014;color:#eee;font:16px/1.4 system-ui,sans-serif;margin:0;padding:16px}"
       "main{max-width:420px;margin:0 auto}h1{font-size:20px;margin:0 0 12px}"
       "fieldset{border:1px solid #333;border-radius:8px;margin:0 0 14px;padding:8px 12px 12px}"
       "legend{color:#6c6;padding:0 6px}label{display:block;margin-top:10px;color:#bbb;font-size:14px}"
       "em{color:#888;font-style:normal}"
       "input,select,button,.btn{box-sizing:border-box}"
       "input,select{width:100%;font-size:16px;padding:10px;margin-top:4px;"
       "border:1px solid #444;border-radius:6px;background:#1c1c22;color:#fff}"
       "button,.btn{display:block;width:100%;padding:12px;font-family:inherit;"
       "font-size:17px;line-height:1.4;border:0;border-radius:8px;background:#2a8;color:#000;"
       "font-weight:bold;text-align:center;text-decoration:none;margin:8px 0}"
       ".btn.alt{background:#28323c;color:#dce}"
       ".btn.danger{background:#a33;color:#fff}"
       ".row{display:flex;gap:8px;align-items:stretch}"
       ".row>*,.row form>*{flex:1;width:auto;margin:8px 0;padding:10px 4px;font-size:15px}"
       ".row form{display:contents}"
       "a{color:#7bd}a,button{touch-action:manipulation;cursor:pointer}"
       ".ok{background:#163;border-radius:6px;padding:8px 10px;margin-bottom:12px}"
       ".hint{color:#888;font-size:13px}"
       ".err{background:#422;border-radius:6px;padding:8px 10px;margin-bottom:12px}"
       "table{width:100%;border-collapse:collapse;font-size:13px;margin-top:8px}"
       "th,td{padding:5px 4px;border-bottom:1px solid #333;text-align:right;"
       "white-space:nowrap}th{color:#8a8}td.ev{text-align:left;color:#bbb}"
       ".res td{background:#163;color:#fff;font-weight:bold}"
       ".tablewrap{overflow-x:auto}</style></head><body><main><h1>SmartDash</h1>";
  if (title.length()) {
    p += "<p class='hint'>";
    p += htmlEscape(title);
    p += "</p>";
  }
  return p;
}

String pageTail() { return "</main></body></html>"; }

// Корень — точка входа после подключения к AP.
String rootPage() {
  String p = pageHead("Main");
  p += "<fieldset><legend>DEVICE</legend>";
  p += "<p>AP: ";
  p += htmlEscape(web_ap_ssid());
  p += "</p><p class='hint'>Wi-Fi is on only while WEB is enabled on the device.</p>";
  p += "</fieldset>";
  p += btnLink("SETTINGS", "/settings");
#if SMARTDASH_FEATURE_SPORT
  p += btnLink("SET FUEL CALIBRATION", "/fuel");
#endif
#if SMARTDASH_FEATURE_DRAG_LOG
  p += btnLink("DRAG LOG", "/drag", "btn alt");
#endif
#if SMARTDASH_FEATURE_LOG
  p += btnLink("ELM LOG", "/log", "btn alt");
#endif
  return p + pageTail();
}

// Калибровка расхода по факту заправки: пользователь вводит пробег с прошлой
// заправки и сколько литров залил, прибор сам считает множитель. Так не нужно
// угадывать коэффициент и его направление — а именно на этом легко ошибиться.
// Новая калибровка применяется к множителю, который уже стоит: если физика
// занижает вдвое, повторная сверка после ввода всё равно сойдётся.
String fuelCalPage(bool saved, bool cleared, int err) {
  String p = pageHead("Fuel calibration");
  const float k = fuel_model_calib() / 1000.0f;
  if (saved) p += noticeBox("ok", "Calibration saved.");
  if (cleared) p += noticeBox("ok", "Calibration reset to 1.000.");
  // Ошибки приходят кодом в query, а не текстом ответа: так пользователь
  // остаётся на странице с формой и видит, что именно не так.
  if (err == 1) {
    p += noticeBox("err", "Enter both distance and litres, greater than zero.");
  } else if (err == 2) {
    p += noticeBox("err", "The trip has no fuel data yet: reset the trip on the "
                          "device, ride some kilometres, then enter the numbers again.");
  } else if (err == 3) {
    p += noticeBox("err", "Resulting calibration is out of range "
                          "(0.300-3.000): check the distance and litres.");
  }

  p += "<fieldset><legend>NOW</legend>";
  p += "<p class='hint'>Calibration: <b>";
  p += String(k, 3);
  p += "</b> x";
  if (String(trip_fuel_tier_name()) == "measured") {
    p += " &middot; the ECU reports fuel flow directly, so the calibration "
         "does not apply";
  }
  p += "</p>";
  p += "<p class='hint'>Trip counters: ";
  const TripStats now = trip_stats();
  p += String(now.distance_m / 1000.0f, 2);
  p += " km, ";
  p += String(trip_fuel_ml() / 1000.0f, 2);
  p += " l used, ";
  p += String(trip_fuel_dist_m() / 1000.0f, 2);
  p += " km with known flow.</p>";
  // Что прибор уже посчитал — чтобы рядом с введёнными литрами было видно
  // исходное число и поправка не выглядела «из воздуха».
  if (now.avg_l100_x10 != 0) {
    p += "<p class='hint'>Display now: <b>";
    p += String(now.avg_l100_x10 / 10.0f, 1);
    p += "</b> l/100 km.</p>";
  }
  p += "</fieldset>";

  p += "<form method='post' action='/fuel'>" + csrfField();
  p += "<fieldset><legend>AT THE PUMP</legend>";
  p += "<p class='hint'>Fill the tank full, reset the trip on the device, ride "
       "as usual, then fill full again. Enter the distance shown on the TRIP "
       "screen and the litres that went in this second time.</p>";
  p += numField("dist_km", "DISTANCE", "", "1", "10000", "0.1", "km", "decimal");
  p += numField("fuel_l", "FUEL FILLED", "", "0.1", "100", "0.01", "l", "decimal");
  p += "<button type='submit'>SAVE</button>";
  p += "<p class='hint'>Litres already accumulated stay as they are: the new "
       "factor affects the following kilometres, so reset the trip after "
       "saving.</p>";
  p += "</fieldset></form>";

  p += postForm("/fuel", "reset") +
       submitButton("RESET TO 1.000", "btn danger", "Reset calibration to 1.000?") +
       "</form>";
  p += btnLink("MAIN", "/", "btn alt");
  return p + pageTail();
}

// POST /fuel: либо калибровка по паре «пробег + литры», либо сброс к 1.000.
void handle_fuel_cal_post() {
  if (!csrfValid()) {
    sendForbidden();
    return;
  }
  if (server.hasArg("action") && server.arg("action") == "reset") {
    fuel_model_set_calib(FUEL_CALIB_DEFAULT);
    storage_log("FUEL calib reset to 1.000 (web)");
    prgRedirect("/fuel?cleared=1");
    return;
  }

  float distKm = 0.0f;
  float litres = 0.0f;
  // Оба поля обязательны: без пробега или литров долю не посчитать, а
  // подставлять «что-нибудь» вместо них — значит молча испортить калибровку.
  if (!decimalArg("dist_km", distKm) || !decimalArg("fuel_l", litres) ||
      distKm <= 0.0f || litres <= 0.0f) {
    prgRedirect("/fuel?err=1");
    return;
  }
  // Фактический расход в л/100 км и отношение к тому, что показал прибор.
  // Именно отношение и есть поправка: физика дала 4.0, а по баку вышло 5.0 —
  // множитель умножается на 1.25.
  const float actualL100 = litres * 100.0f / distKm;
  const TripStats st = trip_stats();
  if (st.fuel_dist_m < FUEL_CAL_MIN_DIST_M || st.avg_l100_x10 == 0) {
    // Сверять не с чем: прибор ещё не накопил литров. Отдельный код, чтобы
    // пользователь понял: дело не в форме, а в отсутствии данных.
    prgRedirect("/fuel?err=2");
    return;
  }
  const float shownL100 = st.avg_l100_x10 / 10.0f;
  const float factor = actualL100 / shownL100;
  // Проверка границ — до приведения к uint16_t. Каст к беззнаковому типу
  // заворачивает по модулю 65536, поэтому опечатка в пробеге («5» вместо «50»)
  // дала бы 18 626 -> 18 626, а 66 000 -> 464, то есть прошла бы проверку
  // диапазона как правдоподобное значение. Считаем в float и отсекаем раньше.
  const float nextK = (float)fuel_model_calib() * factor;
  if (!isfinite(nextK) || nextK < (float)FUEL_CALIB_MIN ||
      nextK > (float)FUEL_CALIB_MAX) {
    prgRedirect("/fuel?err=3");
    return;
  }
  const uint16_t next = (uint16_t)lroundf(nextK);
  const uint16_t prev = fuel_model_calib();
  fuel_model_set_calib(next);
  storage_log("FUEL calib %.3f -> %.3f (web: %.1f l/100 vs %.1f)", prev / 1000.0f,
              fuel_model_calib() / 1000.0f, actualL100, shownL100);
  prgRedirect("/fuel?saved=1");
}

// Журнал — отдельная страница; /elm-log остаётся текстовым эндпоинтом.
// Запись переключается здесь же: не нужно уходить в общие настройки, чтобы
// выключить диагностику на время, когда журнал не нужен.
String logPage(bool cleared) {
  String p = pageHead("ELM log");
  if (cleared) p += noticeBox("ok", "Log cleared.");
  p += "<fieldset><legend>ELM LOG</legend><p class='hint'>Recording: ";
  p += gSettings.logElm ? "<b>ON</b>" : "<b>OFF</b>";
  p += "</p>" + storageHint() + "<p class='hint'>Stored: ";
  p += String(storage_log_size());
  p += " bytes (rotation at 1 MB)</p>";
  p += "<p class='hint'>Text view shows the last 32 KB by default.</p>";
  p += "</fieldset>";
  p += postForm("/log", gSettings.logElm ? "off" : "on") +
       submitButton(gSettings.logElm ? "STOP RECORDING" : "START RECORDING", "btn alt") + "</form>";
  p += "<div class='row'>" + btnLink("VIEW TAIL", "/elm-log") +
       btnLink("VIEW FULL LOG", "/elm-log?all=1") + "</div>";
  p += "<div class='row'>" + btnLink("DOWNLOAD TAIL", "/elm-log?dl=1", "btn alt") +
       btnLink("DOWNLOAD FULL", "/elm-log?all=1&amp;dl=1", "btn alt") + "</div>";
  p += postForm("/elm-log", "clear") +
       submitButton("CLEAR LOG", "btn danger", "Clear ELM log?") + "</form>";
  p += btnLink("MAIN", "/", "btn alt");
  return p + pageTail();
}

// Каждый заезд лежит отдельным CSV. Со списка открывается страница просмотра
// с графиком и таблицей (/drag-view), скачивание и удаление — рядом в одном ряду.
String dragPage(bool cleared, bool deleted) {
  String p = pageHead("Drag log");
  p.reserve(8192);
  if (cleared) p += noticeBox("ok", "Drag logs cleared.");
  if (deleted) p += noticeBox("ok", "Drag run deleted.");
  const size_t n = storage_drag_count();
  p += "<fieldset><legend>DRAG RUNS</legend>";
  p += storageHint();
  p += "<p class='hint'>Stored: ";
  p += String(n);
  p += " runs (last 20 kept)</p>";
  p += "</fieldset>";

  if (!n) {
    p += "<p class='hint'>No drag runs yet.</p>";
  } else {
    for (size_t i = 0; i < n; i++) {
      const String name = storage_drag_name(i);
      const String idx = String(i);
      int peakSpeed = 0;
      uint32_t peakMs = 0;
      size_t sizeBytes = 0;
      const bool hasPeak = storage_drag_peak_named(name, &peakSpeed, &peakMs, &sizeBytes);
      p += "<fieldset><legend>RUN ";
      p += String(i + 1);
      if (hasPeak) {
        char peakBuf[48];
        snprintf(peakBuf, sizeof(peakBuf), " - %d km/h @ %lu.%02lus",
                 peakSpeed, (unsigned long)(peakMs / 1000),
                 (unsigned long)((peakMs % 1000) / 10));
        p += peakBuf;
      }
      p += "</legend><p>";
      p += htmlEscape(name);
      p += "</p><p class='hint'>";
      p += String(sizeBytes);
      p += " bytes</p><div class='row'>";
      p += btnLink("VIEW", "/drag-view?n=" + idx);
      p += btnLink("DOWNLOAD", "/drag-csv?n=" + idx + "&amp;dl=1", "btn alt");
      p += postForm("/drag-delete") +
           "<input type='hidden' name='n' value='" + idx + "'>"
           "<input type='hidden' name='name' value='" + htmlEscape(name) + "'>" +
           submitButton("DELETE", "btn danger", "Delete this run?") + "</form>";
      p += "</div></fieldset>";
    }
  }

  p += "<div class='row'>";
  p += postForm("/drag", "clear") +
       submitButton("CLEAR ALL", "btn danger", "Clear all drag logs?") + "</form>";
  p += btnLink("MAIN", "/", "btn alt") + "</div>";
  return p + pageTail();
}

// Просмотр одного заезда: CSV читается браузером с /drag-csv, по нему строятся
// сводка, график скорости и оборотов и таблица отметок.
String dragViewPage(size_t index) {
  String p = pageHead("Drag run");
  p.reserve(16384);
  p += "<style>canvas{width:100%;height:260px;display:block;background:#15151b;"
       "border:1px solid #333;border-radius:8px;margin:8px 0}"
       ".legend{font-size:13px;color:#bbb;margin:4px 0 10px}"
       ".legend i{display:inline-block;width:10px;height:10px;border-radius:2px;"
       "margin:0 4px 0 10px}.legend i:first-child{margin-left:0}"
       ".charthead{text-align:center;margin:10px 0 4px}"
       ".charttitle{font-weight:bold;font-size:15px;letter-spacing:.5px}"
       ".chartlegend{display:flex;justify-content:center;gap:12px;flex-wrap:wrap;margin:2px 0 6px}"
       ".chartlegend span{white-space:nowrap}"
       ".chartlegend i{margin:0 4px 0 0}"
       ".summary{font-size:18px;font-weight:bold;margin-top:2px}"
       ".abort{color:#ff9d2e;font-weight:bold;margin:10px 0}"
       ".splits th,.splits td{text-align:center;font-variant-numeric:tabular-nums;"
       "font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace}"
       "</style>";
  p += "<fieldset><legend>RUN #" + String(index + 1) +
       "</legend><div id='summary' class='summary'></div></fieldset>";
  p += "<div id='msg' class='hint'></div>";
  p += "<div class='charthead'><div class='charttitle'>SPEED / RPM</div>";
  p += "<div class='legend chartlegend'>"
       "<span><i style='background:#3b9cff'></i>Speed, km/h</span>"
       "<span><i style='background:#3ddc84'></i>RPM x1000</span></div></div>";
  p += "<canvas id='chart'></canvas>";
  p += "<div class='tablewrap'><table id='splits' class='splits'>"
       "<thead><tr><th>KM/H</th><th>TIME</th><th>SPLIT</th></tr></thead>"
       "<tbody></tbody></table></div>";
  p += "<div id='abort' class='abort' hidden></div>";
  p += "<div class='row'>";
  p += btnLink("BACK", "/drag", "btn alt");
  p += "<a class='btn' href='/drag-csv?n=" + String(index) +
       "&amp;dl=1'>Download full CSV</a></div>";
  p += "<script>";
  p += "const DRAG_INDEX = " + String(index) + ";\n";
  p += R"JS(
(function(){
  const msg = document.getElementById('msg');

  function fmtCs(cs){
    return (Math.max(0, cs) / 100).toFixed(2);
  }

  // Пересечение порогов 10..100 км/ч по сэмплам, если в CSV нет строки
  // RESULT/ABORT с готовыми отметками.
  function computeSplits(samples, launchMilliseconds){
    const out = [];
    for (let speed = 10; speed <= 100; speed += 10) {
      let cs = -1;
      for (let i = 0; i < samples.length; i++) {
        if (i === 0) {
          if (samples[i].speed >= speed) {
            cs = Math.max(0, Math.round((samples[i].t - launchMilliseconds) / 10));
            break;
          }
          continue;
        }
        const a = samples[i - 1], b = samples[i];
        if (a.speed < speed && b.speed >= speed && b.t > a.t) {
          const f = (speed - a.speed) / (b.speed - a.speed);
          const t = a.t + (b.t - a.t) * f;
          cs = Math.max(0, Math.round((t - launchMilliseconds) / 10));
          break;
        }
      }
      out.push(cs);
    }
    return out;
  }

  fetch('/drag-csv?n=' + DRAG_INDEX).then(function(r){
    if (!r.ok) throw new Error('HTTP ' + r.status);
    return r.text();
  }).then(function(text){
    const all = [];
    text.split(/\r?\n/).forEach(function(line){
      if (!line.trim() || line.charAt(0) === '#') return;
      const c = line.split(',');
      if (c.length < 6 || c[0] === 't_ms') return;
      all.push(c);
    });
    const isResult = function(c){
      return c[5].indexOf('RESULT') === 0 || c[5].indexOf('ABORT') === 0;
    };
    const resultRow = all.filter(isResult).pop() || null;
    const samples = all.filter(function(c){ return !isResult(c); }).map(function(c){
      return {t: Number(c[0]), rpm: Number(c[3]), speed: Number(c[4]), event: c[5] || ''};
    }).filter(function(s){
      return isFinite(s.t) && isFinite(s.rpm) && isFinite(s.speed);
    });
    if (!samples.length) { msg.textContent = 'No samples in this run.'; return; }

    // Точка старта: последний ARM перед первым RUN; стартовый сэмпл скачка
    // оборотов записан ещё с событием ARM. Без RUN берём первый сэмпл.
    let firstRun = -1;
    for (let i = 0; i < samples.length; i++) {
      if (samples[i].event === 'RUN') { firstRun = i; break; }
    }
    let launchMilliseconds = samples[0].t;
    if (firstRun > 0) {
      for (let i = firstRun - 1; i >= 0; i--) {
        if (samples[i].event === 'ARM') {
          launchMilliseconds = samples[i].t;
          break;
        }
      }
    }

    let maxSpeed = 0;
    let maxSpeedT = samples[0].t;
    samples.forEach(function(s){
      if (s.speed > maxSpeed) {
        maxSpeed = s.speed;
        maxSpeedT = s.t;
      }
    });
    const maxSpeedCs = Math.max(0, Math.round((maxSpeedT - launchMilliseconds) / 10));
    document.getElementById('summary').textContent =
      Math.round(maxSpeed) + ' km/h - ' + fmtCs(maxSpeedCs);

    let splits;
    if (resultRow && resultRow[7] && resultRow[7].length) {
      splits = resultRow[7].split('|').map(function(v){ return parseInt(v, 10); });
    } else {
      splits = computeSplits(samples, launchMilliseconds);
    }

    if (resultRow && resultRow[5].indexOf('ABORT') === 0) {
      const reason = resultRow[5].slice(5).replace(/^:/, '').trim() || 'ABORT';
      const abortEl = document.getElementById('abort');
      abortEl.textContent = 'Run aborted: ' + reason;
      abortEl.hidden = false;
    }

    const body = document.querySelector('#splits tbody');
    const addRow = function(kmh, timeCs, splitCs){
      const tr = document.createElement('tr');
      [String(kmh), fmtCs(timeCs), fmtCs(splitCs)].forEach(function(v){
        const td = document.createElement('td');
        td.textContent = v;
        tr.appendChild(td);
      });
      body.appendChild(tr);
    };
    const reached = [];
    for (let i = 0; i < splits.length && i < 10; i++) {
      const cs = splits[i];
      if (isFinite(cs) && cs >= 0) reached.push({kmh: (i + 1) * 10, cs: cs});
    }
    let lastCs = 0;
    reached.forEach(function(item){
      addRow(item.kmh, item.cs, item.cs - lastCs);
      lastCs = item.cs;
    });
    const lastKmh = reached.length ? reached[reached.length - 1].kmh : 0;
    let maxSpeedDeltaCs = null;
    if (maxSpeed > lastKmh) {
      maxSpeedDeltaCs = maxSpeedCs - lastCs;
      addRow(Math.round(maxSpeed), maxSpeedCs, maxSpeedDeltaCs);
    }

    const points = buildChartSeries(samples);
    draw(points, samples, launchMilliseconds, maxSpeed, maxSpeedCs);
  }).catch(function(e){ msg.textContent = 'Load error: ' + e.message; });

  // Сглаживание линий графика: обороты усредняются по окну ±4 сэмпла, дробная
  // часть скорости оценивается по оборотам внутри полосы одинаковой целой
  // скорости, затем обе величины интерполируются на сетку 50 мс.
  function buildChartSeries(samples){
    const n = samples.length;
    const smoothRpm = new Array(n);
    for (let i = 0; i < n; i++) {
      const a = Math.max(0, i - 4), b = Math.min(n - 1, i + 4);
      let sum = 0;
      for (let k = a; k <= b; k++) sum += samples[k].rpm;
      smoothRpm[i] = sum / (b - a + 1);
    }
    const speedEst = new Array(n);
    const posIdx = [];
    for (let i = 0; i < n; i++) {
      speedEst[i] = samples[i].speed;
      if (samples[i].speed > 0) posIdx.push(i);
    }
    if (posIdx.length >= 2) {
      const posRpm = posIdx.map(function(idx){ return smoothRpm[idx]; });
      const groups = [];
      posIdx.forEach(function(idx, i) {
        const sp = samples[idx].speed;
        if (i === 0 || sp !== samples[posIdx[i - 1]].speed) {
          groups.push({s: sp, sum: 0, n: 0, rpm: 0});
        }
        const g = groups[groups.length - 1];
        g.sum += posRpm[i];
        g.n++;
      });
      groups.forEach(function(g){ g.rpm = g.sum / g.n; });
      const bySpeed = {};
      groups.forEach(function(g){ bySpeed[g.s] = g; });

      let sx = 0, sy = 0, sxx = 0, sxy = 0;
      groups.forEach(function(g){
        sx += g.s; sy += g.rpm; sxx += g.s * g.s; sxy += g.s * g.rpm;
      });
      const gn = groups.length;
      const denom = gn * sxx - sx * sx;
      const globalSlope = Math.abs(denom) > 1e-6 ? (gn * sxy - sx * sy) / denom : 1;
      const est = [];
      posIdx.forEach(function(idx, i) {
        const sp = samples[idx].speed;
        const a = Math.max(0, i - 10), b = Math.min(posIdx.length - 1, i + 10);
        const ds = samples[posIdx[b]].speed - samples[posIdx[a]].speed;
        const slope = Math.abs(ds) >= 3 ? (posRpm[b] - posRpm[a]) / ds : globalSlope;
        const g = bySpeed[sp];
        let d = Math.abs(slope) > 1e-6 ? slope : globalSlope;
        if (Math.abs(d) <= 1e-6) d = 1;
        const frac = 0.5 + (posRpm[i] - g.rpm) / d;
        est.push(sp + Math.max(0, Math.min(0.999, frac)));
      });
      posIdx.forEach(function(idx, i) {
        const a = Math.max(0, i - 2), b = Math.min(posIdx.length - 1, i + 2);
        let sum = 0;
        for (let k = a; k <= b; k++) sum += est[k];
        speedEst[idx] = sum / (b - a + 1);
      });
    }

    const t0 = samples[0].t, tEnd = samples[n - 1].t;
    const out = [];
    let j = 0;
    for (let t = t0; t <= tEnd; t += 50) {
      while (j < n - 1 && samples[j + 1].t < t) j++;
      const j1 = Math.min(n - 1, j + 1);
      const a = samples[j], b = samples[j1];
      const f = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0;
      out.push({
        t: t,
        speed: speedEst[j] + (speedEst[j1] - speedEst[j]) * f,
        rpm: smoothRpm[j] + (smoothRpm[j1] - smoothRpm[j]) * f
      });
    }
    return out;
  }

  function draw(points, samples, launchMilliseconds, maxSpeed, maxSpeedCs){
    const cv = document.getElementById('chart');
    const dpr = window.devicePixelRatio || 1;
    const w = cv.clientWidth || 360, h = 260;
    cv.width = Math.round(w * dpr);
    cv.height = Math.round(h * dpr);
    const ctx = cv.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = '#15151b';
    ctx.fillRect(0, 0, w, h);

    const padL = 42, padR = 42, padT = 16, padB = 28;
    const x0 = padL, x1 = w - padR, y0 = h - padB, y1 = padT;

    let maxRpm = 0;
    samples.forEach(function(s){ maxRpm = Math.max(maxRpm, s.rpm); });
    const speedTop = Math.max(100, maxSpeed);
    const speedStep = Math.max(10, speedTop / 5);
    const rpmTop = Math.max(10000, Math.ceil(maxRpm / 2000) * 2000);
    const rpmStep = 2000;

    const firstRel = (points[0].t - launchMilliseconds) / 1000;
    const lastRel = (points[points.length - 1].t - launchMilliseconds) / 1000;
    const tMin = Math.min(-3, Math.floor(firstRel));
    const tMax = Math.max(1, Math.ceil(lastRel));

    const X = function(tSec){
      return x0 + (tSec - tMin) / Math.max(1e-6, tMax - tMin) * (x1 - x0);
    };
    const Y = function(v){ return y0 - v / speedTop * (y0 - y1); };

    ctx.lineWidth = 1;
    ctx.font = '10px system-ui';

    // Левая ось: скорость, деления от 0 до speedTop с шагом speedTop/5.
    for (let i = 0; i <= 5; i++) {
      const v = i * speedStep;
      const y = Y(v);
      ctx.strokeStyle = '#2a2a32';
      ctx.beginPath(); ctx.moveTo(x0, y); ctx.lineTo(x1, y); ctx.stroke();
      ctx.fillStyle = '#5aa9ff';
      ctx.textAlign = 'right';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(Math.round(v)), x0 - 5, y);
    }

    // Правая ось: обороты x1000, деления с шагом 2000 об/мин.
    for (let v = 0; v <= rpmTop; v += rpmStep) {
      const y = Y(v * speedTop / rpmTop);
      ctx.strokeStyle = '#2a2a32';
      ctx.beginPath(); ctx.moveTo(x1, y); ctx.lineTo(x1 + 3, y); ctx.stroke();
      ctx.fillStyle = '#5fd47f';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(v / 1000), x1 + 6, y);
    }

    // Ось X: время разгона в секундах с шагом 1 с.
    ctx.font = '9px system-ui';
    for (let t = tMin; t <= tMax; t++) {
      const x = X(t);
      ctx.strokeStyle = '#2a2a32';
      ctx.beginPath(); ctx.moveTo(x, y1); ctx.lineTo(x, y0); ctx.stroke();
      ctx.fillStyle = '#888';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'top';
      ctx.fillText(String(t), x, y0 + 5);
    }

    // Старт разгона: сплошная серая линия на 0.
    ctx.save();
    ctx.strokeStyle = '#888';
    ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(X(0), y1); ctx.lineTo(X(0), y0); ctx.stroke();
    ctx.restore();

    // Момент максимальной скорости: пунктирная синяя линия.
    ctx.save();
    ctx.strokeStyle = '#5aa9ff';
    ctx.lineWidth = 1.5;
    ctx.setLineDash([5, 4]);
    const maxSec = maxSpeedCs / 100;
    ctx.beginPath(); ctx.moveTo(X(maxSec), y1); ctx.lineTo(X(maxSec), y0); ctx.stroke();
    ctx.restore();

    const plotSeries = [
      {name: 'Speed', color: '#3b9cff', value: function(p){ return p.speed; }},
      {name: 'RPM', color: '#3ddc84', value: function(p){ return p.rpm * speedTop / rpmTop; }}
    ];
    plotSeries.forEach(function(ser){
      ctx.strokeStyle = ser.color;
      ctx.lineWidth = 2;
      ctx.lineJoin = 'round';
      ctx.beginPath();
      points.forEach(function(p, i){
        const x = X((p.t - launchMilliseconds) / 1000);
        const y = Y(ser.value(p));
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();
    });
  }
})();
)JS";
  p += "</script>";
  return p + pageTail();
}

String settingsPage(bool saved) {
  String p = pageHead("Settings");
  if (saved) p += noticeBox("ok", "Saved.");

  p += "<form method='post' action='/settings'>" + csrfField();
#if SMARTDASH_FEATURE_DASH
  // Тахометр — два селектора с фиксированными списками (SETTINGS_RPM_MAX /
  // SETTINGS_RPM_RED в settings.h). Свободный ввод убран: подбирать максимум
  // шкалы и красную зону «на глаз» нечего, а промах на 500 об/мин давал дугу,
  // где красная зона занимает половину или не видна вовсе. Значения — в об/мин,
  // как на шкале прибора.
  p += "<fieldset><legend>Tachometer</legend>";
  {
    // Буферы живут до конца блока: selectField() читает opts[i].text сразу,
    // поэтому держать их в String и аллоцировать кучу незачем.
    SelectOption opts[SETTINGS_RPM_MAX_COUNT];
    char text[SETTINGS_RPM_MAX_COUNT][8];
    for (int i = 0; i < SETTINGS_RPM_MAX_COUNT; i++) {
      snprintf(text[i], sizeof(text[i]), "%d", SETTINGS_RPM_MAX[i]);
      opts[i] = {SETTINGS_RPM_MAX[i], text[i]};
    }
    p += selectField("rpm_max", "RPM MAX", opts, SETTINGS_RPM_MAX_COUNT, gSettings.rpmMax);
  }
  {
    SelectOption opts[SETTINGS_RPM_RED_COUNT];
    char text[SETTINGS_RPM_RED_COUNT][8];
    for (int i = 0; i < SETTINGS_RPM_RED_COUNT; i++) {
      snprintf(text[i], sizeof(text[i]), "%d", SETTINGS_RPM_RED[i]);
      opts[i] = {SETTINGS_RPM_RED[i], text[i]};
    }
    p += selectField("rpm_red", "RED ZONE", opts, SETTINGS_RPM_RED_COUNT, gSettings.rpmRed);
  }
  // Порядок порогов считает сервер: списки независимы, и выбранная красная зона
  // может оказаться на самом максимуме шкалы — тогда её ширина нулевая и на дуге
  // её не видно. Такое значение сервер зажимает до ближайшего допустимого.
  p += "<p class='hint'>Orange zone starts 2000 rpm before red; red is pulled "
       "back below the scale maximum on save.</p>";
  p += "</fieldset>";

  p += "<fieldset><legend>Temperature</legend>";
  p += numField("cool_lo", "COOL LOW", String(gSettings.coolantLow), "40", "100", "5", "C");
  p += numField("cool_hi", "COOL HIGH", String(gSettings.coolantHigh),
                String(gSettings.coolantLow + 10), "140", "5", "C");
  p += "</fieldset>";

  p += "<fieldset><legend>Voltage</legend>";
  p += numField("volt_lo", "VOLT LOW", String(gSettings.voltLow, 1), "9", "13", "0.5", "V");
  p += numField("volt_mid", "VOLT MID", String(gSettings.voltMid, 1),
                String(gSettings.voltLow + 0.5f, 1), "14", "0.5", "V");
  p += numField("volt_hi", "VOLT HIGH", String(gSettings.voltHigh, 1),
                String(gSettings.voltMid + 0.5f, 1), "18", "0.5", "V");
  p += "</fieldset>";
#endif

  // Панель ST77916 поддерживает только кратные 90°, остальные значения
  // settings_normalize() округляет до ближайшего.
  p += "<fieldset><legend>Display</legend>";
  static const SelectOption rotations[] = {
      {0, "0 deg"}, {90, "90 deg"}, {180, "180 deg"}, {270, "270 deg"}};
  p += selectField("rotation", "ROTATION", rotations, 4, gSettings.rotation);
  {
    SelectOption opts[SETTINGS_BRIGHTNESS_COUNT];
    char text[SETTINGS_BRIGHTNESS_COUNT][8];
    for (int i = 0; i < SETTINGS_BRIGHTNESS_COUNT; i++) {
      snprintf(text[i], sizeof(text[i]), "%d%%", SETTINGS_BRIGHTNESS[i]);
      opts[i] = {SETTINGS_BRIGHTNESS[i], text[i]};
    }
    p += selectField("brightness", "BRIGHTNESS", opts, SETTINGS_BRIGHTNESS_COUNT,
                     gSettings.brightness);
  }
  p += "</fieldset>";

#if SMARTDASH_FEATURE_NAV
  p += "<fieldset><legend>Navigation</legend>";
  {
    SelectOption opts[SETTINGS_NAV_THEME_COUNT];
    for (int i = 0; i < SETTINGS_NAV_THEME_COUNT; i++)
      opts[i] = {SETTINGS_NAV_THEME[i], settings_nav_theme_name(SETTINGS_NAV_THEME[i])};
    p += selectField("nav_theme", "MAP THEME", opts, SETTINGS_NAV_THEME_COUNT,
                     gSettings.navTheme);
  }
  p += "<p class='hint'>Colors of the vector map on Nav: map, buildings, "
       "streets, route line and arrow.</p>";
  p += "</fieldset>";
#endif

#if SMARTDASH_FEATURE_LOG
  p += "<fieldset><legend>Log</legend>";
  p += onOffField("log_elm", "ELM LOG", gSettings.logElm);
  p += "<p class='hint'>Recording stops immediately; written data stays readable. "
       "Drag CSVs are always recorded.</p>";
  p += "</fieldset>";
#endif

#if SMARTDASH_FEATURE_DASH
  p += "<fieldset><legend>Other</legend>";
  p += onOffField("boot_anim", "BOOT ANIM", gSettings.bootAnim);
#if !SMARTDASH_PRODUCT
  p += "<label>MODEL</label><input type='text' name='model' maxlength='";
  p += String(SETTINGS_MODEL_LEN - 1);
  p += "' value='";
  p += htmlEscape(gSettings.model);
  p += "'>";
#endif
  p += "</fieldset>";
#endif

  p += "<button type='submit'>SAVE</button></form>";
  p += btnLink("MAIN", "/", "btn alt");
#if SMARTDASH_FEATURE_DRAG_LOG
  p += btnLink("DRAG LOG", "/drag", "btn alt");
#endif
#if SMARTDASH_FEATURE_LOG
  p += btnLink("ELM LOG", "/log", "btn alt");
#endif
  return p + pageTail();
}

void handle_settings_post() {
  if (!csrfValid()) {
    sendForbidden();
    return;
  }
  Settings next = gSettings;
  bool ok = true;

  auto parseInt = [&ok](const char* key, int& dst) {
    if (!server.hasArg(key)) return;
    String v = server.arg(key);
    v.trim();
    int n = 0;
    if (!strictInt(v, n)) {
      ok = false;
      return;
    }
    dst = n;
  };
  auto parseFloat = [&ok](const char* key, float& dst) {
    if (!server.hasArg(key)) return;
    String v = server.arg(key);
    v.trim();
    char* end = nullptr;
    float f = strtof(v.c_str(), &end);
    // strtof("nan") и "inf" формально разбираются до конца строки, но ломают
    // lroundf() в settings_normalize(). Ограничиваем и диапазон тоже.
    if (*end != '\0' || !isfinite(f) || f < -100.0f || f > 100.0f) {
      ok = false;
      return;
    }
    dst = f;
  };

#if SMARTDASH_FEATURE_DASH
  parseInt("rpm_max", next.rpmMax);
  parseInt("rpm_red", next.rpmRed);
  parseInt("cool_lo", next.coolantLow);
  parseInt("cool_hi", next.coolantHigh);
  parseFloat("volt_lo", next.voltLow);
  parseFloat("volt_mid", next.voltMid);
  parseFloat("volt_hi", next.voltHigh);
#endif
  parseInt("rotation", next.rotation);
  parseInt("brightness", next.brightness);
#if SMARTDASH_FEATURE_NAV
  parseInt("nav_theme", next.navTheme);
#endif
  // Флаг журнала: отсутствие поля (например, страница из кэша браузера)
  // означает «не трогать», а не «включить».
  auto parseFlag = [&ok](const char* key, bool& dst) {
    if (!server.hasArg(key)) return;
    const String v = server.arg(key);
    if (v == "1") dst = true;
    else if (v == "0") dst = false;
    else ok = false;
  };
#if SMARTDASH_FEATURE_LOG
  parseFlag("log_elm", next.logElm);
#endif
#if SMARTDASH_FEATURE_DASH
  if (server.hasArg("boot_anim")) {
    const String v = server.arg("boot_anim");
    if (v != "0" && v != "1") ok = false;
    else next.bootAnim = v == "1";
  }
#endif
#if !SMARTDASH_PRODUCT
  if (server.hasArg("model")) {
    String model = server.arg("model");
    model.trim();
    snprintf(next.model, sizeof(next.model), "%s", model.c_str());
  }
#endif

  // Калибровка модели расхода живёт не в gSettings, а в fuel_model, и правится
  // не здесь, а на отдельной странице /fuel: там вводят пробег и литры с
  // заправки, а множитель считает прибор.
  if (!ok) {
    server.send(400, "text/plain; charset=utf-8", "Bad request");
    return;
  }

  // Нормализация и запись — только здесь, в UI-задаче. elmTask настройки не читает.
  gSettings = next;
  settings_normalize();
  settings_save();
  ui_settings_changed();

  // PRG: обновление страницы не повторяет сохранение.
  prgRedirect("/settings?saved=1");
}

// Непосредственная работа с радио. Вызывается из worker-задачи, поэтому здесь ни
// webRunning, ни csrfToken, ни NVS — только WiFi/DNS/HTTP.
static void applyRadio(bool enable, bool wasRunning) {
  bool actual = enable;
  if (enable && !wasRunning) {
    // Точка доступа и канал с телефоном не работают одновременно: канал должен
    // освободить радио и завершить рекламу до инициализации Wi-Fi.
#if SMARTDASH_FEATURE_NAV
    if (blelink_is_enabled() || blelink_status() != LinkStatus::Off) {
      blelink_set_enabled(false);
      for (int i = 0; i < 200 && blelink_status() != LinkStatus::Off; ++i)
        vTaskDelay(pdMS_TO_TICKS(5));
    }
#endif
#if SMARTDASH_FEATURE_ELM
    // Драйвер адаптера тоже отпускает радио: пока AP поднята, на экране ELM OFF.
    elm_set_paused(true);
    for (int i = 0; i < 200 && !elm_is_paused(); ++i)
      vTaskDelay(pdMS_TO_TICKS(2));
#endif
    // Свободная внутренняя DRAM важна при первом подъёме радио: Wi-Fi-стек
    // выделяет буферы из внутренней RAM, а не из PSRAM. Пустая причина отказа
    // без этой записи не видна: softAP() возвращает только false.
    const uint32_t heapBefore = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    const char* fail = nullptr;
    if (!WiFi.mode(WIFI_AP)) {
      actual = false;
      fail = "mode";
    } else if (!WiFi.softAP(web_ap_ssid().c_str(), WIFI_AP_PASS)) {
      actual = false;
      fail = "softAP";
    } else {
      // "*" — catch-all: любые домены из проверок интернета резолвятся в IP AP.
      // Обработка пакетов идёт в AsyncUDP сама, web_loop() её не опрашивает.
      const IPAddress ip = WiFi.softAPIP();
      if (!dnsServer.start(53, "*", ip)) {
        actual = false;
        fail = "dns";
      } else {
        server.begin();
      }
    }
    if (!actual) {
      storage_log("WEB enable failed at %s heap=%u B", fail ? fail : "?",
                  (unsigned)heapBefore);
      server.stop();
      dnsServer.stop();
      WiFi.softAPdisconnect(true);
    }
  } else if (!enable && wasRunning) {
    server.stop();
    dnsServer.stop();
    WiFi.softAPdisconnect(true);  // true — выключить радио, не только сам AP
  }
  webRan = actual;
  webDone = true;
}

static void webRadioTask(void*) {
  applyRadio(webWanted, webWasRunning);
  webTask = nullptr;
  webBusy = false;
  vTaskDelete(nullptr);
}

}  // namespace

void web_init() {
  // WebServer::handleClient() при отсутствии клиента зовёт delay(1) (~1 мс
  // простоя на каждый такт loop()). У нас в конце loop() уже есть delay(2),
  // планировщик и так получает управление, поэтому лишний yield только
  // удлиняет такт UI. При активном клиенте этот delay не используется —
  // обработка запросов и передача больших CSV/лога остаются без изменений.
  server.enableDelay(false);

  // Маршруты регистрируются один раз; при выключении AP сервер только stop()/begin().
  server.on("/", []() { sendHtml(rootPage()); });

  server.on("/settings", HTTP_GET, []() {
    sendHtml(settingsPage(boolArg("saved")));
  });
  server.on("/settings", HTTP_POST, handle_settings_post);

#if SMARTDASH_FEATURE_SPORT
  // Калибровка расхода: отдельная страница, на которую ведёт кнопка с главной.
  server.on("/fuel", HTTP_GET, []() {
    int err = 0;
    if (server.hasArg("err")) {
      const String v = server.arg("err");
      if (v == "1") err = 1;
      else if (v == "2") err = 2;
      else if (v == "3") err = 3;
    }
    sendHtml(fuelCalPage(boolArg("saved"), boolArg("cleared"), err));
  });
  server.on("/fuel", HTTP_POST, handle_fuel_cal_post);
#endif

#if SMARTDASH_FEATURE_LOG
  // Журнал — отдельная страница в том же стиле; ?cleared=1 — подтверждение очистки.
  server.on("/log", HTTP_GET, []() {
    sendHtml(logPage(boolArg("cleared")));
  });
  // Переключение записи ELM-журнала прямо со страницы журнала (PRG-редирект).
  server.on("/log", HTTP_POST, []() { handle_log_toggle("/log"); });
#endif

#if SMARTDASH_FEATURE_DRAG_LOG
  // Подробные данные заездов: по одному CSV на заезд в /drag.
  server.on("/drag", HTTP_GET, []() {
    sendHtml(dragPage(boolArg("cleared"), boolArg("deleted")));
  });
  server.on("/drag", HTTP_POST, []() {
    if (!csrfValid() || server.arg("action") != "clear") {
      sendForbidden();
      return;
    }
    storage_drag_clear();
    prgRedirect("/drag?cleared=1");
  });

  server.on("/drag-view", HTTP_GET, []() {
    int index = 0;
    if (!dragIndexArg(index)) {
      sendDragNotFound();
      return;
    }
    sendHtml(dragViewPage((size_t)index));
  });

  // Удаление одного заезда: name сверяем с индексом, чтобы не удалить другой
  // файл, если список сдвинулся после открытия страницы.
  server.on("/drag-delete", HTTP_POST, []() {
    if (!csrfValid()) {
      sendForbidden();
      return;
    }
    int index = 0;
    const String name = server.arg("name");
    if (!dragIndexArg(index) || name != storage_drag_name((size_t)index)) {
      sendDragNotFound();
      return;
    }
    storage_drag_remove(name);
    prgRedirect("/drag?deleted=1");
  });

  server.on("/drag-csv", HTTP_GET, []() {
    int index = 0;
    if (!dragIndexArg(index)) {
      sendDragNotFound();
      return;
    }
    // Имя разрешаем один раз: перечисление каталога на каждый запрос стоит
    // десятки миллисекунд.
    const String name = storage_drag_name((size_t)index);
    if (server.arg("dl") == "1") {
      server.sendHeader("Content-Disposition", "attachment; filename=\"" + name + "\"");
    }
    const size_t size = storage_drag_size_named(name);
    StorageReadStream* stream = storage_drag_stream_open(name);
    streamChunks(stream, size, 0, "text/csv; charset=utf-8");
  });
#endif

#if SMARTDASH_FEATURE_LOG
  // Журнал подключений сохраняется во флэше и переживает перезагрузку.
  // GET ?all=1 — весь файл, POST с токеном — очистка и редирект на /log.
  server.on("/elm-log", HTTP_POST, []() {
    if (!csrfValid() || server.arg("action") != "clear") {
      sendForbidden();
      return;
    }
    storage_clear_log();
    prgRedirect("/log?cleared=1");
  });
  server.on("/elm-log", HTTP_GET, []() {
    const LogStream log{storage_log_size, storage_log_tail_start,
                        storage_hold_log_rotation,
                        boolArg("all") ? "elm-full.log" : "elm-tail.log"};
    stream_log(log);
  });
#endif

  // Проверки «есть ли интернет» у Android/Apple/Windows. На каждый такой запрос
  // отвечаем редиректом на корень — ОС показывает вкладку captive portal.
  server.on("/generate_204", redirect_to_root);
  server.on("/gen_204", redirect_to_root);
  server.on("/hotspot-detect.html", redirect_to_root);
  server.on("/library/test/success.html", redirect_to_root);
  server.on("/connecttest.txt", redirect_to_root);
  server.on("/ncsi.txt", redirect_to_root);
  server.on("/fwlink", redirect_to_root);
  server.on("/redirect", redirect_to_root);
  // Всё остальное (favicon, неизвестные probing-пути) тоже ведёт на корень.
  server.onNotFound(redirect_to_root);

  // Применить состояние, сохранённое с прошлого включения. По умолчанию выключено.
  web_set_enabled(gSettings.webEnabled);
}

static void webApplyResult();  // объявление: определена ниже, рядом с web_loop()

void web_set_enabled(bool enabled) {
  // Предыдущая операция ещё не закончилась — запоминаем новый заказ, он
  // применится сразу после завершения текущей (см. web_loop()).
  if (webBusy) {
    webNextSet = true;
    webNextEnabled = enabled;
    webWanted = enabled;
    return;
  }
  if (enabled == webRunning) {
    webWanted = enabled;
    // Радио уже в нужном состоянии: остаётся только рассинхронизация флага.
    if (gSettings.webEnabled != enabled) {
      gSettings.webEnabled = enabled;
      settings_save();
    }
    return;
  }

  // Целевое состояние видно арбитражу радио до того, как начнётся переключение.
  webWanted = enabled;
  // Точка доступа и канал с телефоном делят радио: при включении WEB канал
  // выключается, а драйвер ELM ставится на паузу (на экране ELM OFF).
  if (enabled) {
#if SMARTDASH_FEATURE_ELM
    elm_set_paused(true);
#endif
#if SMARTDASH_FEATURE_NAV
    if (blelink_is_enabled() || blelink_status() != LinkStatus::Off) blelink_set_enabled(false);
#endif
  }
  webWasRunning = webRunning;
  webDone = false;
  webRan = webRunning;
  webBusy = true;
  if (xTaskCreatePinnedToCore(webRadioTask, "webradio", 8192, nullptr, 1, &webTask, 0) == pdPASS)
    return;

  // Задачу поднять не удалось — делаем синхронно, чтобы кнопка не «зависла».
  webTask = nullptr;
  applyRadio(enabled, webWasRunning);
  webBusy = false;
  webApplyResult();
}

// Забрать результат радио-операции. Только из UI-задачи: здесь живут webRunning,
// csrfToken и NVS.
static void webApplyResult() {
  const bool actual = webRan;
  webRunning = actual;
  webWanted = actual;
  // Токен мутирующих запросов живёт ровно одну сессию AP.
  csrfToken = "";
  if (actual) ensureCsrfToken();
  // Пока точка поднята, драйвер ELM на паузе и показывает ELM OFF. Когда AP
  // опускается, радио возвращается ELM, кроме случая, когда его уже запросил
  // канал с телефоном (тогда пауза остаётся за телефоном).
#if SMARTDASH_FEATURE_ELM
#if SMARTDASH_FEATURE_NAV
  if (actual)
    elm_set_paused(true);
  else if (!blelink_is_enabled())
    elm_set_paused(false);
#else
  elm_set_paused(actual);
#endif
#endif
  // В NVS сохраняем реально работающее состояние, а не запрошенное.
  if (gSettings.webEnabled != actual) {
    gSettings.webEnabled = actual;
    settings_save();
  }
  ui_web_state_changed();
}

bool web_is_enabled() { return webRunning; }

bool web_is_busy() { return webBusy; }

bool web_is_requested() { return webWanted; }

// Сколько клиентов на точке. WiFi.softAPgetStationNum() — чтение счётчика
// из Wi-Fi-стека, без блокировки радио, поэтому его можно звать из отчёта PERF.
uint8_t web_station_count() { return webRunning ? WiFi.softAPgetStationNum() : 0; }

void web_loop() {
  if (webDone) {
    webDone = false;
    webApplyResult();
  }
  if (!webBusy && webNextSet) {
    webNextSet = false;
    web_set_enabled(webNextEnabled);
  }
  // Пока worker переключает радио, handleClient() трогать нельзя: server ещё не
  // begin() или уже stop()'нут.
  if (webBusy || !webRunning) return;
  // Браузер может открыть заранее соединение без запроса; WebServer держал бы
  // его до 5 с и не принимал реальный запрос. Закрываем такое соединение сами.
  static uint32_t idleSince = 0;
  NetworkClient& client = server.client();
  if (client.connected() && !client.available()) {
    if (!idleSince) {
      idleSince = millis();
    } else if ((uint32_t)(millis() - idleSince) >= 150) {
      client.stop();
      idleSince = 0;
    }
  } else {
    idleSince = 0;
  }
  server.handleClient();
}
