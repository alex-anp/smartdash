/*
 * Окно подключения к телефону (Phone Monitor).
 *
 * Режимом ANCS владеет lib/ancs: экран только включает и выключает его по тапу
 * и рисует снимок. Имя телефона приходит в UTF-8 (iPhone присылает кириллицу),
 * а встроенные шрифты LovyanGFX покрывают только латиницу — отсюда latinSafe().
 * Тап по кнопке Connect/Disconnect разбирает phone_tap() в этом же файле.
 * Архитектура и контракт экрана — docs/UI_DEV.md; общие имена экранов берут
 * из include/ui_internal.h.
 */
#include "ui_internal.h"

#include <string.h>

#include "ancs.h"
#include "config.h"
#include "ui_compositor.h"

namespace ui {
namespace internal {
namespace {

// Кнопка Connect/Disconnect в окне Phone Monitor (шире, на той же строке).
constexpr UiRect PHONE_BTN = {90, 94, 180, 28};

// Встроенные шрифты LovyanGFX покрывают только латиницу, а iPhone присылает
// кириллицу. Текст переводится в транслитерацию: кириллица -> латиница,
// типографские символы -> ASCII, всё прочее (эмодзи и пр.) пропускается.
void latinSafe(char *dst, size_t cap, const char *src)
{
  // Русский алфавит: заглавные 0x0410..0x042F, строчные на 0x20 больше.
  // Базовый блок покрывает и болгарский/сербский; отдельные буквы — ниже.
  static const char *const kLower[32] = {
      "a", "b", "v", "g", "d", "e", "zh", "z", "i", "y", "k", "l",
      "m", "n", "o", "p", "r", "s", "t", "u", "f", "kh", "ts", "ch",
      "sh", "shch", "", "y", "", "e", "yu", "ya"};
  static const char *const kUpper[32] = {
      "A", "B", "V", "G", "D", "E", "Zh", "Z", "I", "Y", "K", "L",
      "M", "N", "O", "P", "R", "S", "T", "U", "F", "Kh", "Ts", "Ch",
      "Sh", "Shch", "", "Y", "", "E", "Yu", "Ya"};
  size_t j = 0;
  if (src)
  {
    for (size_t i = 0; src[i];)
    {
      const unsigned char c = (unsigned char)src[i];
      uint32_t cp = 0;
      size_t len = 1;
      if (c < 0x80)
      {
        cp = c;
      }
      else if ((c & 0xE0) == 0xC0 && (src[i + 1] & 0xC0) == 0x80)
      {
        cp = ((uint32_t)(c & 0x1F) << 6) | (src[i + 1] & 0x3F);
        len = 2;
      }
      else if ((c & 0xF0) == 0xE0 && (src[i + 1] & 0xC0) == 0x80 &&
               (src[i + 2] & 0xC0) == 0x80)
      {
        cp = ((uint32_t)(c & 0x0F) << 12) | ((uint32_t)(src[i + 1] & 0x3F) << 6) |
             (src[i + 2] & 0x3F);
        len = 3;
      }
      else if ((c & 0xF8) == 0xF0 && (src[i + 1] & 0xC0) == 0x80 &&
               (src[i + 2] & 0xC0) == 0x80 && (src[i + 3] & 0xC0) == 0x80)
      {
        cp = ((uint32_t)(c & 0x07) << 18) | ((uint32_t)(src[i + 1] & 0x3F) << 12) |
             ((uint32_t)(src[i + 2] & 0x3F) << 6) | (src[i + 3] & 0x3F);
        len = 4;
      }
      else
      {
        i++; // битый байт вне UTF-8 — пропускаем
        continue;
      }
      i += len;

      const char *rep = nullptr;
      char one[2] = {0, 0};
      if (cp < 0x80)
      {
        if (cp >= 0x20 && cp < 0x7F)
        {
          one[0] = (char)cp;
          rep = one;
        }
        else if (cp == '\t' || cp == '\n' || cp == '\r')
        {
          rep = " ";
        }
      }
      else if (cp >= 0x0430 && cp <= 0x044F)
      {
        rep = kLower[cp - 0x0430];
      }
      else if (cp >= 0x0410 && cp <= 0x042F)
      {
        rep = kUpper[cp - 0x0410];
      }
      else
      {
        switch (cp)
        {
        // Буквы вне базового блока: ё и украинско-белорусско-сербские.
        case 0x0401:
          rep = "Yo";
          break;
        case 0x0451:
          rep = "yo";
          break;
        case 0x0404:
          rep = "Ye";
          break;
        case 0x0454:
          rep = "ye";
          break;
        case 0x0406:
          rep = "I";
          break;
        case 0x0456:
          rep = "i";
          break;
        case 0x0407:
          rep = "Yi";
          break;
        case 0x0457:
          rep = "yi";
          break;
        case 0x040E:
          rep = "U";
          break;
        case 0x045E:
          rep = "u";
          break;
        case 0x0490:
          rep = "G";
          break;
        case 0x0491:
          rep = "g";
          break;
        case 0x0402:
          rep = "Dj";
          break;
        case 0x0452:
          rep = "dj";
          break;
        case 0x0408:
          rep = "J";
          break;
        case 0x0458:
          rep = "j";
          break;
        case 0x0409:
          rep = "Lj";
          break;
        case 0x0459:
          rep = "lj";
          break;
        case 0x040A:
          rep = "Nj";
          break;
        case 0x045A:
          rep = "nj";
          break;
        case 0x040B:
          rep = "C";
          break;
        case 0x045B:
          rep = "c";
          break;
        case 0x0455:
          rep = "dz";
          break;
        case 0x040F:
          rep = "Dz";
          break;
        case 0x045F:
          rep = "dz";
          break;
        // Типографика, обычная в сообщениях и названиях.
        case 0x00A0:
          rep = " ";
          break;
        case 0x00AB:
        case 0x00BB:
        case 0x201C:
        case 0x201D:
          rep = "\"";
          break;
        case 0x2018:
        case 0x2019:
          rep = "'";
          break;
        case 0x2013:
        case 0x2014:
          rep = "-";
          break;
        case 0x2026:
          rep = "...";
          break;
        case 0x2116:
          rep = "No";
          break;
        case 0x2192:
          rep = "->";
          break;
        // Латиница с диакритикой: базовые буквы без диакритики.
        case 0x00C0: case 0x00C1: case 0x00C2: case 0x00C3: case 0x00C5:
        case 0x0100: case 0x0102: case 0x0104:
          rep = "A";
          break;
        case 0x00E0: case 0x00E1: case 0x00E2: case 0x00E3: case 0x00E5:
        case 0x0101: case 0x0103: case 0x0105:
          rep = "a";
          break;
        case 0x00C6:
          rep = "AE";
          break;
        case 0x00E6:
          rep = "ae";
          break;
        case 0x00C7: case 0x0106: case 0x0108: case 0x010A: case 0x010C:
          rep = "C";
          break;
        case 0x00E7: case 0x0107: case 0x0109: case 0x010B: case 0x010D:
          rep = "c";
          break;
        case 0x00D0: case 0x010E: case 0x0110:
          rep = "D";
          break;
        case 0x00F0: case 0x010F: case 0x0111:
          rep = "d";
          break;
        case 0x00C8: case 0x00C9: case 0x00CA: case 0x00CB:
        case 0x0112: case 0x0114: case 0x0116: case 0x0118: case 0x011A:
          rep = "E";
          break;
        case 0x00E8: case 0x00E9: case 0x00EA: case 0x00EB:
        case 0x0113: case 0x0115: case 0x0117: case 0x0119: case 0x011B:
          rep = "e";
          break;
        case 0x011C: case 0x011E: case 0x0120: case 0x0122:
          rep = "G";
          break;
        case 0x011D: case 0x011F: case 0x0121: case 0x0123:
          rep = "g";
          break;
        case 0x0124: case 0x0126:
          rep = "H";
          break;
        case 0x0125: case 0x0127:
          rep = "h";
          break;
        case 0x00CC: case 0x00CD: case 0x00CE: case 0x00CF:
        case 0x0128: case 0x012A: case 0x012C: case 0x012E: case 0x0130:
          rep = "I";
          break;
        case 0x00EC: case 0x00ED: case 0x00EE: case 0x00EF:
        case 0x0129: case 0x012B: case 0x012D: case 0x012F: case 0x0131:
          rep = "i";
          break;
        case 0x0134:
          rep = "J";
          break;
        case 0x0135:
          rep = "j";
          break;
        case 0x0136:
          rep = "K";
          break;
        case 0x0137: case 0x0138:
          rep = "k";
          break;
        case 0x0139: case 0x013B: case 0x013D: case 0x013F: case 0x0141:
          rep = "L";
          break;
        case 0x013A: case 0x013C: case 0x013E: case 0x0140: case 0x0142:
          rep = "l";
          break;
        case 0x00D1: case 0x0143: case 0x0145: case 0x0147: case 0x014A:
          rep = "N";
          break;
        case 0x00F1: case 0x0144: case 0x0146: case 0x0148: case 0x0149:
        case 0x014B:
          rep = "n";
          break;
        case 0x00D2: case 0x00D3: case 0x00D4: case 0x00D5: case 0x00D6:
        case 0x00D8: case 0x014C: case 0x014E: case 0x0150: case 0x01A0:
        case 0x01A2:
          rep = "O";
          break;
        case 0x00F2: case 0x00F3: case 0x00F4: case 0x00F5: case 0x00F6:
        case 0x00F8: case 0x014D: case 0x014F: case 0x0151: case 0x01A1:
        case 0x01A3:
          rep = "o";
          break;
        case 0x0152:
          rep = "OE";
          break;
        case 0x0153:
          rep = "oe";
          break;
        case 0x0154: case 0x0156: case 0x0158:
          rep = "R";
          break;
        case 0x0155: case 0x0157: case 0x0159:
          rep = "r";
          break;
        case 0x015A: case 0x015C: case 0x015E: case 0x0160:
          rep = "S";
          break;
        case 0x015B: case 0x015D: case 0x015F: case 0x0161:
          rep = "s";
          break;
        case 0x0162: case 0x0164: case 0x0166:
          rep = "T";
          break;
        case 0x0163: case 0x0165: case 0x0167:
          rep = "t";
          break;
        case 0x00D9: case 0x00DA: case 0x00DB: case 0x00DC:
        case 0x0168: case 0x016A: case 0x016C: case 0x016E: case 0x0170:
        case 0x0172: case 0x01AF:
          rep = "U";
          break;
        case 0x00F9: case 0x00FA: case 0x00FB: case 0x00FC:
        case 0x0169: case 0x016B: case 0x016D: case 0x016F: case 0x0171:
        case 0x0173: case 0x01B0:
          rep = "u";
          break;
        case 0x0174:
          rep = "W";
          break;
        case 0x0175:
          rep = "w";
          break;
        case 0x00DD: case 0x0176: case 0x0178:
          rep = "Y";
          break;
        case 0x00FD: case 0x00FF: case 0x0177:
          rep = "y";
          break;
        case 0x0179: case 0x017B: case 0x017D:
          rep = "Z";
          break;
        case 0x017A: case 0x017C: case 0x017E:
          rep = "z";
          break;
        case 0x00DE:
          rep = "Th";
          break;
        case 0x00FE:
          rep = "th";
          break;
        case 0x00DF:
          rep = "ss";
          break;
        // Вьетнамский блок Latin Extended Additional (U+1EA0..U+1EF9):
        // таблица построена по базовой букве, тон отбрасывается.
        case 0x1EA0: case 0x1EA2: case 0x1EA4: case 0x1EA6: case 0x1EA8:
        case 0x1EAA: case 0x1EAC: case 0x1EAE: case 0x1EB0: case 0x1EB2:
        case 0x1EB4: case 0x1EB6:
          rep = "A";
          break;
        case 0x1EA1: case 0x1EA3: case 0x1EA5: case 0x1EA7: case 0x1EA9:
        case 0x1EAB: case 0x1EAD: case 0x1EAF: case 0x1EB1: case 0x1EB3:
        case 0x1EB5: case 0x1EB7:
          rep = "a";
          break;
        case 0x1EB8: case 0x1EBA: case 0x1EBC: case 0x1EBE: case 0x1EC0:
        case 0x1EC2: case 0x1EC4: case 0x1EC6:
          rep = "E";
          break;
        case 0x1EB9: case 0x1EBB: case 0x1EBD: case 0x1EBF: case 0x1EC1:
        case 0x1EC3: case 0x1EC5: case 0x1EC7:
          rep = "e";
          break;
        case 0x1EC8: case 0x1ECA:
          rep = "I";
          break;
        case 0x1EC9: case 0x1ECB:
          rep = "i";
          break;
        case 0x1ECC: case 0x1ECE: case 0x1ED0: case 0x1ED2: case 0x1ED4:
        case 0x1ED6: case 0x1ED8:
          rep = "O";
          break;
        case 0x1ECD: case 0x1ECF: case 0x1ED1: case 0x1ED3: case 0x1ED5:
        case 0x1ED7: case 0x1ED9:
          rep = "o";
          break;
        case 0x1EDA: case 0x1EDC: case 0x1EDE: case 0x1EE0: case 0x1EE2:
          rep = "O";
          break;
        case 0x1EDB: case 0x1EDD: case 0x1EDF: case 0x1EE1: case 0x1EE3:
          rep = "o";
          break;
        case 0x1EE4: case 0x1EE6: case 0x1EE8: case 0x1EEA: case 0x1EEC:
        case 0x1EEE: case 0x1EF0:
          rep = "U";
          break;
        case 0x1EE5: case 0x1EE7: case 0x1EE9: case 0x1EEB: case 0x1EED:
        case 0x1EEF: case 0x1EF1:
          rep = "u";
          break;
        case 0x1EF2: case 0x1EF4: case 0x1EF6: case 0x1EF8:
          rep = "Y";
          break;
        case 0x1EF3: case 0x1EF5: case 0x1EF7: case 0x1EF9:
          rep = "y";
          break;
        default:
          break; // эмодзи и прочее — пропускаем
        }
      }
      if (!rep)
        continue;
      for (const char *p = rep; *p; p++)
      {
        if (j + 1 >= cap)
          goto done;
        dst[j++] = *p;
      }
    }
  }
done:
  dst[j] = '\0';
}

// Что видно в окне подключения к телефону: режим ANCS, состояние линка и данные
// телефона. Точки мигают только пока идёт попытка — их фаза тоже часть view.
struct PhoneView {
  bool on = false;        // режим ANCS включён
  uint8_t status = 0;     // AncsStatus числом
  bool linked = false;
  bool busy = false;
  int8_t dotPhase = -1;
  uint32_t upSec = 0;     // время линка
  size_t notes = 0;
  AncsPhoneInfo info{};
  char name[48] = {};     // транслитерация имени: iPhone присылает кириллицу
};

bool samePhoneViewExceptDots(const PhoneView& a, const PhoneView& b) {
  return a.on == b.on && a.status == b.status && a.linked == b.linked &&
         a.busy == b.busy && a.upSec == b.upSec && a.notes == b.notes &&
         strcmp(a.name, b.name) == 0 &&
         strcmp(a.info.address, b.info.address) == 0 &&
         a.info.mtu == b.info.mtu && a.info.addrType == b.info.addrType &&
         a.info.typeKnown == b.info.typeKnown;
}

bool samePhoneView(const PhoneView& a, const PhoneView& b) {
  return a.dotPhase == b.dotPhase && samePhoneViewExceptDots(a, b);
}

PhoneView phone_view(uint32_t now) {
  PhoneView v;
  const AncsStatus st = ancs_status();
  v.on = ancs_is_enabled();
  v.status = (uint8_t)st;
  v.linked = ancs_get_connected(v.info);
  v.busy = v.on && !v.linked && ancs_busy(st);
  v.dotPhase = v.busy ? busyDotPhase(now) : -1;
  if (v.linked) {
    v.upSec = (now - v.info.sinceMs) / 1000;
    v.notes = ancs_note_count();
    latinSafe(v.name, sizeof(v.name), v.info.name);
  }
  return v;
}

// Окно подключения к телефону — модальный экран: кнопка Connect/Disconnect и
// состояние линка. Только здесь ANCS просит радио у ELM.
void draw_phone_screen(const PhoneView* prev, const PhoneView& v)
{
  auto &d = g();

  // Изменились только мигающие точки — перерисовываем их полосу, а не весь
  // экран: полный кадр здесь стоит ~50 мс, а фаза меняется каждые 260 мс.
  if (prev && prev->dotPhase >= 0 && v.dotPhase >= 0 &&
      prev->dotPhase != v.dotPhase && samePhoneViewExceptDots(*prev, v)) {
    drawBusyDotsOnly(v.dotPhase);
    flushDirty();
    return;
  }

  const AncsStatus st = (AncsStatus)v.status;
  const bool on = v.on;
  const AncsPhoneInfo& info = v.info;
  const bool linked = v.linked;

  screenHeader(d, "PHONE", 38, 4);

  const uint16_t statusColor = ancs_link_color(linked, st);
  if (v.busy)
  {
    // Единственный признак «процесс жив» на этом экране: текст меняется редко,
    // а точки идут по общему индикатору.
    drawBusyLine(d, ancs_status_text(st), 74, statusColor, v.dotPhase);
  }
  else
  {
    hideBusyLine();
    d.setTextColor(statusColor, TFT_BLACK);
    d.drawString(on ? ancs_status_text(st) : "ANCS DISABLED", SCREEN_CENTER_X, 74, 2);
  }

  char buf[48];
  if (!on)
  {
    // Выключено: одна кнопка Connect — включает режим, включает рекламу и
    // подключается к сохранённому телефону (если он есть в NVS).
    d.drawRoundRect(PHONE_BTN.x, PHONE_BTN.y, PHONE_BTN.w, PHONE_BTN.h, 6, UI_DIM);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString("Connect", SCREEN_CENTER_X, PHONE_BTN.y + PHONE_BTN.h / 2, 2);
    d.setTextColor(UI_LABEL, TFT_BLACK);
    d.drawString("ELM327 will be disconnected", SCREEN_CENTER_X, 146, 1);
    d.drawString("Pair the phone in iOS Bluetooth", SCREEN_CENTER_X, 164, 1);
    d.drawString("settings first", SCREEN_CENTER_X, 180, 1);
  }
  else
  {
    // Включено: одна кнопка Disconnect — возвращает радио адаптеру.
    d.drawRoundRect(PHONE_BTN.x, PHONE_BTN.y, PHONE_BTN.w, PHONE_BTN.h, 6, UI_DIM);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString("Disconnect", SCREEN_CENTER_X, PHONE_BTN.y + PHONE_BTN.h / 2, 2);
  }
  drawRule(d, 128);

  if (linked)
  {
    drawField(d, "NAME", v.name, 148, 166, TFT_WHITE);
    drawField(d, "ADDRESS", info.address, 190, 208, TFT_WHITE);

    char up[16];
    formatUptimeSec(v.upSec, up, sizeof(up));
    d.setTextColor(UI_SUBTLE, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%s  MTU %u  %s",
             addrTypeText(info.typeKnown, info.addrType), (unsigned)info.mtu, up);
    d.drawString(buf, SCREEN_CENTER_X, 232, 1);

    // Кольцо ANCS хранит не всю шторку, а только записи, прошедшие фильтр
    // приемника (в этом приборе — подсказки навигатора), поэтому подпись
    // называет их именно так: «notifications» обещало бы счётчик всей шторки,
    // а чужие уведомления в кольцо не попадают и здесь не считаются.
    d.setTextColor(UI_LABEL, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%u nav note%s in ring", (unsigned)v.notes,
             v.notes == 1 ? "" : "s");
    d.drawString(buf, SCREEN_CENTER_X, 254, 1);
  }
  else if (on)
  {
    // Без подключения: прибор рекламируется, iPhone подключается сам из
    // «Настройки → Bluetooth». Список найденных телефонов не показываем —
    // поиск по рекламе оставлен как диагностика по USB ('nav scan').
    d.setTextColor(UI_LABEL, TFT_BLACK);
    d.drawString("Advertising - pair from phone", SCREEN_CENTER_X, 176, 2);
    d.drawString("iPhone: Settings - Bluetooth -", SCREEN_CENTER_X, 198, 1);
    d.drawString("tap SmartDash and allow notifications", SCREEN_CENTER_X, 214, 1);
  }
  else
  {
    d.setTextColor(UI_DIM, TFT_BLACK);
    d.drawString("Tap Connect to start ANCS", SCREEN_CENTER_X, 180, 1);
  }

  drawRule(d, 288);
  drawSwipeHint(d, on ? "Tap Disconnect to free radio" : "ELM327 keeps the radio now", 308);
  drawSwipeHint(d, "SWIPE DOWN - BACK", 322);

  flush();
}

class PhoneScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::PhoneConnect; }
  bool inCarousel() const override { return false; }
  void invalidate() override {
    drawnValid_ = false;
    built_ = false;
  }
  void tick(const ui::Frame& f) override {
    // Те же дешёвые ворота, что у Elm: phone_view() транслитерирует имя и берёт
    // снимок ANCS, а tick() зовётся сотни раз в секунду. Ключ — статус, линк,
    // режим и версия уведомлений + время линка раз в секунду.
    const AncsStatus st = ancs_status();
    const bool on = ancs_is_enabled();
    const uint32_t ver = ancs_notes_version();
    const int8_t phase = (on && st != AncsStatus::Linked && ancs_busy(st))
                             ? busyDotPhase(f.now)
                             : -1;
    const uint32_t upSec = f.now / 1000;
    if (built_ && st == status_ && on == on_ && ver == ver_ && upSec == upSec_) {
      // Изменилась только фаза точек: имя и снимок ANCS переспрашивать не надо.
      view_.dotPhase = phase;
      dotPhase_ = phase;
      return;
    }
    view_ = phone_view(f.now);
    built_ = true;
    status_ = st;
    on_ = on;
    ver_ = ver;
    dotPhase_ = phase;
    upSec_ = upSec;
  }
  void frame(const ui::Frame&) override {
    if (drawnValid_ && samePhoneView(drawn_, view_)) return;
    draw_phone_screen(drawnValid_ ? &drawn_ : nullptr, view_);
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  PhoneView view_{};
  PhoneView drawn_{};
  bool drawnValid_ = false;
  bool built_ = false;
  AncsStatus status_ = AncsStatus::Off;
  bool on_ = false;
  uint32_t ver_ = 0;
  int8_t dotPhase_ = -1;
  uint32_t upSec_ = 0;
};

}  // namespace

// Тап по кнопке Connect/Disconnect. Режимом владеет lib/ancs, поэтому экран
// только просит его включить или снять; кадр соберётся сам — differ увидит
// новый режим в view.
void phone_tap(int32_t x, int32_t y) {
  if (!PHONE_BTN.contains(x, y)) return;
  const bool on = ancs_is_enabled();
  if (on) {
    // «Disconnect» возвращает радио адаптеру: режим снимает подписки и
    // запускает обычный цикл ELM.
    ancs_set_enabled(false);
  } else {
    // «Connect» включает режим и подключается к сохранённому телефону из NVS;
    // если телефон не спарен — просто ждёт в рекламе.
    ancs_set_enabled(true);
    ancs_connect_saved();
  }
  ui::screen_for(ui::Id::PhoneConnect).invalidate();
}

Screen& phone_screen() {
  static PhoneScreen instance;
  return instance;
}

}  // namespace internal
}  // namespace ui
