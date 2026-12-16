/*
 * Отладочный скриншот экрана через USB Serial.
 *
 * ЖК-панель в display.cpp нечитаемая, поэтому кадр берётся не с матрицы, а из
 * полноэкранного спрайта в PSRAM (ui_framebuffer()). Чтение и передача идут
 * порциями в UI-задаче: elmTask в спрайт не пишет, а большая запись за раз
 * замораживала бы тач. Хост-скрипт tools/screenshot.py ловит кадр по маркерам,
 * проверяет CRC и сохраняет PNG в tmp/scr/.
 */
#include "screenshot.h"

#include <Arduino.h>
#include <ctype.h>
#include <esp_heap_caps.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "settings.h"
#include "storage.h"
#include "ui.h"

namespace {

// Маркеры без ведущего '\n': скрипт ищет их в потоке, где могут быть строки
// загрузки и другие отладочные сообщения.
const char START_MARK[] = "__SMARTDASH_SCREENSHOT_V1__";
const char END_MARK[] = "__SMARTDASH_SCREENSHOT_END__";
constexpr uint32_t TRANSFER_TIMEOUT_MS = 5000;
constexpr size_t WRITE_CHUNK = 4096;

enum class State { Idle, Header, Payload, Footer };

State state = State::Idle;
const uint8_t* frame = nullptr;
uint8_t* snapshot = nullptr;
size_t frameLen = 0;
size_t frameSent = 0;
uint32_t crcState = 0;       // незавершённое состояние CRC-32
uint32_t lastProgressMs = 0;

char header[128];
char footer[64];
size_t headerLen = 0;
size_t headerSent = 0;
size_t footerLen = 0;
size_t footerSent = 0;

// CRC-32 (полином 0xEDB88320) считается по мере передачи, чтобы не делать
// отдельный проход по 252 КБ перед отправкой первого байта.
void crc32_add(const uint8_t* data, size_t len) {
  while (len--) {
    crcState ^= *data++;
    for (int bit = 0; bit < 8; ++bit) {
      crcState = (crcState >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crcState & 1u));
    }
  }
}

bool verbIs(const char* line, const char* verb) {
  while (*line == ' ' || *line == '\t') ++line;
  const size_t n = strlen(verb);
  for (size_t i = 0; i < n; ++i) {
    if (tolower((unsigned char)line[i]) != verb[i]) return false;
  }
  const char next = line[n];
  return next == '\0' || next == ' ' || next == '\t' || next == '\r' || next == '\n';
}

size_t writePart(const uint8_t* data, size_t len, size_t& sent) {
  if (sent >= len) return 0;
  const int room = Serial.availableForWrite();
  if (room <= 0) return 0;
  size_t want = len - sent;
  if (want > (size_t)room) want = (size_t)room;
  if (want > WRITE_CHUNK) want = WRITE_CHUNK;
  const size_t wrote = Serial.write(data + sent, want);
  if (wrote) {
    sent += wrote;
    lastProgressMs = millis();
  }
  return wrote;
}

void finish() {
  state = State::Idle;
  frame = nullptr;
  if (snapshot) {
    heap_caps_free(snapshot);
    snapshot = nullptr;
  }
  frameLen = 0;
  frameSent = 0;
  crcState = 0;
  headerSent = 0;
  footerSent = 0;
}

}  // namespace

bool screenshot_handle_line(const char* line) {
  if (!verbIs(line, "scr") && !verbIs(line, "screen") && !verbIs(line, "screenshot")) {
    return false;
  }
  if (state != State::Idle) {
    Serial.println("Screenshot: transfer already in progress");
    return true;
  }

  int w = 0, h = 0;
  const uint8_t* front = ui_framebuffer(&w, &h);
  if (!front || w <= 0 || h <= 0) {
    Serial.println("Screenshot: no framebuffer (PSRAM sprite unavailable)");
    return true;
  }

  frameLen = (size_t)w * (size_t)h * 2u;  // RGB565, по строкам, младший байт первым
  // Передача порциями идёт отдельными тактами loop(), а UI-задача продолжает
  // перерисовывать передний спрайт. Снимок в PSRAM замораживает кадр целиком:
  // иначе скриншот ловил бы полустёртые кадры разных экранов.
  snapshot = static_cast<uint8_t*>(
      heap_caps_malloc(frameLen, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!snapshot) {
    Serial.println("Screenshot: no memory for frame snapshot");
    frameLen = 0;
    return true;
  }
  memcpy(snapshot, front, frameLen);
  frame = snapshot;
  frameSent = 0;
  crcState = 0xFFFFFFFFu;
  int rot = gSettings.rotation % 360;
  if (rot < 0) rot += 360;

  snprintf(header, sizeof(header),
           "\n%s W=%d H=%d BPP=16 ROT=%d LEN=%u\n",
           START_MARK, w, h, rot, (unsigned int)frameLen);
  headerLen = strlen(header);
  headerSent = 0;
  footerSent = 0;
  footer[0] = '\0';
  state = State::Header;
  lastProgressMs = millis();

  storage_log("SCREENSHOT %u bytes rot=%d", (unsigned int)frameLen, rot);
  return true;
}

bool screenshot_busy() { return state != State::Idle; }

void screenshot_loop() {
  if (state == State::Idle) return;
  if (millis() - lastProgressMs > TRANSFER_TIMEOUT_MS) {
    Serial.println("Screenshot: timeout, transfer aborted");
    finish();
    return;
  }

  if (state == State::Header) {
    writePart((const uint8_t*)header, headerLen, headerSent);
    if (headerSent >= headerLen) state = State::Payload;
    return;
  }

  if (state == State::Payload) {
    if (frameSent >= frameLen) {
      const uint32_t finalCrc = ~crcState;
      snprintf(footer, sizeof(footer), "\n%s CRC=%08lX\n",
               END_MARK, (unsigned long)finalCrc);
      footerLen = strlen(footer);
      state = State::Footer;
      return;
    }
    const int room = Serial.availableForWrite();
    if (room <= 0) return;
    size_t want = frameLen - frameSent;
    if (want > (size_t)room) want = (size_t)room;
    if (want > WRITE_CHUNK) want = WRITE_CHUNK;
    const size_t wrote = Serial.write(frame + frameSent, want);
    if (wrote) {
      crc32_add(frame + frameSent, wrote);
      frameSent += wrote;
      lastProgressMs = millis();
    }
    return;
  }

  // Footer: после него хост уже может собрать и проверить файл целиком.
  writePart((const uint8_t*)footer, footerLen, footerSent);
  if (footerSent >= footerLen) finish();
}
