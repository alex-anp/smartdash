/*
 * Обновление прошивки с microSD.
 *
 * Источник образа — /firmware.bin на карте. Перед записью проверяются размер
 * и сигнатура образа (0xE9), затем Update.begin()/write()/end(true) пишут его
 * в неактивный OTA-раздел; после end(true) загрузчик переключается на него, и
 * прибор перезагружается.
 *
 * Запись идёт порциями по 4 КБ с такта UI-задачи: стирание и программирование
 * сектора занимают десятки миллисекунд, поэтому между порциями экран успевает
 * перерисовать прогресс, а loop() остаётся живым. Во время программирования
 * флеша кэш PSRAM выключается, поэтому на это время останавливаются радио
 * (WEB, канал с телефоном, ELM), задача журнала и чтение файла — все, кто мог
 * бы в этот момент трогать PSRAM или писать в карту/NVS. После ошибки
 * восстановленное состояние радио и журнала возвращается; после успеха
 * прибор перезагружается и поднимает всё заново.
 */
#include "ota.h"

#include <Update.h>
#include <esp_image_format.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>
#include <string.h>

#include "blelink.h"
#include "elm327.h"
#include "settings.h"
#include "storage.h"
#include "web.h"
#if SMARTDASH_FEATURE_NAV
#include "nav_bg.h"
#include "nav_map.h"
#endif

namespace {

constexpr size_t OTA_CHUNK = 4096;  // один сектор флеша
constexpr uint8_t IMAGE_MAGIC = 0xE9;
constexpr uint32_t CONFIRM_TIMEOUT_MS = 5000;
constexpr uint32_t PREPARE_TIMEOUT_MS = 10000;
constexpr uint32_t RADIO_SETTLE_MS = 250;
constexpr uint32_t REBOOT_DELAY_MS = 1800;
constexpr uint32_t FILE_CHECK_MS = 1000;

OtaState state = OtaState::Idle;
bool fileReady = false;
size_t fileSize = 0;
uint8_t percent = 0;
const char* errorText = nullptr;
uint32_t revision = 1;

uint32_t confirmUntil = 0;
uint32_t prepareStartedAt = 0;
uint32_t settleAt = 0;
uint32_t rebootAt = 0;
uint32_t nextFileCheck = 0;

bool updateBegun = false;
bool elmPaused = false;
bool logPaused = false;    // пауза журнала подтверждена (файл закрыт, очередь пуста)
bool logTouched = false;   // storage_log_pause() уже снимал флаг журнала
bool radioRequested = false;
bool webWasOn = false;
bool linkWasOn = false;
uint32_t offset = 0;
const esp_partition_t* targetPart = nullptr;
// Первые 16 байт образа Update оставляет в памяти до end(true), чтобы
// недописанная прошивка не стала загрузочной. Для проверки образа до
// переключения раздела их нужно записать в начало раздела самим.
alignas(4) uint8_t firstHeader[16] = {};
// Буфер чтения образа в статической внутренней DRAM: в такте loop() стек
// UI-задачи маленький, а 4 КБ под образ держать в PSRAM нельзя — во время
// записи во флеш кэш PSRAM выключен. Дублирует буфер Update, но без него
// пришлось бы читать файл по одному байту.
uint8_t chunkBuf[OTA_CHUNK];

void bump() { revision++; }

void setFileInfo(bool present, size_t size) {
  if (fileReady == present && fileSize == size) return;
  fileReady = present;
  fileSize = present ? size : 0;
  if (!present) percent = 0;
  bump();
}

void refreshFileInfo() {
  const StorageFirmwareInfo info = storage_firmware_info();
  setFileInfo(info.present, info.size);
}

const char* updateErrorText() {
  const char* s = Update.errorString();
  if (!s) return "FLASH ERROR";
  if (strstr(s, "Magic")) return "NOT FIRMWARE";
  if (strstr(s, "Erase")) return "ERASE FAILED";
  if (strstr(s, "Write")) return "WRITE FAILED";
  if (strstr(s, "Activate") || strstr(s, "Read")) return "VERIFY FAILED";
  if (strstr(s, "size") || strstr(s, "Size") || strstr(s, "Space")) return "TOO BIG";
  if (strstr(s, "Partition")) return "NO OTA SLOT";
  return "FLASH ERROR";
}

bool verifyImage() {
  if (!targetPart) return false;
  if (esp_partition_write(targetPart, 0, firstHeader, sizeof(firstHeader)) != ESP_OK)
    return false;
  esp_partition_pos_t pos{targetPart->address, targetPart->size};
  esp_image_metadata_t meta;
  memset(&meta, 0, sizeof(meta));
  meta.start_addr = targetPart->address;
  return esp_image_verify(ESP_IMAGE_VERIFY_SILENT, &pos, &meta) == ESP_OK;
}

void restoreRadio() {
  if (!radioRequested) return;
  radioRequested = false;
  if (webWasOn) {
    web_set_enabled(true);
    return;
  }
#if SMARTDASH_FEATURE_NAV
  if (linkWasOn) {
    blelink_set_enabled(true);
    return;
  }
#endif
#if SMARTDASH_FEATURE_ELM
  elm_set_paused(false);
#endif
}

void failOta(const char* msg) {
  if (updateBegun) {
    Update.abort();
    updateBegun = false;
  }
  storage_firmware_close();
  if (logTouched) {
    storage_set_log_enabled(gSettings.logElm);
    logPaused = false;
    logTouched = false;
  }
  restoreRadio();
  // Пауза ELM восстановлена или снята радио-модулем: следующая попытка должна
  // снова занять ELM и заново отсчитать паузу после остановки.
  elmPaused = false;
  errorText = msg;
  state = OtaState::Error;
  percent = 0;
  bump();
  storage_log("OTA FAIL %s size=%lu", msg ? msg : "?", (unsigned long)fileSize);
}

void updateProgress() {
  if (!fileSize) return;
  uint32_t p = (uint32_t)((uint64_t)offset * 100ULL / (uint64_t)fileSize);
  if (p > 100) p = 100;
  if ((uint8_t)p == percent) return;
  percent = (uint8_t)p;
  bump();
}

void finishOta() {
  if (!verifyImage()) {
    failOta("BAD IMAGE");
    return;
  }
  if (!Update.end(true)) {
    failOta(updateErrorText());
    return;
  }
  updateBegun = false;
  storage_firmware_close();
  if (logTouched) {
    storage_set_log_enabled(gSettings.logElm);
    logPaused = false;
    logTouched = false;
  }
  storage_log("OTA OK bytes=%lu", (unsigned long)fileSize);
  state = OtaState::Done;
  percent = 100;
  rebootAt = millis() + REBOOT_DELAY_MS;
  bump();
}

void beginPrepare() {
  // Запрошенное состояние WEB, а не только работающее: если пользователь
  // только что выключил точку доступа, а радио ещё останавливается, после
  // ошибки и перезагрузки WEB должен остаться выключенным.
  webWasOn = web_is_requested();
#if SMARTDASH_FEATURE_NAV
  linkWasOn = blelink_is_enabled();
  nav_bg_abort_rx("ota");
  nav_map_abort_rx("ota");
#else
  linkWasOn = false;
#endif
  radioRequested = true;
  if (webWasOn) web_set_enabled(false);
#if SMARTDASH_FEATURE_NAV
  if (linkWasOn) blelink_set_enabled(false);
#endif
  prepareStartedAt = millis();
  state = OtaState::Preparing;
  bump();
}

void startOta() {
  const esp_partition_t* part = esp_ota_get_next_update_partition(nullptr);
  if (!part) {
    errorText = "NO OTA SLOT";
    state = OtaState::Error;
    percent = 0;
    bump();
    storage_log("OTA FAIL %s size=%lu", errorText, (unsigned long)fileSize);
    return;
  }
  if (fileSize < sizeof(firstHeader)) {
    errorText = "NOT FIRMWARE";
    state = OtaState::Error;
    percent = 0;
    bump();
    storage_log("OTA FAIL %s size=%lu", errorText, (unsigned long)fileSize);
    return;
  }
  if (fileSize > part->size) {
    errorText = "TOO BIG";
    state = OtaState::Error;
    percent = 0;
    bump();
    storage_log("OTA FAIL %s size=%lu", errorText, (unsigned long)fileSize);
    return;
  }
  targetPart = part;
  beginPrepare();
}

void stepPreparing(uint32_t now) {
  const bool webQuiet = !web_is_enabled() && !web_is_busy() && !web_is_requested();
#if SMARTDASH_FEATURE_NAV
  const bool linkQuiet = !blelink_is_enabled() && blelink_status() == LinkStatus::Off;
#else
  const bool linkQuiet = true;
#endif
  if (!webQuiet || !linkQuiet) {
    if ((uint32_t)(now - prepareStartedAt) > PREPARE_TIMEOUT_MS) failOta("RADIO BUSY");
    return;
  }
  // web_loop() сохранил в NVS выключенное состояние AP; возвращаем прежнюю
  // настройку, чтобы после успешной перезагрузки точка поднялась как была.
  if (webWasOn && !gSettings.webEnabled) {
    gSettings.webEnabled = true;
    settings_save();
  }
  if (!elmPaused) {
#if SMARTDASH_FEATURE_ELM
    elm_set_paused(true);
#endif
    elmPaused = true;
    settleAt = now;
  }
#if SMARTDASH_FEATURE_ELM
  if (!elm_is_paused()) {
    if ((uint32_t)(now - prepareStartedAt) > PREPARE_TIMEOUT_MS) failOta("RADIO BUSY");
    return;
  }
#endif
  if ((uint32_t)(now - settleAt) < RADIO_SETTLE_MS) return;
#if SMARTDASH_FEATURE_NAV
  // Задачи фона-карты и векторной карты тоже работают с PSRAM: во время
  // записи флеша кэш выключен, поэтому ждём, пока обе освободят буферы.
  if (nav_bg_busy() || nav_map_busy()) {
    if ((uint32_t)(now - prepareStartedAt) > PREPARE_TIMEOUT_MS) failOta("SYSTEM BUSY");
    return;
  }
#endif
  if (!logPaused) {
    // storage_log_pause() снимает флаг журнала сразу, ещё до закрытия файла и
    // опустошения очереди, поэтому восстановление в failOta() привязано к
    // logTouched, а не к подтверждённой паузе logPaused.
    logTouched = true;
    if (!storage_log_pause()) {
      if ((uint32_t)(now - prepareStartedAt) > PREPARE_TIMEOUT_MS) failOta("LOG BUSY");
      return;
    }
    logPaused = true;
  }
  if (!storage_firmware_open(fileSize)) {
    failOta("FILE ERROR");
    return;
  }
  if (!Update.begin(fileSize, U_FLASH)) {
    failOta(updateErrorText());
    return;
  }
  updateBegun = true;
  const size_t want = fileSize < sizeof(chunkBuf) ? fileSize : sizeof(chunkBuf);
  const size_t n = storage_firmware_read(chunkBuf, want);
  if (n < sizeof(firstHeader)) {
    failOta("READ ERROR");
    return;
  }
  if (chunkBuf[0] != IMAGE_MAGIC) {
    failOta("NOT FIRMWARE");
    return;
  }
  memcpy(firstHeader, chunkBuf, sizeof(firstHeader));
  if (Update.write(chunkBuf, n) != n) {
    failOta(updateErrorText());
    return;
  }
  offset = n;
  updateProgress();
  if (offset >= fileSize) {
    finishOta();
  } else {
    state = OtaState::Running;
    bump();
  }
}

}  // namespace

void ota_init() {
  state = OtaState::Idle;
  fileReady = false;
  fileSize = 0;
  percent = 0;
  errorText = nullptr;
  revision = 1;
  updateBegun = false;
  elmPaused = false;
  logPaused = false;
  logTouched = false;
  radioRequested = false;
  webWasOn = false;
  linkWasOn = false;
  offset = 0;
  targetPart = nullptr;
  memset(firstHeader, 0, sizeof(firstHeader));
  nextFileCheck = 0;
  refreshFileInfo();
}

void ota_button_tap() {
  const uint32_t now = millis();
  switch (state) {
    case OtaState::Idle:
      refreshFileInfo();
      if (!fileReady) return;
      state = OtaState::Confirm;
      confirmUntil = now + CONFIRM_TIMEOUT_MS;
      bump();
      break;
    case OtaState::Confirm:
      if ((int32_t)(now - confirmUntil) >= 0) {
        state = OtaState::Idle;
        bump();
      } else {
        startOta();
      }
      break;
    case OtaState::Error:
      errorText = nullptr;
      state = OtaState::Idle;
      nextFileCheck = now + FILE_CHECK_MS;
      refreshFileInfo();
      bump();
      break;
    case OtaState::Preparing:
    case OtaState::Running:
    case OtaState::Done:
      break;
  }
}

void ota_step() {
  const uint32_t now = millis();
  switch (state) {
    case OtaState::Idle:
      if ((int32_t)(now - nextFileCheck) >= 0) {
        nextFileCheck = now + FILE_CHECK_MS;
        refreshFileInfo();
      }
      break;
    case OtaState::Confirm:
      if ((int32_t)(now - confirmUntil) >= 0) {
        state = OtaState::Idle;
        bump();
      }
      break;
    case OtaState::Preparing:
      stepPreparing(now);
      break;
    case OtaState::Running: {
      const size_t left = fileSize - offset;
      const size_t want = left < sizeof(chunkBuf) ? left : sizeof(chunkBuf);
      const size_t n = storage_firmware_read(chunkBuf, want);
      if (!n) {
        failOta("READ ERROR");
        break;
      }
      if (Update.write(chunkBuf, n) != n) {
        failOta(updateErrorText());
        break;
      }
      offset += n;
      updateProgress();
      if (offset >= fileSize) finishOta();
      break;
    }
    case OtaState::Done:
      if ((int32_t)(now - rebootAt) >= 0) esp_restart();
      break;
    case OtaState::Error:
      break;
  }
}

OtaStatus ota_status() {
  OtaStatus s;
  s.state = state;
  s.fileReady = fileReady;
  s.fileSize = fileSize;
  s.percent = percent;
  s.error = errorText;
  s.revision = revision;
  return s;
}

bool ota_is_busy() {
  return state == OtaState::Preparing || state == OtaState::Running ||
         state == OtaState::Done;
}
