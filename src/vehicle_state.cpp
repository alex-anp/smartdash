/*
 * Снимок состояния автомобиля: mailbox между производителем и UI-задачей.
 *
 * Единственная точка публикации — vehicle_publish(), единственная точка
 * чтения — vehicle_take(). Всё остальное состояние (драйвер BLE, экраны,
 * накопитель поездки) работает с собственной копией снимка и не имеет права
 * писать в разделяемое состояние напрямую.
 */
#include "vehicle_state.h"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace {

// Последний опубликованный снимок. Доступ — только под mutex.
VehicleSample latest;
bool haveLatest = false;
SemaphoreHandle_t mutex = nullptr;

// Чей снимок сейчас главный. Пока sim включён, ответы адаптера не должны
// перебивать поданные значения: тестовый режим проходит через тот же путь, что
// и живые данные, и сценарии tools/sim_*.py сверяют именно поданное.
SampleSource preferred = SampleSource::Elm;

// Создать мьютекс могут две задачи: setup() (основная) и, в редком случае
// первого снимка раньше, производитель. Право создать — только UI-задаче в
// setup(), поэтому здесь просто подстраховка: без мьютекса не копируем.
SemaphoreHandle_t ensureMutex() {
  if (!mutex) mutex = xSemaphoreCreateMutex();
  return mutex;
}

}  // namespace

void vehicle_state_init() { ensureMutex(); }

void vehicle_publish(const VehicleSample& sample, SampleSource source) {
  SemaphoreHandle_t m = ensureMutex();
  if (!m) return;
  xSemaphoreTake(m, portMAX_DELAY);
  // Пока главный источник — Sim, ответы адаптера отбрасываются; обратное верно
  // тоже: снимок симуляции сразу вытесняет снимок ELM. Снимок None (sim off)
  // стирает последний кадр всегда.
  if (source != preferred && source != SampleSource::None) {
    xSemaphoreGive(m);
    return;
  }
  latest = sample;
  haveLatest = true;
  xSemaphoreGive(m);
}

void vehicle_set_source(SampleSource next) {
  SemaphoreHandle_t m = ensureMutex();
  if (!m) return;
  xSemaphoreTake(m, portMAX_DELAY);
  preferred = next;
  xSemaphoreGive(m);
}

bool vehicle_take(VehicleSample& out) {
  SemaphoreHandle_t m = ensureMutex();
  if (!m) return false;
  xSemaphoreTake(m, portMAX_DELAY);
  if (!haveLatest) {
    xSemaphoreGive(m);
    return false;
  }
  out = latest;
  haveLatest = false;
  xSemaphoreGive(m);
  return true;
}
