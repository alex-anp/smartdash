#ifndef BUILD_CONFIG_H
#define BUILD_CONFIG_H

// Вариант сборки. Выбирается флагом -DSMARTDASH_VARIANT=N в platformio.ini:
//   0 — dev_state: все экраны, журнал, PERF, USB-консоль и sim;
//   1 — prod: только навигатор (Nav, Phone, About), без Dash и ELM;
//   2 — prod: только основная панель (Dash, ELM, About);
//   3 — prod: Dash + Trip/Drag/Diag (ELM, About, логи заездов);
//   4 — prod: все экраны и функции, кроме журнала, PERF и USB-консоли.
//
// Код экранов и модулей остаётся в прошивке целиком: флаги ниже задают, какие
// экраны доступны, какие фоновые части запускать и какие страницы веба
// показывать.

#define SMARTDASH_VARIANT_DEV   0
#define SMARTDASH_VARIANT_NAV   1
#define SMARTDASH_VARIANT_DASH  2
#define SMARTDASH_VARIANT_SPORT 3
#define SMARTDASH_VARIANT_FULL  4

#ifndef SMARTDASH_VARIANT
#define SMARTDASH_VARIANT SMARTDASH_VARIANT_DEV
#endif

#if SMARTDASH_VARIANT != SMARTDASH_VARIANT_DEV && \
    SMARTDASH_VARIANT != SMARTDASH_VARIANT_NAV && \
    SMARTDASH_VARIANT != SMARTDASH_VARIANT_DASH && \
    SMARTDASH_VARIANT != SMARTDASH_VARIANT_SPORT && \
    SMARTDASH_VARIANT != SMARTDASH_VARIANT_FULL
#error "SMARTDASH_VARIANT must be 0..4"
#endif

// Продуктовая сборка: отключаются диагностический журнал, PERF и USB-консоль.
#define SMARTDASH_PRODUCT (SMARTDASH_VARIANT != SMARTDASH_VARIANT_DEV)

// Наборы экранов и связанных с ними подсистем.
#define SMARTDASH_FEATURE_DASH \
  (SMARTDASH_VARIANT != SMARTDASH_VARIANT_NAV)
#define SMARTDASH_FEATURE_NAV \
  (SMARTDASH_VARIANT == SMARTDASH_VARIANT_NAV || \
   SMARTDASH_VARIANT == SMARTDASH_VARIANT_FULL || \
   SMARTDASH_VARIANT == SMARTDASH_VARIANT_DEV)
#define SMARTDASH_FEATURE_SPORT \
  (SMARTDASH_VARIANT == SMARTDASH_VARIANT_SPORT || \
   SMARTDASH_VARIANT == SMARTDASH_VARIANT_FULL || \
   SMARTDASH_VARIANT == SMARTDASH_VARIANT_DEV)
#define SMARTDASH_FEATURE_ELM (SMARTDASH_FEATURE_DASH)

// About есть во всех вариантах (в том числе в навигаторе — кнопки WEB и прошивки).
#define SMARTDASH_FEATURE_ABOUT 1
// Drag есть только вместе с SPORT, поэтому CSV заездов идут за ним.
#define SMARTDASH_FEATURE_DRAG_LOG (SMARTDASH_FEATURE_SPORT)
// SD-карта нужна журналу в dev, CSV заездов в SPORT/FULL и обновлению
// прошивки с /firmware.bin. Кнопка обновления есть на About во всех
// вариантах, поэтому карта доступна везде.
#define SMARTDASH_FEATURE_SD 1
#define SMARTDASH_FEATURE_LOG (!SMARTDASH_PRODUCT)
#define SMARTDASH_FEATURE_USB_CLI (!SMARTDASH_PRODUCT)
#define SMARTDASH_FEATURE_PERF (!SMARTDASH_PRODUCT)
#define SMARTDASH_FEATURE_SIM (!SMARTDASH_PRODUCT)

#endif  // BUILD_CONFIG_H
