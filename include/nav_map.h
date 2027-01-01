#ifndef NAV_MAP_H
#define NAV_MAP_H

#include <Arduino.h>
#include <stdint.h>

#include <LovyanGFX.hpp>

// Векторная навигационная карта экрана Nav: телефон присылает ломаную
// маршрута и текущую позу, модуль рисует её сам (тёмный фон, светящаяся
// линия маршрута, стрелка в центре, поворот по курсу).
//
// Протокол:
//   CMD `SCN <id> <bytes> <crc32>` — начало сцены; бинарные чанки идут в
//   характеристику IMG тем же форматом [id:2][offset:2][payload], что и
//   кадры фона. Тело сцены (little-endian):
//     u8 version = 1, u8 flags, u16 count,
//     count × (int32 latE7, int32 lonE7).
//   CMD `BG <id> <bytes> <crc32>` — фоновые улицы (тем же кольцом IMG).
//   Тело (little-endian):
//     u8 version = 1, u8 flags, u16 wayCount, int32 originLatE7,
//     int32 originLonE7, затем wayCount раз:
//       u8 class, u16 pointCount, pointCount × (int16 dxM, int16 dyM),
//     где dxM/dyM — метры от origin (x на восток, y на юг), class 0 —
//     крупные улицы, 1 — обычные, 2 — второстепенные/проезды.
//   CMD `BX <id> <bytes> <crc32>` — карта вокруг экрана одним сообщением
//   (тем же кольцом IMG): `u8 1, u8 0, u16 wayCount, u16 buildingCount,
//   int32 originLatE7, int32 originLonE7`, затем wayCount × (u8 class, u16 n,
//   n × int16 dx/dy), затем buildingCount × (u16 n, n × int16 dx/dy).
//   Один заголовок и одно подтверждение вместо двух (`BG` + `BD`).
//   CMD `BD <id> <bytes> <crc32>` — контуры зданий (тем же кольцом IMG).
//   Тело: u8 version = 1, u8 flags, u16 count, int32 originLatE7,
//   int32 originLonE7, затем count раз:
//     u16 pointCount, pointCount × (int16 dxM, int16 dyM).
//   CMD `PS <latE7> <lonE7> <heading10> <speed10>` — текущая поза
//   (heading в градусах × 10, скорость км/ч × 10).
//   Ответ телефону через EVT: `MAP OK <id>` / `MAP ERR <id>`.
//
// Контракт и формат — docs/LINK_DEV.md, docs/nav_map.md в ScooterNav.

// Тестовая сцена без телефона: ломаная в 1e-7 градуса и поза в начале.
// Нужна для проверки отрисовки на столе (команда `navmap test`).
bool nav_map_debug_scene(const int32_t* latE7, const int32_t* lonE7, int count,
                         int32_t poseLatE7, int32_t poseLonE7, float headingDeg);

// Тестовые фоновые улицы (сетка кварталов вокруг origin) — для проверки на столе.
bool nav_map_debug_bg(int32_t originLatE7, int32_t originLonE7);

// Тестовые здания (прямоугольники) — для проверки на столе.
bool nav_map_debug_bd(int32_t originLatE7, int32_t originLonE7);

// Индекс текущей темы векторной карты экрана Nav. Вызывается UI-задачей;
// задача рендера замечает смену индекса и собирает кадр заново.
void nav_map_set_theme(uint8_t theme);

// Сбросить состояние карты (вызывается при старте прошивки).
void nav_map_init();

// Разобрать команду начала сцены `SCN ...`. true — команда обработана.
bool nav_map_apply_command(const char* cmd, uint32_t now);

// Разобрать команду позы `PS ...`. true — команда обработана.
bool nav_map_apply_pose(const char* cmd);

// Забрать чанки сцены из кольца IMG и собрать её. Вызывать каждый такт
// UI-задачи до nav_bg_poll(). Один чанк из кольца забирает тот, кто позвал
// первым: nav_bg_poll() проверяет nav_map_receiving() и уступает приём.
void nav_map_poll();

// Приём сцены идёт прямо сейчас: nav_bg_poll() в это время не должен забирать
// чанки из общего кольца IMG.
bool nav_map_receiving();

// Есть ли готовая сцена для отрисовки.
bool nav_map_available();

// Версия карты: растёт на новую сцену и позу — экран по ней перерисовывается.
uint32_t nav_map_version();

// Свежий кадр карты для спрайта UI: если он готов, забирает его и отдаёт
// прежний буфер спрайта (spare) карте как место под следующий кадр. nullptr —
// нового кадра пока нет.
uint16_t* nav_map_take_frame(uint16_t* spare);

// Попросить задачу рендера собрать кадр заново, если нового готового нет
// (например, перерисовали HUD поверх карты, а кадр не обновлялся).
void nav_map_request_refresh();

// Подождать готовый кадр (для синхронной отрисовки: смена экрана, подготовка
// кадра карусели). true — кадр появился.
bool nav_map_wait_frame(uint32_t timeoutMs);

// Прервать приём текущей сцены (например, пришёл кадр фона).
// Задача рендера занята кадром или доводит позу (она тоже трогает PSRAM).
// Запись флеша (OTA) ждёт, пока задача освободит кадровые буферы.
bool nav_map_busy();
void nav_map_abort_rx(const char* why);

// Погасить карту: конец маршрута, обрыв линка, выключение канала.
void nav_map_clear(const char* why);

#endif  // NAV_MAP_H
