# UI: экраны, view-model и композитор

Как устроен рендеринг интерфейса, почему ключа перерисовки на каждый экран стало
недостаточно и как экраны переведены на общий контракт «view → differ → paint».
Документ описывает итоговую архитектуру, «Грабли» — то, что вылезло по ходу
работы, «Этапы» — что именно сделано в каждой фазе.

Смежные документы: `docs/SMARTDASH_DEV.md` (общая архитектура и рендеринг),
`docs/TRIP_DEV.md`, `docs/DIAG_DEV.md`, `docs/NAV_DEV.md` (экраны по отдельности),
`docs/SETTINGS.md` (настройки), `AGENTS.md` (правила работы с кодом).

## Проблема

Рефакторинг закончен (см. «Этапы»): ниже — исходное состояние, с которого всё
началось, и по нему видно, зачем понадобился общий контракт. Перерисовкой
управляли четыре разные стратегии, размазанные по `src/ui.cpp` и глобальным
переменным:

| Экран | Чем решалось «рисовать ли кадр» | Где было |
|---|---|---|
| Dash | сравнение с `drawn` по виджетам + `drawnLinkRank` + сглаживание `shownRpm` | `ui_show_dash()` |
| Trip | `TripDrawKey` + `sameTripKey()` | `ui_loop()` / `draw_trip_screen()` |
| Diag | `DiagCache` (строка/цвет/процент на сектор + ключ центра + `hintLink`) | `draw_diag_screen()` |
| Drag | полный кадр раз в 100 мс, пока `Running` | `dragScreenDirty` + таймер |
| ELM / Nav / Phone | таймер 600 мс + флаг `<screen>ScreenDirty` | `ui_loop()` |
| About | флаг события + `storage_sd_ready()` | `ui_loop()` |

Плюс восемь глобальных флагов, которые обязаны были меняться синхронно:
`dragScreenDirty`, `tripScreenDirty`, `diagScreenDirty`, `elm_screen_dirty`,
`navScreenDirty`, `phoneScreenDirty`, `aboutRedrawPending`,
`settingsRedrawPending`.

Чем это плохо на практике:

1. **Ключ и рисование дублируются.** `ui_loop()` строит `TripDrawKey` из
   `trip_stats()`, а `draw_trip_screen()` строит его заново и записывает в
   `drawnTripKey`. Добавили поле на экран — забыли в ключе, экран «залип».
2. **Контракт вывода разный.** `draw_drag_screen()`, `draw_trip_screen()`,
   `draw_elm_screen()`, `draw_nav_screen()`, `draw_about_screen()`,
   `draw_phone_screen()` сами зовут `flush()`, `draw_diag_screen()` —
   `flushDirty()`, Dash — свой путь в `ui_show_dash()`. Решение «полный кадр или
   кусками» принимают сразу экран, `flushDirty()` и `screen() == Screen::Diag`
   внутри него.
3. **Невидимое состояние протекает в кэш.** `busyLine` — глобальная запись с
   полем `.screen`; её обязательно гасить вручную (`forgetBusyLine()` внутри
   `screenHeader()`), иначе на новом экране дорисуется чужая группа сегментов.
4. **Добавление экрана — около десяти правок** в разных местах: `enum Screen`,
   `carouselMainScreen()`, `screenHasEntryEffects()`, `drawScreenFrame()`,
   `applyScreenState()`, `handle_tap()`, `poll_touch()`, if-цепочка в
   `ui_loop()`, `ui_show_screen()`, блок инвалидации по настройкам в начале
   `ui_loop()`. Пропустили одну — экран есть, но настройки к нему не применяются.

Анимации и светящиеся индикаторы добавляют ровно эту же хрупкость в квадрате:
состояние меняется не по снимку OBD, а по `millis()`, и каждый экран снова
начинает решать это сам (`busyLine.phase`, `busyPhaseAt()`, `refreshBusyLine()`).

## Цели и не-цели

**Цель.** Один контракт экрана, в котором «то, что сравнивается» и «то, что
рисуется» — один и тот же объект. Тогда любое новое видимое состояние (анимация,
мигание, появление плавности) — это просто поле view, а не новое условие
перерисовки.

**Не-цели и то, что не трогаем:**

- бюджет кадра. Полный кадр — 252 КБ по QSPI (~13.6 мс), статика Dash — 41 мс,
  полный экран ELM Monitor — ~50 мс, частичный вывод — 1–5 КБ. Инкрементальность
  обязана сохраниться: «рисовать каждый такт» не вариант;
- источник данных. `VehicleSample` остаётся почтой (`vehicle_publish()` /
  `vehicle_take()`), накопители `trip`/`drag` и фасад ELM не меняются;
- потоки. Вся отрисовка — только в UI-задаче; `elmTask` и канал с телефоном не
  получают новых обязанностей;
- карусель и анимацию перехода — механика двух спрайтов остаётся, меняется
  способ подготовки кадра;
- формат экранов визуально. Рефакторинг не должен двигать ни один пиксель
  (кроме случаев, отмеченных отдельно).

## Слои

```
данные                          экран                                  вывод
──────                          ─────                                  ─────
VehicleSample (почта)  ──┐
trip_stats()            ├──> build view ──> V (POD) ──> differ(prev, cur) ──> paint()
blelink_*(), elm_*(),   │                    ▲                 │
drag_*(), settings      │                    │                 └──> ui::dirty(rect)
gSettings, millis()  ───┘              prev = V (нарисовано)              │
                                                                          v
                                                              композитор: partial/full →
                                                              pushImageDMA / pushSprite
```

Три независимые части:

1. **Экран** (`Screen`) — знает свои данные, строит view, решает, что
   перерисовать. Живёт в своём объекте, без глобальных флагов.
2. **Композитор** (`ui_compositor`) — спрайты, «грязные» прямоугольники,
   частичный вывод, кадр карусели, поворот панели. Ничего не знает про экраны,
   кроме того, куда рисовать.
3. **Оркестратор** (`ui.cpp`) — такт UI-задачи: забрать снимок, покормить
   накопители, обработать ввод, выбрать экран, вызвать экран и композитор.

## `ui::Id` и таблица экранов

`enum Screen` переехал в публичный заголовок и переименован, чтобы не путаться с
классом экрана:

```cpp
// include/ui_screen.h
namespace ui {
enum class Id : uint8_t {
  Dash, Trip, Drag, Diag, Nav, About, ElmConnect, PhoneConnect, Count
};
}
```

Регистрация — статическая таблица, без `new`, `std::function` и фабрик:

```cpp
namespace {
DashScreen  dashScreen;
TripScreen  tripScreen;
// ...
ui::Screen* const kScreens[] = {
    &dashScreen, &tripScreen, &dragScreen, &diagScreen,
    &navScreen, &aboutScreen, &elmScreen, &phoneScreen,
};
}
ui::Screen& ui::screen_for(Id id) { return *kScreens[(int)id]; }
```

Порядок в таблице обязан совпадать с `Id`; статическая проверка —
`static_assert(sizeof(kScreens) / sizeof(kScreens[0]) == (int)ui::Id::Count)`.

## Интерфейс экрана

```cpp
// include/ui_screen.h
namespace ui {

struct Frame {
  const VehicleSample& sample;  // последний снимок OBD
  bool haveSample;              // был ли новый снимок с прошлого такта
  uint32_t now;                 // единое время такта: из него считаются все фазы
};

class Screen {
 public:
  virtual ~Screen() = default;

  virtual Id id() const = 0;

  // Навигационные свойства — вместо switch по id в ui.cpp.
  virtual bool inCarousel() const { return true; }
  virtual bool entryEffects() const { return false; }  // нельзя кэшировать кадр
  virtual bool allowsPartial() const { return true; }   // можно выводить кусками

  // Побочные эффекты перехода: ровно один раз, в известном порядке.
  virtual void enter(Id from) {}
  virtual void leave(Id to) {}

  // Каждый такт UI, независимо от того, был ли кадр. Сюда — подача данных
  // в автоматы (drag_feed, storage_drag_sample) и синхронизация режимов
  // (elm_set_race_mode). Рисовать здесь нельзя.
  virtual void tick(const Frame&) {}

  // Собрать view, сравнить с нарисованным, покрасить разницу. Вызывается
  // каждый такт; «ничего не изменилось» — ранний выход внутри differ.
  virtual void frame(const Frame&) = 0;

  // Следующий frame() рисует с нуля (вход на экран, смена настроек,
  // другой спрайт, возврат с модального окна).
  virtual void invalidate() = 0;

  // Ввод. true — событие обработано экраном.
  virtual bool tap(int32_t x, int32_t y) { return false; }
  virtual bool hold(uint32_t heldMs) { return false; }
  virtual bool doubleTap(int32_t x) { return false; }
};

}  // namespace ui
```

Цели отрисовки в `Frame` нет: экраны рисуют через `g()` — это `ui::target()`
текущего кадра (передний или задний спрайт), поэтому экрану не важно, куда
именно попадёт кадр — на панель, в задний спрайт карусели или в никуда.

Почему именно так:

- **`tick()` отдельно от `frame()`.** В `ui_loop()` до отрисовки живёт логика,
  которая обязана выполняться на каждом сэмпле (`drag_feed()`,
  `storage_drag_sample()`, `elm_set_race_mode(true)`, `elm_set_diag_mode(true)`).
  Если смешать её с отрисовкой, экран с частичным выводом перестанет получать
  сэмплы в те такты, когда рисовать нечего. Это самая вероятная ошибка при
  добавлении нового экрана.
- **`enter()`/`leave()` вместо `applyScreenState()`.** Снятие
  `elm_set_rssi_watch()`, закрытие CSV заезда, сброс кэша кадра — это переходы, а не
  «побочный эффект отрисовки».
- **`inCarousel()`/`entryEffects()` вместо `switch`.** Избавляет от проверок id
  в `carouselBegin()`/`carouselPrepare()`.
- **`allowsPartial()` вместо `screen() == Screen::Diag`.** Свойство кадра, а не
  идентификатора: стартовая анимация на Dash запрещает куски, пока идёт.

## View: правила

View — обычная структура без поведения, `POD`, фиксированные буферы:

1. **Никаких `String`, `std::vector`, `new`.** Экран строится каждый такт (или по
   дешёвому ключу — тогда реже); аллокации в UI-задаче недопустимы
   (фрагментация PSRAM и цена).
2. **Только видимое.** Если значение не влияет на пиксели — его в view нет.
   Пример: источник данных (`Sim`/`Elm`) в view не входит, «нет данных»
   выражается прочерками.
3. **Округление до того, что видно.** Напряжение — десятые вольта (`uint16_t`),
   пробег — сотни метров, время — секунды. Иначе differ будет перерисовывать
   экран от невидимых изменений.
4. **Фазы времени — поля.** `int8_t busyPhase`, прогресс анимации, `bool blinkOn`.
   Именно это делает мигание и анимации обычными полями, а не исключениями.
5. **View не хранит «нарисованное».** Рядом лежит второй экземпляр `V` —
   `drawn_`, плюс `bool drawnValid_`. Differ их сравнивает.
6. **Размер — под контроль.** Два экземпляра V на экран. Ориентир: `DiagView`
   ~200 байт, `TripView` — 24 байта, `ElmView` — около 300 (список скана),
   `NavView` — около 40 (только поля подсказки: строк команд экран не хранит).

## Differ и paint-протокол

Два решения, которые нельзя перепутать:

1. **Differ решает «рисовать или нет», paint — «что именно грязно».**
   Прямоугольники в композитор добавляет красящий код (`ui::dirty(...)`,
   внутри draw_* это `addDirtyRect()`). Differ не вычисляет области: он не знает
   геометрию.
2. **`drawn_` обновляется в конце `frame()` только по факту отрисовки.**
   Ошибка-образец, от которой ушли: `draw_trip_screen()` писал `drawnTripKey` в
   конце себя; если бы она возвращалась раньше (как когда-то `draw_nav_screen()`
   при пустой подсказке), кэш врал бы.

Три шаблона, покрывающие все виджеты:

```cpp
// 1. Скаляр: сравнить, нарисовать.
if (!hasPrev || prev.speed != cur.speed) {
  draw_speed_gauge(DASH_SPEED_GAUGE, cur.speed, ...);  // внутри: ui::dirty(...)
}

// 2. Интервал (дуга RPM): нужны оба конца, а не равенство.
if (!hasPrev || prev.rpm != cur.rpm) {
  if (!hasPrev) draw_rpm(cur.rpm);
  else          update_rpm(prev.rpm, cur.rpm);
}

// 3. Блок из нескольких полей одного виджета: одно решение на блок.
if (!hasPrev || prev.coolant != cur.coolant || prev.voltTenths != cur.voltTenths ||
    prev.link != cur.link || prev.busyPhase != cur.busyPhase) {
  draw_bottom(cur);                   // стирает и рисует блок целиком
}
```

Правило для «стирающих» виджетов (нижний блок, группа сегментов, бейдж статуса):
стирание и рисование — **один** вызов, иначе после уменьшения числа разрядов
остаются хвосты. Это уже так (`draw_bottom()`, `draw_diag_block()`), менять не
нужно.

## Композитор

Из `ui.cpp` вынесено всё, что раньше занимало там первые сотни строк:
`canvasA`/`canvasB`, `frontSprite`/`backSprite`, `drawSprite`, `frameSilent`,
`partialBuf`, `dirtyRects`, `needFullFlush`, `flush()`, `addDirtyRect()`,
`partialFlushRect()`, `flushDirty()`.

Итог Ф0:

| Файл | Что |
|---|---|
| `include/ui_compositor.h` | контракт: `compositor_init`, `begin_frame`, `dirty`, `end_frame`, `carousel_blit`, `swap_canvases` |
| `src/ui_compositor.cpp` | два спрайта в PSRAM, список областей, полный/частичный вывод, карусель |
| `src/ui_common.cpp` | обёртки `flush()`/`addDirtyRect()`/`flushDirty()` и `g()` под прежние имена, рядом с примитивами отрисовки |

Прямых обращений к спрайтам в экранах больше нет: `g()` — это
`ui::target()`, `ui_framebuffer()` берёт буфер через `ui::front_canvas()`.

Контракт (фактический, `include/ui_compositor.h`):

```cpp
// include/ui_compositor.h
namespace ui {

void compositor_init();      // два спрайта в PSRAM + DMA-буфер полосы
bool compositor_ready();

LGFX_Sprite* front_canvas();  // то, что видно на панели
LGFX_Sprite* back_canvas();   // куда готовится следующий экран карусели
lgfx::LGFX_Device& target();  // цель отрисовки (спрайт кадра или панель)

// Кадр: silent — кадр для карусели (на панель рано),
// allow_partial — решение экрана «можно ли кусками».
void begin_frame(LGFX_Sprite* sprite, bool silent, bool allow_partial);
void target_front();          // вернуть цель на передний спрайт
void dirty(int x, int y, int w, int h);   // бывший addDirtyRect()
void request_full_frame();    // поворот панели, смена настроек, статика
void set_partial_allowed(bool allowed);
void end_frame();             // бывший flushDirty()/flush()
void drop_frame();            // кадр не выводим

// Карусель: собрать сдвинутый кадр из двух спрайтов.
void carousel_blit(lgfx::LGFX_Device& dst, int32_t offset);
void swap_canvases();         // после анимации перехода

}
```

Что изменилось по существу:

- **«Можно ли кусками» — свойство экрана.** Вместо
  `sweep_done || screen() == Screen::Diag` оркестратор спрашивает
  `Screen::allowsPartial()`; сейчас единственный, кто возвращает false, — Dash
  во время стартовой анимации.
- **Вывод — вне экрана.** Решает композитор: экран только красит и помечает
  `ui::dirty(...)`, а `flush()`/`flushDirty()` в `ui_common.cpp` остались
  тонкими обёртками (`request_full_frame()`/`set_partial_allowed()` +
  `end_frame()`), чтобы сами draw_* не пришлось переписывать в один заход.
- **`g()`** — это `ui::target()`: спрайт текущего кадра, а вне кадра — передний.

Не делалось (вынесено в «Открытые вопросы»): differ-состояние на каждый спрайт
отдельно. Сейчас `drawn_` один, поэтому кадр в заднем спрайте считается
«ненарисованным», а после обмена буферов `resetDrawCaches()` инвалидирует все
экраны.

## Карусель в новой схеме

Механика двух спрайтов и 220 мс не меняются. Меняется подготовка:

1. `carouselBegin(from, to, dir)` вызывает `applyScreenState()` (побочные
   эффекты ухода/входа — в прежнем порядке), затем `carouselPrepare(to)`:
   `begin_frame(back_canvas(), silent=true, …)` → `drawScreenFrame(to)` →
   `target_front()`.
2. Кэш заднего кадра — отдельная запись `carousel.backScreen`/`backValid`/
   `backAt`: экран о ней не знает. Экраны с `entryEffects() == true`
   кэшироваться не могут (Drag обязан снова вызвать `drag_begin()`).
3. После доезда — `swap_canvases()`. Экраны не узнают об этом: спрайт сменился,
   поэтому `resetDrawCaches()` инвалидирует все, и следующий `frame()`
   перерисовывается с нуля.
4. Пока идёт анимация, оркестратор не вызывает `frame()` активного экрана
   (как раньше), но `tick()` вызывается: данные копятся.

## Где живут анимации и мигание

Каждый случай — поле view, ни одного нового флага перерисовки:

| Что нужно | Поле view | Что делает differ |
|---|---|---|
| три сегмента «идёт попытка» | `int8_t busyPhase` (0…3) | перерисует только группу сегментов (её `ui::dirty`) |
| плавная стрелка RPM | `int rpm` (сглаживание в `dash_view()` из `tick()`) | `update_rpm(prev.rpm, cur.rpm)` |
| появление «панель просыпается» | `bool sweep` | пока sweep идёт — полный кадр (`allowsPartial()` = false) |
| мигающий индикатор тревоги | `bool blinkOn` | перерисует прямоугольник индикатора |
| прогресс перехода | `uint8_t progress` | виджет сам красит свой прямоугольник |

Последние две строки — ещё не существующие виджеты: они показывают, как
добавляется новое видимое состояние, когда оно понадобится.

Сглаживание RPM живёт в Dash и считается **каждый такт**: от частоты кадров
оно не зависит (τ=250/600 мс).

## Канонический пример: Trip

До (как было):

```cpp
// ui_loop()
const TripHold hold = tripHoldState();
const TripDrawKey key = trip_draw_key(trip_stats());
if (!drawnTripKeyValid || tripScreenDirty || hold != drawnTripHold ||
    !sameTripKey(key, drawnTripKey)) { draw_trip_screen(); }

// draw_trip_screen(), конец
drawnTripKey = trip_draw_key(st);
drawnTripKeyValid = true;
drawnTripHold = hold;
flush();
```

После (Ф2, сделано):

```cpp
struct TripView {
  uint32_t dist100;     // пробег в сотнях метров
  uint32_t seconds;     // время двигателя
  uint16_t max_speed;
  uint16_t max_rpm;
  int16_t  max_coolant;
  uint16_t min_volt_dv;
  uint16_t fuel_x10;    // видимый расход
  bool     fuelMissing; // «--» вместо числа
  uint8_t  avg_speed;
  uint8_t  hold;        // TripHold: 0/1/2
};

class TripScreen final : public ui::Screen {
 public:
  ui::Id id() const override { return ui::Id::Trip; }

  void invalidate() override { drawnValid_ = false; }

  void tick(const ui::Frame&) override {
    // Подсказка сброса меняется по времени удержания, поэтому view строится на
    // каждом такте, а не только по снимку.
    view_ = trip_view(trip_stats(), tripHoldState());
  }

  void frame(const ui::Frame&) override {
    // Ничего не изменилось — кадр не нужен вовсе.
    if (drawnValid_ && sameTripView(drawn_, view_)) return;
    draw_trip_screen(view_);   // только читает view
    drawn_ = view_;
    drawnValid_ = true;
  }

 private:
  TripView view_{};    // что видно сейчас
  TripView drawn_{};   // что нарисовано: compare и paint говорят об одном
  bool drawnValid_ = false;
};
```

`trip_draw_key()`, `sameTripKey()`, `drawnTripKey`, `tripScreenDirty`,
`drawnTripHold` удалены. Удержание стало полем view: `hold` меняется сам, и
`sameTripView()` видит его как обычное изменение. `drawTripDistance()` теперь
принимает сотни метров, а `formatTripValue()`/`tripValueMissing()` — view, так
что метры (невидимые на экране) в сравнение не попадают.

Пока экран рисуется целиком, differ — это только ранний выход `frame()`;
разбиение на «полный кадр» и «дифф» для Trip не нужно — он и раньше
перерисовывался полным кадром, differ лишь решает, когда его делать.

## Экраны по одному

| Экран | Что оказалось особенным |
|---|---|
| **Trip** | простой, ключ уже был — эталон для остальных |
| **About** | событийный; `web_is_*()`, `storage_sd_label()` и `storage_sd_ready()` переехали в `AboutView`; кнопка WEB по-прежнему красится внутри `draw_about_screen()` по полям view |
| **Phone / Elm** | список найденных устройств и busy-строка — во view; `elm_get_found()` возвращает копию, поэтому view строится в `tick()` по дешёвому ключу, а не в paint; фаза сегментов — поле view |
| **Diag** | `DiagCache` растворился во `DiagView` (9 строк/цветов/процентов + ключ центра + состояние связи); `allowsPartial()` = true; `DIRTY_RECT_MAX` остаётся 24 (21 прямоугольник худший кадр) |
| **Drag** | `tick()` обязателен: `drag_feed()` и `storage_drag_sample()` на каждом сэмпле; `frame()` — полный кадр, ограничение 100 мс только в `Running`; смена `DragState` — `invalidate()` |
| **Nav** | только `NV|`-подсказка: `nav_view()` собирает `NavGuidance` (`nav_get()`, версия `nav_version()`) либо пустое состояние; differ сравнивает поля, `frame()` — полный кадр, сброс кэша — в `leave()`; после 5 с открытого экрана `tick()` сам включает канал с телефоном (`NAV_AUTO_LINK_MS`) |
| **Dash** | делался последним: дуга (инкрементальный `update_rpm`), сегменты скорости, нижний блок, sweep, сглаживание; `allowsPartial()` = false, пока идёт sweep; после 5 с открытого экрана `tick()` сам выключает канал с телефоном (`DASH_AUTO_LINK_MS`) и возвращает радио ELM |

## Где что живёт

`src/ui.cpp` — только оркестратор UI-задачи, около 750 строк. Каждый экран целиком
(view, differ, paint, класс, кнопки своего экрана) лежит в своём файле, общие
примитивы отрисовки — в `ui_common.cpp`. Внутренний контракт этих файлов —
`include/ui_internal.h`, публичный остаётся `include/ui.h`.

| Файл | Что |
|---|---|
| `src/ui.cpp` | такт UI: `initUi`/`loopUi`, ввод, карусель, `switchScreen`, таблица `kScreens` |
| `src/ui_common.cpp` | дуга RPM и шкала, сегментные цифры и маски, табло скорости, нижний блок, busy-строка, заголовки, подписи, цвета и текст статуса канала с телефоном |
| `src/ui_dash.cpp` | Dash: дуга, табло, нижний блок, сглаживание оборотов, стартовая анимация (`boot_sweep_*`) |
| `src/ui_trip.cpp` | Trip: view счётчиков, differ, удержание для сброса (`trip_hold_reset_gesture`, `trip_reset_run`) |
| `src/ui_drag.cpp` | Drag: подача сэмплов в автомат, CSV, таблица отметок, сброс (`drag_reset_run`, `drag_screen_init`) |
| `src/ui_diag.cpp` | Diag: кольцо секторов, дуги, коды DTC |
| `src/ui_nav.cpp` | Nav: подсказка `NV|`, табло скорости навигатора |
| `src/ui_elm.cpp` | ELM Monitor: список найденных, данные линка, тап по Scan и строке (`elm_tap`) |
| `src/ui_phone.cpp` | Phone Monitor: канал с телефоном и кнопка Connect/Disconnect (`phone_tap`) |
| `src/ui_about.cpp` | About: данные устройства, карта, кнопка WEB (`about_tap`) |

Правила разделения:

- Экраны не знают друг о друге. Общее состояние (`cur`, `touch`) объявлено в
  `ui::internal` и берётся из `include/ui_internal.h`; писать его по-прежнему
  имеет право только UI-задача.
- Геометрия и побочные эффекты кнопок принадлежат экрану: `ui.cpp` лишь
  выбирает, кому передать тап (`handle_tap`), и не держит чужих констант.
  Поэтому кнопка и её тап-зона не могут разъехаться при правке геометрии.
- Экраны не решают, выводить кадр целиком или кусками: `flush()`/`flushDirty()`
  — обёртки над композитором, решение принимает `allowsPartial()` экрана.
- Аксессоры `dash_screen()`…`phone_screen()` возвращают статические объекты;
  таблица `kScreens` строится из них и проверяется `static_assert` по `ui::Id`.

Публичный фасад `include/ui.h` (`ui_init`, `ui_loop`, `ui_settings_changed`,
`ui_web_state_changed`, `ui_show_screen`, `ui_framebuffer`) — тонкие обёртки над
`ui::internal`: тела живут внутри namespace, потому что обращаются к общему
состоянию такта без квалификации.

## Что делает `ui_loop()`

По шагам: `perf` → флаги настроек (`invalidate` всем) → забрать снимок →
`trip_feed` → `trip_tick` → `link_cmds_poll` → `nav_track` → ввод
(`poll_touch`/`poll_button`) → разрывы (link lost, радио у телефона) →
`boot_sweep_tick` → `tick()` активного
экрана → анимация карусели или `frame()` → вывод.

`ui_show_dash()` из `include/ui.h` удалён: он вызывался только внутри `ui.cpp`,
а кадр Dash теперь собирает `DashScreen::frame()`.

## Чек-лист нового экрана

1. Описать `struct <Name>View` (только видимое, без heap) и `<name>_view()`,
   который собирается в `tick()`.
2. Написать `same<Name>View()` — сравнение ровно тех полей, что попадут на
   панель (округление до видимого: десятые вольта, сотни метров).
3. Класс-наследник `ui::Screen` держит `view_`, `drawn_` и `drawnValid_`;
   `frame()` делает ранний выход при равенстве, иначе красит разницу.
4. Побочные эффекты входа — `enter()`, подача данных — `tick()`.
5. Завести файл `src/ui_<имя>.cpp`: класс в `namespace ui::internal`, рядом
   аксессор `Screen& <имя>_screen()` со статическим объектом. Добавить `Id` в
   `ui::Id`, прототип аксессора в `include/ui_internal.h` и строку в `kScreens`
   (компилятор проверит размер через `static_assert`).
6. Если экран в карусели — дописать переход в `carouselMainScreen()`; если
   модальный (не в карусели) — `inCarousel()` вернуть `false`, и проверить
   вертикальные свайпы в `poll_touch()` (откуда и куда).
7. Имя для `view <name>` — строка в таблице `showScreenByName()` (ui.cpp).
8. Если экран тяжёлый (мьютексы, `String`, `SD_MMC`) — собирать view по
   дешёвому ключу в `tick()`, а не каждый такт.
9. Проверка: скриншот + `PERF` (см. ниже).

## Этапы

Каждую фазу собирали и проверяли отдельно; поведение на экране после фазы не
менялось.

- [x] **Ф0. Композитор.** Вынести canvas/dirty/flush в `src/ui_compositor.cpp`
      + `include/ui_compositor.h`. Экраны продолжают звать `flush()` — он стал
      обёрткой над `end_frame()`. Публичный API `ui.h` не меняется.
      Сделано: `g()` → `ui::target()`, `addDirtyRect()` → `ui::dirty()`,
      `flush()`/`flushDirty()` → `request_full_frame()` + `end_frame()`,
      карусель → `carousel_blit()`/`swap_canvases()`, `ui_framebuffer()` →
      `front_canvas()`. Проверка «можно ли кусками» приходит через
      `set_partial_allowed()` из `flushDirty()`; в Ф3 она заменена на
      `allowsPartial()` экрана.
- [x] **Ф1. Каркас.** Сделано: `include/ui_screen.h` (`ui::Id`, `Frame`,
      `Screen`), таблица `kScreens` + `ui::screen_for()` в `src/ui.cpp`,
      `static_assert` на совпадение с `Id`. Один класс на экран, у каждого — та
      же логика «нужен ли кадр», что раньше стояла веткой в `ui_loop()`
      (`due()`), вход/уход (`enter`/`leave`) и инвалидация. `applyScreenState()`
      вместо if-цепочки зовёт `leave(prev)` → `enter(next)`; проверка
      `screenHasEntryEffects()`, `inCarousel()` и `flushDirty()` спрашивают
      экран. `settingsRedrawPending` и `ui_init()` инвалидируют всю таблицу.
      Глобальные флаги экранов и `due()` прожили до Ф7 — они ушли вместе с
      последним экраном, переведённым на view.
- [x] **Ф2. Trip.** Сделано: `TripDrawKey`/`sameTripKey` заменены на `TripView`
      (то же поле `hold`, но как `uint8_t`), `trip_view()` собирается в
      `tick()`, `draw_trip_screen()` принимает view и больше не пишет кэш.
      `drawTripDistance()` считает разряды из сотен метров, `formatTripValue()`
      и `tripValueMissing()` читают view. `tripScreenDirty`,
      `drawnTripKey*`, `drawnTripHold` удалены; сброс поездки — `invalidate()`.
- [x] **Ф3. Diag.** Сделано: `DiagCache` заменён на `DiagView` (готовые строки,
      цвета, проценты дуг, состояние связи и картинка центра); `diag_view()`
      собирается в `tick()`, `draw_diag_screen(prev, v)` рисует только
      изменившиеся секторы, подсказки и центр. `diagStaticDrawn`, `diagCache`,
      `diagInvalidate()` и 250-мс таймер удалены — новый DTC перерисовывает
      центр сам, потому что он в view. `flushDirty()` больше не знает про Diag.
- [x] **Ф4. Nav.** Сделано: `NavView` (статус, линк, подсказка `NV|` — манёвр,
      расстояние, скорость, прогресс, остаток, признак `stale`), `nav_view()`
      собирается в `tick()` по дешёвому ключу (версия подсказки, линк, статус,
      `NAV_STALE_MS/8`); строк команд во view нет — экран их не показывает. `navScreenDirty`,
      `last_nav_draw` и 600-мс таймер удалены, `handle_tap`/
      `handle_nav_double_tap` больше не ставят флаги. **Историческая запись:**
      сначала экран показывал кольцо уведомлений с листанием (`nav.sel`/`nav.uid`/
      `nav.follow`); на P4 листание, позиция и счётчик убраны — экран стал
      подсказкой навигатора.
- [x] **Ф5. Drag.** Сделано: `DragView` (состояние, причина прерывания, время
      на табло, скорость, отметки), `drag_view()` собирается в `tick()` после
      подачи сэмпла. Раньше `due()` оставлял 100-мс ограничение для `Running`
      (таблица и сегментная строка дороже differ по полям); в Ф7 оно переехало
      внутрь `frame()` и стало `static constexpr repaintMs()`.
      `drag_reset_run()` теперь зовёт `invalidate()`, а `enter()`/`leave()`
      сбрасывают нарисованную копию; `dragScreenDirty` удалён.
- [x] **Ф6. Dash.** Сделано: `DashView` (сглаженные обороты, ограниченная
      скорость, температура, десятые вольта, уровень линка), `dash_view()`
      собирается в `tick()` — сглаживание переехало туда, потому что стрелка
      должна двигаться каждый такт, даже когда кадр не выводится.
      `draw_dash_screen(prev, v)` рисует статику только при `prev == nullptr`, а
      дальше обновляет дугу инкрементально (`update_rpm`), скорость и нижний
      блок по своим полям. Удалены `drawn` (`VehicleSample`), `drawnLinkRank`,
      `dirty`, `static_drawn`, `invalidateWidgetCache()` и `ui_show_dash()` из
      `include/ui.h`.
- [x] **Ф7. Уборка.** Сделано: Elm, Phone и About переведены на view
      (`ElmView`, `PhoneView`, `AboutView`), глобальные флаги
      `elm_screen_dirty`, `phoneScreenDirty`, `aboutRedrawPending`,
      `aboutSdShown`, `last_elm_draw`, `last_phone_draw` и счётчики событий
      телефона удалены. `due()` и `repaintMs()` убраны из контракта: `ui_loop()` зовёт
      `tick()` → `frame()`, а экран сам делает ранний выход, если view не
      изменилась.
      Фаза индикатора стала полем view (`int8_t busyPhase`: Dash, Nav, Elm,
      Phone), и экран перерисовывает только группу сегментов
      (`drawBusySegmentsOnly()`); `busyLine.screen` и `refreshBusyLine()` удалены.
      `forgetBusyLine()` переименован в `hideBusyLine()` — функция больше не
      привязана к экрану.
      Тяжёлые экраны собирают view по дешёвому ключу, а не каждый такт:
      `ElmScreen` (статус/линк/фаза/время + 600 мс на RSSI и список скана),
      `PhoneScreen` (режим/статус/линк/счётчики + секунда),
      `AboutScreen` (WEB/карта + секунда), `NavScreen` дополнен фазой точек.
      Без этого `tick()` раз в 2 мс тянул бы мьютексы, `String` и
      `SD_MMC.cardSize()` сотни раз в секунду.
      `resetDrawCaches()` остался, но теперь означает ровно то, что делает:
      «нарисованное в этом спрайте больше не нарисовано» — при обмене буферов
      карусели и при кадре в задний спрайт.
- [x] **Ф8. Файлы по экранам.** Механический перенос без изменения поведения:
      `ui.cpp` остался оркестратором (около 750 строк), каждый экран уехал в свой
      `src/ui_<экран>.cpp`, общие примитивы отрисовки — в `src/ui_common.cpp`,
      контракт между ними — `include/ui_internal.h`. Публичный `include/ui.h`
      не менялся: `ui_*()` стали тонкими обёртками над `ui::internal`.
      Ввод раздан экранам через хуки: `elm_tap`, `phone_tap`, `about_tap`
      (кнопки своего экрана), `trip_hold_reset_gesture`/`trip_reset_run`,
      `drag_reset_run`; `handle_tap()` в `ui.cpp` остался диспетчером по экранам.
      Стартовая анимация приборов переехала в `ui_dash.cpp` под API
      `boot_sweep_init/done/finish/tick`: это анимация Dash, а не такта UI.
      Сборка после переноса — SUCCESS, RAM 21.8 %, Flash 22.8 %.

На каждой фазе обязательной была сборка `~/.platformio/penv/bin/pio run -e
jc3636w518c` (в конце — SUCCESS, RAM 22.2 %, Flash 22.5 %). Проверок на железе
в этом заходе не было: прошивка на плату — только с разрешения пользователя,
поэтому пункты «Проверки без тестов» ниже — чек-лист на первый прогон, а не
отчёт.

## Проверка без тестов

Тестов и CI в проекте нет. Ниже — чек-лист приёмки, который надо прогнать на
плате после прошивки:

1. **Скриншоты.** `view <name>` + `tools/screenshot.py`. Для статических
   экранов CRC кадра обязан совпасть с исходной (до рефакторинга) сборкой:
   About, Diag без данных, Trip после `trip reset`, Dash при `sim` с
   фиксированными значениями и выключенной стартовой анимацией.
   Байт-в-байт — единственная надёжная защита от «вроде похоже».
2. **Дифференциальный тест мигания.** Два кадра с интервалом ~300 мс при
   неизменных данных: различие обязано лежать **только** в прямоугольнике
   точек/индикатора. Любая лишняя «грязь» означает, что differ покрасил не то.
   Полезно оформить как `tools/screen_diff.py` (пока — вручную или через
   существующий PNG).
3. **`PERF`.** Строка `PERF` раз в 5 с: `ui`/`draw` avg/max и `period` не хуже
   базовой линии; `POLLSTAT` — не изменился (рефакторинг не должен трогать
   опрос).
4. **Сценарии `sim`.** `tools/sim_dash.py`, `tools/sim_drag.py`,
   `tools/sim_trip.py`, `tools/sim_nav.py` — состояния экранов и строки
   `trip`/`DRAG` в журнале те же.

## Грабли

- **`screenHeader()` стирает весь экран** (`fillScreen`) — это не «нарисовать
  заголовок», а полная инвалидация. Полнокадровый экран всегда начинает с фона,
  а differ не пытается «дочинить» заголовок.
- **Отрисовка не меняет состояние.** Исторический пример — `draw_nav_screen()`
  когда-то правил `nav.sel`/`nav.uid`; сейчас состояние Nav целиком приходит из
  `nav_view()` (`nav_get()` + версия). Ранний `return` в отрисовке иначе
  оставит кэш неверным — правило для любого нового экрана.
- **`draw_trip_screen()` раньше писал ключ в конце себя.** Ровно та ошибка, от
  которой уходим: `drawn_` обновляется только в `frame()`, после успешной
  отрисовки.
- **`flush()` внутри экрана** остался только как обёртка композитора
  (`request_full_frame()` + `end_frame()`), а `flushDirty()` спрашивает
  `allowsPartial()` у экрана. Решение «полный кадр или кусками» принимает
  композитор, экран только сообщает состояние (идёт ли стартовая анимация).
- **`busyLine` больше не привязан к экрану.** Фаза — поле view (`busyPhase`),
  поэтому differ сам решает, что изменилась только группа сегментов, и красит
  её через `drawBusySegmentsOnly()`. `hideBusyLine()` нужен там, где экран
  рисует текст вместо сегментов (владение строкой остаётся у экрана, а не у
  глобальной записи).
- **Анимация не должна стоить полного кадра.** Фаза сегментов меняется каждые
  260 мс, а полный кадр ELM/Phone/Nav — ~50 мс. Поэтому у каждого экрана с ними
  есть `sameXViewExceptBusy()`: если дело только в фазе, красится группа
  сегментов. Без этого одна фаза перерисовывала бы весь экран (в карусели —
  ещё и через два спрайта).
- **View тяжёлых экранов собирается по ключу, а не каждый такт.** `tick()`
  зовётся каждые ~2 мс; `ElmView` тянет список под `portENTER_CRITICAL`,
  `PhoneView` — снимок канала под мьютексом, `AboutView` — `storage_sd_label()` и
  `SD_MMC.cardSize()`. Собирать их каждый такт — это сотни `String` и
  мьютексов в секунду. Ключ (статус/линк/фаза/секунда, 600 мс на RSSI и скан)
  сохраняет прежнюю частоту обновления, а differ по-прежнему решает про кадр.
- **Порядок `applyScreenState()` → `carouselPrepare()`** важен: `drag_cancel()`
  должен отработать до того, как Diag включит свой профиль. Порядок
  `leave(from)` → `enter(to)` → подготовка заднего кадра сохраняется.
- **`elm_set_race_mode(true)` вызывается на каждом такте** в `ui_loop()`, а не
  только на входе: если ELM инициализировался после входа на Drag, флаг обязан
  включиться. Это `tick()`, не `enter()`.
- **`Diag` помечает до 21 прямоугольника за кадр.** `DIRTY_RECT_MAX = 24`
  трогать нельзя; переполнение включает полный кадр (252 КБ).
- **Поворот панели** (`apply_rotation()`) — инвалидация всех экранов и полный
  кадр; выполняется в UI-задаче, не в экране.
- **Карусель и кэш differ.** Кадр в заднем спрайте пригоден только для того же
  экрана: `drawn_` у экрана один, поэтому после `swap_canvases()`
  `resetDrawCaches()` инвалидирует все, и следующий `frame()` перерисовывается
  с нуля. `entryEffects()` — причина не кэшировать кадр вообще (Drag обязан
  снова вызвать `drag_begin()`).

## Открытые вопросы

- Нужно ли differ-состояние на каждый спрайт (быстрый возврат каруселью). Сейчас
  `drawn_` один: кадр в заднем спрайте считается «ненарисованным», и после
  обмена буферов `resetDrawCaches()` инвалидирует все экраны. Если `PERF` по
  `draw` покажет заметную цену повторного входа в карусель, понадобится второй
  экземпляр view на спрайт.
- Оставлять ли `ui::g()` или передавать цель явно в каждую paint-функцию (много
  мелких правок, выигрыш — ясность).
