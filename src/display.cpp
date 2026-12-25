/*
 * Конфигурация LovyanGFX под плату JC3636W518C.
 *
 * Дисплей — ST77916 360x360, подключённый по 4-линейному SPI (QSPI).
 * Панель помечена как нечитаемая: запись быстрая, чтение пикселей не используется.
 * Подсветка управляется через PWM, а контроллер тача CST816S входит в тот же
 * экземпляр LGFX, поэтому getTouch() доступен через display_get().
 */
#include "display.h"
#include "config.h"

namespace {

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST77916 _panel;
  lgfx::Bus_SPI _bus;
  lgfx::Light_PWM _light;
  lgfx::Touch_CST816S _touch;

 public:
  LGFX() {
    {
      // Шина QSPI: одна линия такта и четыре линии данных из config.h.
      // 40 МГц на запись / 16 МГц на чтение — проверенная комбинация для этой панели.
      auto cfg = _bus.config();
      cfg.spi_host = SPI2_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 40000000UL;
      cfg.freq_read = 16000000UL;
      cfg.spi_3wire = true;
      cfg.use_lock = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = TFT_SCK;
      cfg.pin_io0 = TFT_SDA0;
      cfg.pin_io1 = TFT_SDA1;
      cfg.pin_io2 = TFT_SDA2;
      cfg.pin_io3 = TFT_SDA3;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }

    {
      // Геометрия ST77916: 360x360, инверсия, порядок RGB, без чтения назад.
      // Значения dummy_read_* и bus_shared=false взяты из демо производителя.
      auto cfg = _panel.config();
      cfg.pin_cs = TFT_CS;
      cfg.pin_rst = TFT_RST;
      cfg.pin_busy = -1;
      cfg.panel_width = SCREEN_WIDTH;
      cfg.panel_height = SCREEN_HEIGHT;
      cfg.memory_width = SCREEN_WIDTH;
      cfg.memory_height = SCREEN_HEIGHT;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.offset_rotation = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits = 1;
      cfg.readable = false;
      cfg.invert = true;
      cfg.rgb_order = true;
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;
      _panel.config(cfg);
    }

    {
      // Подсветка через PWM; уровень задаётся display_set_brightness()
      // из настроек, начальное значение — display_init().
      auto cfg = _light.config();
      cfg.pin_bl = TFT_BLK;
      cfg.invert = false;
      cfg.freq = 5000;
      cfg.pwm_channel = 0;
      _light.config(cfg);
      _panel.setLight(&_light);
    }

    {
      // CST816S на I2C0. Линии INT/RST позволяют корректно будить и сбрасывать контроллер.
      auto cfg = _touch.config();
      cfg.i2c_port = 0;
      cfg.i2c_addr = 0x15;  // адрес CST816S по умолчанию
      // Тач на отдельной шине I2C: панельные SPI-транзакции он не трогает,
      // поэтому чтение тача из своей задачи не прерывает вывод кадра.
      cfg.bus_shared = false;
      cfg.pin_sda = TOUCH_PIN_NUM_I2C_SDA;
      cfg.pin_scl = TOUCH_PIN_NUM_I2C_SCL;
      cfg.pin_int = TOUCH_PIN_NUM_INT;
      cfg.pin_rst = TOUCH_PIN_NUM_RST;
      cfg.freq = 400000;
      cfg.x_min = 0;
      cfg.x_max = SCREEN_WIDTH - 1;
      cfg.y_min = 0;
      cfg.y_max = SCREEN_HEIGHT - 1;
      cfg.offset_rotation = 0;
      _touch.config(cfg);
      _panel.setTouch(&_touch);
    }

    setPanel(&_panel);
  }
};

LGFX gfx;

}  // namespace

LGFX_Device& display_get() { return gfx; }

void display_init() {
  gfx.init();              // Применяет все настройки панели/шины/подсветки/тача выше
  gfx.setRotation(0);
  display_set_brightness(DISPLAY_BRIGHTNESS);
  // Заставки нет: гасим панель, первый кадр дашборда рисуется в первом такте loop().
  gfx.fillScreen(TFT_BLACK);
}

// Поворот задаётся из UI-задачи. Вместе с MADCTL панели LovyanGFX сам
// пересчитывает координаты тача, поэтому свайпы и тап-зоны остаются на месте.
void display_set_rotation(int degrees) {
  int r = constrain(degrees / 90, 0, 3);
  gfx.setRotation((uint_fast8_t)r);
}

void display_set_brightness(int percent) {
  int p = constrain(percent, 0, 100);
  gfx.setBrightness((uint_fast8_t)((p * 255 + 50) / 100));
}
