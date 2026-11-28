#pragma once
#include <LovyanGFX.hpp>
// Match V59 TFT_eSPI native 320x240 and MADCTL=0x48 at logical rotation 0.
// LGFX offset 6 maps logical 0/2 to internal 6/4. Remove refresh-order bits
// MH/ML so that MADCTL is exactly 0x48/0x88 with BGR enabled.
class CydPanel : public lgfx::Panel_ILI9341 {
 protected:
  uint8_t getMadCtl(uint8_t r) const override {
    return lgfx::Panel_ILI9341::getMadCtl(r) & 0xEBu;
  }
};
class CydDisplay : public lgfx::LGFX_Device {
  CydPanel panel;
  lgfx::Bus_SPI bus;
 public:
  CydDisplay() {
    auto b=bus.config(); b.spi_host=HSPI_HOST; b.spi_mode=0;
    b.freq_write=10000000; b.freq_read=1000000; b.spi_3wire=false;
    b.use_lock=true; b.pin_sclk=14; b.pin_mosi=13; b.pin_miso=12; b.pin_dc=2;
    bus.config(b); panel.setBus(&bus);
    auto p=panel.config(); p.pin_cs=15; p.pin_rst=-1; p.pin_busy=-1;
    p.memory_width=320; p.memory_height=240; p.panel_width=320; p.panel_height=240;
    p.offset_x=0; p.offset_y=0; p.offset_rotation=6; p.readable=true;
    p.invert=false; p.rgb_order=false; p.bus_shared=false;
    panel.config(p); setPanel(&panel);
  }
  void setWriteClock(uint32_t hz) { waitDMA(); bus.setClock(hz); }
};
using TFT_eSprite=lgfx::LGFX_Sprite;
#ifndef TFT_BLACK
#define TFT_BLACK uint16_t(0x0000)
#define TFT_WHITE uint16_t(0xFFFF)
#define TFT_RED uint16_t(0xF800)
#define TFT_GREEN uint16_t(0x07E0)
#define TFT_YELLOW uint16_t(0xFFE0)
#define TFT_CYAN uint16_t(0x07FF)
#define TFT_LIGHTGREY uint16_t(0xD69A)
#define TFT_DARKGREY uint16_t(0x7BEF)
#endif
