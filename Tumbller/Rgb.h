#include "Adafruit_NeoPixel.h"

class RGB : public Adafruit_NeoPixel
{
public:
  RGB() : Adafruit_NeoPixel(NUMPIXELS, RGB_PIN, NEO_GRB + NEO_KHZ800) {}
  uint32_t led_rgb_new[NUMPIXELS];
  uint32_t led_rgb_old[NUMPIXELS];
  int brightness = 50;

  void initialize()
  {
    begin();
    setBrightness(brightness);
    show();
  }
  enum LIGHTS // one bit per LED
  {
    ALL = 0x0F,
    FRONT = 0x0C,
    BACK = 0x03,
    LEFT = 0x06,
    RIGHT = 0x09,
  };
  static const uint32_t RED = 0xFF0000, GREEN = 0x00FF00, BLUE = 0x0000FF, YELLOW = 0xFFFF00;

  // Kept out of line: copied into every caller, the colours took 1.5 KB of flash.
  void __attribute__((noinline)) setLights(unsigned char lights, uint32_t color, bool flash)
  {
    for (unsigned char i = 0; i < NUMPIXELS; i++)
    {
      led_rgb_new[i] = lights & (1 << i) ? color : 0;
      led_rgb_old[i] = flash ? 0 : led_rgb_new[i];
    }
  }
  // Call from loop(): shows the colours, alternating every delay_time ms.
  void blink(unsigned long delay_time)
  {
    if ((millis() - previous_millis < delay_time) && (delay_flag == 0))
    {
      delay_flag = 1;
      for (size_t i = 0; i < numPixels(); i++)
      {
        setPixelColor(i, led_rgb_new[i]);
      }
      show();
    }
    else if ((millis() - previous_millis < delay_time * 2) && (millis() - previous_millis > delay_time) && (delay_flag == 1))
    {
      delay_flag = 2;
      for (size_t i = 0; i < numPixels(); i++)
      {
        setPixelColor(i, led_rgb_old[i]);
      }
      show();
    }
    else if (millis() - previous_millis >= delay_time * 2)
    {
      delay_flag = 0;
      previous_millis = millis();
    }
  }
  void __attribute__((noinline)) changeBrightness(int value)
  {
    brightness = constrain(value, 0, 255);
    setBrightness(brightness);
    show();
  }
  void lightOff() { setLights(ALL, 0, false); }
  void steady(uint32_t color) { setLights(ALL, color, false); }
  void flash(uint32_t color, unsigned char lights = ALL) { setLights(lights, color, true); }

private:
  unsigned char delay_flag = 0;
  unsigned long previous_millis = 0;
} rgb;
