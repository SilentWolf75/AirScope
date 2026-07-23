#include "hardware/display.h"

#include "hardware/display_font.h"

LGFX tft;

void displayInit() {
  // Power the backlight on D3 (GPIO 5)
  pinMode(5, OUTPUT);
  digitalWrite(5, HIGH);

  tft.init();
  tft.setRotation(2);
  tft.setBrightness(255);
  tft.setTextWrap(false);
  displayFontInit();
}
