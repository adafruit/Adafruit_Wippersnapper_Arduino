/*!
 * @file Wippersnapper_StatusLED.cpp
 *
 * Interfaces for the Wippersnapper status indicator LED/NeoPixel/Dotstar/RGB
 * LED.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2020-2022 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#include "Wippersnapper_StatusLED.h"
#include "wippersnapper.h"

extern wippersnapper *Ws;
#ifdef USE_STATUS_NEOPIXEL
Adafruit_NeoPixel *statusPixel = new Adafruit_NeoPixel(
    STATUS_NEOPIXEL_NUM, STATUS_NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);
#endif

#ifdef USE_STATUS_DOTSTAR
Adafruit_DotStar *statusPixelDotStar = new Adafruit_DotStar(
    STATUS_DOTSTAR_NUM, STATUS_DOTSTAR_PIN_DATA, STATUS_DOTSTAR_PIN_CLK,
    STATUS_DOTSTAR_DEFAULT_COLOR_ORDER);
#endif

/*!
    @brief    Initializes board-specific status LED pixel
*/
void initStatusLED() {
#ifdef USE_STATUS_NEOPIXEL
  if (Ws->lockStatusNeoPixelV2 == false) {
#if defined(NEOPIXEL_I2C_POWER)
    pinMode(NEOPIXEL_I2C_POWER, OUTPUT);
    digitalWrite(NEOPIXEL_I2C_POWER, HIGH);
#elif defined(NEOPIXEL_POWER)
    pinMode(NEOPIXEL_POWER, OUTPUT);
// turn NeoPixel power pin on
#ifndef ARDUINO_MAGTAG29_ESP32S2
    digitalWrite(NEOPIXEL_POWER, HIGH);
#else
    digitalWrite(NEOPIXEL_POWER, LOW);
#endif
#endif
    statusPixel = new Adafruit_NeoPixel(
        STATUS_NEOPIXEL_NUM, STATUS_NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);
    statusPixel->begin();
    statusPixel->show(); // turn OFF all pixels
    Ws->lockStatusNeoPixelV2 = true;
  }
#endif

#ifdef USE_STATUS_DOTSTAR
  if (Ws->lockStatusDotStarV2 == false) {
#ifdef STATUS_DOTSTAR_COLOR_ORDER
    // Board requires a non-default color order in the constructor
    statusPixelDotStar = new Adafruit_DotStar(
        STATUS_DOTSTAR_NUM, STATUS_DOTSTAR_PIN_DATA, STATUS_DOTSTAR_PIN_CLK,
        STATUS_DOTSTAR_COLOR_ORDER);
#else
    statusPixelDotStar = new Adafruit_DotStar(
        STATUS_DOTSTAR_NUM, STATUS_DOTSTAR_PIN_DATA, STATUS_DOTSTAR_PIN_CLK,
        STATUS_DOTSTAR_DEFAULT_COLOR_ORDER);
#endif
    statusPixelDotStar->begin();
    statusPixelDotStar->show(); // turn OFF all pixels
    Ws->lockStatusDotStarV2 = true;
  }
#endif

#ifdef USE_STATUS_LED
  pinMode(STATUS_LED_PIN, OUTPUT);

// Turn off LED initially
#if defined(ARDUINO_ESP8266_ADAFRUIT_HUZZAH)
  analogWrite(STATUS_LED_PIN, 255);
#elif defined(ARDUINO_ARCH_ESP32)
  // Ws->_pwmComponent->attach(STATUS_LED_PIN, LEDC_BASE_FREQ,
  // LEDC_TIMER_12_BIT); Ws->_pwmComponent->writeDutyCycle(STATUS_LED_PIN, 0);
  // // turn OFF
#elif defined(ARDUINO_RASPBERRY_PI_PICO_W)
  digitalWrite(STATUS_LED_PIN, 0);
#else
  analogWrite(STATUS_LED_PIN, 0);
#endif

  Ws->lockStatusLEDV2 = true; // set global pin "lock" flag
#endif
}

/*!
    @brief    De-initializes the status LED and releases pin.
*/
void ReleaseStatusPixel() {
#ifdef USE_STATUS_NEOPIXEL
  if (statusPixel != nullptr) {
    delete statusPixel;
    statusPixel = nullptr;
  }
  Ws->lockStatusNeoPixelV2 = false; // unlock
#endif

#ifdef USE_STATUS_DOTSTAR
  if (statusPixelDotStar != nullptr) {
    delete statusPixelDotStar;
    statusPixelDotStar = nullptr;
  }
  Ws->lockStatusDotStarV2 = false; // unlock
#endif

#ifdef USE_STATUS_LED
  digitalWrite(STATUS_LED_PIN, 0); // turn off
  pinMode(STATUS_LED_PIN,
          INPUT);              // "release" for use by setting to input (hi-z)
  Ws->lockStatusLEDV2 = false; // un-set global pin "lock" flag
#endif
}

/*!
    @brief    Sets the status pixel's brightness
    @param    brightness
              Desired pixel brightness, from 0.0 (0%) to 1.0 (100%).
*/
void setStatusLEDBrightness(float brightness) {
  // Clamp brightness between 0.0-1.0 (0% to 100%)
  if (brightness > 1.0)
    brightness = 1.0;
  if (brightness < 0.0)
    brightness = 0.0;
  Ws->status_pixel_brightnessV2 = brightness;
}

/*!
    @brief    Sets a status RGB LED's color
    @param    color
              Desired RGB color.
*/
void setStatusLEDColor(uint32_t color) {
#ifdef USE_STATUS_NEOPIXEL
  if (!Ws->lockStatusNeoPixelV2)
    return; // status pixel is in-use elsewhere

  uint8_t red = (color >> 16) & 0xff;  // red
  uint8_t green = (color >> 8) & 0xff; // green
  uint8_t blue = color & 0xff;         // blue
  // map() the Ws->status_pixel_brightnessV2
  int brightness = Ws->status_pixel_brightnessV2 * 255.0;
  // flood all neopixels
  for (int i = 0; i < STATUS_NEOPIXEL_NUM; i++) {
    statusPixel->setPixelColor(i, brightness * red / 255,
                               brightness * green / 255,
                               brightness * blue / 255);
  }
  statusPixel->show();
#endif

#ifdef USE_STATUS_DOTSTAR
  if (!Ws->lockStatusDotStarV2)
    return; // status pixel is in-use elsewhere

  uint8_t red = (color >> 16) & 0xff;  // red
  uint8_t green = (color >> 8) & 0xff; // green
  uint8_t blue = color & 0xff;         // blue
  // map() the Ws->status_pixel_brightnessV2
  int brightness = Ws->status_pixel_brightnessV2 * 255.0;
  // flood all dotstar pixels
  for (int i = 0; i < STATUS_DOTSTAR_NUM; i++) {
    statusPixelDotStar->setPixelColor(i, brightness * red / 255,
                                      brightness * green / 255,
                                      brightness * blue / 255);
  }
  statusPixelDotStar->show();
#endif

#ifdef USE_STATUS_LED
  if (!Ws->lockStatusLEDV2)
    return; // status pixel is in-use elsewhere
#ifdef ARDUINO_RASPBERRY_PI_PICO_W
  digitalWrite(STATUS_LED_PIN, color > 0);
#else
/*   if (color != WS_COLOR_RGB32_BLACK)
    Ws->_pwmComponent->writeDutyCycle(
        STATUS_LED_PIN, map(Ws->status_pixel_brightnessV2, 0.0, 1.0, 0, 1023));
  else
    Ws->_pwmComponent->writeDutyCycle(STATUS_LED_PIN, 0); */
#endif
#endif
}

/*!
    @brief    Sets a status RGB LED's color
    @param    color
              Desired RGB color.
    @param    brightness
              Brightness level, as an integer
*/
void setStatusLEDColor(uint32_t color, int brightness) {
#ifdef USE_STATUS_NEOPIXEL
  if (!Ws->lockStatusNeoPixelV2)
    return; // status pixel is in-use elsewhere

  // parse out the color elements
  uint8_t red = (color >> 16) & 0xff;  // red
  uint8_t green = (color >> 8) & 0xff; // green
  uint8_t blue = color & 0xff;         // blue
  // flood all neopixels
  for (int i = 0; i < STATUS_NEOPIXEL_NUM; i++) {
    statusPixel->setPixelColor(i, brightness * red / 255,
                               brightness * green / 255,
                               brightness * blue / 255);
  }
  statusPixel->show();
#endif

#ifdef USE_STATUS_DOTSTAR
  if (!Ws->lockStatusDotStarV2)
    return; // status pixel is in-use elsewhere

  uint8_t red = (color >> 16) & 0xff;  // red
  uint8_t green = (color >> 8) & 0xff; // green
  uint8_t blue = color & 0xff;         // blue
  // flood all dotstar pixels
  for (int i = 0; i < STATUS_DOTSTAR_NUM; i++) {
    statusPixelDotStar->setPixelColor(i, brightness * red / 255,
                                      brightness * green / 255,
                                      brightness * blue / 255);
  }
  statusPixelDotStar->show();
#endif

#ifdef USE_STATUS_LED
  if (!Ws->lockStatusLEDV2)
    return;

#ifdef ARDUINO_RASPBERRY_PI_PICO_W
  digitalWrite(STATUS_LED_PIN, color > 0);
#else
  if (color != WS_COLOR_RGB32_BLACK) {
    // re-map for pixel as a LED
    int pulseWidth = map(brightness, 0, 255, 0, 1023);
    // Ws->_pwmComponent->writeDutyCycle(STATUS_LED_PIN, pulseWidth);
  } else {
    // Ws->_pwmComponent->writeDutyCycle(STATUS_LED_PIN, 0);
  }
#endif
#endif
}

/*!
    @brief   Retrieve the pin number used for NeoPixel data output. Valid even
             while the status pixel is released (statusPixel is nullptr).
    @return  Arduino pin number (-2 if not set).
*/
int16_t getStatusNeoPixelPin() {
#ifdef USE_STATUS_NEOPIXEL
  return STATUS_NEOPIXEL_PIN;
#endif
  return -2;
}

/*!
    @brief   Retrieve the pin number used for DotStar data output.
    @return  Arduino pin number (-2 if not set).
*/
int16_t getStatusDotStarDataPin() {
#ifdef USE_STATUS_DOTSTAR
  return STATUS_DOTSTAR_PIN_DATA;
#endif
  return -2;
}

/*!
    @brief    Fades the status LED.
    @param    color
              The specific color to fade the status LED.
    @param    numFades
              The amount of time to fade/pulse the status LED.
*/
void statusLEDFade(uint32_t color, int numFades = 3) {
  // don't fade if our pixel is off
  if (Ws->status_pixel_brightnessV2 == 0.0)
    return;

  // pulse `numFades` times
  for (int i = 0; i < numFades; i++) {
    // fade up
    for (int i = 0; i <= 255; i += 5) {
      setStatusLEDColor(color, i);
      delay(10);
    }
    // fade down
    for (int i = 0; i >= 255; i -= 5) {
      setStatusLEDColor(color, i);
      delay(10);
    }
  }

// Turn status LED off
#if not defined(ARDUINO_ESP8266_ADAFRUIT_HUZZAH)
  setStatusLEDColor(WS_COLOR_RGB32_BLACK);
#else
  // The Adafruit Feather ESP8266's built-in LED is reverse wired
  setStatusLEDColor(WS_COLOR_RGB32_BLACK ^ 1);
#endif
}

/*!
    @brief    Briefly flashes the status LED green to indicate the board
              is connected and running the app loop, then turns it off.
    @param    durationMs
              How long the LED stays lit, in milliseconds.
*/
void statusLEDFlashConnected(int durationMs) {
  setStatusLEDColor(LED_CONNECTED);
  delay(durationMs);
  setStatusLEDColor(WS_COLOR_RGB32_BLACK);
}

/*!
    @brief    Converts the a ws_led_status_t status state to color.
    @param    statusState
              Hardware's status state.
    @return   Color as a uint32_t
*/
uint32_t ledStatusStateToColor(ws_led_status_t statusState) {
  uint32_t ledColor;
  switch (statusState) {
  case WS_LED_STATUS_HEARTBEAT:
    ledColor = WS_COLOR_RGB32_GREEN;
    break;
  case WS_LED_STATUS_ERROR_RUNTIME:
    ledColor = WS_COLOR_RGB32_RED;
    break;
  case WS_LED_STATUS_WIFI_CONNECTING:
    ledColor = WS_COLOR_RGB32_AMBER;
    break;
  case WS_LED_STATUS_MQTT_CONNECTING:
    ledColor = WS_COLOR_RGB32_BLUE;
    break;
  case WS_LED_STATUS_WAITING_FOR_REG_MSG:
    ledColor = WS_COLOR_RGB32_PINK;
    break;
  case WS_LED_STATUS_FS_WRITE:
    ledColor = WS_COLOR_RGB32_YELLOW;
    break;
  default:
    ledColor = WS_COLOR_RGB32_BLACK;
    break;
  }
  return ledColor;
}

/*!
    @brief    Sets the status LED to a specific color depending on
              the hardware's state.
    @param    statusState
              Hardware's status state.
*/
void statusLEDSolid(ws_led_status_t statusState = WS_LED_STATUS_ERROR_RUNTIME) {
#ifdef USE_STATUS_LED
  if (!Ws->lockStatusLEDV2)
    return;
#endif

#ifdef USE_STATUS_NEOPIXEL
  if (!Ws->lockStatusNeoPixelV2)
    return; // status pixel is in-use elsewhere
#endif

  uint32_t ledColor = ledStatusStateToColor(statusState);
  setStatusLEDColor(ledColor);
}

/*!
    @brief    Blinks a status LED a specific color depending on
              the hardware's state.
    @param    statusState
              Hardware's status state.
    @param    blink_num
              Number of times to blink the LED.
*/
void statusLEDBlink(ws_led_status_t statusState, int blink_num) {
#ifdef USE_STATUS_LED
  if (!Ws->lockStatusLEDV2)
    return;
#endif

#ifdef USE_STATUS_NEOPIXEL
  if (!Ws->lockStatusNeoPixelV2)
    return; // status pixel is in-use elsewhere
#endif

  // set number of times to blink
  int blinkNum = blink_num;
  // set blink color
  uint32_t ledColor = ledStatusStateToColor(statusState);

  while (blink_num > 0) {
    setStatusLEDColor(ledColor);
    delay(100);
#if defined(ARDUINO_ESP8266_ADAFRUIT_HUZZAH)
    // The Adafruit Feather ESP8266's built-in LED is reverse wired
    setStatusLEDColor(WS_COLOR_RGB32_BLACK ^ 1);
#else
    setStatusLEDColor(WS_COLOR_RGB32_BLACK);
#endif
    delay(100);
    blink_num--;
  }
}