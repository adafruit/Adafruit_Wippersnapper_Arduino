/*!
 * @file src/components/display/drivers/dispDrvQuadAlphaNum.h
 *
 * Device driver for Quad Alphanumeric Displays w/I2C Backpack
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell for Adafruit Industries 2025
 *
 * MIT license, all text here must be included in any redistribution.
 *
 */

#ifndef WS_DISP_DRV_QUAD_ALPHANUM_H
#define WS_DISP_DRV_QUAD_ALPHANUM_H

#include "dispDrvBaseI2c.h"
#include <Adafruit_LEDBackpack.h>
#include <Arduino.h>

/*!
    @brief  Class that provides a driver interface for Quad Alphanumeric
   Displays w/I2C Backpack
*/
class dispDrvQuadAlphaNum : public dispDrvBaseI2c {
public:
  /*!
      @brief    Constructor for a quad alphanumeric display.
      @param    i2c
                The I2C interface.
      @param    sensorAddress
                7-bit device address.
      @param    mux_channel
                The I2C multiplexer channel.
      @param    driver_name
                The name of the driver.
      @param    panel
                The name of the panel.
  */
  dispDrvQuadAlphaNum(TwoWire *i2c, uint16_t sensorAddress,
                      uint32_t mux_channel, const char *driver_name,
                      const char *panel)
      : dispDrvBaseI2c(i2c, sensorAddress, mux_channel, driver_name, panel) {}

  /*!
      @brief    Destructor.
  */
  ~dispDrvQuadAlphaNum() {
    if (_alpha4) {
      if (!_skip_shutdown)
        setPower(false);
      delete _alpha4;
      _alpha4 = nullptr;
    }
  }

  /*!
      @brief    Initializes the quad alphanumeric display and begins I2C.
      @returns  True if initialized successfully, False otherwise.
  */
  bool begin() override {
    _alpha4 = new Adafruit_AlphaNum4();
    bool did_begin = _alpha4->begin(_address, _i2c);
    if (did_begin) {
      _alpha4->setBrightness(_brightness);
    }
    return did_begin;
  }

  /*!
    @brief    Configures a LED backpack.
    @param    brightness
              The brightness of the LED backpack.
    @param    alignment
              The alignment of the LED backpack.
*/
  void ConfigureI2CBackpack(int32_t brightness, uint32_t alignment) override {
    WS_DEBUG_PRINTLN(
        "[i2c] dispDrvQuadAlphaNum::ConfigureI2CBackpack() called");
    if (alignment == LED_BACKPACK_ALIGNMENT_RIGHT) {
      _alignment = LED_BACKPACK_ALIGNMENT_RIGHT;
    } else {
      _alignment = LED_BACKPACK_ALIGNMENT_DEFAULT;
    }
    _brightness = brightness;
    WS_DEBUG_PRINTLN("[i2c] dispDrvQuadAlphaNum::configured");
  }

  /*!
      @brief    Sets the brightness of the LED backpack.
      @param    b
                  The brightness value, from 0 (off) to 15 (full brightness).
  */
  void SetLedBackpackBrightness(uint8_t b) override {
    if (_alpha4 == nullptr) {
      return;
    }
    _alpha4->setBrightness(b);
  }

  /*!
      @brief    Turns the quad alphanumeric display on or off. The LEDs are
                driven by the HT16K33 backpack, not a backlight pin, so this
                overrides the base class backlight pin handling. The HT16K33
                keeps its display RAM while off, so turning it back on
                restores the last message.
      @param    on
                  True to turn the display on, False to turn it off.
  */
  void setPower(bool on) override {
    if (_alpha4 == nullptr)
      return;
    _alpha4->setDisplayState(on);
  }

  /*!
      @brief    Writes a message to the quad alphanumeric display.
      @param    message
                  The message to be displayed.
  */
  void WriteMessage(const char *message) override {
    if (_alpha4 == nullptr || message == nullptr) {
      return;
    }
    // Clear before writing
    _alpha4->clear();

    // Calculate the total message length
    size_t msg_len = strlen(message);

    // Count all characters but excluding decimal points as they are part of the
    // "segment"
    int char_count = 0;
    for (size_t i = 0; i < msg_len && char_count < LED_MAX_CHARS; i++) {
      if (message[i] != '.') {
        char_count++;
      }
    }

    // Set the starting position based on alignment
    int pos_start;
    if (_alignment == LED_BACKPACK_ALIGNMENT_LEFT) {
      pos_start = 0; // start at the leftmost position
    } else {
      pos_start = LED_MAX_CHARS - char_count; // start at the rightmost position
    }

    // Write to the display's buffer
    int cur_idx = pos_start;
    for (size_t i = 0; i < msg_len && cur_idx < LED_MAX_CHARS; i++) {
      char ch = message[i];

      if (ch == '.') {
        // If the previous character has already been processed (or we're at the
        // start of the message), we need to show the decimal as a character
        if (i == 0 || message[i - 1] == '.') {
          _alpha4->writeDigitAscii(cur_idx, ch, false);
          cur_idx++;
        } else {
          // Set decimal on an already written character
          _alpha4->writeDigitAscii(cur_idx - 1, message[i - 1], true);
        }
        continue;
      }

      // Perform a look-ahead for the decimal
      bool display_dot = (i + 1 < msg_len && message[i + 1] == '.');

      // Write the character to the display buffer
      _alpha4->writeDigitAscii(cur_idx, ch, display_dot);
      cur_idx++;
    }

    // Issue the buffered data in RAM to the display
    _alpha4->writeDisplay();
  }

  /*!
      @brief    Writes a floating point value to the quad alphanumeric display.
      @param    value
                  The value to be displayed. Only the first four digits are
      displayed.
  */
  void WriteValue(float value) override {
    char message[8 + 1];
    snprintf(message, sizeof(message), "%.3f", value);
    WriteMessage(message);
  }

  /*!
      @brief    Writes an integer value to the quad alphanumeric display.
      @param    value
                  The value to be displayed. Only the first four digits are
      displayed.
  */
  void WriteValue(int32_t value) override {
    char message[LED_MAX_CHARS + 1];
    snprintf(message, sizeof(message), "%ld", value);
    WriteMessage(message);
  }

protected:
  Adafruit_AlphaNum4 *_alpha4 =
      nullptr;         ///< ptr to a 4-digit alphanumeric display object
  int32_t _brightness; ///< Brightness of the LED backpack, from 0 (off) to 15
                       ///< (full brightness)
  uint32_t _alignment =
      LED_BACKPACK_ALIGNMENT_DEFAULT; ///< Determines L/R alignment of the
                                      ///< message displayed
};

#endif // WS_DISP_DRV_QUAD_ALPHANUM_H
