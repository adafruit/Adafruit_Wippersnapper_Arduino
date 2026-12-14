/*!
 * @file src/components/display/drivers/dispDrv7Seg.h
 *
 * Device driver designed specifically to work with the Adafruit LED 7-Segment
 * I2C backpacks:
 * ----> http://www.adafruit.com/products/881
 * ----> http://www.adafruit.com/products/880
 * ----> http://www.adafruit.com/products/879
 * ----> http://www.adafruit.com/products/878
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

#ifndef WS_DISP_DRV_7SEG_H
#define WS_DISP_DRV_7SEG_H

#include "dispDrvBaseI2c.h"
#include <Adafruit_LEDBackpack.h>
#include <Arduino.h>

/*!
    @brief  Class that provides a driver for an Adafruit 7-Segment LED matrix
   w/I2C backpack.
*/
class dispDrv7Seg : public dispDrvBaseI2c {
public:
  /*!
      @brief    Constructor for an Adafruit 7-Segment LED matrix w/I2C backpack.
      @param    i2c
                The I2C interface.
      @param    sensorAddress
                7-bit device address.
      @param    mux_channel
                The I2C multiplexer channel.
      @param    driver_name
                The name of the driver.
      @param    panel
                The panel/variant name.
  */
  dispDrv7Seg(TwoWire *i2c, uint16_t sensorAddress, uint32_t mux_channel,
              const char *driver_name, const char *panel)
      : dispDrvBaseI2c(i2c, sensorAddress, mux_channel, driver_name, panel) {}

  /*!
      @brief    Destructor.
  */
  ~dispDrv7Seg() {
    if (_matrix) {
      if (!_skip_shutdown)
        setPower(false);
      delete _matrix;
      _matrix = nullptr;
    }
  }

  /*!
      @brief    Initializes the 7-segment LED matrix and begins I2C
     communication.
      @returns  True if initialized successfully, False otherwise.
  */
  bool begin() override {
    _matrix = new Adafruit_7segment();
    bool did_begin = _matrix->begin(_address, _i2c);
    if (did_begin) {
      _matrix->setBrightness(_brightness);
    }
    return did_begin;
  }

  /*!
    @brief    Configures the LED matrix's I2C backpack.
    @param    brightness
              The brightness of the i2c backpack (0-15).
    @param    alignment
              The alignment of the i2c backpack's LED matrix (left/right).
*/
  void ConfigureI2CBackpack(int32_t brightness, uint32_t alignment) override {
    if (alignment == LED_BACKPACK_ALIGNMENT_RIGHT) {
      _alignment = LED_BACKPACK_ALIGNMENT_RIGHT;
    } else {
      _alignment = LED_BACKPACK_ALIGNMENT_DEFAULT;
    }

    // Normalize brightness: < 0 to 8 (median), Adafruit_LEDBackpack
    // handles > 15 internally
    if (brightness < 0) {
      brightness = 8;
    }
    _brightness = brightness;
  }

  /*!
      @brief    Sets the brightness of the LED backpack.
      @param    b
                  The brightness value, from 0 (off) to 15 (full brightness).
  */
  void SetLedBackpackBrightness(uint8_t b) override {
    if (_matrix == nullptr) {
      return;
    }
    _matrix->setBrightness(b);
  }

  /*!
      @brief    Turns the 7-segment display on or off. The LEDs are driven by
                the HT16K33 backpack, not a backlight pin, so this overrides
                the base class backlight pin handling. The HT16K33 keeps its
                display RAM while off, so turning it back on restores the last
                message.
      @param    on
                  True to turn the display on, False to turn it off.
  */
  void setPower(bool on) override {
    if (_matrix == nullptr)
      return;
    _matrix->setDisplayState(on);
  }

  /*!
      @brief    Writes the first four characters of a message to the Adafruit
     7-segment LED matrix.
      @param    message
                  The message to be displayed.
  */
  void WriteMessage(const char *message) override {
    if (_matrix == nullptr || message == nullptr) {
      return;
    }

    // Clear before writing
    _matrix->clear();

    // Calculate the number of characters to display
    size_t len_display = min(strlen(message), (size_t)LED_MAX_CHARS);

    // Set the starting position based on alignment
    int pos_start;
    if (_alignment == LED_BACKPACK_ALIGNMENT_LEFT) {
      pos_start = 0; // start at the leftmost position of the display
    } else {
      // Exclude decimal points from the character count because those get
      // displayed on a "special" segment of the LED display
      int seg_chars = 0;
      for (size_t i = 0; i < len_display; i++) {
        if (message[i] != '.') {
          seg_chars++;
        }
      }
      // start at the rightmost position of the display
      pos_start = LED_MAX_CHARS - seg_chars;
    }

    // Write to the display's buffer
    int cur_idx = pos_start;
    for (size_t i = 0; i < len_display; i++) {
      // Skip decimal separators; they are handled as a display flag on the
      // preceding character.
      if (message[i] == '.') {
        continue;
      }

      // skip position 2
      if (cur_idx == 2) {
        cur_idx++;
      }
      // Save the character because if there's a decimal, we need to skip it in
      // the buffer
      char ch = message[i];

      // Look-ahead for a decimal point to attach to the current character
      bool display_dot = false;
      if (i + 1 < len_display && message[i + 1] == '.') {
        display_dot = true;
        i++;
      }

      // Write the character to the display buffer
      _matrix->writeDigitAscii(cur_idx, ch, display_dot);
      cur_idx++;
    }
    // Issue the buffered data in RAM to the display
    _matrix->writeDisplay();
  }

  /*!
      @brief    Writes a floating point value to the Adafruit 7-segment LED
     matrix.
      @param    value
                  The value to be displayed. Only the first four digits are
      displayed.
  */
  void WriteValue(float value) override {
    char message[8 + 1];
    snprintf(message, sizeof(message), "%.5f", value);
    WriteMessage(message);
  }

  /*!
      @brief    Writes an integer value to the Adafruit 7-segment LED matrix.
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
  Adafruit_7segment *_matrix =
      nullptr;         ///< ptr to a 7-segment LED matrix object
  int32_t _brightness; ///< Brightness of the LED backpack, from 0 (off) to 15
                       ///< (full brightness)
  uint32_t _alignment =
      LED_BACKPACK_ALIGNMENT_DEFAULT; ///< Determines L/R alignment of the
                                      ///< message displayed
};

#endif // WS_DISP_DRV_7SEG_H
