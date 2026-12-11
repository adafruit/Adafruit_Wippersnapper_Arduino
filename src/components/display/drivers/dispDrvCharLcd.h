/*!
 * @file src/components/display/drivers/dispDrvCharLcd.h
 *
 * Device driver for I2C Character LCDs (HD44780)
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

#ifndef WS_DISP_DRV_CHAR_LCD_H
#define WS_DISP_DRV_CHAR_LCD_H

#include "dispDrvBaseI2c.h"
#include <Adafruit_LiquidCrystal.h>
#include <Arduino.h>

/*!
    @brief  Class that provides a driver interface for a lcd character display.
            This class is a wrapper around the Adafruit_LiquidCrystal library.
*/
class dispDrvCharLcd : public dispDrvBaseI2c {
public:
  /*!
      @brief    Constructor for a lcd character display.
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
  dispDrvCharLcd(TwoWire *i2c, uint16_t sensorAddress, uint32_t mux_channel,
                 const char *driver_name, const char *panel)
      : dispDrvBaseI2c(i2c, sensorAddress, mux_channel, driver_name, panel) {}

  /*!
      @brief    Destructor.
  */
  ~dispDrvCharLcd() {
    if (_lcd) {
      if (!_skip_shutdown)
        setPower(false);
      delete _lcd;
      _lcd = nullptr;
    }
  }

  /*!
      @brief    Initializes an I2C character LCD and begins I2C communication.
      @returns  True if initialized successfully, False otherwise.
  */
  bool begin() override {
    _lcd = new Adafruit_LiquidCrystal(_address, _i2c);
    bool did_begin = _lcd->begin(_cols, _rows);
    if (did_begin && _enable_backlight) {
      _lcd->setBacklight(HIGH);
    }
    return did_begin;
  }

  /*!
      @brief    Configures the LCD's size and backlight.
      @note     MUST be called prior to begin() to configure the LCD's size
      @param   rows
                The number of rows in the LCD.
      @param   cols
              The number of columns in the LCD.
      @param   enable_backlight
              True if the backlight is enabled, False otherwise.
  */
  void ConfigureCharLcd(uint32_t rows, uint32_t cols,
                        bool enable_backlight) override {
    _rows = rows;
    _cols = cols;
    _enable_backlight = enable_backlight;
  }

  /*!
       @brief    Enables or disables the backlight on a character LCD.
       @param    enable_backlight
                   True to enable the backlight, False to disable it.
 */
  void EnableBackLightCharLCD(bool enable_backlight) override {
    if (_lcd == nullptr)
      return;
    if (enable_backlight) {
      _lcd->setBacklight(HIGH);
    } else {
      _lcd->setBacklight(LOW);
    }
    _enable_backlight = enable_backlight;
  }

  /*!
      @brief    Turns the character LCD on or off. The backlight is on the
                I2C backpack, not a GPIO pin, so this overrides the base
                class backlight pin handling. The LCD keeps its text while
                off, so turning it back on restores the last message.
      @param    on
                  True to turn the LCD on, False to turn it off.
  */
  void setPower(bool on) override {
    if (_lcd == nullptr)
      return;
    if (on) {
      _lcd->display();
      if (_enable_backlight)
        _lcd->setBacklight(HIGH);
    } else {
      _lcd->noDisplay();
      _lcd->setBacklight(LOW);
    }
  }

  /*!
      @brief    Writes a message to the LCD.
      @param    message
                The message to be displayed.
  */
  void WriteMessage(const char *message) override {
    if (_lcd == nullptr)
      return;

    // Before writing, let's clear the display
    _lcd->clear();

    size_t message_length = strlen(message);
    size_t cur_idx = 0; // Current index in the message

    // Write each row until it hits: \n, or the end of the message, or the last
    // column/row position
    for (int cur_row = 0; cur_row < _rows && cur_idx < message_length;
         cur_row++) {
      // Write each row out at the beginning of the row
      _lcd->setCursor(0, cur_row);
      for (int cur_col = 0; cur_col < _cols && cur_idx < message_length;
           cur_col++) {
        char parsed_char = 0;
        bool is_newline = false;
        if (parseWriteToken(message, message_length, cur_idx, parsed_char,
                            is_newline, char(0xDF))) {
          if (is_newline) {
            cur_idx++;
            break;
          }
          _lcd->write(parsed_char);
          cur_idx++;
          continue;
        }

        _lcd->write(message[cur_idx]);
        cur_idx++;
      }
    }
  }

protected:
  Adafruit_LiquidCrystal *_lcd =
      nullptr;            ///< Pointer to the Adafruit_LiquidCrystal object
  uint8_t _rows;          ///< Number of rows in the display
  uint8_t _cols;          ///< Number of columns in the display
  bool _enable_backlight; ///< Flag to enable/disable backlight
};

#endif // WS_DISP_DRV_CHAR_LCD_H
