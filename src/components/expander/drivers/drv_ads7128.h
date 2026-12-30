/*!
 * @file src/components/expander/drivers/drv_ads7128.h
 *
 * Header-only expander driver for the ADS7128 8-channel, 12-bit ADC and
 * GPIO expander. Wraps the Adafruit_ADS7128 library.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Tyeth Gundry 2026 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#ifndef WS_EXPANDER_DRV_ADS7128_H
#define WS_EXPANDER_DRV_ADS7128_H
#include "../hardware.h"
#include <Adafruit_ADS7128.h>

#define ADS7128_RESOLUTION 12 ///< ADC resolution, in bits

/*!
    @brief  Expander driver for the ADS7128 8-channel, 12-bit ADC and GPIO
            expander. Each channel is an analog input, digital input or
            push-pull digital output. The ADS7128 has no internal pull
            resistors, so hasPull() keeps the base class default (none).
*/
class ExpanderADS7128 : public ExpanderHardware {
public:
  /*!
   * @brief Constructor for the ADS7128 expander driver.
   */
  ExpanderADS7128() {}

  /*!
   * @brief Destructor for the ADS7128 expander driver.
   */
  ~ExpanderADS7128() {}

  /*!
   * @brief Initializes the ADS7128 driver with the given I2C address and bus.
   * @param i2c_addr The I2C address of the expander.
   * @param wire The TwoWire I2C bus to use for communication.
   * @return True if initialization was successful, False otherwise.
   */
  bool begin(uint8_t i2c_addr, TwoWire *wire) override {
    _i2c_addr = i2c_addr;
    _analog_mask = 0xFF; // all channels are analog inputs after reset
    return _ads.begin(i2c_addr, wire);
  }

  /*!
   * @brief Sets the mode of a channel. Analog and digital inputs both arrive
   *        as WS_INPUT, so WS_INPUT selects a digital input here and
   *        analogRead() switches its channel to an analog input.
   * @param pin The channel number (0-7).
   * @param mode OUTPUT, or a WS_INPUT* mode from ws_boards.h.
   */
  void pinMode(uint8_t pin, uint8_t mode) override {
    if (pin > 7)
      return;
    ads7128_pin_mode_t ads_mode = ADS7128_INPUT;
    if (mode == OUTPUT)
      ads_mode = ADS7128_OUTPUT;
    if (_ads.pinMode(pin, ads_mode))
      _analog_mask &= ~(1 << pin);
  }

  /*!
   * @brief Writes a digital value to a channel configured as an output.
   * @param pin The channel number (0-7).
   * @param value HIGH or LOW.
   */
  void digitalWrite(uint8_t pin, uint8_t value) override {
    _ads.digitalWrite(pin, value != LOW);
  }

  /*!
   * @brief Reads the digital value of a channel configured as an input.
   * @param pin The channel number (0-7).
   * @return HIGH or LOW.
   */
  uint8_t digitalRead(uint8_t pin) override {
    return _ads.digitalRead(pin) ? HIGH : LOW;
  }

  /*!
   * @brief Reads the raw ADC value from a channel, first switching it to an
   *        analog input if it isn't one already.
   * @param pin The channel number (0-7).
   * @return The raw 12-bit ADC value, or 0 on error.
   */
  uint32_t analogRead(uint8_t pin) override {
    if (pin > 7)
      return 0;
    if (!(_analog_mask & (1 << pin))) {
      if (!_ads.pinMode(pin, ADS7128_ANALOG))
        return 0;
      _analog_mask |= (1 << pin);
    }
    uint16_t value = _ads.analogRead(pin);
    if (value == 0xFFFF) // library error value
      return 0;
    return (uint32_t)value;
  }

  /*!
   * @brief Returns the ADS7128's ADC resolution.
   * @return The ADC resolution, in bits.
   */
  uint8_t getAdcResolution() override { return ADS7128_RESOLUTION; }

private:
  Adafruit_ADS7128 _ads;       ///< Adafruit ADS7128 driver instance
  uint8_t _analog_mask = 0xFF; ///< Bit n set if channel n is an analog input
};

#endif // WS_EXPANDER_DRV_ADS7128_H
