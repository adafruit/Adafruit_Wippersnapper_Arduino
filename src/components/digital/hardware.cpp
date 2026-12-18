/*!
 * @file src/components/digital/hardware.cpp
 *
 * Hardware driver for the digital.proto API
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2026 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#include "hardware.h"

/*!
    @brief  DigitalHardware constructor
    @param  pin_num       The pin number.
    @param  direction     The pin's direction.
    @param  sample_mode   The pin's sample mode.
    @param  initial_value The pin's initial value.
    @param  period        The pin's period in milliseconds.
    @param  expander_drv  Pointer to expander driver, or nullptr.
    @param  is_inverted   True if the pin's logic is active-low (inverted).
*/
DigitalHardware::DigitalHardware(uint8_t pin_num,
                                 ws_digital_Direction direction,
                                 ws_digital_SampleMode sample_mode,
                                 bool initial_value, ulong period,
                                 ExpanderHardware *expander_drv,
                                 bool is_inverted)
    : _pin_num(pin_num), _direction(direction), _sample_mode(sample_mode),
      _value(initial_value), _prv_value(initial_value), _first_read(true),
      _is_inverted(is_inverted), _period(period), _prv_time(0),
      _did_read_send(false), _expander_drv(expander_drv) {
  SetMode();
}

/*!
    @brief  DigitalHardware destructor. Resets pin to floating INPUT state.
*/
DigitalHardware::~DigitalHardware() {
  bool has_expander = (_expander_drv != nullptr);

  if (!has_expander) {
    digitalWrite(_pin_num, LOW);
    pinMode(_pin_num, INPUT);
  } else {
    _expander_drv->digitalWrite(_pin_num, LOW);
    _expander_drv->pinMode(_pin_num, INPUT);
  }

  if (IsStatusLEDPin())
    initStatusLED();
}

/*!
    @brief  Converts a logical pin value to the electrical level to drive.
            The digital.proto `is_inverted` field marks active-low pins
            (e.g. an LED wired to VCC): IO always speaks in logical values,
            so inverted pins must drive the opposite electrical level.
    @param  logical_value  The logical value from the broker's perspective.
    @return HIGH or LOW, the electrical level to apply to the pin.
*/
uint8_t DigitalHardware::GetElectricalLevel(bool logical_value) {
  bool level = logical_value;
  if (_is_inverted)
    level = !logical_value;
  if (level)
    return HIGH;
  return LOW;
}

/*!
    @brief  Configures the pin's mode based on its direction.
    @return True if the pin was successfully configured.
*/
bool DigitalHardware::SetMode() {
  if (IsStatusLEDPin())
    ReleaseStatusPixel();

  bool has_expander = (_expander_drv != nullptr);

  if (_direction == ws_digital_Direction_D_OUTPUT) {
    uint8_t level = GetElectricalLevel(_value);
    if (!has_expander) {
      pinMode(_pin_num, OUTPUT);
      digitalWrite(_pin_num, level);
#if defined(ARDUINO_ESP8266_ADAFRUIT_HUZZAH)
      if (level == LOW)
        digitalWrite(_pin_num, HIGH);
#endif
    } else {
      _expander_drv->pinMode(_pin_num, OUTPUT);
      _expander_drv->digitalWrite(_pin_num, level);
    }
  } else {
    uint8_t mode;
    if (!GetInputMode(_direction, mode))
      return false;
    if (!has_expander) {
      pinMode(_pin_num, mode);
    } else {
      _expander_drv->pinMode(_pin_num, mode);
    }
  }
  return true;
}

/*!
    @brief  Checks whether this platform can set up a pin for an input
            direction (e.g. ESP8266 has no pull-down).
    @param  direction  D_INPUT, D_INPUT_PULL_UP or D_INPUT_PULL_DOWN.
    @return True if the direction is supported, else False.
*/
bool DigitalHardware::IsInputModeSupported(ws_digital_Direction direction) {
  uint8_t mode;
  return GetInputMode(direction, mode);
}

/*!
    @brief  Resolves the pinMode() value for an input direction.
    @note   Which pins have pull resistors comes from the board and expander
            definitions (hasPullup/hasPulldown), which the broker uses to
            filter pins; it isn't checked again here.
    @note   INPUT_PULLDOWN is a macro on cores that have it (ESP32, SAMD)
            and a PinMode enum value on ArduinoCore-API cores
            (arduino-pico), which define ARDUINO_API_VERSION. Elsewhere
            (ESP8266) a pull-down is rejected. This only holds while no
            header included here pulls in Adafruit_seesaw.h, which #defines
            its own INPUT_PULLDOWN fallback (see drv_seesaw.h).
    @note   RP2350 chip revisions before A4 have a pull-down erratum (E9)
            that can latch the pin high.
    @param  direction  D_INPUT, D_INPUT_PULL_UP or D_INPUT_PULL_DOWN.
    @param  mode       Out: the pinMode() value to use. Left unchanged if
                       the direction isn't supported.
    @return True if this platform supports the direction, else False.
*/
bool DigitalHardware::GetInputMode(ws_digital_Direction direction,
                                   uint8_t &mode) {
  if (direction == ws_digital_Direction_D_INPUT) {
    mode = INPUT;
  } else if (direction == ws_digital_Direction_D_INPUT_PULL_UP) {
    mode = INPUT_PULLUP;
  } else if (direction == ws_digital_Direction_D_INPUT_PULL_DOWN) {
#if defined(INPUT_PULLDOWN) || defined(ARDUINO_API_VERSION)
    mode = INPUT_PULLDOWN;
#else
    return false;
#endif
  } else {
    return false;
  }
  return true;
}

/*!
    @brief  Writes a value to the pin and updates internal state.
    @param  value  The value to write.
*/
void DigitalHardware::Write(bool value) {
  if (_value == value)
    return;

  uint8_t level = GetElectricalLevel(value);
  if (_expander_drv != nullptr) {
    _expander_drv->digitalWrite(_pin_num, level);
  } else {
    digitalWrite(_pin_num, level);
  }
  _value = value;
}

/*!
    @brief  Reads the pin's current value from hardware and updates
            internal state.
    @return The pin's current value.
*/
bool DigitalHardware::ReadValue() {
  bool raw;
  if (_expander_drv != nullptr) {
    raw = _expander_drv->digitalRead(_pin_num);
  } else {
    raw = digitalRead(_pin_num);
  }

  _value = GetLogicalValue(raw);
  return _value;
}

/*!
    @brief  Converts an electrical level to the logical value IO speaks in:
            is_inverted (active-low) pins read as the opposite of their
            electrical level.
    @param  level  The pin's electrical level, True for HIGH.
    @return The logical value.
*/
bool DigitalHardware::GetLogicalValue(bool level) const {
  if (_is_inverted)
    return !level;
  return level;
}

/*!
    @brief  Checks if the pin's value has changed since last check.
    @return True if the value changed.
*/
bool DigitalHardware::CheckEvent() {
  ReadValue();

  // First read after add: _prv_value was only a guess (the Add's
  // initial_value), so we cannot infer a real transition from it. Comparing
  // against the guess either suppressed the initial report entirely (guess
  // happened to match the real state, IO never learns the pin's value) or
  // fabricated a transition that never happened. Seed the baseline from this
  // read and report it as the pin's initial state instead.
  if (_first_read) {
    _first_read = false;
    _prv_value = _value;
    return true;
  }

  // Has the value changed since the last time we checked?
  if (_value == _prv_value)
    return false;
  _prv_value = _value;
  return true;
}

/*!
    @brief  Checks if the pin's timer has expired and reads the value.
    @return True if the timer expired.
*/
bool DigitalHardware::CheckTimer() {
  ulong cur_time = millis();
  if (!IsPinTimerExpired(cur_time))
    return false;

  _prv_time = cur_time;
  ReadValue();
  return true;
}

/*!
    @brief  Checks if the pin's timer has expired.
    @param  cur_time  The current time in milliseconds.
    @return True if the timer has expired.
*/
bool DigitalHardware::IsPinTimerExpired(ulong cur_time) {
  return cur_time - _prv_time > _period;
}

/*!
    @brief  Gets the pin's number.
    @return The pin's number.
*/
uint8_t DigitalHardware::GetPinNum() const { return _pin_num; }

/*!
    @brief  Gets the pin's current value.
    @return The pin's current value.
*/
bool DigitalHardware::GetPinValue() const { return _value; }

/*!
    @brief  Gets the pin's direction.
    @return The pin's direction.
*/
ws_digital_Direction DigitalHardware::GetDirection() const {
  return _direction;
}

/*!
    @brief  Gets the pin's internal pull resistor direction.
    @return D_INPUT_PULL_UP or D_INPUT_PULL_DOWN if the pin has an internal
            pull resistor enabled, D_INPUT otherwise (no pull).
*/
ws_digital_Direction DigitalHardware::getPullDirection() const {
  if (_direction == ws_digital_Direction_D_INPUT_PULL_UP ||
      _direction == ws_digital_Direction_D_INPUT_PULL_DOWN) {
    return _direction;
  }
  return ws_digital_Direction_D_INPUT;
}

/*!
    @brief  Gets the pin's sample mode.
    @return The pin's sample mode.
*/
ws_digital_SampleMode DigitalHardware::GetSampleMode() const {
  return _sample_mode;
}

/*!
    @brief  Gets the expander driver, or nullptr for native pins.
    @return Pointer to the expander driver, or nullptr.
*/
ExpanderHardware *DigitalHardware::GetExpanderDriver() const {
  return _expander_drv;
}

/*!
    @brief  Gets whether the last read was sent to IO.
    @returns  True if the last read was sent successfully, False otherwise.
*/
bool DigitalHardware::DidReadSend() const { return _did_read_send; }

/*!
    @brief  Marks that a pin value has been sent to IO. CheckEvent() compares
            against it from now on, so an event pin doesn't report a value IO
            already has, or miss a change since a sleep cycle's forced read.
    @param  value  The logical value that was sent.
*/
void DigitalHardware::MarkSent(bool value) {
  _did_read_send = true;
  _prv_value = value;
  _first_read = false;
}

/*!
    @brief  Resets the pin's did_read_send flag to false.
*/
void DigitalHardware::ResetSendFlag() { _did_read_send = false; }

/*!
    @brief  Checks if this pin is the status LED pin.
    @return True if this pin is the status LED pin.
*/
bool DigitalHardware::IsStatusLEDPin() const {
#ifdef STATUS_LED_PIN
  return _pin_num == STATUS_LED_PIN;
#endif
  return false;
}
