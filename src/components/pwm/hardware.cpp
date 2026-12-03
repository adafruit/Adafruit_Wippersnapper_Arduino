/*!
 * @file src/components/pwm/hardware.cpp
 *
 * Hardware for the pwm.proto message.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2025-2026 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#include "hardware.h"

#define UINT_16BIT_MAX                                                         \
  65535u ///< pwm.Write.duty_cycle's full scale (100% duty), a fixed 16 bits

/*!
    @brief  Ctor for PWMHardware
*/
PWMHardware::PWMHardware() { _is_attached = false; }

/*!
    @brief  Dtor for PWMHardware
*/
PWMHardware::~PWMHardware() {
  if (_is_attached)
    detach();
}

/*!
    @brief  The bit depth analogWrite() runs at on cores without ESP32 LEDC,
            set by attach() where the core can change it. The cores' own
            limits: ESP8266 analogWriteRange up to 16 bits (10 keeps its
            software PWM accurate at kHz rates), RP2040/RP2350 12 bits up to
            ~30 kHz at 125 MHz, SAMD maps any width onto its timers. Other
            cores stay at Arduino's 8-bit default.
    @return The analogWrite() bit depth.
*/
#ifndef ARDUINO_ARCH_ESP32
static uint8_t nativePwmBits() {
#if defined(ARDUINO_ARCH_ESP8266)
  return 10;
#elif defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_SAMD)
  return 12;
#else
  return 8;
#endif
}
#endif // ARDUINO_ARCH_ESP32

/*!
    @brief  Scales a 16-bit duty cycle to a backend's range, rounding to
            nearest, in integer maths: 0 gives 0 and 65535 gives full
            exactly, the result never decreases as duty rises, and it is
            within half a step of the ideal. Divides by 65535, not 65536 (a
            >>16 shift would lose 100%). 64-bit maths covers full up to 2^20
            (ESP32 LEDC's deepest timer).
    @param  duty The duty cycle, 0-65535.
    @param  full The backend's count for 100% duty.
    @return duty scaled to 0-full.
*/
static uint32_t scaleDuty16(uint16_t duty, uint32_t full) {
  if (duty == 0)
    return 0;
  if (duty >= UINT_16BIT_MAX)
    return full;

  uint32_t scaled =
      (uint32_t)(((uint64_t)duty * full + UINT_16BIT_MAX / 2) / UINT_16BIT_MAX);
  return scaled > full ? full : scaled;
}

/*!
    @brief  Attach a pin to the PWM hardware
    @param  pin The pin to attach
    @param  frequency The frequency of the PWM signal
    @param  resolution The LEDC timer resolution, in bits, on ESP32. Other
                       cores run at nativePwmBits(): the broker's 16-bit
                       duty cycle is scaled to either.
    @param  is_inverted If true (pwm.Add.is_inverted), the output is
                        active-low: duty d drives 65535 - d, and the pin
                        idles HIGH (logical off) once attached and detached.
    @param  expander_drv Pointer to an expander driver, or nullptr for
                         native pins.
    @return true if the pin was successfully attached, false otherwise
*/
bool PWMHardware::attach(uint8_t pin, uint32_t frequency, uint32_t resolution,
                         bool is_inverted, ExpanderHardware *expander_drv) {
  if (frequency == 0)
    return false;

  bool has_expander = (expander_drv != nullptr);

  // Attach the pin
  if (!has_expander) {
#ifdef ARDUINO_ARCH_ESP32
    _is_attached = ledcAttach(pin, frequency, resolution);
#else
    // NOTE: these cores share one analogWrite() resolution and frequency
    // across all pins, so the last pin attached sets them for every pin
    // (the status LED only analogWrite()s once, at boot, before any attach)
#if defined(ARDUINO_ARCH_ESP8266) || defined(ARDUINO_ARCH_RP2040) ||           \
    defined(ARDUINO_ARCH_SAMD)
    analogWriteResolution(nativePwmBits());
#endif
#if defined(ARDUINO_ARCH_ESP8266) || defined(ARDUINO_ARCH_RP2040)
    if (frequency > 0)
      analogWriteFreq(frequency);
#endif
    _is_attached = true;
#endif
  } else {
    _is_attached = true;
    _expander_drv = expander_drv;
  }

  if (_is_attached) {
    _pin = pin;
    _frequency = frequency;
    _resolution = resolution;
    _is_inverted = is_inverted;
    _duty_cycle = 0;
    // A freshly attached pin idles low, which is "on" for an active-low
    // output: park an inverted pin at logical off until the first write
    if (_is_inverted)
      writeDutyCycle(0);
  }

  return _is_attached;
}

/*!
    @brief  Detaches a PWM pin and frees it for use.
    @return true if the PWM pin was successfully detached, false otherwise.
*/
bool PWMHardware::detach() {
  if (!_is_attached)
    return false;

  bool did_detach = false;
  bool has_expander = (_expander_drv != nullptr);

  // Detach the pin
  if (!has_expander) {
#ifdef ARDUINO_ARCH_ESP32
    did_detach = ledcDetach(_pin);
#else
    // Leave the pin at logical off: HIGH for an active-low output
    digitalWrite(_pin, _is_inverted ? HIGH : LOW);
    did_detach = true;
#endif
  } else {
    // analogWrite needs full-scale 16-bit values; HIGH would only be 1.
    _expander_drv->analogWrite(_pin, _is_inverted ? UINT_16BIT_MAX : 0);
    did_detach = true;
  }

  _is_attached = false; // always mark as false, for tracking
  return did_detach;
}

/*!
    @brief  Dispatches a PWM write message to the appropriate method.
    @param  msg The PWM write message containing the payload type and value.
    @return true if the write was successful, false otherwise.
*/
bool PWMHardware::write(ws_pwm_Write *msg) {
  if (msg->which_payload == ws_pwm_Write_duty_cycle_tag) {
    return writeDutyCycle(msg->payload.duty_cycle);
  } else if (msg->which_payload == ws_pwm_Write_frequency_tag) {
    return writeTone(msg->payload.frequency) == msg->payload.frequency;
  }
  WS_DEBUG_PRINTLN("[pwm] Error: Invalid payload type!");
  return false;
}

/*!
    @brief  Writes a duty cycle to a PWM pin, scaled from the broker's fixed
            16-bit range to the pin's hardware range (adafruit/
            Adafruit_Wippersnapper_Arduino#1188): ESP32 LEDC 0 to 2^N
            (2^N is 100% and arduino-esp32 3.3.x treats 2^N−1 as "full on"),
            other cores 0 to 2^nativePwmBits()-1, an expander's 16-bit PWM
            unscaled.
    @param  duty The duty cycle, 0-65535 (pwm.Write.duty_cycle; a negative
                 int32 arrives here above 65535 and is rejected too).
    @return true if the duty cycle was written, false if the pin isn't
            attached, duty is out of range or the write failed.
*/
bool PWMHardware::writeDutyCycle(uint32_t duty) {
  if (!_is_attached)
    return false;

  if (duty > UINT_16BIT_MAX) {
    WS_DEBUG_PRINT("[pwm] Error: duty_cycle out of range (0-65535): ");
    WS_DEBUG_PRINTLNVAR(duty);
    return false;
  }
  _duty_cycle = duty;

  if (_expander_drv != nullptr) {
    // Expander PWM (seesaw) is natively 16-bit: no scaling
    _expander_drv->analogWrite(
        _pin, (uint16_t)(_is_inverted ? UINT_16BIT_MAX - duty : duty));
    return true;
  }

#ifdef ARDUINO_ARCH_ESP32
  uint32_t full = 1UL << _resolution;
#else
  uint32_t full = (1UL << nativePwmBits()) - 1;
#endif
  uint32_t out = scaleDuty16((uint16_t)duty, full);

  // Active-low outputs are inverted in the hardware's range, after scaling,
  // so it stays exactly symmetric
  bool invert = _is_inverted;
#if defined(ARDUINO_ESP8266_ADAFRUIT_HUZZAH) && defined(STATUS_LED_PIN)
  // Adafruit Feather ESP8266's analogWrite() gets inverted since the builtin
  // LED is reverse-wired. OR'd (not XOR'd) with is_inverted, so a broker
  // that also flags that LED as inverted doesn't cancel the flip out.
  // TODO: this still flips every native pin, as v1 did; decide whether it
  // should be the LED pin only, or dropped for is_inverted from the broker.
  invert = true;
#endif
  if (invert)
    out = full - out;

#ifdef ARDUINO_ARCH_ESP32
  return analogWrite(out);
#else
  ::analogWrite(_pin, (int)out);
  return true;
#endif
}

/*!
    @brief  Writes a frequency to a PWM pin with a fixed duty cycle. On
            ESP32, ledcWriteTone() reconfigures the pin's LEDC timer to 10
            bits at freq, so _resolution and _frequency follow it: a duty
            write after a tone then scales to the 10-bit timer, not the
            Add's resolution (adafruit/Adafruit_Wippersnapper_Arduino#1190).
            NOTE: LEDC pins attached with the same frequency and resolution
            share a timer, so a tone retunes those too; their _resolution
            isn't updated (the broker's tone and fixed-frequency pins attach
            at different frequencies, so they don't share).
    @param  freq The desired frequency to write to the pin.
    @return The frequency that was written to the pin.
*/
uint32_t PWMHardware::writeTone(uint32_t freq) {
  if (!_is_attached) {
    WS_DEBUG_PRINTLN("[pwm] Pin not attached!");
    return false;
  }

  // NOTE: Tone generation is not supported on expander pins
  if (_expander_drv != nullptr)
    return 0;

  uint32_t rc = 0;
#ifdef ARDUINO_ARCH_ESP32
  rc = ledcWriteTone(_pin, freq);
  // freq 0 only writes duty 0 and leaves the timer as it was
  if (freq > 0 && rc > 0) {
    _resolution = 10; // ledcWriteTone()'s fixed timer resolution
    _frequency = rc;
  }
#else
  tone(_pin, freq);
  rc = freq;
#endif

  return rc;
}

/*!
    @brief  Returns the pin number of the PWM pin
    @return The logical pin number of the PWM pin
*/
uint8_t PWMHardware::GetPin() { return _pin; }

/*!
    @brief  Returns a pointer to the expander driver, or nullptr for native
   pins.
    @return Pointer to the ExpanderHardware driver, or nullptr.
*/
ExpanderHardware *PWMHardware::GetExpanderDriver() { return _expander_drv; }

// LEDC API Wrappers
#ifdef ARDUINO_ARCH_ESP32
/*!
    @brief  Mocks the Arduino analogWrite() function for the Arduino-ESP32
            LEDC API
    @param  value The value to write
    @return true if the value was successfully written, false otherwise
*/
bool PWMHardware::analogWrite(uint32_t value) { return ledcWrite(_pin, value); }

#endif // ARDUINO_ARCH_ESP32