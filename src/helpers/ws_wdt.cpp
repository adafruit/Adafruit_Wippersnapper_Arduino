/*!
 * @file ws_wdt.cpp
 *
 * Watchdog timer wrapper class implementation for Adafruit WipperSnapper.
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

#include "ws_wdt.h"

// Static member definitions for the legacy RP2350 sleep callback
#ifdef WS_RP2350_LEGACY_SLEEP
volatile bool ws_wdt::_awake = false;

void ws_wdt::wakeCallback() { _awake = true; }
#endif

/*!
    @brief  Constructor for the watchdog timer wrapper class.
*/
ws_wdt::ws_wdt() {
#ifdef WS_RP2350_LEGACY_SLEEP
  _did_wake_from_sleep = false;
  _is_sleep_cfg_timer = false;
  _max_sleep_period_ms = 0;
  _sleep_gpio_pin = 0;
  _sleep_gpio_edge = false;
  _sleep_gpio_level = false;
  _awake = false;

  // Register wake callback for timer-based sleep
  Watchdog.setWakeCb(wakeCallback);
#endif
}

/*!
    @brief  Destructor for the watchdog timer wrapper class.
*/
ws_wdt::~ws_wdt() {
#ifdef WS_RP2350_LEGACY_SLEEP
  _did_wake_from_sleep = false;
  _is_sleep_cfg_timer = false;
  _max_sleep_period_ms = 0;
  _sleep_gpio_pin = 0;
  _sleep_gpio_edge = false;
  _sleep_gpio_level = false;
#endif
}

/*!
    @brief  Enables the watchdog timer with the specified timeout.
    @param  timeout_ms
            The timeout duration in milliseconds. Defaults to
            WS_WDT_DEFAULT_TIMEOUT_MS (60000ms).
    @returns The actual timeout set by the hardware (may differ from requested),
             or 0 on failure.
*/
int ws_wdt::enable(int timeout_ms) {
#ifdef OFFLINE_MODE_WOKWI
  // Wokwi simulator does not support WDT
  timeout_ms = timeout_ms;
  return timeout_ms;
#else
#ifdef ARDUINO_ARCH_ESP32
  // If this task is already subscribed to the TWDT (by us or the sketch),
  // unsubscribe first so Watchdog.enable() can re-register it.
  // esp_task_wdt_status() is the source of truth, not _isEsp32WdtSet.
  if (esp_task_wdt_status(NULL) == ESP_OK)
    Watchdog.disable();
#endif
  int rc = Watchdog.enable(timeout_ms);
#ifdef ARDUINO_ARCH_ESP32
  // The first successful enable() subscribes this task to the TWDT; feed()
  // is a no-op until then unless the task is already subscribed.
  // Watchdog.enable() returns the timeout in ms (0 on failure) rather than
  // an esp_err_t, so confirm the subscription with the TWDT itself.
  _isEsp32WdtSet = (esp_task_wdt_status(NULL) == ESP_OK);
#endif
  return rc;
#endif
}

/*!
    @brief  Disables the watchdog timer.
*/
void ws_wdt::disable() {
#ifndef OFFLINE_MODE_WOKWI
#if defined(ARDUINO_ARCH_ESP32)
  // Watchdog.disable() unsubscribes this task from the TWDT, which logs
  // "task_wdt: task not found" if the task was never subscribed.
  // esp_task_wdt_status() is the source of truth, not _isEsp32WdtSet.
  if (esp_task_wdt_status(NULL) == ESP_OK)
    Watchdog.disable();
  _isEsp32WdtSet = false;
#elif !defined(ARDUINO_ARCH_RP2040)
  // RP2040 WDT cannot be disabled once enabled
  Watchdog.disable();
#endif
#endif
}

/*!
    @brief  Reconfigures the watchdog timer with a new timeout.
    @param  timeout_ms
            The new timeout duration in milliseconds.
    @returns The actual timeout set by the hardware, or 0 on failure.
    @note   On RP2040, the WDT cannot be reconfigured after enabling,
            so this will return 0.
*/
int ws_wdt::reconfigure(int timeout_ms) {
#ifdef ARDUINO_ARCH_RP2040
  // RP2040 WDT cannot be reconfigured after enabling
  return 0;
#endif

#ifdef OFFLINE_MODE_WOKWI
  timeout_ms = timeout_ms;
  return timeout_ms;
#else
  disable();
  return enable(timeout_ms);
#endif
}

/*!
    @brief  Feeds (resets) the watchdog timer to prevent a hardware reset.
*/
void ws_wdt::feed() {
#ifndef OFFLINE_MODE_WOKWI
#ifdef ARDUINO_ARCH_ESP32
  // No-op until enable() has subscribed this task to the TWDT, or the task
  // was already subscribed elsewhere (e.g. a sketch calling enableLoopWDT()).
  // arduino-esp32 3.x initializes the TWDT itself at boot, so an
  // unsubscribed esp_task_wdt_reset() logs "task_wdt: task not found".
  if (!_isEsp32WdtSet && esp_task_wdt_status(NULL) != ESP_OK)
    return;
#endif
  Watchdog.reset();
#endif
}

// Legacy RP2350 sleep API (SleepyDog without the RP sleep API)
#ifdef WS_RP2350_LEGACY_SLEEP

/*!
    @brief  Registers an AON timer wakeup source for the RP2350.
    @param  max_period_ms
            The maximum sleep duration in milliseconds. If 0, sleeps
   indefinitely until an external wake event occurs.
*/
void ws_wdt::registerTimerWakeup(int max_period_ms) {
  _did_wake_from_sleep = false;
  _is_sleep_cfg_timer = true;
  _max_sleep_period_ms = max_period_ms;
}

/*!
    @brief  Registers a GPIO pin wakeup source for the RP2350.
    @param  gpio_pin
            The GPIO pin number to monitor for the wake event.
    @param  edge
            If true, wake on any change (rising or falling edge). If false, wake
            on the specified level.
    @param  high
            If edge is false, specifies whether to wake on a high level (true)
            or low level (false) on the GPIO pin.
*/
void ws_wdt::registerGPIOWakeup(uint gpio_pin, bool edge, bool high) {
  _did_wake_from_sleep = false;
  _is_sleep_cfg_timer = false;
  _sleep_gpio_pin = gpio_pin;
  _sleep_gpio_edge = edge;
  _sleep_gpio_level = high;
}

/*!
    @brief  Starts sleep mode based on the registered wakeup configuration.
            For timer-based sleep, uses the Adafruit Watchdog Library pattern:
            callback setup -> sleep entry -> wait loop -> resume.
            For GPIO-based sleep, the device enters dormant mode and returns
            directly after the wake event (no callback involved).
*/
void ws_wdt::startSleep() {
  if (_is_sleep_cfg_timer) {
    // Timer-based sleep = use callback + wait loop
    _awake = false;
    Watchdog.goToSleepUntil(_max_sleep_period_ms, true);

    // Wait for wake callback to fire
    while (!_awake) {
      // Tight polling loop, waits for callback to set _awake = true
    }
  } else {
    // GPIO-based sleep = no callback, continues execution after wake
    Watchdog.goToSleepUntilPin(_sleep_gpio_pin, _sleep_gpio_edge,
                               _sleep_gpio_level);
  }

  // MUST call to re-enable clocks (calls sleep_power_up())
  Watchdog.resumeFromSleep();
  _did_wake_from_sleep = true;
}

/*!
    @brief  Gets the duration of the most recent sleep period for RP2350.
    @returns The sleep duration in milliseconds.
*/
long ws_wdt::getSleepDuration() { return Watchdog.getSleepDuration(); }

/*!
    @brief  Resumes the RP2350 from sleep mode.
    @note   The actual resume (Watchdog.resumeFromSleep()) is now called
            inside startSleep() as part of the wake sequence. This method
            exists for external callers that need to ensure the wake flag
            is set.
*/
void ws_wdt::resumeFromSleep() {
  // Resume is handled inside startSleep() - this ensures the flag is set
  _did_wake_from_sleep = true;
}

/*!
    @brief  Checks if the sleep configuration is timer-based.
    @returns True if timer-based, False if GPIO-based.
*/
bool ws_wdt::isSleepConfigTimer() { return _is_sleep_cfg_timer; }

/*!
    @brief  Checks if the RP2350 woke from sleep mode.
    @returns True if the device woke from sleep, False otherwise.
*/
bool ws_wdt::didWakeFromSleep() { return _did_wake_from_sleep; }

#endif