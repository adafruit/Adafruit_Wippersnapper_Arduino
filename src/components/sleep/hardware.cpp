/*!
 * @file src/components/sleep/hardware.cpp
 *
 * Hardware implementation for the sleep.proto message.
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
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
#ifdef ARDUINO_ARCH_ESP32
#include <stdlib.h>
// Stored in RTC memory to persist across sleep cycles
RTC_SLOW_ATTR static struct timeval sleep_enter_time;
RTC_SLOW_ATTR static uint32_t cnt_soft_rtc;
RTC_DATA_ATTR ws_sleep_SleepMode
    sleep_mode; ///< Current sleep mode (deep/light), persists across sleep
                ///< cycles
RTC_DATA_ATTR static uint32_t sleep_cycles;
RTC_DATA_ATTR static char log_filename_rtc[64];
RTC_DATA_ATTR static ws_sleep_Ext0Config
    ext0_config_rtc; ///< Last ext0 wakeup config that was successfully armed,
                     ///< persists across sleep cycles
RTC_DATA_ATTR static uint32_t
    timer_duration_rtc; ///< Last configured timer wakeup duration, in
                        ///< seconds (0 = none), persists across sleep cycles
RTC_DATA_ATTR static ws_digital_Direction
    ext0_pull_direction_rtc; ///< Pull direction of the last ext0 wakeup pin
                             ///< that was successfully armed, persists across
                             ///< sleep cycles
/*!
    @brief  Sleep hardware constructor for ESP32x MCUs.
*/
SleepHardware::SleepHardware() {
  GetSleepWakeupCause();
  CalculateSleepDuration();
  // Only reset soft RTC counter on power-on boot, not when waking from sleep
  if (_wakeup_cause == ESP_SLEEP_WAKEUP_UNDEFINED) {
    cnt_soft_rtc = 0;
  }
}
#elif defined(ARDUINO_ARCH_RP2350)
static uint32_t cnt_soft_rtc = 0;
static ws_sleep_SleepMode sleep_mode = ws_sleep_SleepMode_S_DEEP;
static uint32_t sleep_cycles = 0;
static char log_filename_rtc[64] = {0};
static uint32_t timer_duration_rtc =
    0; ///< Last configured timer wakeup duration, in seconds (0 = none)
/*!
    @brief  Sleep hardware constructor for RP2350.
*/
SleepHardware::SleepHardware() {
  _did_wake_from_sleep = Ws->_wdt->didWakeFromSleep();
  CalculateSleepDuration();
  if (!_did_wake_from_sleep) {
    cnt_soft_rtc = 0;
  }
}
#endif

/*!
    @brief  Sleep hardware destructor
*/
SleepHardware::~SleepHardware() {}

/*!
    @brief  Gets the wakeup source which caused wakeup from sleep.
*/
void SleepHardware::GetSleepWakeupCause() {
#ifdef ARDUINO_ARCH_ESP32
  _wakeup_cause = esp_sleep_get_wakeup_cause();
#endif
}

/*!
    @brief  Gets the pin that woke the device, if a pin did, and the level
            that triggered the wakeup. Call right after waking, the next
            sleep config may arm another pin.
    @param  pin
            Out: the pin number.
    @param  level
            Out: the electrical level that woke the device, True for HIGH.
    @return True if a pin woke the device, False for any other wakeup cause.
*/
bool SleepHardware::GetWakePin(uint8_t *pin, bool *level) {
#ifdef ARDUINO_ARCH_ESP32
  // ESP32-C3/C5/C6 wake on GPIO, the others on ext0, RegisterExt0Wakeup()
  // arms either. It stored the pin and level in RTC memory, which also
  // survives deep sleep.
  if (_wakeup_cause != ESP_SLEEP_WAKEUP_EXT0 &&
      _wakeup_cause != ESP_SLEEP_WAKEUP_GPIO)
    return false;
  int32_t pin_num = WsPinNameToNum(ext0_config_rtc.pin);
  if (pin_num == WS_PIN_INVALID)
    return false;
  *pin = (uint8_t)pin_num;
  *level = ext0_config_rtc.level;
  return true;
#else
  // The RP2350's wakeup cause isn't tracked
  (void)pin;
  (void)level;
  return false;
#endif
}

#ifdef ARDUINO_ARCH_ESP32
/*!
    @brief  Returns the esp_sleep_source_t wakeup cause.
    @return The wakeup cause as esp_sleep_source_t.
*/
esp_sleep_source_t SleepHardware::GetEspSleepSource() { return _wakeup_cause; }

/*!
    @brief  Returns a human-readable name for the wakeup cause.
    @return C string describing the wakeup reason.
*/
const char *SleepHardware::GetWakeupReasonName() {
  switch (_wakeup_cause) {
  case ESP_SLEEP_WAKEUP_UNDEFINED:
    return "Undefined";
  case ESP_SLEEP_WAKEUP_ALL:
    return "All";
  case ESP_SLEEP_WAKEUP_EXT0:
    return "EXT0";
  case ESP_SLEEP_WAKEUP_EXT1:
    return "EXT1";
  case ESP_SLEEP_WAKEUP_TIMER:
    return "Timer";
  case ESP_SLEEP_WAKEUP_TOUCHPAD:
    return "Touchpad";
  case ESP_SLEEP_WAKEUP_ULP:
    return "ULP";
  case ESP_SLEEP_WAKEUP_GPIO:
    return "GPIO";
  case ESP_SLEEP_WAKEUP_UART:
    return "UART";
  case ESP_SLEEP_WAKEUP_WIFI:
    return "WiFi";
  case ESP_SLEEP_WAKEUP_COCPU:
    return "COCPU";
  case ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG:
    return "COCPU_Trap";
  case ESP_SLEEP_WAKEUP_BT:
    return "Bluetooth";
  default:
    return "Unknown";
  }
}
#else
/*!
    @brief  Returns a human-readable name for the wakeup cause (RP2350).
    @return C string describing the wakeup reason.
*/
const char *SleepHardware::GetWakeupReasonName() { return "Unknown"; }
#endif // ARDUINO_ARCH_ESP32

/*!
    @brief  Returns the current (or previously entered) sleep mode. This mode
            is set when enabling deep or light sleep, and can be retrieved
            post-sleep from the RTC memory.
    @return The sleep mode.
*/
ws_sleep_SleepMode SleepHardware::GetSleepMode() {
#ifdef ARDUINO_ARCH_RP2350
  // For RP2350, we only support light sleep
  sleep_mode = ws_sleep_SleepMode_S_LIGHT;
#endif
  return sleep_mode;
}

/*!
    @brief  Sets the sleep mode in RTC memory for persistence across sleep.
    @param  mode The sleep mode to set.
*/
void SleepHardware::SetSleepMode(ws_sleep_SleepMode mode) { sleep_mode = mode; }

/*!
    @brief  Calculates the duration of the last sleep period.
*/
void SleepHardware::CalculateSleepDuration() {
#ifdef ARDUINO_ARCH_ESP32
/**
 * Prefer to use RTC mem instead of NVS to save the deep sleep enter time,
 * unless the chip does not support RTC mem(such as esp32c2). Because the time
 * overhead of NVS will cause the recorded deep sleep enter time to be not very
 * accurate.
 */
#if !SOC_RTC_FAST_MEM_SUPPORTED
  // Initialize NVS (required once before any NVS operations)
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
      err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);

  // Get deep sleep enter time from NVS
  NvsReadI32("slp_enter_sec", (int32_t *)&sleep_enter_time.tv_sec);
  NvsReadI32("slp_enter_usec", (int32_t *)&sleep_enter_time.tv_usec);
#endif // !SOC_RTC_FAST_MEM_SUPPORTED

  struct timeval now;
  gettimeofday(&now, NULL);
  _sleep_time = (now.tv_sec - sleep_enter_time.tv_sec) +
                (now.tv_usec - sleep_enter_time.tv_usec) / ONE_SECOND_IN_US;

  // Update sleep cycle count
  sleep_cycles += 1;
#if !SOC_RTC_FAST_MEM_SUPPORTED
  NvsWriteU32("cnt_sleep_cycles", sleep_cycles);
#endif // !SOC_RTC_FAST_MEM_SUPPORTED
#else
  // For chips without RTC memory, we rely on the WDT sleep duration tracking
  _sleep_time = (int)(Ws->_wdt->getSleepDuration() / 1000);
  sleep_cycles += 1;
#endif // ARDUINO_ARCH_ESP32
}

/*!
    @brief  Returns the calculated sleep duration.
    @return The sleep duration in seconds.
*/
int SleepHardware::GetSleepDurationSecs() { return _sleep_time; }

/*!
    @brief  Stores the configured timer wakeup duration, so a failed wake
            can sleep again for the same time.
    @param  duration_secs
            Timer wakeup duration, in seconds. 0 when no timer is armed.
*/
void SleepHardware::StoreTimerDuration(uint32_t duration_secs) {
  timer_duration_rtc = duration_secs;
}

/*!
    @brief  Returns the last configured timer wakeup duration.
    @return The timer wakeup duration in seconds, 0 if no timer is armed.
*/
uint32_t SleepHardware::GetTimerDuration() { return timer_duration_rtc; }

/*!
    @brief  Sets the sleep enter time before entering sleep mode.
            On chips with RTC memory, stores in RTC_SLOW_ATTR variable.
            On chips without RTC memory (ESP32-C2), also persists to NVS.
*/
void SleepHardware::SetSleepEnterTime() {
#ifdef ARDUINO_ARCH_ESP32
  // Capture current time
  int rc = gettimeofday(&sleep_enter_time, NULL);
  if (rc != 0) {
    WS_DEBUG_PRINTLN("[sleep] ERROR: Failed to get current time");
    return;
  }

#if !SOC_RTC_FAST_MEM_SUPPORTED
  // For chips without RTC memory (ESP32-C2), persist to NVS
  NvsWriteI32("slp_enter_sec", (int32_t)sleep_enter_time.tv_sec);
  NvsWriteI32("slp_enter_usec", (int32_t)sleep_enter_time.tv_usec);
#endif
#endif // ARDUINO_ARCH_ESP32
}

#ifdef ARDUINO_ARCH_ESP32
/*!
    @brief  Enables wakeup by timer on ESP32x MCUs.
    @param  duration
            Time before wakeup, in microseconds.
    @return True if timer wakeup was enabled, False otherwise.
*/
bool SleepHardware::RegisterRTCTimerWakeup(uint64_t duration) {
  esp_err_t rc = esp_sleep_enable_timer_wakeup(duration);
  if (rc != ESP_OK)
    return false;
  return true;
}

/*!
    @brief  Registers an external GPIO wakeup source on ESP32x MCUs.
    @param  pin_name
            The GPIO pin name as a string (e.g. "D5", "A0", "5").
    @param  pin_level
            The GPIO level to trigger wakeup (true for HIGH, false for LOW).
    @param  pull_direction
            Internal pull resistor to enable, taken from the component that
            owns the pin: D_INPUT_PULL_UP, D_INPUT_PULL_DOWN, or D_INPUT (no
            pull).
    @return True if the wakeup source was successfully registered, False
   otherwise.
*/
bool SleepHardware::RegisterExt0Wakeup(const char *pin_name, bool pin_level,
                                       ws_digital_Direction pull_direction) {
  esp_err_t rc;
  if (!pin_name) {
    WS_DEBUG_PRINTLN("[sleep] ERROR: pin_name is null");
    return false;
  }

  // Resolve the pin name the same way the Digital/Analog controllers do
  int32_t pin_num = WsPinNameToNum(pin_name);
  if (pin_num == WS_PIN_INVALID) {
    WS_DEBUG_PRINTLN("[sleep] ERROR: Invalid pin name for ext0 wakeup");
    return false;
  }
  gpio_num_t pin = (gpio_num_t)pin_num;

  // KNOWN LIMITATION (adafruit/Adafruit_Wippersnapper_Arduino#1240): ext0
  // and GPIO wakeups are level triggered, so a pin already at its wake level
  // when the device sleeps (e.g. a door left open) wakes it at once. In deep
  // sleep each wake is a reboot, so it loops through WiFi and a checkin every
  // few seconds until the pin changes. Not handled yet, see the issue.

#if defined(CONFIG_IDF_TARGET_ESP32C3) ||                                      \
    defined(CONFIG_IDF_TARGET_ESP32C5) ||                                      \
    defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32P4)
  // Configure pull resistor to match the owning component's configuration
  if (pull_direction == ws_digital_Direction_D_INPUT_PULL_UP) {
    gpio_pulldown_dis(pin);
    gpio_pullup_en(pin);
  } else if (pull_direction == ws_digital_Direction_D_INPUT_PULL_DOWN) {
    gpio_pullup_dis(pin);
    gpio_pulldown_en(pin);
  } else {
    gpio_pullup_dis(pin);
    gpio_pulldown_dis(pin);
  }

  // NOTE: For ESP32-C3/C5/C6, deep sleep requires RTC-capable pins, otherwise
  // we fall back to light sleep for other pins Check if pin is RTC-capable for
  // deep sleep GPIO wakeup
  if (esp_sleep_is_valid_wakeup_gpio(pin)) {
#if defined(CONFIG_IDF_TARGET_ESP32P4)
    // ESP32-P4 has no ext0 or deep sleep GPIO wakeup, its LP IOs (GPIO0-15)
    // wake from deep sleep via ext1, with pulls set through the RTC GPIO API
    if (pin_pull) {
      if (pin_level) {
        rtc_gpio_pullup_dis(pin);
        rtc_gpio_pulldown_en(pin);
      } else {
        rtc_gpio_pulldown_dis(pin);
        rtc_gpio_pullup_en(pin);
      }
    } else {
      rtc_gpio_pullup_dis(pin);
      rtc_gpio_pulldown_dis(pin);
    }
    rc = esp_sleep_enable_ext1_wakeup_io(1ULL << pin,
                                         pin_level ? ESP_EXT1_WAKEUP_ANY_HIGH
                                                   : ESP_EXT1_WAKEUP_ANY_LOW);
    if (rc != ESP_OK) {
      WS_DEBUG_PRINTLN("[sleep] ERROR: Failed to enable ext1 wakeup");
      return false;
    }
#else
    // RTC-capable, use deep sleep GPIO wakeup
    esp_deepsleep_gpio_wake_up_mode_t wakeup_mode =
        pin_level ? ESP_GPIO_WAKEUP_GPIO_HIGH : ESP_GPIO_WAKEUP_GPIO_LOW;
    rc = esp_deep_sleep_enable_gpio_wakeup(1ULL << pin, wakeup_mode);
    if (rc != ESP_OK) {
      WS_DEBUG_PRINTLN(
          "[sleep] ERROR: Failed to enable deep sleep GPIO wakeup");
      return false;
    }
#endif
  } else {
    // Not RTC-capable, fall back to light sleep GPIO wakeup
    WS_DEBUG_PRINTLN(
        "[sleep] Pin not valid for deep sleep, falling back to light sleep");

    gpio_int_type_t intr_type =
        pin_level ? GPIO_INTR_HIGH_LEVEL : GPIO_INTR_LOW_LEVEL;
    rc = gpio_wakeup_enable(pin, intr_type);
    if (rc != ESP_OK) {
      WS_DEBUG_PRINTLN("[sleep] ERROR: Failed to enable GPIO wakeup");
      return false;
    }
    rc = esp_sleep_enable_gpio_wakeup();
    if (rc != ESP_OK) {
      WS_DEBUG_PRINTLN(
          "[sleep] ERROR: Failed to enable light sleep GPIO wakeup");
      return false;
    }
    // Override existing sleep mode to light sleep
    SetSleepMode(ws_sleep_SleepMode_S_LIGHT);
  }

#else
  // Standard ESP32, S2, S3 - use RTC GPIO wakeup

  // Configure pull resistor using RTC GPIO API, matching the owning
  // component's configuration
  if (pull_direction == ws_digital_Direction_D_INPUT_PULL_UP) {
    rtc_gpio_pulldown_dis(pin);
    rtc_gpio_pullup_en(pin);
  } else if (pull_direction == ws_digital_Direction_D_INPUT_PULL_DOWN) {
    rtc_gpio_pullup_dis(pin);
    rtc_gpio_pulldown_en(pin);
  } else {
    rtc_gpio_pullup_dis(pin);
    rtc_gpio_pulldown_dis(pin);
  }

  rc = esp_sleep_enable_ext0_wakeup(pin, pin_level ? 1 : 0);
  if (rc != ESP_OK) {
    WS_DEBUG_PRINTLN("[sleep] ERROR: Failed to enable ext0 wakeup");
    return false;
  }
#endif

  // Persist the ext0 config so HandleNetFSMFailure() can re-arm this same
  // wakeup source after a network failure
  strncpy(ext0_config_rtc.pin, pin_name, sizeof(ext0_config_rtc.pin) - 1);
  ext0_config_rtc.pin[sizeof(ext0_config_rtc.pin) - 1] = '\0';
  ext0_config_rtc.level = pin_level;
  ext0_pull_direction_rtc = pull_direction;

  return true;
}

/*!
    @brief  Retrieves the pin name from the last ext0 wakeup config that was
            successfully armed, stored in RTC memory.
    @return The stored ext0 pin name, or nullptr if ext0 was never configured.
*/
const char *SleepHardware::GetEspSleepExt0PinName() {
  if (ext0_config_rtc.pin[0] == '\0') {
    WS_DEBUG_PRINTLN("[sleep] No stored ext0 pin name found in RTC memory");
    return nullptr;
  }
  WS_DEBUG_PRINT("[sleep] Retrieved ext0 pin name from RTC memory: ");
  WS_DEBUG_PRINTLNVAR(ext0_config_rtc.pin);
  return ext0_config_rtc.pin;
}

/*!
    @brief  Forgets the stored ext0 wakeup config, so GetEspSleepExt0PinName()
            returns nullptr until RegisterExt0Wakeup() arms a pin again.
*/
void SleepHardware::ClearEspSleepExt0() {
  memset(&ext0_config_rtc, 0, sizeof(ext0_config_rtc));
  ext0_pull_direction_rtc = ws_digital_Direction_D_INPUT;
}

/*!
    @brief  Retrieves the wakeup level from the last ext0 wakeup config that was
            successfully armed, stored in RTC memory.
    @return The stored ext0 wakeup level (True for HIGH, False for LOW).
*/
bool SleepHardware::GetEspSleepExt0Level() { return ext0_config_rtc.level; }

/*!
    @brief  Retrieves the pull resistor direction from the last ext0 wakeup
            pin that was successfully armed, stored in RTC memory.
    @return The stored ext0 pull direction (D_INPUT_PULL_UP,
            D_INPUT_PULL_DOWN, or D_INPUT for no pull).
*/
ws_digital_Direction SleepHardware::GetEspSleepExt0PullDirection() {
  return ext0_pull_direction_rtc;
}
#endif // ARDUINO_ARCH_ESP32

/*!
    @brief  For Light Sleep Mode - Re-enable power to all external components
   that were disabled before entering light sleep (i.e: tft, i2c, neopixel, etc)
*/
void SleepHardware::ReenableExternalComponents() {
#if defined(NEOPIXEL_POWER)
  pinMode(NEOPIXEL_POWER, OUTPUT);
#ifndef ARDUINO_MAGTAG29_ESP32S2
  digitalWrite(NEOPIXEL_POWER, HIGH);
#else
  digitalWrite(NEOPIXEL_POWER, LOW);
#endif
#endif

#if defined(TFT_POWER)
  pinMode(TFT_POWER, OUTPUT);
  digitalWrite(TFT_POWER, HIGH);
#endif

#if defined(PIN_I2C_POWER)
  pinMode(PIN_I2C_POWER, OUTPUT);
  digitalWrite(PIN_I2C_POWER, HIGH);
#elif defined(TFT_I2C_POWER)
  pinMode(TFT_I2C_POWER, OUTPUT);
  digitalWrite(TFT_I2C_POWER, HIGH);
#elif defined(NEOPIXEL_I2C_POWER)
  pinMode(NEOPIXEL_I2C_POWER, OUTPUT);
#ifndef PIN_I2C_POWER_INVERTED
  digitalWrite(NEOPIXEL_I2C_POWER, HIGH);
#else
  digitalWrite(NEOPIXEL_I2C_POWER, LOW);
#endif
#endif

  // Re-create the status pixel only if DisableExternalComponents() released
  // it, otherwise a component owns its pin
  if (_released_status_pixel) {
    initStatusLED();
    _released_status_pixel = false;
  }
}

/*!
    @brief  Disables power to all external components that may draw power
            during sleep (i.e: tft, i2c, neopixel, etc)
*/
void SleepHardware::DisableExternalComponents() {
#if defined(TFT_POWER)
  pinMode(TFT_POWER, OUTPUT);
  digitalWrite(TFT_POWER, LOW);
#endif

  // Release the status pixel, unless a component already owns its pin
  if (Ws->lockStatusNeoPixelV2 || Ws->lockStatusDotStarV2 ||
      Ws->lockStatusLEDV2) {
    ReleaseStatusPixel();
    _released_status_pixel = true;
  }

#if defined(NEOPIXEL_POWER)
  pinMode(NEOPIXEL_POWER, OUTPUT);
  digitalWrite(NEOPIXEL_POWER, LOW);
#endif

#if defined(ARDUINO_ADAFRUIT_FEATHER_ESP32S2)
  // (case specific to only the adafruit feather esp32-s2) - turn off the I2C
  // power by setting pin to rest state (off)
  pinMode(PIN_I2C_POWER, INPUT);
#elif defined(PIN_I2C_POWER)
  pinMode(PIN_I2C_POWER, OUTPUT);
  digitalWrite(PIN_I2C_POWER, LOW);
#elif defined(TFT_I2C_POWER)
  pinMode(TFT_I2C_POWER, OUTPUT);
  digitalWrite(TFT_I2C_POWER, LOW);
#elif defined(NEOPIXEL_I2C_POWER)
  // Keep the shared NeoPixel/I2C rail powered during light sleep
  if (GetSleepMode() == ws_sleep_SleepMode_S_DEEP) {
    pinMode(NEOPIXEL_I2C_POWER, OUTPUT);
#ifndef PIN_I2C_POWER_INVERTED
    digitalWrite(NEOPIXEL_I2C_POWER, LOW);
#else
    digitalWrite(NEOPIXEL_I2C_POWER, HIGH);
#endif
  }
#endif
}

/*!
    @brief  Retrieves the current sleep cycle count.
    @return The number of sleep cycles completed.
*/
uint32_t SleepHardware::GetSleepCycleCount() {
#if defined(ARDUINO_ARCH_ESP32) && !SOC_RTC_FAST_MEM_SUPPORTED
  NvsReadU32("cnt_sleep_cycles", &sleep_cycles);
#endif
  return sleep_cycles;
}

/*!
    @brief  Retrieves the previous soft RTC counter value from RTC memory.
            On chips without RTC memory (ESP32-C2), reads from NVS.
    @return The stored soft RTC counter value.
*/
uint32_t SleepHardware::GetPrvSoftRtcCounter() {
#if defined(ARDUINO_ARCH_ESP32) && !SOC_RTC_FAST_MEM_SUPPORTED
  uint32_t counter = 0;
  NvsReadU32("cnt_soft_rtc", &counter);
  return counter;
#else
  return cnt_soft_rtc;
#endif
}

/*!
    @brief  Stores the soft RTC counter value to RTC memory.
            On chips without RTC memory (ESP32-C2), persists to NVS.
    @param  counter The counter value to store.
*/
void SleepHardware::StoreSoftRtcCounter(uint32_t counter) {
  cnt_soft_rtc = counter;
#if defined(ARDUINO_ARCH_ESP32) && !SOC_RTC_FAST_MEM_SUPPORTED
  NvsWriteU32("cnt_soft_rtc", counter);
#endif
}

/*!
    @brief  Stores the log filename to RTC memory for persistence across sleep.
            On chips without RTC memory (ESP32-C2), persists to NVS.
    @param  filename The log filename to store.
*/
void SleepHardware::StoreLogFilename(const char *filename) {
  if (filename == nullptr)
    return;

  WS_DEBUG_PRINT("[sleep] Storing log filename for persistence: ");
  WS_DEBUG_PRINTLNVAR(filename);

#if defined(ARDUINO_ARCH_ESP32) && !SOC_RTC_FAST_MEM_SUPPORTED
  NvsWriteStr("log_filename", filename);
  WS_DEBUG_PRINTLN("[sleep] Log filename stored to NVS");
#else
  strncpy(log_filename_rtc, filename, sizeof(log_filename_rtc) - 1);
  log_filename_rtc[sizeof(log_filename_rtc) - 1] = '\0';
  WS_DEBUG_PRINTLN("[sleep] Log filename stored to RTC memory");
#endif
}

/*!
    @brief  Retrieves the stored log filename from RTC memory.
            On chips without RTC memory (ESP32-C2), reads from NVS.
    @return The stored log filename, or nullptr if not set.
*/
const char *SleepHardware::GetLogFilename() {
#if defined(ARDUINO_ARCH_ESP32) && !SOC_RTC_FAST_MEM_SUPPORTED
  static char nvs_log_filename[64];
  nvs_log_filename[0] = '\0';
  NvsReadStr("log_filename", nvs_log_filename, sizeof(nvs_log_filename));
  if (nvs_log_filename[0] == '\0') {
    WS_DEBUG_PRINTLN("[sleep] No stored log filename found in NVS");
    return nullptr;
  }
  WS_DEBUG_PRINT("[sleep] Retrieved log filename from NVS: ");
  WS_DEBUG_PRINTLNVAR(nvs_log_filename);
  return nvs_log_filename;
#else
  if (log_filename_rtc[0] == '\0') {
    WS_DEBUG_PRINTLN("[sleep] No stored log filename found in RTC memory");
    return nullptr;
  }
  WS_DEBUG_PRINT("[sleep] Retrieved log filename from RTC memory: ");
  WS_DEBUG_PRINTLNVAR(log_filename_rtc);
  return log_filename_rtc;
#endif
}

/* NVS helper functions for ESP32x MCUs without RTC memory (e.g. ESP32-C2) to
 * persist data across sleep cycles */
#ifdef ARDUINO_ARCH_ESP32
#if !SOC_RTC_FAST_MEM_SUPPORTED
/*!
    @brief  Reads a uint32_t value from NVS storage.
    @param  key   The NVS key to read from (max 15 chars).
    @param  value Pointer to store the read value.
    @return True if read succeeded or key not found, false on error.
*/
bool SleepHardware::NvsReadU32(const char *key, uint32_t *value) {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open("storage", NVS_READONLY, &nvs_handle);
  if (err != ESP_OK) {
    WS_DEBUG_PRINTLN("[sleep] ERROR: Failed to open NVS for read");
    return false;
  }

  err = nvs_get_u32(nvs_handle, key, value);
  nvs_close(nvs_handle);
  return (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND);
}

/*!
    @brief  Writes a uint32_t value to NVS storage.
    @param  key   The NVS key to write to (max 15 chars).
    @param  value The value to store.
    @return True if write and commit succeeded, false on error.
*/
bool SleepHardware::NvsWriteU32(const char *key, uint32_t value) {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &nvs_handle);
  if (err != ESP_OK) {
    WS_DEBUG_PRINTLN("[sleep] ERROR: Failed to open NVS for write");
    return false;
  }

  err = nvs_set_u32(nvs_handle, key, value);
  if (err == ESP_OK)
    err = nvs_commit(nvs_handle);
  nvs_close(nvs_handle);
  return (err == ESP_OK);
}

/*!
    @brief  Reads an int32_t value from NVS storage.
    @param  key   The NVS key to read from (max 15 chars).
    @param  value Pointer to store the read value.
    @return True if read succeeded or key not found, false on error.
*/
bool SleepHardware::NvsReadI32(const char *key, int32_t *value) {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open("storage", NVS_READONLY, &nvs_handle);
  if (err != ESP_OK) {
    WS_DEBUG_PRINTLN("[sleep] ERROR: Failed to open NVS for read");
    return false;
  }

  err = nvs_get_i32(nvs_handle, key, value);
  nvs_close(nvs_handle);
  return (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND);
}

/*!
    @brief  Writes an int32_t value to NVS storage.
    @param  key   The NVS key to write to (max 15 chars).
    @param  value The value to store.
    @return True if write and commit succeeded, false on error.
*/
bool SleepHardware::NvsWriteI32(const char *key, int32_t value) {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &nvs_handle);
  if (err != ESP_OK) {
    WS_DEBUG_PRINTLN("[sleep] ERROR: Failed to open NVS for write");
    return false;
  }

  err = nvs_set_i32(nvs_handle, key, value);
  if (err == ESP_OK)
    err = nvs_commit(nvs_handle);
  nvs_close(nvs_handle);
  return (err == ESP_OK);
}

/*!
    @brief  Reads a string value from NVS storage.
    @param  key     The NVS key to read from (max 15 chars).
    @param  value   Buffer to store the read string.
    @param  max_len Maximum length of the buffer.
    @return True if read succeeded or key not found, false on error.
*/
bool SleepHardware::NvsReadStr(const char *key, char *value, size_t max_len) {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open("storage", NVS_READONLY, &nvs_handle);
  if (err != ESP_OK) {
    WS_DEBUG_PRINTLN("[sleep] ERROR: Failed to open NVS for read");
    return false;
  }

  size_t required_size = max_len;
  err = nvs_get_str(nvs_handle, key, value, &required_size);
  nvs_close(nvs_handle);
  return (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND);
}

/*!
    @brief  Writes a string value to NVS storage.
    @param  key   The NVS key to write to (max 15 chars).
    @param  value The string to store.
    @return True if write and commit succeeded, false on error.
*/
bool SleepHardware::NvsWriteStr(const char *key, const char *value) {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &nvs_handle);
  if (err != ESP_OK) {
    WS_DEBUG_PRINTLN("[sleep] ERROR: Failed to open NVS for write");
    return false;
  }

  err = nvs_set_str(nvs_handle, key, value);
  if (err == ESP_OK)
    err = nvs_commit(nvs_handle);
  nvs_close(nvs_handle);
  return (err == ESP_OK);
}
#endif // !SOC_RTC_FAST_MEM_SUPPORTED
#endif // ARDUINO_ARCH_ESP32
#endif // ARDUINO_ARCH_ESP32 || ARDUINO_ARCH_RP2350