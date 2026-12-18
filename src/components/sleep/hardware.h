/*!
 * @file src/components/sleep/hardware.h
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
#ifndef WS_SLEEP_HARDWARE_H
#define WS_SLEEP_HARDWARE_H

#ifdef ARDUINO_ARCH_ESP32
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <sys/time.h>
#include <time.h>
#endif

#include "wippersnapper.h"
#ifdef WS_SLEEP

/*!
    @brief  Interface for interacting with hardware's sleep functionality.
*/
class SleepHardware {
public:
  SleepHardware();
  ~SleepHardware();
  void DisableExternalComponents();
  void ReenableExternalComponents();
  const char *GetWakeupReasonName();
#ifdef ARDUINO_ARCH_ESP32
  bool RegisterRTCTimerWakeup(uint64_t duration);
  bool RegisterExt0Wakeup(const char *pin_name, bool pin_level,
                          ws_digital_Direction pull_direction);
  esp_sleep_source_t GetEspSleepSource();
  const char *GetEspSleepExt0PinName();
  void ClearEspSleepExt0();
  bool GetEspSleepExt0Level();
  ws_digital_Direction GetEspSleepExt0PullDirection();
#endif
#ifdef WS_RP_SLEEP
  const char *RegisterRpWakeup(uint32_t timer_ms, int pin, bool pin_level,
                               ws_digital_Direction pull_direction);
  bool HasRpWakePin();
  int StartRpSleep();
  void RadioOn();
  bool DidWakeFromSleep();
#endif
  ws_sleep_SleepMode GetSleepMode();
  void SetSleepMode(ws_sleep_SleepMode mode);
  void CalculateSleepDuration();
  int GetSleepDurationSecs();
  void StoreTimerDuration(uint32_t duration_secs);
  uint32_t GetTimerDuration();
  void SetSleepEnterTime();
  void GetSleepWakeupCause();
  bool GetWakePin(uint8_t *pin, bool *level);
  // Storage API for RTC timestamps
  uint32_t GetPrvSoftRtcCounter();
  void StoreSoftRtcCounter(uint32_t counter);
  uint32_t GetSleepCycleCount();
  // Storage API for log filename persistence
  void StoreLogFilename(const char *filename);
  const char *GetLogFilename();

private:
  int _sleep_time; ///< Time spent sleeping, in seconds
  bool _released_status_pixel =
      false; ///< True if DisableExternalComponents() released the status pixel
#ifdef ARDUINO_ARCH_ESP32
  esp_sleep_source_t
      _wakeup_cause; ///< Sleep wakeup cause, obtained during class construction
  // NVS helpers (for chips without RTC memory)
  bool NvsReadU32(const char *key, uint32_t *value);
  bool NvsWriteU32(const char *key, uint32_t value);
  bool NvsReadI32(const char *key, int32_t *value);
  bool NvsWriteI32(const char *key, int32_t value);
  bool NvsReadStr(const char *key, char *value, size_t max_len);
  bool NvsWriteStr(const char *key, const char *value);
#endif
#ifdef WS_RP_SLEEP
  int _wake_reason;   ///< SleepyDogWake value of the last wake
  uint32_t _slept_ms; ///< Time slept, SLEEPYDOG_SLEPT_UNKNOWN if not measured
  void RadioOff();
#endif
#ifdef WS_RP2350_LEGACY_SLEEP
  bool _did_wake_from_sleep; ///< Whether device woke from sleep (tracked via
                             ///< ws_wdt)
#endif
};

#endif // WS_SLEEP
#endif // WS_SLEEP_HARDWARE_H