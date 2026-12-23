#ifndef WS_HELPER_MACROS_H
#define WS_HELPER_MACROS_H

#define WS_DEBUG          ///< Define to enable debugging to serial terminal
#define WS_PRINTER Serial ///< Where debug messages will be printed

// Define actual debug output functions when necessary.
#ifdef WS_DEBUG

#ifdef ARDUINO_ARCH_ESP8266
// ESP8266: Use F() macro to store string literals in Flash (PROGMEM)
#define WS_DEBUG_PRINT(x)                                                      \
  {                                                                            \
    WS_PRINTER.print(F(x));                                                    \
  } ///< Prints debug output (Flash).
#define WS_DEBUG_PRINTLN(x)                                                    \
  {                                                                            \
    WS_PRINTER.println(F(x));                                                  \
  } ///< Prints line from debug output (Flash).
#else
// Other platforms: Standard variadic macros
#define WS_DEBUG_PRINT(...)                                                    \
  {                                                                            \
    WS_PRINTER.print(__VA_ARGS__);                                             \
  } ///< Prints debug output.
#define WS_DEBUG_PRINTLN(...)                                                  \
  {                                                                            \
    WS_PRINTER.println(__VA_ARGS__);                                           \
  } ///< Prints line from debug output.
#endif

// Variable printing macros - use for non-string-literal arguments
#define WS_DEBUG_PRINTVAR(...)                                                 \
  {                                                                            \
    WS_PRINTER.print(__VA_ARGS__);                                             \
  } ///< Print variable to serial.
#define WS_DEBUG_PRINTLNVAR(...)                                               \
  {                                                                            \
    WS_PRINTER.println(__VA_ARGS__);                                           \
  } ///< Print variable with newline.
#define WS_DEBUG_PRINTHEX(...)                                                 \
  {                                                                            \
    WS_PRINTER.print(__VA_ARGS__, HEX);                                        \
  } ///< Prints debug output in hex.

#else
#define WS_DEBUG_PRINT(...)                                                    \
  {                                                                            \
  } ///< Prints debug output
#define WS_DEBUG_PRINTLN(...)                                                  \
  {                                                                            \
  } ///< Prints line from debug output.
#define WS_DEBUG_PRINTVAR(...)                                                 \
  {                                                                            \
  } ///< Print variable disabled.
#define WS_DEBUG_PRINTLNVAR(...)                                               \
  {                                                                            \
  } ///< Print variable with newline disabled.
#define WS_DEBUG_PRINTHEX(...)                                                 \
  {                                                                            \
  } ///< Prints debug output in hex disabled.
#endif

// Free heap, in bytes. On ESP32 this is internal RAM only (excludes PSRAM).
// Returns 0 on architectures without a free-heap API.
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266)
#define WS_FREE_HEAP() ((uint32_t)ESP.getFreeHeap()) ///< Free heap, bytes
#elif defined(ARDUINO_ARCH_RP2040)
#define WS_FREE_HEAP() ((uint32_t)rp2040.getFreeHeap()) ///< Free heap, bytes
#else
#define WS_FREE_HEAP() ((uint32_t)0) ///< Free heap unsupported on this arch
#endif

// Optional runtime heap checkpoints, using the existing debug output and
// architecture-specific free-heap accessor. Call only after Serial.begin().
#ifndef WS_DEBUG_HEAP
#define WS_DEBUG_HEAP 0
#endif

#if WS_DEBUG_HEAP
#define WS_HEAP_LOG(stage)                                                     \
  do {                                                                         \
    WS_DEBUG_PRINT("[heap] " stage " free=");                                   \
    WS_DEBUG_PRINTLNVAR(WS_FREE_HEAP());                                         \
  } while (0)
#else
#define WS_HEAP_LOG(stage) do { } while (0)
#endif

#define WS_DELAY_WITH_WDT(timeout)                                             \
  {                                                                            \
    unsigned long start = millis();                                            \
    while (millis() - start < timeout) {                                       \
      delay(10);                                                               \
      yield();                                                                 \
      Ws->_wdt->feed();                                                        \
      if (millis() < start) {                                                  \
        start = millis(); /* if rollover */                                    \
      }                                                                        \
    }                                                                          \
  } ///< Delay function

/*!
    @brief  Retry a function until a condition is met or a timeout is reached.
    @param  func
            The function to retry.
    @param  result_type
            The type of the result of the function.
    @param  result_var
            The variable to store the last result of the function.
    @param  condition
            The condition to check the result against.
    @param  timeout
            The maximum time to retry the function.
    @param  interval
            The time to wait between retries.
    @param  ...
            The arguments to pass to the function.
*/
#define RETRY_FUNCTION_UNTIL_TIMEOUT(func, result_var, condition, timeout,     \
                                     interval, ...)                            \
  {                                                                            \
    unsigned long startTime = millis();                                        \
    while (millis() - startTime < timeout) {                                   \
      result_var = func(__VA_ARGS__);                                          \
      if (condition(result_var)) {                                             \
        break;                                                                 \
      }                                                                        \
      if (startTime > millis()) {                                              \
        startTime = millis(); /* if rollover */                                \
      }                                                                        \
      WS_DELAY_WITH_WDT(interval);                                             \
    }                                                                          \
  } ///< Retry a function until a condition is met or a timeout is reached.

#endif // WS_HELPER_MACROS_H