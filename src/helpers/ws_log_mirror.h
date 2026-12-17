/*!
 * @file src/helpers/ws_log_mirror.h
 *
 * Writes the WipperSnapper debug log to USB Serial and to arduino-pico's
 * debug port as well, when a build sets one (the board's "Debug Port" menu,
 * FQBN option dbgport, which defines DEBUG_RP2040_PORT). On a Pico W with
 * dbgport=Serial1 the log also goes out of UART0 on GP0/GP1, so it survives
 * USB dropping around a sleep.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) 2026 Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#ifndef WS_LOG_MIRROR_H
#define WS_LOG_MIRROR_H

#include <Arduino.h>

#if defined(ARDUINO_ARCH_RP2040) && defined(DEBUG_RP2040_PORT)
/*!
    @brief  A Print that writes to the core's debug port (DEBUG_RP2040_PORT)
            and to USB Serial. The core starts the debug port at 115200
            before setup(). flush() waits until the UART has sent its last
            byte, so a flush just before sleeping gets every line out.
*/
class WsLogMirror : public Print {
public:
  /*!
      @brief  Writes one byte to both outputs.
      @param  c  The byte.
      @return 1 if the debug port took it, else 0.
  */
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *buffer, size_t size) override;
  void flush() override;
};

extern WsLogMirror WsLog; ///< The debug log when a core debug port is set

void WsLogBootWarning();
#else
/*!
    @brief  Nothing to warn about without a core debug port.
*/
inline void WsLogBootWarning() {}
#endif

#endif // WS_LOG_MIRROR_H
