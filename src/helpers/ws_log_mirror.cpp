/*!
 * @file src/helpers/ws_log_mirror.cpp
 *
 * Writes the WipperSnapper debug log to USB Serial and to arduino-pico's
 * debug port (see ws_log_mirror.h).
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
#include "wippersnapper.h"

#if defined(ARDUINO_ARCH_RP2040) && defined(DEBUG_RP2040_PORT)
WsLogMirror WsLog;

/*!
    @brief  True when the debug port is a separate port from USB Serial
            (dbgport=Serial would otherwise print every line twice).
    @return True if both outputs should be written.
*/
static bool wsLogHasUsbCopy() {
  return (const void *)&DEBUG_RP2040_PORT != (const void *)&Serial;
}

/*!
    @brief  Writes a buffer to the debug port, then to USB Serial. The USB
            write skips itself while no host has the port open.
    @param  buffer  The bytes.
    @param  size    How many.
    @return How many bytes the debug port took.
*/
size_t WsLogMirror::write(const uint8_t *buffer, size_t size) {
  size_t written = DEBUG_RP2040_PORT.write(buffer, size);
  if (wsLogHasUsbCopy()) {
    Serial.write(buffer, size);
  }
  return written;
}

/*!
    @brief  Waits until both outputs have sent what they hold.
*/
void WsLogMirror::flush() {
  if (wsLogHasUsbCopy()) {
    Serial.flush();
  }
  DEBUG_RP2040_PORT.flush();
}
#endif
