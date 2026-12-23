#ifndef WS_HELPER_HEAP_H
#define WS_HELPER_HEAP_H

// Enable with -DWS_DEBUG_HEAP=1 for ESP8266 startup/memory diagnostics.
#ifndef WS_DEBUG_HEAP
#define WS_DEBUG_HEAP 0
#endif

#if defined(ARDUINO_ARCH_ESP8266) && WS_DEBUG_HEAP
#include <pgmspace.h>

// Stage names are in flash. Uses ROM UART output, including before Serial.begin.
void ws_heap_log(const char *stage);
#define WS_HEAP_LOG(stage) ws_heap_log(PSTR(stage))

// Declare checkpoints on either side of a global object's initialization.
class WsHeapCheckpoint {
public:
  explicit WsHeapCheckpoint(const char *stage) { ws_heap_log(stage); }
};
#else
#define WS_HEAP_LOG(stage) do { } while (0)
#endif

#endif // WS_HELPER_HEAP_H
