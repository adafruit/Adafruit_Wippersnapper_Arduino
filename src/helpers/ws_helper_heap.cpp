#include "ws_helper_heap.h"

#if defined(ARDUINO_ARCH_ESP8266) && WS_DEBUG_HEAP
#include <Arduino.h>
#include <cont.h>
#include <ets_sys.h>
#include <stdarg.h>

extern "C" {
// ESP8266 core records the most recent failed allocation, without enabling
// verbose allocator tracing. Zero means no failure has been recorded.
extern void *umm_last_fail_alloc_addr;
extern int umm_last_fail_alloc_size;
}

// Pass the ROM UART writer directly: Serial.begin() can disable the SDK's
// installed printf callback, but heap checkpoints must keep printing.
static void heap_printf(const char *format, ...)
    __attribute__((format(printf, 1, 2)));
static void heap_printf(const char *format, ...) {
  va_list args;
  va_start(args, format);
  ets_vprintf(ets_uart_putc1, format, args);
  va_end(args);
}

void __attribute__((noinline)) ws_heap_log(const char *stage) {
  // Do not use String, Serial, or a printf buffer here: this also runs before
  // C++ global constructors, and must not allocate memory to report memory.
  heap_printf("\n[heap] ");
  for (char c; (c = pgm_read_byte(stage)) != '\0'; ++stage)
    ets_putc(c);

  uint32_t free_heap = ESP.getFreeHeap();
  uint32_t largest = 0;
  uint8_t fragmentation = 0;
#if defined(UMM_INFO)
  ESP.getHeapStats(&free_heap, &largest, &fragmentation);
#endif
  uintptr_t sp;
  __asm__ __volatile__("mov %0, a1" : "=r"(sp));
  bool on_cont = g_pcont && sp >= (uintptr_t)g_pcont->stack &&
                 sp < (uintptr_t)g_pcont->stack_end;
  // cont_free is the sketch stack high-water mark, NOT free system stack.
  // The SP and context identify which stack the checkpoint is executing on.
  uint32_t cont_free = g_pcont ? ESP.getFreeContStack() : 0;
  heap_printf(" free=%u max=%u frag=%u%% sp=%08x ctx=%s cont_free=%u"
              " last_fail=%d caller=%08x\n",
              free_heap, largest, (unsigned)fragmentation, (unsigned)sp,
              on_cont ? "cont" : "sys", cont_free, umm_last_fail_alloc_size,
              (unsigned)(uintptr_t)umm_last_fail_alloc_addr);
}

// Arduino's explicit preinit hook runs after heap/UART/continuation-stack
// initialization and before global C++ constructors. This override exists only
// in diagnostic builds; it must not use objects with dynamic initialization.
extern "C" void preinit(void) {
  // Select UART0 before Serial's global constructor runs.
  uart_buff_switch(0);
  WS_HEAP_LOG("preinit: before global constructors");
}
#endif
