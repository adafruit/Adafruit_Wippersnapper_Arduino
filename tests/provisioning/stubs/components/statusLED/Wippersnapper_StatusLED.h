#pragma once
enum ws_led_status_t { WS_LED_STATUS_ERROR_RUNTIME, WS_LED_STATUS_FS_WRITE };
void statusLEDSolid(ws_led_status_t);
