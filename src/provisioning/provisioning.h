/*!
 * @file provisioning.h
 *
 * WipperSnapper shared provisioning
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2024 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#pragma once
#include "components/statusLED/Wippersnapper_StatusLED.h"
#include "filesystem_adapter.h"

void provisioningWarning(filesystemAdapter &adapter, const String &message);
[[noreturn]] void
provisioningHalt(filesystemAdapter &adapter, const String &message,
                 ws_led_status_t status = WS_LED_STATUS_ERROR_RUNTIME);

/** Boot-time parser; the caller owns the adapter and must outlive this object.
 */
class Provisioning {
public:
  explicit Provisioning(filesystemAdapter &adapter) : _adapter(adapter) {}
  void parseSecrets();
  void getSdCsPin();

private:
  filesystemAdapter &_adapter;
};
