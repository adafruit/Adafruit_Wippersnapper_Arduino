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
#include "ConfigJson.h"
#include "components/statusLED/Wippersnapper_StatusLED.h"
#include <Arduino.h>

enum class JsonReadStatus { Ok, Missing, OpenFailed, InvalidJson };
struct JsonReadResult {
  JsonReadStatus status;
  DeserializationError error;
  JsonReadResult(JsonReadStatus s,
                 DeserializationError e = DeserializationError::Ok)
      : status(s), error(e) {}
};

/** Non-owning provisioning backend. Native handles never escape readJson(). */
class filesystemAdapter {
public:
  virtual ~filesystemAdapter() = default;
  /** Clear doc before reading; close the file and clear partial JSON on error.
   */
  virtual JsonReadResult readJson(const char *path, JsonDocument &doc) = 0;
};

String provisioningDiagnostic(const char *prefix, const String &message);
void provisioningWarning(const String &message);
[[noreturn]] void
provisioningHalt(const String &message,
                ws_led_status_t status = WS_LED_STATUS_ERROR_RUNTIME);

/** Parsing outcomes; concrete adapters decide how to report them. */
struct ProvisioningResult {
  String error;
  String alternativeNetworksWarning;
  String countryWarning;
  // Validation must fail even if allocating the diagnostic text fails.
  bool success = false;
  bool ok() const { return success; }
};

/** Boot-time parser; the caller owns the adapter and must outlive this object.
 */
class Provisioning {
public:
  explicit Provisioning(filesystemAdapter &adapter) : _adapter(adapter) {}
  ProvisioningResult parseSecrets();
  void getSdCsPin();

private:
  filesystemAdapter &_adapter;
};
