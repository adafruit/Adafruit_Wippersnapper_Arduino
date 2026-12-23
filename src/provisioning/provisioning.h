/*!
 * @file provisioning.h
 *
 * WipperSnapper Shared Provisioning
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
#pragma once
#include "ConfigJson.h"
#include "components/statusLED/Wippersnapper_StatusLED.h"
#include <Arduino.h>

enum ProvisioningError {
  None,                       ///< Reading or parsing succeeded.
  FileMissing,                ///< The requested file does not exist.
  FileOpenFailed,             ///< The requested file could not be opened for reading.
  JsonEmptyInput,             ///< No JSON content was available to parse.
  JsonIncompleteInput,        ///< Input ended before the JSON document was complete.
  InvalidJson,                ///< The input contains invalid JSON syntax.
  JsonNoMemory,               ///< Insufficient memory to deserialize the JSON document.
  JsonTooDeep,                ///< JSON nesting exceeds the parser's depth limit.
  MissingNetwork,             ///< secrets.json has no network_type_wifi entry.
  EmptyAlternativeNetworks,   ///< alternative_networks is an empty array.
  InvalidAlternativeNetworks, ///< alternative_networks is present but is not an array.
  InvalidIoCredentials,       ///< IO credentials contain default placeholder values.
  InvalidNetworkCredentials   ///< WiFi credentials contain default placeholder values.
}; ///< File reading and provisioning errors

ProvisioningError convertJsonErrorToProvisioningError(DeserializationError error);
String provisioningErrorMessage(ProvisioningError error);
String formatProvisioningError(const char *prefix, const String &message);
void warnViaSerial(const String &message);
void haltWithSerialError(const String &message,
                         ws_led_status_t status = WS_LED_STATUS_ERROR_RUNTIME);

/** Shared provisioning parser; filesystem subclasses provide JSON reading. */
class Provisioning {
public:
  virtual ~Provisioning() = default;
  ProvisioningError parseSecretsFile(); ///< Parses secrets.json; returns None on success
  void getSdCsPinFromConfigFile(); ///< Retrieves the SD card chip select pin from the configuration JSON

protected:
  virtual ProvisioningError readJson(const char *path, JsonDocument &doc) = 0; ///< FS-native JSON read
  virtual void reportWarning(const String &message) = 0; ///< Reports a warning without halting
};
