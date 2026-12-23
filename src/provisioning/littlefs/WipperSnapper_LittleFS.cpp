/*!
 * @file Wippersnapper_LittleFS.cpp
 *
 * Interfaces with LittleFS filesystem for ESP32, ESP8266 platforms.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2021-2024 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#if defined(ARDUINO_FEATHER_ESP32) ||                                          \
    defined(ARDUINO_ESP8266_ADAFRUIT_HUZZAH) ||                                \
    defined(ARDUINO_ADAFRUIT_ITSYBITSY_ESP32) ||                               \
    defined(ARDUINO_ADAFRUIT_FEATHER_ESP32_V2) ||                              \
    defined(ARDUINO_ADAFRUIT_QTPY_ESP32_PICO) ||                               \
    defined(ARDUINO_SPARKLEMOTION_ESP32) ||                                    \
    defined(ARDUINO_SPARKLEMOTIONMINI_ESP32) ||                                \
    defined(ARDUINO_SPARKLEMOTIONSTICK_ESP32) ||                               \
    defined(ARDUINO_ADAFRUIT_QTPY_ESP32C3) || defined(ARDUINO_ESP32_DEV) ||    \
    defined(ESP32_DEV) || defined(ARDUINO_ADAFRUIT_FEATHER_ESP32C6) ||         \
    defined(ARDUINO_DFROBOT_FIREBEETLE_2_ESP32C5) ||                           \
    defined(WS_LILYGO_T_DONGLE_C5) || defined(ARDUINO_ESP32C5_DEV) ||          \
    defined(ARDUINO_ESP32C3_DEV)
#include "WipperSnapper_LittleFS.h"

#include "../provisioning.h"

WipperSnapper_LittleFS::WipperSnapper_LittleFS() {
  if (!LittleFS.begin())
    haltWithSerialError("Failure initializing LittleFS!");
}
WipperSnapper_LittleFS::~WipperSnapper_LittleFS() { LittleFS.end(); }

void WipperSnapper_LittleFS::handleProvisioningResult(
    ProvisioningError error) {
  if (error != ProvisioningError::None)
    haltWithSerialError(provisioningErrorMessage(error));
}

void WipperSnapper_LittleFS::reportWarning(const String &message) {
  warnViaSerial(message);
}

ProvisioningError WipperSnapper_LittleFS::readJson(const char *path,
                                                JsonDocument &doc) {
  doc.clear();
  if (!LittleFS.exists(path))
    return ProvisioningError::FileMissing;
  File file = LittleFS.open(path, "r");
  if (!file)
    return ProvisioningError::FileOpenFailed;
  DeserializationError error = deserializeJson(doc, file);
  file.close();
  if (error)
    doc.clear();
  return convertJsonErrorToProvisioningError(error);
}
#endif
