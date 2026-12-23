/*!
 * @file Wippersnapper_LittleFS.h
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
#ifndef WIPPERSNAPPER_LITTLEFS_V2_H
#define WIPPERSNAPPER_LITTLEFS_V2_H

#include "../filesystem_adapter.h"
#include <LittleFS.h>

struct ProvisioningResult;

/*!
    @brief  Class that handles WipperSnapper's LittleFS filesystem.
*/
class WipperSnapper_LittleFS : public filesystemAdapter {
public:
  WipperSnapper_LittleFS();
  ~WipperSnapper_LittleFS();
  void handleProvisioningResult(const ProvisioningResult &result);
  JsonReadResult readJson(const char *path, JsonDocument &doc) override;
};
#endif // WIPPERSNAPPER_LITTLEFS_H
