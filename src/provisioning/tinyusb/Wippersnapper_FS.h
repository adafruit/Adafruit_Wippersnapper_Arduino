/*!
 * @file Wippersnapper_FS.h
 *
 * Wippersnapper filesystem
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
#ifndef WIPPERSNAPPER_FS_V2_H
#define WIPPERSNAPPER_FS_V2_H

#include "Adafruit_SPIFlash.h"
#include "Adafruit_TinyUSB.h"
#include "SdFat_Adafruit_Fork.h"
// using f_mkfs() for formatting
// clang-format off
#include "fatfs/ff.h" // ff.h defines BYTE/DWORD etc. that diskio.h needs
#include "fatfs/diskio.h"
// clang-format on

#include "../provisioning.h"
#include "wippersnapper.h"

// forward decl.
class wippersnapper;
struct displayConfig;

// global TinyUSB callbacks
int32_t qspi_msc_write_cb_v2(uint32_t lba, uint8_t *buffer, uint32_t bufsize);
int32_t qspi_msc_read_cb_v2(uint32_t lba, void *buffer, uint32_t bufsize);
void qspi_msc_flush_cb_v2(void);

/*!
    @brief  Class that handles Wippersnapper's optional filesystem commands
                and storage.
*/
class Wippersnapper_FS : public Provisioning {
public:
  Wippersnapper_FS();
  ~Wippersnapper_FS() override;

  void initUSBMSC();

  void handleProvisioningResult(ProvisioningError error);

  bool writeFSContents();
  void fsHalt(String msg);
  void fsHalt(String msg, ws_led_status_t ledStatusColor);
  void eraseCPFS();

  bool createBootFile();
  void writeToBootOut(PGM_P str, bool halt = false);
  void eraseBootFile();

  // Secrets.json API
  void createSecretsFile();
  bool getSecretsFile();
#ifdef ARDUINO_FUNHOUSE_ESP32S2
  void parseDisplayConfig(displayConfig &displayFile);
  void createDisplayConfig();
#endif
protected:
  ProvisioningError readJson(const char *path, JsonDocument &doc) override;
  void reportWarning(const String &message) override;

private:
  void appendDiagnostic(const char *message);
  void prepareForHalt();
  void secretsComplete();
  bool _bootLogReady = false;
  bool _is_secrets_file_empty = false;
};
extern wippersnapper *Ws;
#endif // Wippersnapper_FS_V2_V2_H
