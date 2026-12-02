/*!
 * @file sen6x_device.h
 *
 * Protocol layer shared by the WipperSnapper SEN6x drivers. One table-driven
 * implementation on top of Sensirion Core covers the whole Sensirion SEN6x
 * family: SEN60, SEN62, SEN63C, SEN65, SEN66, SEN68 and SEN69C.
 *
 * SEN62..SEN69C share one command set at 0x6B and differ only in the
 * "read measured values" command and the words it returns. The discontinued
 * SEN60 sits at 0x6C and has its own command set and status word, but uses
 * the same Sensirion I2C framing.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Tyeth Gundry 2026 for Adafruit Industries.
 *
 * MIT license, all text here must be included in any redistribution.
 *
 */

#ifndef SEN6X_DEVICE_H
#define SEN6X_DEVICE_H

#include <Arduino.h>
#include <SensirionCore.h>
#include <Wire.h>

#define SEN6X_STATUS_FAN_SPEED_WARNING (1UL << 21) ///< Fan speed out of range
#define SEN6X_STATUS_CO2_1_ERROR (1UL << 12)       ///< CO2 sensor error (CO2-1)
#define SEN6X_STATUS_PM_ERROR (1UL << 11)          ///< PM sensor error
#define SEN6X_STATUS_HCHO_ERROR (1UL << 10)        ///< HCHO sensor error
#define SEN6X_STATUS_CO2_2_ERROR (1UL << 9)        ///< CO2 sensor error (CO2-2)
#define SEN6X_STATUS_GAS_ERROR (1UL << 7)          ///< VOC/NOx sensor error
#define SEN6X_STATUS_RHT_ERROR (1UL << 6)          ///< RH/T sensor error
#define SEN6X_STATUS_FAN_ERROR (1UL << 4)          ///< Fan error

/**************************************************************************/
/*!
    @brief  Describes one SEN6x model: how to read it and which values its
            measurement frame carries, after the four PM mass concentrations.
*/
/**************************************************************************/
struct Sen6xModel {
  const char *name; ///< Lower-case model name, as used for the device name
  uint16_t readCmd; ///< "Read measured values" command
  uint8_t numWords; ///< Words returned by readCmd
  bool hasRht;      ///< Humidity and temperature follow PM
  bool hasVocNox;   ///< VOC and NOx indices follow RH/T
  bool hasHcho;     ///< Formaldehyde (ppb) follows VOC/NOx
  bool hasCo2;      ///< CO2 (ppm) is the last word
  bool co2Signed;   ///< CO2 is int16 (SEN63C/SEN69C) rather than uint16
  bool isSen60;     ///< SEN60 command set (0x6C) instead of SEN6x (0x6B)
};

/**************************************************************************/
/*!
    @brief  Talks to any SEN6x model over I2C and caches its latest
            measurement. Values that the sensor reports as unknown, or that
            the model does not measure, are NAN.
*/
/**************************************************************************/
class Sen6xDevice {
public:
  /*******************************************************************************/
  /*!
      @brief    Looks up a model by name (case-insensitive), e.g. "sen68".
      @param    name
                The model or device name.
      @returns  The model, or nullptr if the name is not a SEN6x model.
  */
  /*******************************************************************************/
  static const Sen6xModel *findModel(const char *name) {
    size_t count;
    const Sen6xModel *models = getModels(count);
    for (size_t i = 0; i < count; i++) {
      if (strncasecmp(name, models[i].name, strlen(models[i].name)) == 0)
        return &models[i];
    }
    return nullptr;
  }

  /*******************************************************************************/
  /*!
      @brief    Sets the I2C bus and address, and picks the model. A name that
                is not a specific model (e.g. "sen6x") is detected from the
                address (0x6C is a SEN60) or the product name.
      @param    i2c
                The I2C bus.
      @param    address
                7-bit I2C address.
      @param    name
                The device name, e.g. "sen66", or "sen6x" to detect.
      @returns  True if the model is known, False otherwise.
  */
  /*******************************************************************************/
  bool init(TwoWire *i2c, uint8_t address, const char *name) {
    _i2c = i2c;
    _address = address;
    _model = findModel(name);
    if (_model == nullptr && address == 0x6C)
      _model = findModel("sen60");
    if (_model == nullptr)
      _model = detectModel();
    return _model != nullptr;
  }

  /*******************************************************************************/
  /*!
      @brief    Resets the sensor and waits for it to restart.
      @returns  True if the command was acknowledged, False otherwise.
  */
  /*******************************************************************************/
  bool reset() {
    if (_model->isSen60)
      return sendCommand(0x3F8D, 1000); // 1 ms + 1 s start-up
    return sendCommand(0xD304, 1200);
  }

  /*******************************************************************************/
  /*!
      @brief    Starts continuous measurement.
      @returns  True if the command was acknowledged, False otherwise.
  */
  /*******************************************************************************/
  bool startMeasurement() {
    return _model->isSen60 ? sendCommand(0x2152, 1) : sendCommand(0x0021, 50);
  }

  /*******************************************************************************/
  /*!
      @brief    Checks whether a new measurement is ready.
      @returns  True if new data is ready, False if not or on error.
  */
  /*******************************************************************************/
  bool dataReady() {
    uint16_t word;
    if (_model->isSen60)
      return readWords(0xE4B8, 1, &word, 1) && (word & 0x07FF) != 0;
    return readWords(0x0202, 20, &word, 1) && (word & 0x0001) != 0;
  }

  /*******************************************************************************/
  /*!
      @brief    Reads the device status into status(), using the SEN6x 32-bit
                layout for every model (SEN60 fan bits are mapped onto it).
      @returns  True if the status was read, False otherwise.
  */
  /*******************************************************************************/
  bool readStatus() {
    uint16_t words[2];
    if (_model->isSen60) {
      if (!readWords(0xE00B, 1, words, 1))
        return false;
      _status = words[0] & SEN6X_STATUS_FAN_ERROR;
      if (words[0] & (1U << 1))
        _status |= SEN6X_STATUS_FAN_SPEED_WARNING;
      return true;
    }
    if (!readWords(0xD206, 20, words, 2))
      return false;
    _status = ((uint32_t)words[0] << 16) | words[1];
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Reads the measured values and decodes them for this model.
                The cached values are only replaced when the read succeeds.
      @returns  True if the measurement was read, False otherwise.
  */
  /*******************************************************************************/
  bool readMeasurement() {
    uint16_t w[10];
    if (!readWords(_model->readCmd, _model->isSen60 ? 1 : 20, w,
                   _model->numWords))
      return false;
    pm1p0 = scaledU16(w[0], 10.0f);
    pm2p5 = scaledU16(w[1], 10.0f);
    pm4p0 = scaledU16(w[2], 10.0f);
    pm10p0 = scaledU16(w[3], 10.0f);
    uint8_t i = 4;
    humidity = temperature = vocIndex = noxIndex = hcho = co2 = NAN;
    if (_model->hasRht) {
      humidity = scaledI16(w[i++], 100.0f);
      temperature = scaledI16(w[i++], 200.0f);
    }
    if (_model->hasVocNox) {
      vocIndex = scaledI16(w[i++], 10.0f);
      noxIndex = scaledI16(w[i++], 10.0f);
    }
    if (_model->hasHcho)
      hcho = scaledU16(w[i++], 10.0f);
    if (_model->hasCo2)
      co2 = _model->co2Signed ? scaledI16(w[i], 1.0f) : scaledU16(w[i], 1.0f);
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    The model in use.
      @returns  The model, or nullptr before a successful init().
  */
  /*******************************************************************************/
  const Sen6xModel *model() const { return _model; }

  /*******************************************************************************/
  /*!
      @brief    The last status word read by readStatus().
      @returns  Status bits, see the SEN6X_STATUS_* defines.
  */
  /*******************************************************************************/
  uint32_t status() const { return _status; }

  float pm1p0 = NAN;       ///< PM1.0 mass concentration, ug/m3
  float pm2p5 = NAN;       ///< PM2.5 mass concentration, ug/m3
  float pm4p0 = NAN;       ///< PM4.0 mass concentration, ug/m3
  float pm10p0 = NAN;      ///< PM10 mass concentration, ug/m3
  float humidity = NAN;    ///< Relative humidity, %
  float temperature = NAN; ///< Temperature, degrees C
  float vocIndex = NAN;    ///< VOC index (1-500, 100 is normal)
  float noxIndex = NAN;    ///< NOx index (1-500, 1 is normal)
  float hcho = NAN;        ///< Formaldehyde, ppb
  float co2 = NAN;         ///< CO2, ppm

private:
  /*******************************************************************************/
  /*!
      @brief    The supported models. findModel() compares name prefixes, so
                a generic name such as "sen6x" matches none of them.
      @param    count
                Set to the number of models.
      @returns  The model table.
  */
  /*******************************************************************************/
  static const Sen6xModel *getModels(size_t &count) {
    static const Sen6xModel models[] = {
        // name, readCmd, words, RHT, VOC/NOx, HCHO, CO2, CO2 signed, SEN60
        {"sen60", 0xEC05, 9, false, false, false, false, false, true},
        {"sen62", 0x04A3, 6, true, false, false, false, false, false},
        {"sen63c", 0x0471, 7, true, false, false, true, true, false},
        {"sen65", 0x0446, 8, true, true, false, false, false, false},
        {"sen66", 0x0300, 9, true, true, false, true, false, false},
        {"sen68", 0x0467, 9, true, true, true, false, false, false},
        {"sen69c", 0x04B5, 10, true, true, true, true, true, false},
    };
    count = sizeof(models) / sizeof(models[0]);
    return models;
  }

  /*******************************************************************************/
  /*!
      @brief    Detects the model from the product name (e.g. "SEN66"),
                readable at 0x6B by every model except the SEN60.
      @returns  The model, or nullptr if it could not be identified.
  */
  /*******************************************************************************/
  const Sen6xModel *detectModel() {
    uint16_t words[16];
    if (!readWords(0xD014, 20, words, 16))
      return nullptr;
    char name[33];
    for (uint8_t i = 0; i < 16; i++) {
      name[2 * i] = (char)(words[i] >> 8);
      name[2 * i + 1] = (char)(words[i] & 0xFF);
    }
    name[32] = '\0';
    return findModel(name);
  }

  /*******************************************************************************/
  /*!
      @brief    Sends a command and waits for it to execute.
      @param    cmd
                16-bit command.
      @param    delayMs
                Execution time to wait, in milliseconds.
      @returns  True if the sensor acknowledged the command.
  */
  /*******************************************************************************/
  bool sendCommand(uint16_t cmd, uint16_t delayMs) {
    uint8_t buffer[2];
    SensirionI2CTxFrame tx =
        SensirionI2CTxFrame::createWithUInt16Command(cmd, buffer, 2);
    uint16_t error = SensirionI2CCommunication::sendFrame(_address, tx, *_i2c);
    delay(delayMs);
    return error == 0;
  }

  /*******************************************************************************/
  /*!
      @brief    Sends a read command and receives CRC-checked 16-bit words.
      @param    cmd
                16-bit command.
      @param    delayMs
                Execution time to wait before reading, in milliseconds.
      @param    words
                Destination for the received words.
      @param    numWords
                Number of words to read (at most 16).
      @returns  True if all words were received with valid CRCs.
  */
  /*******************************************************************************/
  bool readWords(uint16_t cmd, uint16_t delayMs, uint16_t *words,
                 uint8_t numWords) {
    if (!sendCommand(cmd, delayMs))
      return false;
    uint8_t buffer[48]; // 16 words of 2 data bytes + CRC
    size_t numBytes = (size_t)numWords * 3;
    SensirionI2CRxFrame rx(buffer, numBytes);
    if (SensirionI2CCommunication::receiveFrame(_address, numBytes, rx,
                                                *_i2c) != 0)
      return false;
    uint16_t error = 0;
    for (uint8_t i = 0; i < numWords; i++)
      error |= rx.getUInt16(words[i]);
    return error == 0;
  }

  /*******************************************************************************/
  /*!
      @brief    Scales an unsigned value, mapping 0xFFFF (unknown) to NAN.
      @param    raw
                Raw word.
      @param    divisor
                Scale factor from the datasheet.
      @returns  The scaled value, or NAN.
  */
  /*******************************************************************************/
  static float scaledU16(uint16_t raw, float divisor) {
    return raw == 0xFFFF ? NAN : raw / divisor;
  }

  /*******************************************************************************/
  /*!
      @brief    Scales a signed value, mapping 0x7FFF (unknown) to NAN.
      @param    raw
                Raw word.
      @param    divisor
                Scale factor from the datasheet.
      @returns  The scaled value, or NAN.
  */
  /*******************************************************************************/
  static float scaledI16(uint16_t raw, float divisor) {
    return raw == 0x7FFF ? NAN : (int16_t)raw / divisor;
  }

  TwoWire *_i2c = nullptr;            ///< I2C bus
  uint8_t _address = 0;               ///< 7-bit I2C address
  const Sen6xModel *_model = nullptr; ///< Model in use
  uint32_t _status = 0;               ///< Last status word
};

#endif // SEN6X_DEVICE_H
