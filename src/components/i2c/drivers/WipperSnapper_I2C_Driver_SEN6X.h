/*!
 * @file WipperSnapper_I2C_Driver_SEN6X.h
 *
 * Device driver for the Sensirion SEN6x family: SEN60, SEN62, SEN63C, SEN65,
 * SEN66, SEN68 and SEN69C (particulate matter, plus temperature, humidity,
 * VOC, NOx, CO2 and formaldehyde depending on the model).
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Tyeth Gundry 2022 for Adafruit Industries.
 * Modified (c) by Martin Ebner 2024 https://github.com/MartinEbnerSensirion
 *
 * MIT license, all text here must be included in any redistribution.
 *
 */

#ifndef WipperSnapper_I2C_Driver_SEN6X_H
#define WipperSnapper_I2C_Driver_SEN6X_H

#include "WipperSnapper_I2C_Driver.h"
#include "sen6x_device.h"
#include <Wire.h>

/**************************************************************************/
/*!
    @brief  Class that provides a driver interface for the SEN6x sensors.
*/
/**************************************************************************/
class WipperSnapper_I2C_Driver_SEN6X : public WipperSnapper_I2C_Driver {

public:
  /*******************************************************************************/
  /*!
      @brief    Constructor for a SEN6x sensor.
      @param    i2c
                The I2C interface.
      @param    sensorAddress
                7-bit device address.
      @param    deviceName
                The device name, e.g. "sen66". "sen6x" detects the model.
  */
  /*******************************************************************************/
  WipperSnapper_I2C_Driver_SEN6X(TwoWire *i2c, uint16_t sensorAddress,
                                 const char *deviceName)
      : WipperSnapper_I2C_Driver(i2c, sensorAddress) {
    _i2c = i2c;
    _sensorAddress = sensorAddress;
    strncpy(_deviceName, deviceName, sizeof(_deviceName) - 1);
    _deviceName[sizeof(_deviceName) - 1] = '\0';
  }

  /*******************************************************************************/
  /*!
      @brief    Initializes the SEN6x sensor and starts measuring.
      @returns  True if initialized successfully, False otherwise.
  */
  /*******************************************************************************/
  bool begin() {
    if (!_sen.init(_i2c, (uint8_t)_sensorAddress, _deviceName))
      return false;
    if (!_sen.reset())
      return false;
    // Wait 1 second for sensors to start recording + 100ms for reset command
    delay(1100);
    return _sen.startMeasurement();
  }

  /*******************************************************************************/
  /*!
      @brief    Checks if sensor was read within last 1s, or is the first read.
      @returns  True if the sensor was recently read, False otherwise.
  */
  bool HasBeenReadInLastSecond() {
    return _lastRead != 0 && millis() - _lastRead < ONE_SECOND_IN_MILLIS;
  }

  /*******************************************************************************/
  /*!
      @brief    Checks if the sensor is ready to be read
      @returns  True if the sensor is ready, False otherwise.
  */
  /*******************************************************************************/
  bool IsSensorReady() {
    for (int i = 0; i < 2; i++) {
      if (_sen.dataReady()) {
        return true;
      }
      delay(100);
    }
    return false;
  }

  /*******************************************************************************/
  /*!
      @brief    Reads the sensor.
      @returns  True if the sensor was read successfully, False otherwise.
  */
  /*******************************************************************************/
  bool ReadSensorData() {
    // dont read sensor more than once per second
    if (HasBeenReadInLastSecond()) {
      return true;
    }

    if (!IsSensorReady()) {
      return false;
    }

    if (!_sen.readMeasurement()) {
      return false;
    }
    _lastRead = millis();
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Gets the SEN6x's current temperature.
      @param    tempEvent
                Pointer to an Adafruit_Sensor event.
      @returns  True if the temperature was obtained successfully, False
                otherwise.
  */
  /*******************************************************************************/
  bool getEventAmbientTemp(sensors_event_t *tempEvent) {
    if (!ReadSensorData() || isnan(_sen.temperature)) {
      return false;
    }
    tempEvent->temperature = _sen.temperature;
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Gets the SEN6x's current relative humidity reading.
      @param    humidEvent
                Pointer to an Adafruit_Sensor event.
      @returns  True if the humidity was obtained successfully, False
                otherwise.
  */
  /*******************************************************************************/
  bool getEventRelativeHumidity(sensors_event_t *humidEvent) {
    if (!ReadSensorData() || isnan(_sen.humidity)) {
      return false;
    }
    humidEvent->relative_humidity = _sen.humidity;
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Gets the SEN6x's current NOX reading.
                Note: Unknown on models without a gas sensor, and during the
                first 10..11 seconds after power-on or device reset.
      @param    noxIndexEvent
                  Adafruit Sensor event for NOx Index (0-500, 1 is normal)
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  /*******************************************************************************/
  bool getEventNOxIndex(sensors_event_t *noxIndexEvent) {
    if (!ReadSensorData() || isnan(_sen.noxIndex)) {
      return false;
    }
    noxIndexEvent->nox_index = _sen.noxIndex;
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Gets the SEN6x's current VOC reading.
      @param    vocIndexEvent
                  Adafruit Sensor event for VOC Index (1-500, 100 is normal)
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  /*******************************************************************************/
  bool getEventVOCIndex(sensors_event_t *vocIndexEvent) {
    if (!ReadSensorData() || isnan(_sen.vocIndex)) {
      return false;
    }
    vocIndexEvent->voc_index = _sen.vocIndex;
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Gets the SEN6x sensor's PM1.0 STD reading.
      @param    pm10StdEvent
                  Adafruit Sensor event for PM1.0
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  /*******************************************************************************/
  bool getEventPM10_STD(sensors_event_t *pm10StdEvent) {
    if (!ReadSensorData() || isnan(_sen.pm1p0)) {
      return false;
    }
    pm10StdEvent->pm10_std = _sen.pm1p0;
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Gets the SEN6x sensor's PM2.5 STD reading.
      @param    pm25StdEvent
                  Adafruit Sensor event for PM2.5
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  /*******************************************************************************/
  bool getEventPM25_STD(sensors_event_t *pm25StdEvent) {
    if (!ReadSensorData() || isnan(_sen.pm2p5)) {
      return false;
    }
    pm25StdEvent->pm25_std = _sen.pm2p5;
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Gets the SEN6x sensor's PM4.0 STD reading.
      @param    pm40StdEvent
                  Adafruit Sensor event for PM4.0
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  /*******************************************************************************/
  bool getEventPM40_STD(sensors_event_t *pm40StdEvent) {
    if (!ReadSensorData() || isnan(_sen.pm4p0)) {
      return false;
    }
    pm40StdEvent->data[0] = _sen.pm4p0;
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Gets the SEN6x sensor's PM10.0 STD reading.
      @param    pm100StdEvent
                  Adafruit Sensor event for PM10.0
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  /*******************************************************************************/
  bool getEventPM100_STD(sensors_event_t *pm100StdEvent) {
    if (!ReadSensorData() || isnan(_sen.pm10p0)) {
      return false;
    }
    pm100StdEvent->pm100_std = _sen.pm10p0;
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Gets the SEN6x sensor's CO2 reading (SEN63C, SEN66, SEN69C).
      @param    co2Event
                  Adafruit Sensor event for CO2
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  /*******************************************************************************/
  bool getEventCO2(sensors_event_t *co2Event) {
    if (!ReadSensorData() || isnan(_sen.co2)) {
      return false;
    }
    co2Event->CO2 = _sen.co2;
    return true;
  }

  /*******************************************************************************/
  /*!
      @brief    Gets the SEN6x sensor's formaldehyde (HCHO) reading (SEN68,
                SEN69C).
      @param    gasEvent
                  Adafruit Sensor event for gas concentration, in ppb
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  /*******************************************************************************/
  bool getEventGasConcentrationPPB(sensors_event_t *gasEvent) {
    if (!ReadSensorData() || isnan(_sen.hcho)) {
      return false;
    }
    gasEvent->gas_concentration_ppb = _sen.hcho;
    return true;
  }

protected:
  Sen6xDevice _sen;         ///< SEN6x protocol and cached measurement
  char _deviceName[8] = ""; ///< Device name, selects the model
  ulong _lastRead = 0;      ///< Last time the sensor was read
};

#endif // WipperSnapper_I2C_Driver_SEN6X
