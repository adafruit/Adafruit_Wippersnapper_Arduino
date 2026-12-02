/*!
 * @file drvSen6x.h
 *
 * Device driver for the Sensirion SEN6x family: SEN60, SEN62, SEN63C, SEN65,
 * SEN66, SEN68 and SEN69C (particulate matter, plus temperature, humidity,
 * VOC, NOx, CO2 and formaldehyde depending on the model).
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Tyeth Gundry 2026 for Adafruit Industries.
 * Modified (c) by Martin Ebner 2024 https://github.com/MartinEbnerSensirion
 *
 * MIT license, all text here must be included in any redistribution.
 *
 */

#ifndef DRV_SEN6X_H
#define DRV_SEN6X_H

#include "drvBase.h"
#include "sen6x_device.h"
#include <Wire.h>

/// Datasheet 4.3.3: fan speed is unchecked for the first 10s (settling); PM
/// start-up as SEN5x Table 1, up to 30s
#define SEN6X_PM_STARTUP_MS 30000
/// Datasheet Table 4: VOC/NOx events reliably detected after <60s
#define SEN6X_INDEX_STARTUP_MS 60000

/**************************************************************************/
/*!
    @brief  Class that provides a driver interface for the SEN6x sensors.
*/
/**************************************************************************/
class drvSen6x : public drvBase {

public:
  /*******************************************************************************/
  /*!
      @brief    Constructor for a SEN6x sensor.
      @param    i2c
                The I2C interface.
      @param    sensorAddress
                7-bit device address.
      @param    mux_channel
                The I2C multiplexer channel.
      @param    driver_name
                The name of the driver, which selects the model, e.g.
                "sen66". "sen6x" detects the model.
  */
  /*******************************************************************************/
  drvSen6x(TwoWire *i2c, uint16_t sensorAddress, uint32_t mux_channel,
           const char *driver_name)
      : drvBase(i2c, sensorAddress, mux_channel, driver_name) {}

  /*******************************************************************************/
  /*!
      @brief    Initializes the SEN6x sensor and starts measuring.
      @returns  True if initialized successfully, False otherwise.
  */
  /*******************************************************************************/
  bool begin() {
    if (!_sen.init(_i2c, (uint8_t)_address, _name))
      return false;
    if (!_sen.reset())
      return false;
    if (!_sen.startMeasurement())
      return false;
    // Start-up gates (fan settling, gas-index learning) run from here
    _start_ms = millis();
    return true;

    // POTENTIAL CUSTOM SETTINGS (not yet exposed via the v2 properties API):
    //  - Temperature offset / acceleration parameters (setTemperatureOffset...)
    //    to compensate for self-heating in an enclosure.
    //  - Ambient pressure / altitude for CO2 compensation
    //    (setAmbientPressure / setSensorAltitude).
    //  - VOC/NOx algorithm tuning parameters.
    //  - Automatic fan cleaning interval.
  }

  /*******************************************************************************/
  /*!
      @brief    Checks if the sensor has a new measurement ready.
      @returns  True if a new measurement is ready, False otherwise.
  */
  /*******************************************************************************/
  bool IsSensorReady() override { return _sen.dataReady(); }

  /*******************************************************************************/
  /*!
      @brief    Reads the status word and all metrics in one pass so every
                metric in a read pass reflects the same sample. The cached
                values are only replaced when the read succeeds, so the last
                good sample survives a failed read. Values the sensor reports
                as unknown (e.g. CO2 for the first 5-6s, VOC/NOx for the first
                10-11s) are NAN.
      @returns  True if the read succeeded, False otherwise.
  */
  /*******************************************************************************/
  bool ReadSensorData() override {
    return _sen.readStatus() && _sen.readMeasurement();
  }

  /*******************************************************************************/
  /*!
      @brief    Checks a status bit from the last read.
      @param    bit
                One of the SEN6X_STATUS_* bits.
      @returns  True if the bit is set.
  */
  /*******************************************************************************/
  bool StatusSet(uint32_t bit) { return (_sen.status() & bit) != 0; }

  /*******************************************************************************/
  /*!
      @brief    Checks the PM channel is trustworthy: fan settled (datasheet
                4.3.3 / SEN5x Table 1 start-up) and no fan/PM/speed fault.
      @returns  True if PM values may be published, False otherwise.
  */
  /*******************************************************************************/
  bool PmValid() {
    return millis() - _start_ms >= SEN6X_PM_STARTUP_MS &&
           !StatusSet(SEN6X_STATUS_FAN_ERROR | SEN6X_STATUS_PM_ERROR |
                      SEN6X_STATUS_FAN_SPEED_WARNING);
  }

  /*******************************************************************************/
  /*!
      @brief    Checks the gas indices are trustworthy: past the switch-on
                learning window (datasheet Table 4, <60s) and no gas fault.
      @returns  True if VOC/NOx indices may be published, False otherwise.
  */
  /*******************************************************************************/
  bool GasValid() {
    return millis() - _start_ms >= SEN6X_INDEX_STARTUP_MS &&
           !StatusSet(SEN6X_STATUS_GAS_ERROR);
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
    if (!AttemptRead() || StatusSet(SEN6X_STATUS_RHT_ERROR) ||
        isnan(_sen.temperature)) {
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
    if (!AttemptRead() || StatusSet(SEN6X_STATUS_RHT_ERROR) ||
        isnan(_sen.humidity)) {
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
    if (!AttemptRead() || !GasValid() || isnan(_sen.noxIndex)) {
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
    if (!AttemptRead() || !GasValid() || isnan(_sen.vocIndex)) {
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
    if (!AttemptRead() || !PmValid() || isnan(_sen.pm1p0)) {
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
    if (!AttemptRead() || !PmValid() || isnan(_sen.pm2p5)) {
      return false;
    }
    pm25StdEvent->pm25_std = _sen.pm2p5;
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
    if (!AttemptRead() || !PmValid() || isnan(_sen.pm10p0)) {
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
    // NAN = unknown (first 5-6s); CO2 error bits = CO2 sensor fault
    if (!AttemptRead() || isnan(_sen.co2) ||
        StatusSet(SEN6X_STATUS_CO2_1_ERROR | SEN6X_STATUS_CO2_2_ERROR)) {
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
    // NAN = unknown (start-up) or not measured; HCHO error = sensor fault
    if (!AttemptRead() || isnan(_sen.hcho) ||
        StatusSet(SEN6X_STATUS_HCHO_ERROR)) {
      return false;
    }
    gasEvent->gas_concentration_ppb = _sen.hcho;
    return true;
  }

protected:
  Sen6xDevice _sen;    ///< SEN6x protocol and cached measurement
  ulong _start_ms = 0; ///< millis() measurement started
};

#endif // DRV_SEN6X_H
