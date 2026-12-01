/*!
 * @file drvBase.h
 *
 * Base implementation for I2C device drivers.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2025-2026 for Adafruit Industries.
 *
 * MIT license, all text here must be included in any redistribution.
 *
 */

#ifndef DRV_BASE_H
#define DRV_BASE_H
#include "../../../helpers/ws_helper_macros.h"
#include "../../../helpers/ws_helper_pins.h"
#include <Adafruit_Sensor.h>
#include <Arduino.h>
#include <Wire.h>
#include <functional>
#include <map>
#include <protos/i2c.pb.h>

struct DecodedSetting; ///< Forward declaration

/*! Size of the device name buffer, exactly matches ws_i2c_Add.name in
    i2c.pb.h */
#define DRV_BASE_NAME_LEN (sizeof(((ws_i2c_Add *)0)->name))
/*! Size of the pin name buffers, exactly matches
    ws_i2c_AddressSpace.pin_scl/pin_sda in i2c.pb.h */
#define DRV_BASE_PIN_NAME_LEN (sizeof(((ws_i2c_AddressSpace *)0)->pin_scl))
/*! Max number of sensor TypesEntry per device, exactly matches
    ws_i2c_Add.types in i2c.pb.h */
#define DRV_BASE_MAX_SENSORS                                                   \
  (sizeof(((ws_i2c_Add *)0)->types) / sizeof(ws_i2c_Add_TypesEntry))
static_assert(sizeof(WsPinName::name) >= DRV_BASE_PIN_NAME_LEN,
              "WsPinName.name must hold any ws_i2c_AddressSpace pin name");

#ifndef ONE_SECOND_IN_MS
#define ONE_SECOND_IN_MS 1000 ///< One second expressed in milliseconds
#endif
/*! Initial value for _sensor_period_prv: backdates the last-publish stamp so
    a newly added device publishes its first reading on the next update() pass
    instead of waiting out a full period. Name kept in sync with the v1 driver
    base (src/components/i2c/drivers/WipperSnapper_I2C_Driver.h on main). */
#define PERIOD_24HRS_AGO_MILLIS (millis() - (24 * 60 * 60 * 1000))
/*! _tick_lead_ms value for drivers whose fastTick() must run continuously
    (host-side algorithms such as the SGP gas index), rather than only in the
    window before a read is due. */
#define TICK_ALWAYS UINT32_MAX
#define UINT12_MAX 0xFFF ///< Maximum value for a 12-bit unsigned integer

/*!
    @brief  Base class for I2C Drivers.
*/
class drvBase {

public:
  /*!
      @brief    Instanciates an I2C sensor.
      @param    i2c
                The I2C hardware interface, default is Wire.
      @param    address
                The I2C sensor's unique address.
      @param    mux_channel
                An optional channel number used to address a device on a I2C
     MUX.
      @param    driver_name
                The name of the driver.
  */
  drvBase(TwoWire *i2c, uint16_t address, uint32_t mux_channel,
          const char *driver_name) {
    _i2c = i2c;
    _address = address;
    _i2c_mux_addr = 0x0;
    _i2c_mux_channel = mux_channel;
    strncpy(_name, driver_name, sizeof(_name) - 1);
    _name[sizeof(_name) - 1] = '\0';
    _did_read_send = false;
    _sensor_period = 0;
    _sensor_period_prv = PERIOD_24HRS_AGO_MILLIS;
    _last_fast_tick = PERIOD_24HRS_AGO_MILLIS;
    _sensors_count = 0;
  }

  /*!
      @brief    Destructor for an I2C sensor.
  */
  virtual ~drvBase() {}

  /*!
      @brief    Gets the name of the driver.
      @returns  The driver's name.
  */
  const char *GetDrvName() { return _name; }

  /*!
      @brief    Gets the I2C device's address.
      @returns  The I2C device's unique i2c address.
  */
  uint16_t GetAddress() { return _address; }

  /*!
      @brief    Gets the I2C MUX address.
      @returns  The I2C MUX address.
  */
  uint32_t GetMuxAddress() { return _i2c_mux_addr; }

  /*!
      @brief    Sets the I2C MUX address.
      @param    mux_address
                The I2C MUX address.
  */
  void SetMuxAddress(uint32_t mux_address) { _i2c_mux_addr = mux_address; }

  /*!
      @brief    Validates and sets the I2C bus pin names for this driver,
                resolving each to its pin number.
      @param    pin_scl
                The SCL pin name.
      @param    pin_sda
                The SDA pin name.
      @returns  True if both names are non-null, fit without truncation,
                and resolve to pin numbers; False otherwise.
  */
  bool SetPins(const char *pin_scl, const char *pin_sda) {
    bool scl_ok = _pin_scl.Set(pin_scl);
    bool sda_ok = _pin_sda.Set(pin_sda);
    return scl_ok && sda_ok;
  }

  /*!
      @brief    Gets the SCL pin name for this driver's I2C bus.
      @returns  The SCL pin name.
  */
  const char *GetPinSCL() { return _pin_scl.name; }

  /*!
      @brief    Gets the SDA pin name for this driver's I2C bus.
      @returns  The SDA pin name.
  */
  const char *GetPinSDA() { return _pin_sda.name; }

  /*!
      @brief    Gets the I2C MUX channel connected to the I2C device.
      @returns  The desired MUX channel.
  */
  uint32_t GetMuxChannel() { return _i2c_mux_channel; }

  /*!
      @brief    Checks if the I2C driver is attached to an I2C MUX.
      @returns  True if the I2C driver uses an I2C MUX, False otherwise.
  */
  bool HasMux() { return _i2c_mux_addr != 0; }

  /*!
      @brief    Validates an i2c device's sensor types. Static so it can be
                called before a driver is constructed.
      @param    types
                Pointer to an array of TypesEntry objects.
      @param    types_count
                The number of sensor types in the array.
      @returns  True if all sensor types are valid, False if any entry has
                an unspecified sensor type.
  */
  static bool ValidateSensorTypes(const ws_i2c_Add_TypesEntry *types,
                                  size_t types_count) {
    for (size_t i = 0; i < types_count; i++) {
      if (types[i].value == ws_sensor_Type_T_UNSPECIFIED)
        return false;
    }
    return true;
  }

  /*!
      @brief    Configures an i2c device's sensors.
      @param    types
                Pointer to an array of TypesEntry objects.
      @param    types_count
                The number of active sensors to read from the device.
  */
  void EnableSensorReads(ws_i2c_Add_TypesEntry *types, size_t types_count) {
    _sensors_count = types_count;
    for (size_t i = 0; i < _sensors_count; i++) {
      _sensors[i] = types[i];
    }
  }

  /*!
      @brief    Gets the number of enabled sensors.
      @returns  The number of enabled sensors.
  */
  size_t GetEnabledSensorCnt() { return _sensors_count; }

  /*!
      @brief    Gets whether the last read was sent to IO.
      @returns  True if the last read was sent successfully, False otherwise.
  */
  bool GetDidReadSend() const { return _did_read_send; }

  /*!
      @brief    Sets whether the last read was sent to IO.
      @param    did_read_send
                True if the read was sent successfully, False otherwise.
  */
  void SetDidReadSend(bool did_read_send) { _did_read_send = did_read_send; }

  /*!
      @brief    Initializes the I2C sensor and begins I2C.
      @returns  True if initialized successfully, False otherwise.
  */
  virtual bool begin() = 0;

  /*!
      @brief    Sets the sensor's period and converts from seconds to
                milliseconds.
      @param    period The period for the sensor to return values within, in
                seconds.
  */
  void SetSensorPeriod(float period) {
    if (period < 0) {
      _sensor_period = 0;
      return;
    }
    _sensor_period = (unsigned long)(period * 1000.0f);
  }

  /*!
      @brief    Sets the sensor's previous period and converts from seconds
                to milliseconds.
      @param    period The period for the sensor to return values within, in
                seconds.
  */
  void SetSensorPeriodPrv(ulong period) { _sensor_period_prv = period; }

  /*!
      @brief    Gets the sensor's period.
      @returns  The sensor's period, in milliseconds.
  */
  ulong GetSensorPeriod() { return _sensor_period; }

  /*!
      @brief    Gets the sensor's previous period.
      @returns  The sensor's previous period, in milliseconds.
  */
  ulong GetSensorPeriodPrv() { return _sensor_period_prv; }

  /*!
      @brief    Base implementation - Selects a MUX channel for use with the
                I2C device.
      @param    channel
                The MUX channel to select.
  */
  virtual void SelectMUXChannel(uint8_t channel) { return; }

  /*!
      @brief    Applies a set of decoded settings to the driver. When no
                settings are provided, the driver's default configuration is
                applied instead. Dispatches each setting key to the matching
                set* method; unknown keys are reported via the return value.
      @param    settings
                Pointer to the decoded settings array, or nullptr.
      @param    count
                The number of settings in the array.
      @returns  True if all settings (or the defaults) were applied
                successfully, False if any setting key was unsupported.
  */
  bool configure(DecodedSetting *settings, size_t count);

  /*!
      @brief    Base implementation - Applies the driver's default
                configuration. Override in drivers that have configurable
                defaults to apply when no broker settings are provided.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool configureDefaults() { return true; }

  /*!
      @brief    Driver hook: background tick for devices that cannot produce a
                sample inside one read pass, either because an algorithm needs
                a fixed cadence (SGP gas index at ~1 Hz) or because the
                measurement takes longer than we are willing to block (VL53
                ranging, MLX90632 step mode, DS18B20 conversion). Set
                _fast_tick_ms in the constructor to opt in. By default ticks
                run only in the _tick_lead_ms window before the next read is
                due, so a device with a 5 minute period is not measured every
                second; set _tick_lead_ms = TICK_ALWAYS for algorithms that
                must run continuously. Take one non-blocking step per call and
                call NewSample() once the cached values are ready to publish -
                for a ticking driver that is the only way a sample reaches
                AttemptRead(). _first_tick is true on the first call of a lead
                window, so a multi-step measurement can restart from scratch
                instead of trusting a result that completed while idle. The
                controller selects the device's MUX channel before each tick.
  */
  virtual void fastTick() {}

  /*!
      @brief    Controller query: is fastTick() due for this driver? True every
                _fast_tick_ms while a read is pending: within _tick_lead_ms of
                the period elapsing, during a retry backoff, or when forced
                (sleep mode) and not yet published. Drivers with _tick_lead_ms
                == TICK_ALWAYS tick unconditionally.
      @param    now
                The current millis() timestamp.
      @param    force
                True if the update is forced (sleep mode).
      @returns  True if the controller should call fastTick() now.
  */
  bool FastTickDue(ulong now, bool force) {
    if (_fast_tick_ms == 0 || now - _last_fast_tick < _fast_tick_ms)
      return false;
    if (_tick_lead_ms != TICK_ALWAYS) {
      bool pending =
          force ? !_did_read_send
                : (now - _sensor_period_prv) + _tick_lead_ms >= _sensor_period;
      if (!pending)
        return false;
    }
    // A gap of more than one missed tick means the lead window just opened:
    // let fastTick() restart its measurement state rather than trust results
    // that completed while it was idle.
    _first_tick = now - _last_fast_tick > 2 * _fast_tick_ms;
    _last_fast_tick = now;
    return true;
  }

  /*!
      @brief    Checks whether the device has a new measurement ready to read.
                Override in drivers whose silicon exposes a data-ready flag
                (e.g. Sensirion CO2/PM devices) so AttemptRead() only takes a
                sample when a fresh one exists. Must be non-blocking; the
                controller backs off and retries when this returns false.
                Not used by ticking drivers, whose samples come from
                fastTick().
      @returns  True if a new measurement is ready (default), False otherwise.
  */
  virtual bool IsSensorReady() { return true; }

  /*!
      @brief    Driver hook: performs the device's measurement transaction,
                reading every metric at once into the driver's cached members.
                Override in drivers whose metrics come from one measurement;
                leave the default for drivers that read directly inside their
                getEvent*() functions. Called by AttemptRead() only when
                IsSensorReady() is true. Leave the cached members untouched
                on failure so the last good sample survives.
      @returns  True if the read succeeded and the cache holds a valid sample,
                False otherwise.
  */
  virtual bool ReadSensorData() { return true; }

  /*!
      @brief    Controller entry point: attempts to take one shared sample for
                the read pass. Runs the driver's IsSensorReady() and
                ReadSensorData() hooks and the cache bookkeeping. The
                controller calls this once per due pass, before any
                getEvent*() call, and the getEvent*() accessors call it again
                to fetch the cached sample, so every metric in a pass reflects
                the same measurement and causes no further bus traffic. A
                sample is served only until the controller consumes it
                (SampleDone()); after that a fresh measurement is required,
                so a stalled or disconnected device stops publishing instead of
                repeating its last value. Ticking drivers (_fast_tick_ms set)
                are served only samples filed by fastTick(). Drivers override
                the hooks, not this.
      @returns  True if an unconsumed sample is cached, False if no new sample
                is available (device not ready, or the read failed).
  */
  virtual bool AttemptRead() {
    // Serve the unconsumed sample: taken earlier this pass, or by fastTick()
    if (_have_data && !_sample_consumed)
      return true;
    // Ticking drivers get their samples from fastTick() only
    if (_fast_tick_ms != 0)
      return false;
    if (!IsSensorReady() || !ReadSensorData())
      return false;
    NewSample();
    // False while the sample was a warm-up discard: the controller retries
    return _have_data && !_sample_consumed;
  }

  /*!
      @brief    Controller query: may this driver be read now? False while the
                driver is waiting out a retry backoff (honoured even when the
                update is forced, so a device that is not ready is not
                re-polled every loop iteration), or while its publish period
                has not elapsed and the update is not forced.
      @param    now
                The current millis() timestamp.
      @param    force
                True to ignore the publish period (sleep mode).
      @returns  True if the controller should call AttemptRead() now.
  */
  bool ReadDue(ulong now, bool force) {
    if (_in_backoff && (long)(now - _retry_at) >= 0)
      _in_backoff = false;
    if (_in_backoff)
      return false;
    return force || now - _sensor_period_prv >= _sensor_period;
  }

  /*!
      @brief    Controller notification that the read pass has finished.
                Either way the cached sample is marked consumed, so the next
                pass requires a fresh measurement. On success the failure
                counter is reset. On failure the next attempt is scheduled,
                mirroring the v1 update() retry behavior: a few quick retries
                ~1s apart, then wait out a full period.
      @param    published
                True if the pass produced a device event that was published or
                logged, False if it produced nothing.
      @returns  The delay until the next attempt in milliseconds (0 on
                success), for the debug log.
  */
  ulong SampleDone(bool published) {
    _sample_consumed = true;
    if (published) {
      _read_fails = 0;
      return 0;
    }
    // 3 quick retries before backing off, matching v1's update() retry count
    ulong retry_in = ONE_SECOND_IN_MS;
    if (++_read_fails >= 3) {
      _read_fails = 0;
      retry_in = _sensor_period;
    }
    // Never re-poll a failing device faster than 1 Hz (period 0 / sub-second)
    if (retry_in < ONE_SECOND_IN_MS)
      retry_in = ONE_SECOND_IN_MS;
    _retry_at = millis() + retry_in;
    _in_backoff = true;
    return retry_in;
  }

  /*!
      @brief    Base implementation - Applies a gain setting to the driver.
                Must override in driver.
      @param    gain
                The gain index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setGain(const ws_config_Value &gain) { return false; }

  /*!
      @brief    Base implementation - Applies a light gain setting to the
                driver. Must override in driver.
      @param    light_gain
                The light gain index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setLightGain(const ws_config_Value &light_gain) { return false; }

  /*!
      @brief    Base implementation - Applies a light resolution setting to
                the driver. Must override in driver.
      @param    light_resolution
                The light resolution index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setLightResolution(const ws_config_Value &light_resolution) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a proximity resolution setting
                to the driver. Must override in driver.
      @param    prox_resolution
                The proximity resolution index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setProxResolution(const ws_config_Value &prox_resolution) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a light measurement rate setting
                to the driver. Must override in driver.
      @param    light_meas_rate
                The light measurement rate index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setLightMeasRate(const ws_config_Value &light_meas_rate) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a proximity measurement rate
                setting to the driver. Must override in driver.
      @param    prox_meas_rate
                The proximity measurement rate index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setProxMeasRate(const ws_config_Value &prox_meas_rate) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies an integration time setting to
                the driver. Must override in driver.
      @param    integration_time
                The integration time index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setIntegrationTime(const ws_config_Value &integration_time) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a measurement rate setting to
                the driver. Must override in driver.
      @param    measurement_rate
                The measurement rate index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setMeasurementRate(const ws_config_Value &measurement_rate) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies an averaged sample count setting
                to the driver. Must override in driver.
      @param    averaged_samples
                The averaged sample count index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setAveragedSamples(const ws_config_Value &averaged_samples) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a read delay setting to the
                driver. The read delay is the minimum delay between new
                measurements. Must override in driver.
      @param    read_delay
                The read delay index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setReadDelay(const ws_config_Value &read_delay) { return false; }

  /*!
      @brief    Base implementation - Applies a lux reading method setting to
                the driver. Selects the method used to calculate lux. Must
                override in driver.
      @param    lux_method
                The lux method index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setLuxMethod(const ws_config_Value &lux_method) { return false; }

  /*!
      @brief    Base implementation - Applies a temperature oversampling
                setting to the driver. Must override in driver.
      @param    temp_oversampling
                The temperature oversampling index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setTempOversampling(const ws_config_Value &temp_oversampling) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a pressure oversampling setting
                to the driver. Must override in driver.
      @param    pressure_oversampling
                The pressure oversampling index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool
  setPressureOversampling(const ws_config_Value &pressure_oversampling) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a humidity oversampling setting
                to the driver. Must override in driver.
      @param    humidity_oversampling
                The humidity oversampling index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool
  setHumidityOversampling(const ws_config_Value &humidity_oversampling) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies an IIR filter setting to the
                driver. Must override in driver.
      @param    iir_filter
                The IIR filter index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setIirFilter(const ws_config_Value &iir_filter) { return false; }

  /*!
      @brief    Base implementation - Applies an output data rate (ODR)
                setting to the driver. The ODR selects the sensor's sampling
                frequency, in Hz. Must override in driver.
      @param    output_data_rate
                The output data rate index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setOutputDataRate(const ws_config_Value &output_data_rate) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a measurement mode setting to
                the driver. Must override in driver.
      @param    mode
                The measurement mode index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setMode(const ws_config_Value &mode) { return false; }

  /*!
      @brief    Base implementation - Applies a filter setting to the driver.
                Must override in driver.
      @param    filter
                The filter index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setFilter(const ws_config_Value &filter) { return false; }

  /*!
      @brief    Base implementation - Applies a standby duration setting to
                the driver. Must override in driver.
      @param    standby
                The standby duration index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setStandby(const ws_config_Value &standby) { return false; }

  /*!
      @brief    Base implementation - Applies a calibration setting to the
                driver. The calibration selects the voltage range and max
                current measurement. Must override in driver.
      @param    calibration
                The calibration index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setCalibration(const ws_config_Value &calibration) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a power mode setting to the
                driver. Selects the sensor's power/measurement state (e.g.
                standby, normal, forced, continuous). Must override in driver.
      @param    power_mode
                The power mode index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setPowerMode(const ws_config_Value &power_mode) { return false; }

  /*!
      @brief    Base implementation - Applies an over-sample ratio (OSR)
                setting to the driver. Must override in driver.
      @param    oversample_ratio
                The over-sample ratio index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setOverSampleRatio(const ws_config_Value &oversample_ratio) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a down-sample ratio (DSR)
                setting to the driver. Must override in driver.
      @param    downsample_ratio
                The down-sample ratio index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setDownSampleRatio(const ws_config_Value &downsample_ratio) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a full-scale range setting to
                the driver. Must override in driver.
      @param    range
                The range index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setRange(const ws_config_Value &range) { return false; }

  /*!
      @brief    Base implementation - Applies a bus/voltage ADC conversion
                time setting to the driver. Must override in driver.
      @param    voltage_conversion_time
                The voltage conversion time index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool
  setVoltageConversionTime(const ws_config_Value &voltage_conversion_time) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a shunt/current ADC conversion
                time setting to the driver. Must override in driver.
      @param    current_conversion_time
                The current conversion time index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool
  setCurrentConversionTime(const ws_config_Value &current_conversion_time) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies an ADC range setting to the
                driver (e.g. high vs low shunt-voltage range). Must override
                in driver.
      @param    adc_range
                The ADC range index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setAdcRange(const ws_config_Value &adc_range) { return false; }

  /*!
      @brief    Base implementation - Applies a shunt resistance (ohms)
                calibration value to the driver. Must override in driver.
      @param    shunt_resistance
                The shunt resistance, in ohms, from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setShuntResistance(const ws_config_Value &shunt_resistance) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a maximum expected current
                (amps) calibration value to the driver. Must override in
                driver.
      @param    max_current
                The maximum expected current, in amps, from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setMaxCurrent(const ws_config_Value &max_current) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies an on-chip heater setting to the
                driver. Must override in driver.
      @param    heater
                The heater setting index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setHeater(const ws_config_Value &heater) { return false; }

  /*!
      @brief    Base implementation - Applies an internal clock frequency
                setting to the driver. Must override in driver.
      @param    clock_frequency
                The clock frequency index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setClockFrequency(const ws_config_Value &clock_frequency) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies an output stage setting to the
                driver (e.g. analog vs PWM output). Must override in driver.
      @param    output_stage
                The output stage index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setOutputStage(const ws_config_Value &output_stage) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a slow (moving-average) filter
                setting to the driver. Must override in driver.
      @param    slow_filter
                The slow filter index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setSlowFilter(const ws_config_Value &slow_filter) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a fast-filter threshold setting
                to the driver. Must override in driver.
      @param    fast_filter_threshold
                The fast filter threshold index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool
  setFastFilterThreshold(const ws_config_Value &fast_filter_threshold) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a hysteresis setting to the
                driver. Must override in driver.
      @param    hysteresis
                The hysteresis index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setHysteresis(const ws_config_Value &hysteresis) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a start (zero) position to the
                driver, mapping the start of a partial rotation. Must override
                in driver.
      @param    z_position
                The zero position raw value from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setZPosition(const ws_config_Value &z_position) { return false; }

  /*!
      @brief    Base implementation - Applies a stop (maximum) position to the
                driver, mapping the end of a partial rotation. Must override
                in driver.
      @param    m_position
                The maximum position raw value from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setMPosition(const ws_config_Value &m_position) { return false; }

  /*!
      @brief    Base implementation - Applies a maximum angle setting to the
                driver. Must override in driver.
      @param    max_angle
                The maximum angle raw value from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setMaxAngle(const ws_config_Value &max_angle) { return false; }

  /*!
      @brief    Base implementation - Applies a proximity LED current setting
                to the driver. Must override in driver.
      @param    prox_led_current
                The proximity LED current index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setProxLedCurrent(const ws_config_Value &prox_led_current) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a proximity duty-cycle setting
                to the driver. Must override in driver.
      @param    prox_duty
                The proximity duty-cycle index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setProxDuty(const ws_config_Value &prox_duty) { return false; }

  /*!
      @brief    Base implementation - Applies a proximity integration time
                setting to the driver. Must override in driver.
      @param    prox_integration_time
                The proximity integration time index from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool
  setProxIntegrationTime(const ws_config_Value &prox_integration_time) {
    return false;
  }

  /*!
      @brief    Base implementation - Applies a sea-level pressure reference
                (hPa) used to compute altitude from barometric pressure. The
                value is sent directly (float), not an option index. Must
                override in driver.
      @param    sea_level_pressure
                The reference sea-level pressure, in hPa, from the broker.
      @returns  True if applied successfully, False otherwise.
  */
  virtual bool setSeaLevelPressure(const ws_config_Value &sea_level_pressure) {
    return false;
  }

  /*!
      @brief    Gets a sensor's CO2 value.
      @param    co2Event
                The CO2 value, in ppm.
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  virtual bool getEventCO2(sensors_event_t *co2Event) { return false; };

  /*!
      @brief    Gets a sensor's eCO2 value.
      @param    eco2Event
                The equivalent CO2 value, in ppm.
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  virtual bool getEventECO2(sensors_event_t *eco2Event) { return false; }

  /*!
      @brief    Gets a sensor's TVOC value.
      @param    tvocEvent
                The Total Volatile Organic Compounds value, in ppb.
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  virtual bool getEventTVOC(sensors_event_t *tvocEvent) { return false; }

  /*!
      @brief    Gets a sensor's gas concentration, in parts per billion. The
                gas measured depends on the sensor (e.g. formaldehyde/HCHO).
      @param    gasEvent
                Adafruit Sensor event, populate gas_concentration_ppb.
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  virtual bool getEventGasConcentrationPPB(sensors_event_t *gasEvent) {
    return false;
  }

  /*!
      @brief    Gets a sensor's gas concentration, in parts per million. The
                gas measured depends on the sensor (e.g. CO, NO2).
      @param    gasEvent
                Adafruit Sensor event, populate gas_concentration_ppm.
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  virtual bool getEventGasConcentrationPPM(sensors_event_t *gasEvent) {
    return false;
  }

  /*!
      @brief    Base implementation - Reads an ambient temperature sensor (°C).
                Expects value to return in the proper SI unit.
      @param    tempEvent
                Pointer to an Adafruit_Sensor event.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventAmbientTemp(sensors_event_t *tempEvent) { return false; }

  /*!
      @brief    Base implementation - Reads a humidity sensor and converts
                the reading into the expected SI unit.
      @param    humidEvent
                Pointer to an Adafruit_Sensor event.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventRelativeHumidity(sensors_event_t *humidEvent) {
    return false;
  }

  /*!
      @brief    Base implementation - Reads a pressure sensor and converts
                the reading into the expected SI unit.
      @param    pressureEvent
                Pointer to an Adafruit_Sensor event.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventPressure(sensors_event_t *pressureEvent) {
    return false;
  }

  /*!
      @brief    Base implementation - Reads a Altitude sensor and converts
                the reading into the expected SI unit.
      @param    altitudeEvent
                Altitude reading, in meters.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventAltitude(sensors_event_t *altitudeEvent) {
    return false;
  }

  /*!
      @brief    Base implementation - Reads a object temperature sensor and
                converts the reading into the expected SI unit.
      @param    objectTempEvent
                object temperature sensor reading, in meters.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventObjectTemp(sensors_event_t *objectTempEvent) {
    return false;
  }

  /*!
      @brief    Base implementation - Reads a object light sensor and
                converts the reading into the expected SI unit.
      @param    lightEvent
                Light sensor reading, in meters.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventLight(sensors_event_t *lightEvent) { return false; }

  /*!
      @brief    Base implementation - Reads a light sensor and converts the
                reading into lux. Only override this for drivers that report
                a calibrated lux value (not raw counts).
      @param    luxEvent
                Light sensor reading, in lux (stored in luxEvent->light).
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventLux(sensors_event_t *luxEvent) { return false; }

  /*!
      @brief    Base implementation - Reads a object pm10 std. sensor and
                converts the reading into the expected SI unit.
      @param    pm10StdEvent
                pm10 std. sensor reading, in ppm.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventPM10_STD(sensors_event_t *pm10StdEvent) { return false; }

  /*!
      @brief    Base implementation - Reads a object pm10 env. sensor and
                converts the reading into the expected SI unit.
      @param    pm10EnvEvent
                pm10 env. sensor reading, in ppm.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventPM10_Env(sensors_event_t *pm10EnvEvent) { return false; }

  /*!
      @brief    Base implementation - Reads a object pm25 std. sensor and
                converts the reading into the expected SI unit.
      @param    pm25StdEvent
                pm25 std. sensor reading, in ppm.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventPM25_STD(sensors_event_t *pm25StdEvent) { return false; }

  /*!
      @brief    Base implementation - Reads a object pm25 env. sensor and
                converts the reading into the expected SI unit.
      @param    pm25EnvEvent
                pm25 env. sensor reading, in ppm.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventPM25_Env(sensors_event_t *pm25EnvEvent) { return false; }

  /*!
      @brief    Base implementation - Reads a object pm100 std. sensor and
                converts the reading into the expected SI unit.
      @param    pm100StdEvent
                pm100 std. sensor reading, in ppm.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventPM100_STD(sensors_event_t *pm100StdEvent) {
    return false;
  }

  /*!
      @brief    Base implementation - Reads a object pm100 env. sensor and
                converts the reading into the expected SI unit.
      @param    pm100EnvEvent
                pm100 env. sensor reading, in ppm.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventPM100_Env(sensors_event_t *pm100EnvEvent) {
    return false;
  }

  /*!
      @brief    Base implementation - Reads a object unitless % std. sensor and
                converts the reading into the expected SI unit.
      @param    unitlessPercentEvent
                unitless %  sensor reading.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventUnitlessPercent(sensors_event_t *unitlessPercentEvent) {
    return false;
  }

  /*!
      @brief    Base implementation - Reads a voltage sensor and converts the
                reading into the expected SI unit.
      @param    voltageEvent
                voltage sensor reading, in volts.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventVoltage(sensors_event_t *voltageEvent) { return false; }

  /*!
      @brief    Base implementation - Reads a current sensor and converts the
                reading into the expected SI unit.
      @param    currentEvent
                current sensor reading, in volts.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventCurrent(sensors_event_t *currentEvent) { return false; }

  /*!
      @brief    Gets a sensor's Raw value.
      @param    rawEvent
                The Raw value.
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  virtual bool getEventRaw(sensors_event_t *rawEvent) { return false; }

  /*!
      @brief    Helper function to obtain a sensor's ambient temperature value
                in °F. Requires `getEventAmbientTemp()` to be fully
                implemented by a driver.
      @param    AmbientTempFEvent
                The ambient temperature value, in °F.
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  virtual bool getEventAmbientTempF(sensors_event_t *AmbientTempFEvent) {
    // obtain ambient temp. in °C
    if (!getEventAmbientTemp(AmbientTempFEvent)) {
      return false;
    }
    // convert event from °C to °F
    AmbientTempFEvent->temperature =
        (AmbientTempFEvent->temperature * 9.0) / 5.0 + 32;
    return true;
  }

  /*!
      @brief    Helper function to obtain a sensor's object temperature value
                in °F. Requires `getEventObjectTemp()` to be fully
                implemented by a driver.
      @param    objectTempFEvent
                The object temperature value, in °F.
      @returns  True if the sensor value was obtained successfully, False
                otherwise.
  */
  virtual bool getEventObjectTempF(sensors_event_t *objectTempFEvent) {
    // obtain ambient temp. in °C
    if (!getEventObjectTemp(objectTempFEvent))
      return false;
    // convert event from °C to °F
    objectTempFEvent->temperature =
        (objectTempFEvent->temperature * 9.0) / 5.0 + 32.0;
    return true;
  }

  /****************************** SENSOR_TYPE: Gas Resistance (ohms)
   * *******************************/

  /*!
      @brief    Base implementation - Reads a gas resistance sensor and converts
                the reading into the expected SI unit.
      @param    gasEvent
                gas resistance sensor reading, in ohms.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventGasResistance(sensors_event_t *gasEvent) {
    return false;
  }

  /*!
      @brief    Base implementation - Reads a NOx Index sensor and converts
                the reading into the expected SI unit.
      @param    gasEvent
                NOx Index sensor reading, unitless.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventNOxIndex(sensors_event_t *gasEvent) { return false; }

  /*!
      @brief    Base implementation - Reads a VOC Index sensor and converts
                the reading into the expected SI unit.
      @param    gasEvent
                VOC Index sensor reading, unitless.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventVOCIndex(sensors_event_t *gasEvent) { return false; }

  /*!
      @brief    Base implementation - Reads a proximity sensor and
                converts the reading into the expected SI unit.
      @param    proximityEvent
                Proximity sensor reading, in millimeters.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool getEventProximity(sensors_event_t *proximityEvent) {
    return false;
  }

  /*!
      @brief   Reads a sensor's event from the i2c driver.
      @param    entry
                The TypesEntry to read. key is the broker-assigned index,
                value is the sensor's SI type. Drivers with multiple
                components of the same type may override this, switch on
                entry.key, and fall back to drvBase::GetSensorEvent().
      @param    sensors_event
                Pointer to an Adafruit_Sensor event.
      @returns  True if the sensor event was obtained successfully, False
                otherwise.
  */
  virtual bool GetSensorEvent(const ws_i2c_Add_TypesEntry &entry,
                              sensors_event_t *sensors_event) {
    std::map<ws_sensor_Type, fnGetEvent>::iterator it =
        SensorEventHandlers.find(entry.value);
    if (it == SensorEventHandlers.end())
      return false; // Could not find entry.value
    return it->second(sensors_event);
  }

  /*!
      @brief    Function type for sensor event handlers
      @param    sensors_event_t*
                Pointer to the sensor event structure to be filled
      @returns  True if event was successfully read, False otherwise
  */
  using fnGetEvent = std::function<bool(sensors_event_t *)>;

  // Maps SensorType to function calls
  std::map<ws_sensor_Type, fnGetEvent> SensorEventHandlers = {
      {ws_sensor_Type_T_LIGHT,
       [this](sensors_event_t *event) -> bool {
         return this->getEventLight(event);
       }},
      {ws_sensor_Type_T_LUX,
       [this](sensors_event_t *event) -> bool {
         return this->getEventLux(event);
       }},
      {ws_sensor_Type_T_PRESSURE,
       [this](sensors_event_t *event) -> bool {
         return this->getEventPressure(event);
       }},
      {ws_sensor_Type_T_PROXIMITY,
       [this](sensors_event_t *event) -> bool {
         return this->getEventProximity(event);
       }},
      {ws_sensor_Type_T_RELATIVE_HUMIDITY,
       [this](sensors_event_t *event) -> bool {
         return this->getEventRelativeHumidity(event);
       }},
      {ws_sensor_Type_T_AMBIENT_TEMPERATURE,
       [this](sensors_event_t *event) -> bool {
         return this->getEventAmbientTemp(event);
       }},
      {ws_sensor_Type_T_OBJECT_TEMPERATURE,
       [this](sensors_event_t *event) -> bool {
         return this->getEventObjectTemp(event);
       }},
      {ws_sensor_Type_T_VOLTAGE,
       [this](sensors_event_t *event) -> bool {
         return this->getEventVoltage(event);
       }},
      {ws_sensor_Type_T_CURRENT,
       [this](sensors_event_t *event) -> bool {
         return this->getEventCurrent(event);
       }},
      {ws_sensor_Type_T_RAW,
       [this](sensors_event_t *event) -> bool {
         return this->getEventRaw(event);
       }},
      {ws_sensor_Type_T_PM10_STD,
       [this](sensors_event_t *event) -> bool {
         return this->getEventPM10_STD(event);
       }},
      {ws_sensor_Type_T_PM25_STD,
       [this](sensors_event_t *event) -> bool {
         return this->getEventPM25_STD(event);
       }},
      {ws_sensor_Type_T_PM100_STD,
       [this](sensors_event_t *event) -> bool {
         return this->getEventPM100_STD(event);
       }},
      {ws_sensor_Type_T_PM10_ENV,
       [this](sensors_event_t *event) -> bool {
         return this->getEventPM10_Env(event);
       }},
      {ws_sensor_Type_T_PM25_ENV,
       [this](sensors_event_t *event) -> bool {
         return this->getEventPM25_Env(event);
       }},
      {ws_sensor_Type_T_PM100_ENV,
       [this](sensors_event_t *event) -> bool {
         return this->getEventPM100_Env(event);
       }},
      {ws_sensor_Type_T_CO2,
       [this](sensors_event_t *event) -> bool {
         return this->getEventCO2(event);
       }},
      {ws_sensor_Type_T_GAS_RESISTANCE,
       [this](sensors_event_t *event) -> bool {
         return this->getEventGasResistance(event);
       }},
      {ws_sensor_Type_T_ALTITUDE,
       [this](sensors_event_t *event) -> bool {
         return this->getEventAltitude(event);
       }},
      {ws_sensor_Type_T_ECO2,
       [this](sensors_event_t *event) -> bool {
         return this->getEventECO2(event);
       }},
      {ws_sensor_Type_T_UNITLESS_PERCENT,
       [this](sensors_event_t *event) -> bool {
         return this->getEventUnitlessPercent(event);
       }},
      {ws_sensor_Type_T_AMBIENT_TEMPERATURE_FAHRENHEIT,
       [this](sensors_event_t *event) -> bool {
         return this->getEventAmbientTempF(event);
       }},
      {ws_sensor_Type_T_OBJECT_TEMPERATURE_FAHRENHEIT,
       [this](sensors_event_t *event) -> bool {
         return this->getEventObjectTempF(event);
       }},
      {ws_sensor_Type_T_VOC_INDEX,
       [this](sensors_event_t *event) -> bool {
         return this->getEventVOCIndex(event);
       }},
      {ws_sensor_Type_T_NOX_INDEX,
       [this](sensors_event_t *event) -> bool {
         return this->getEventNOxIndex(event);
       }},
      {ws_sensor_Type_T_TVOC,
       [this](sensors_event_t *event) -> bool {
         return this->getEventTVOC(event);
       }},
      {ws_sensor_Type_T_GAS_CONCENTRATION_PPB,
       [this](sensors_event_t *event) -> bool {
         return this->getEventGasConcentrationPPB(event);
       }},
      {ws_sensor_Type_T_GAS_CONCENTRATION_PPM,
       [this](sensors_event_t *event) -> bool {
         return this->getEventGasConcentrationPPM(event);
       }}}; ///< SensorType to function call map

  ws_i2c_Add_TypesEntry
      _sensors[DRV_BASE_MAX_SENSORS]; ///< Keyed sensor types from broker.

protected:
  TwoWire *_i2c;                 ///< Pointer to the TwoWire bus
  uint16_t _address;             ///< The device's I2C address.
  uint32_t _i2c_mux_addr;        ///< The I2C MUX address, if applicable.
  uint32_t _i2c_mux_channel;     ///< The I2C MUX channel, if applicable.
  char _name[DRV_BASE_NAME_LEN]; ///< The device's name.
  WsPinName _pin_scl;       ///< The SCL pin (name + resolved number) for this
                            ///< driver's bus.
  WsPinName _pin_sda;       ///< The SDA pin (name + resolved number) for this
                            ///< driver's bus.
  ulong _sensor_period;     ///< The sensor's period, in milliseconds.
  ulong _sensor_period_prv; ///< The sensor's previous period, in milliseconds.
  size_t _sensors_count;    ///< Number of sensors on the device.
  bool _did_read_send; ///< True if data was read and sent to IO successfully.
  bool _have_data = false;       ///< True once a valid sample has been cached.
  bool _sample_consumed = false; ///< True once the controller has finished the
                                 ///< read pass that used the cached sample.
  uint8_t _read_fails = 0;    ///< Consecutive failed read passes (for backoff).
  ulong _retry_at = 0;        ///< millis() timestamp of the next allowed read
                              ///< attempt while backing off.
  bool _in_backoff = false;   ///< True while waiting out a read backoff.
  uint32_t _fast_tick_ms = 0; ///< fastTick() cadence in ms; 0 = no tick.
  uint32_t _tick_lead_ms = TICK_ALWAYS; ///< How long before a read is due the
                                        ///< ticks start; TICK_ALWAYS = always.
  ulong _last_fast_tick;        ///< millis() timestamp of the last fastTick().
  bool _first_tick = false;     ///< True during the first fastTick() of a lead
                                ///< window (the previous tick was long ago).
  uint8_t _discard_samples = 0; ///< Warm-up samples still to be dropped by
                                ///< NewSample(); set in the constructor by
                                ///< drivers whose first conversions are known
                                ///< to be garbage.

  /*!
      @brief    Marks the driver's cached values as a fresh, publishable
                sample. Called by AttemptRead() after a successful
                ReadSensorData(), and by ticking drivers from fastTick() once a
                measurement has completed. While _discard_samples is non-zero
                the sample is dropped instead (and the counter decremented):
                many devices return garbage for their first conversion(s)
                after power-up - the DS18B20's 85C reset value, the HDC302X's
                -45C, the SGP gas-index blackout - and this is the one place
                to swallow them.
  */
  void NewSample() {
    if (_discard_samples > 0) {
      _discard_samples--;
      return;
    }
    _have_data = true;
    _sample_consumed = false;
  }
};
#endif // DRV_BASE_H