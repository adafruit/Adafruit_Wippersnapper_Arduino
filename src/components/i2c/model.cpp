/*!
 * @file src/components/i2c/model.cpp
 *
 * Model for the i2c.proto and display.proto messages.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2025-2026 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#include "model.h"
#include "wippersnapper.h"
#include <cstdlib>
#include <cstring>

/*!
    @brief  I2C constructor
*/
I2cModel::I2cModel() {
  memset(&_msg_i2c_d2b, 0, sizeof(_msg_i2c_d2b));
  memset(&_msg_i2c_add, 0, sizeof(_msg_i2c_add));
  memset(&_msg_i2c_remove, 0, sizeof(_msg_i2c_remove));
  memset(&_msg_i2c_event, 0, sizeof(_msg_i2c_event));
}

/*!
    @brief  I2C destructor
*/
I2cModel::~I2cModel() {
  endProbe();
  memset(&_msg_i2c_d2b, 0, sizeof(_msg_i2c_d2b));
  memset(&_msg_i2c_add, 0, sizeof(_msg_i2c_add));
  memset(&_msg_i2c_remove, 0, sizeof(_msg_i2c_remove));
  memset(&_msg_i2c_event, 0, sizeof(_msg_i2c_event));
}

/*!
    @brief    Returns the numeric event value mapped to a sensor event.
    @param    sensor_type
                The SensorType.
    @param    event
                The sensors_event_t event.
    @returns  The value of the SensorType.
*/
float GetValueFromSensorsEvent(ws_sensor_Type sensor_type,
                               sensors_event_t *event) {
  float value = 0.0;
  switch (sensor_type) {
  case ws_sensor_Type_T_AMBIENT_TEMPERATURE:
    value = event->temperature;
    break;
  case ws_sensor_Type_T_AMBIENT_TEMPERATURE_FAHRENHEIT:
    value = event->temperature;
    break;
  case ws_sensor_Type_T_OBJECT_TEMPERATURE:
    value = event->temperature;
    break;
  case ws_sensor_Type_T_OBJECT_TEMPERATURE_FAHRENHEIT:
    value = event->temperature;
    break;
  case ws_sensor_Type_T_RAW:
    value = event->data[0];
    break;
  case ws_sensor_Type_T_RELATIVE_HUMIDITY:
    value = event->relative_humidity;
    break;
  case ws_sensor_Type_T_PRESSURE:
    value = event->pressure;
    break;
  case ws_sensor_Type_T_VOLTAGE:
    value = event->voltage;
    break;
  case ws_sensor_Type_T_CURRENT:
    value = event->current;
    break;
  case ws_sensor_Type_T_CO2:
    value = event->CO2;
    break;
  case ws_sensor_Type_T_ECO2:
    value = event->eCO2;
    break;
  case ws_sensor_Type_T_TVOC:
    value = event->tvoc;
    break;
  case ws_sensor_Type_T_VOC_INDEX:
    value = event->voc_index;
    break;
  case ws_sensor_Type_T_NOX_INDEX:
    value = event->nox_index;
    break;
  case ws_sensor_Type_T_PM10_STD:
    value = event->pm10_std;
    break;
  case ws_sensor_Type_T_PM25_STD:
    value = event->pm25_std;
    break;
  case ws_sensor_Type_T_PM100_STD:
    value = event->pm100_std;
    break;
  case ws_sensor_Type_T_GAS_RESISTANCE:
    value = event->gas_resistance;
    break;
  case ws_sensor_Type_T_ALTITUDE:
    value = event->altitude;
    break;
  case ws_sensor_Type_T_UNITLESS_PERCENT:
    value = event->unitless_percent;
    break;
  case ws_sensor_Type_T_LIGHT:
  case ws_sensor_Type_T_LUX:
    value = event->light;
    break;
  default:
    value = 0.0;
    break;
  }
  return value;
}

/*!
    @brief  Decodes a I2cDeviceRemove message from an input stream.
    @param    stream
                A pointer to the pb_istream_t stream.
    @returns  True if the I2cDeviceRemove message was decoded successfully,
              False otherwise.
*/
bool I2cModel::DecodeI2cDeviceRemove(pb_istream_t *stream) {
  WS_DEBUG_PRINTLN("[i2c] Set _msg_i2c_remove...");
  memset(&_msg_i2c_remove, 0, sizeof(_msg_i2c_remove));
  bool is_success = false;
  is_success = pb_decode(stream, ws_i2c_Remove_fields, &_msg_i2c_remove);
  WS_DEBUG_PRINT("is_success: ");
  WS_DEBUG_PRINTLNVAR(is_success);
  return is_success;
}

/*!
    @brief    Returns a pointer to the I2cDeviceRemove message.
    @returns  Pointer to the I2cDeviceRemove message.
*/
ws_i2c_Remove *I2cModel::GetI2cDeviceRemoveMsg() { return &_msg_i2c_remove; }

// ---- Probe decode/encode API ----

/*!
    @brief    Returns a pointer to the I2cD2B message.
    @returns  Pointer to the I2cD2B message.
*/
ws_i2c_D2B *I2cModel::GetI2cD2B() { return &_msg_i2c_d2b; }

/*!
    @brief    Decodes a I2cDeviceAddReplace message from an input stream.
    @param   stream
                A pointer to the pb_istream_t stream.
    @returns  True if the stream was decoded successfully, False otherwise.
*/
bool I2cModel::DecodeI2cDeviceAddReplace(pb_istream_t *stream) {
  memset(&_msg_i2c_add, 0, sizeof(_msg_i2c_add));
  return pb_decode(stream, ws_i2c_Add_fields, &_msg_i2c_add);
}

/*!
    @brief    Returns a pointer to the I2cDeviceAddOrReplace message.
    @returns  Pointer to the I2cDeviceAddOrReplace message.
*/
ws_i2c_Add *I2cModel::GetI2cDeviceAddOrReplaceMsg() { return &_msg_i2c_add; }

// ---- Settings decode API ----

/*!
    @brief    Sets up nanopb decode callbacks on an Add message's settings
              field before decode.
    @param    add
              Pointer to the ws_i2c_Add message to wire callbacks on.
*/
void I2cModel::SetupAddDecodeCallbacks(ws_i2c_Add *add) {
  _decoded_settings_count = 0;
  add->settings.settings.funcs.decode = cbDecodeSettingsEntry;
  add->settings.settings.arg = this;
}

DecodedSetting *I2cModel::GetDecodedSettings() { return _decoded_settings; }

size_t I2cModel::GetDecodedSettingsCount() { return _decoded_settings_count; }

bool I2cModel::cbDecodeSettingKey(pb_istream_t *stream, const pb_field_t *field,
                                  void **arg) {
  char *key_buf = (char *)*arg;
  size_t len = stream->bytes_left;
  if (len >= MAX_SETTING_KEY_LEN) {
    len = MAX_SETTING_KEY_LEN - 1;
  }
  if (!pb_read(stream, (pb_byte_t *)key_buf, len)) {
    return false;
  }
  key_buf[len] = '\0';
  return true;
}

bool I2cModel::cbDecodeSettingsEntry(pb_istream_t *stream,
                                     const pb_field_t *field, void **arg) {
  I2cModel *model = (I2cModel *)*arg;
  if (model->_decoded_settings_count >= MAX_I2C_SETTINGS) {
    return false;
  }

  DecodedSetting *setting =
      &model->_decoded_settings[model->_decoded_settings_count];
  memset(setting, 0, sizeof(DecodedSetting));

  // Prepare entry with a callback for the key. str_value is a fixed-size
  // array (config.options max_size == MAX_SETTING_STR_LEN), not a callback:
  // nanopb no longer runs decode callbacks inside a oneof
  // (nanopb/nanopb@5e72160).
  ws_config_Settings_SettingsEntry entry =
      ws_config_Settings_SettingsEntry_init_zero;
  entry.key.funcs.decode = cbDecodeSettingKey;
  entry.key.arg = setting->key;

  if (!pb_decode(stream, ws_config_Settings_SettingsEntry_fields, &entry)) {
    return false;
  }

  // Copy decoded values into the DecodedSetting
  setting->has_value = entry.has_value;
  if (entry.has_value) {
    setting->which_value = entry.value.which_value;
    if (entry.value.which_value == ws_config_Value_int_value_tag) {
      setting->int_value = entry.value.value.int_value;
    } else if (entry.value.which_value == ws_config_Value_float_value_tag) {
      setting->float_value = entry.value.value.float_value;
    } else if (entry.value.which_value == ws_config_Value_bool_value_tag) {
      setting->bool_value = entry.value.value.bool_value;
    } else if (entry.value.which_value == ws_config_Value_str_value_tag) {
      strncpy(setting->str_value, entry.value.value.str_value,
              sizeof(setting->str_value) - 1);
      setting->str_value[sizeof(setting->str_value) - 1] = '\0';
    }
  }

  model->_decoded_settings_count++;
  return true;
}

ws_config_Value DecodedSettingToValue(const DecodedSetting &setting) {
  ws_config_Value value = ws_config_Value_init_zero;
  value.which_value = setting.which_value;
  if (setting.which_value == ws_config_Value_int_value_tag) {
    value.value.int_value = setting.int_value;
  } else if (setting.which_value == ws_config_Value_float_value_tag) {
    value.value.float_value = setting.float_value;
  } else if (setting.which_value == ws_config_Value_bool_value_tag) {
    value.value.bool_value = setting.bool_value;
  } else if (setting.which_value == ws_config_Value_str_value_tag) {
    strncpy(value.value.str_value, setting.str_value,
            sizeof(value.value.str_value) - 1);
    value.value.str_value[sizeof(value.value.str_value) - 1] = '\0';
  }
  return value;
}

/*!
    @brief    Clears the I2cDeviceEvent message.
*/
void I2cModel::ClearI2cDeviceEvent() {
  memset(&_msg_i2c_event, 0, sizeof(_msg_i2c_event));
  _msg_i2c_event.events_count = 0;
}

/*!
    @brief    Sets the I2cDeviceEvent message's device description.
    @param    pin_scl
                The SCL pin name.
    @param    pin_sda
                The SDA pin name.
    @param    addr_device
                The device address.
    @param    addr_mux
                The MUX address.
    @param    mux_channel
                The MUX channel.
*/
void I2cModel::SetI2cDeviceEventDeviceDescripton(const char *pin_scl,
                                                 const char *pin_sda,
                                                 uint32_t addr_device,
                                                 uint32_t addr_mux,
                                                 uint32_t mux_channel) {
  _msg_i2c_event.has_descriptor = true;
  _msg_i2c_event.descriptor.has_address_space = true;
  strncpy(_msg_i2c_event.descriptor.address_space.pin_scl, pin_scl,
          sizeof(_msg_i2c_event.descriptor.address_space.pin_scl) - 1);
  _msg_i2c_event.descriptor.address_space
      .pin_scl[sizeof(_msg_i2c_event.descriptor.address_space.pin_scl) - 1] =
      '\0';
  strncpy(_msg_i2c_event.descriptor.address_space.pin_sda, pin_sda,
          sizeof(_msg_i2c_event.descriptor.address_space.pin_sda) - 1);
  _msg_i2c_event.descriptor.address_space
      .pin_sda[sizeof(_msg_i2c_event.descriptor.address_space.pin_sda) - 1] =
      '\0';
  _msg_i2c_event.descriptor.address = addr_device;
  _msg_i2c_event.descriptor.address_space.mux_address = addr_mux;
  _msg_i2c_event.descriptor.address_space.mux_channel = mux_channel;
}

/*!
    @brief    Adds a SensorEvent to the I2cDeviceEvent message.
    @param    event
                The sensors_event_t event.
    @param    type_entry
                The TypesEntry for this sensor.
    @returns  True if the SensorEvent was added successfully, False otherwise.
*/
bool I2cModel::AddI2cDeviceSensorEvent(sensors_event_t &event,
                                       ws_i2c_Add_TypesEntry type_entry) {
  if (_msg_i2c_event.events_count >= MAX_DEVICE_EVENTS)
    return false; // Maximum amount of events reached

  pb_size_t idx = _msg_i2c_event.events_count;
  _msg_i2c_event.events[idx].key = type_entry.key;
  _msg_i2c_event.events[idx].has_value = true;
  _msg_i2c_event.events[idx].value.type = type_entry.value;

  float value = GetValueFromSensorsEvent(type_entry.value, &event);
  _msg_i2c_event.events[idx].value.which_value =
      ws_sensor_Event_float_value_tag;
  _msg_i2c_event.events[idx].value.value.float_value = value;

  _msg_i2c_event.events_count++;
  return true;
}

/*!
    @brief    Encodes an I2cDeviceEvent message.
    @returns  True if the message was encoded successfully, False otherwise.
*/
bool I2cModel::EncodeI2cDeviceEvent() {
  size_t sz_msg;
  if (!pb_get_encoded_size(&sz_msg, ws_i2c_Event_fields, &_msg_i2c_event))
    return false;

  uint8_t buf[sz_msg];
  pb_ostream_t msg_stream = pb_ostream_from_buffer(buf, sizeof(buf));
  return pb_encode(&msg_stream, ws_i2c_Event_fields, &_msg_i2c_event);
}

/*!
    @brief    Wraps the current I2cDeviceEvent in the ws_i2c_D2B envelope so it
              can be published to IO online (alongside probe results).
    @returns  True if the wrapped D2B message is encodable, False otherwise.
*/
bool I2cModel::EncodeI2cDeviceEventD2B() {
  memset(&_msg_i2c_d2b, 0, sizeof(_msg_i2c_d2b));
  _msg_i2c_d2b.which_payload = ws_i2c_D2B_event_tag;
  _msg_i2c_d2b.payload.event = _msg_i2c_event;

  // Verify we can get the encoded size before handing it to PublishD2b.
  size_t sz_msg;
  if (!pb_get_encoded_size(&sz_msg, ws_i2c_D2B_fields, &_msg_i2c_d2b))
    return false;

  return true;
}

/*!
    @brief    Returns a pointer to the I2cDeviceEvent message.
    @returns  Pointer to the I2cDeviceEvent message.
*/
ws_i2c_Event *I2cModel::GetI2cDeviceEvent() { return &_msg_i2c_event; }

I2cModel::ProbeContext::~ProbeContext() {
  if (_model)
    _model->endProbe();
}

bool I2cModel::beginProbe(ProbeContext &buffers, ws_i2c_Probe *request) {
  if (!request || _probe || buffers._model)
    return false; // Do not overwrite a live scan or bind one context twice.
  _probe = &buffers;
  buffers._model = this;
  memset(&_msg_i2c_d2b, 0, sizeof(_msg_i2c_d2b));
  request->address_spaces.funcs.decode = cbDecodeAddressSpace;
  request->address_spaces.arg = this;
  request->addresses.funcs.decode = cbDecodeAddress;
  request->addresses.arg = this;
  return true;
}

void I2cModel::endProbe() {
  if (!_probe)
    return;
  // Callback pointers must be cleared before the backing arrays are freed.
  memset(&_msg_i2c_d2b, 0, sizeof(_msg_i2c_d2b));
  free(_probe->spaces);
  free(_probe->addresses);
  free(_probe->found);
  _probe->spaces = nullptr;
  _probe->addresses = nullptr;
  _probe->found = nullptr;
  _probe->spaces_count = _probe->spaces_capacity = 0;
  _probe->addresses_count = _probe->addresses_capacity = 0;
  _probe->allocation_failed = _probe->prepared = false;
  _probe->_model = nullptr;
  _probe = nullptr;
}

bool I2cModel::probeAllocationFailed() const {
  return _probe && _probe->allocation_failed;
}

ws_i2c_AddressSpace *I2cModel::GetProbeAddressSpaces() {
  return _probe ? _probe->spaces : nullptr;
}

size_t I2cModel::GetProbeAddressSpacesCount() const {
  return _probe ? _probe->spaces_count : 0;
}

uint32_t *I2cModel::GetProbeAddresses() {
  return _probe ? _probe->addresses : nullptr;
}

size_t I2cModel::GetProbeAddressesCount() const {
  return _probe ? _probe->addresses_count : 0;
}

bool I2cModel::cbDecodeAddressSpace(pb_istream_t *stream, const pb_field_t *,
                                    void **arg) {
  auto *model = static_cast<I2cModel *>(*arg);
  auto *probe = model->_probe;
  if (!probe)
    return false;
  if (probe->spaces_count >= MAX_PROBE_SPACES)
    return false;
  ws_i2c_AddressSpace space = ws_i2c_AddressSpace_init_zero;
  if (!pb_decode(stream, ws_i2c_AddressSpace_fields, &space))
    return false;
  if (probe->spaces_count == probe->spaces_capacity) {
    size_t capacity = probe->spaces_capacity ? probe->spaces_capacity * 2 : 1;
    if (capacity > MAX_PROBE_SPACES)
      capacity = MAX_PROBE_SPACES;
    ws_i2c_AddressSpace *spaces =
        (ws_i2c_AddressSpace *)malloc(capacity * sizeof(ws_i2c_AddressSpace));
    if (!spaces) {
      probe->allocation_failed = true;
      return false;
    }
    if (probe->spaces_count)
      memcpy(spaces, probe->spaces,
             probe->spaces_count * sizeof(ws_i2c_AddressSpace));
    free(probe->spaces);
    probe->spaces = spaces;
    probe->spaces_capacity = capacity;
  }
  probe->spaces[probe->spaces_count++] = space;
  return true;
}

bool I2cModel::cbDecodeAddress(pb_istream_t *stream, const pb_field_t *,
                               void **arg) {
  auto *model = static_cast<I2cModel *>(*arg);
  auto *probe = model->_probe;
  if (!probe)
    return false;
  if (probe->addresses_count >= MAX_PROBE_ADDRESSES)
    return false;
  uint32_t address = 0;
  if (!pb_decode_varint32(stream, &address))
    return false;
  if (probe->addresses_count == probe->addresses_capacity) {
    size_t capacity =
        probe->addresses_capacity ? probe->addresses_capacity * 2 : 1;
    if (capacity > MAX_PROBE_ADDRESSES)
      capacity = MAX_PROBE_ADDRESSES;
    uint32_t *addresses = (uint32_t *)malloc(capacity * sizeof(uint32_t));
    if (!addresses) {
      probe->allocation_failed = true;
      return false;
    }
    if (probe->addresses_count)
      memcpy(addresses, probe->addresses,
             probe->addresses_count * sizeof(uint32_t));
    free(probe->addresses);
    probe->addresses = addresses;
    probe->addresses_capacity = capacity;
  }
  probe->addresses[probe->addresses_count++] = address;
  return true;
}

bool I2cModel::prepareProbeResults() {
  if (!_probe)
    return false;
  _probe->prepared = false;
  // Remove callbacks before replacing the arrays they referenced.
  memset(&_msg_i2c_d2b, 0, sizeof(_msg_i2c_d2b));
  free(_probe->found);
  _probe->found = nullptr;
  if (_probe->spaces_count) {
    const size_t size =
        _probe->spaces_count * sizeof(ProbeContext::FoundAddressesCtx);
    _probe->found = (ProbeContext::FoundAddressesCtx *)malloc(size);
    if (!_probe->found) {
      _probe->allocation_failed = true;
      return false;
    }
    memset(_probe->found, 0, size);
  }
  _msg_i2c_d2b.which_payload = ws_i2c_D2B_probed_tag;
  _probe->prepared = true;
  return true;
}

ws_i2c_AddressSpaceResult *I2cModel::GetNextProbedResult() {
  auto &results = _msg_i2c_d2b.payload.probed;
  if (!_probe || !_probe->prepared ||
      results.results_count >= _probe->spaces_count)
    return nullptr;
  return &results.results[results.results_count++];
}

uint8_t *I2cModel::GetFoundAddressBuf(size_t idx) {
  return _probe && _probe->prepared && idx < _probe->spaces_count
             ? _probe->found[idx].addresses
             : nullptr;
}

size_t *I2cModel::GetFoundAddressCount(size_t idx) {
  return _probe && _probe->prepared && idx < _probe->spaces_count
             ? &_probe->found[idx].count
             : nullptr;
}

bool I2cModel::cbEncodeFoundAddresses(pb_ostream_t *stream,
                                      const pb_field_t *field,
                                      void *const *arg) {
  auto *ctx = static_cast<ProbeContext::FoundAddressesCtx *>(*arg);
  if (ctx->count > MAX_PROBE_ADDRESSES)
    return false;
  for (size_t i = 0; i < ctx->count; i++) {
    if (!pb_encode_tag_for_field(stream, field) ||
        !pb_encode_varint(stream, ctx->addresses[i]))
      return false;
  }
  return true;
}

bool I2cModel::EncodeProbed() {
  if (!_probe || !_probe->prepared)
    return false;
  auto &results = _msg_i2c_d2b.payload.probed;
  for (pb_size_t i = 0; i < results.results_count; i++) {
    results.results[i].found_addresses.funcs.encode = cbEncodeFoundAddresses;
    results.results[i].found_addresses.arg = &_probe->found[i];
  }
  size_t size;
  return pb_get_encoded_size(&size, ws_i2c_D2B_fields, &_msg_i2c_d2b);
}
