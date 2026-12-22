/*!
 * @file src/components/expander/controller.cpp
 *
 * Controller for WipperSnapper's expander component, bridges between the
 * expander.proto API and the hardware layer.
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
#include "controller.h"

ExpanderController::ExpanderController() {}

ExpanderController::~ExpanderController() { RemoveAll(); }

/*!
    @brief  Removes every expander, as a checkin that applies its response
            in full re-adds them. Remove the pins on them first.
*/
void ExpanderController::RemoveAll() {
  for (ExpanderHardware *drv : _expanders) {
    delete drv;
  }
  _expanders.clear();
}

/*!
 * @brief Routes messages using the expander.proto API to the
 *        appropriate controller functions.
 * @param stream The nanopb input stream.
 * @return True if the message was successfully routed, False otherwise.
 */
bool ExpanderController::Router(pb_istream_t *stream) {
  // Save stream before decoding — the add case needs to re-decode
  // with settings callbacks, and ws_pb_decode consumes the stream.
  pb_istream_t saved_stream = *stream;

  ws_expander_B2D b2d = ws_expander_B2D_init_zero;
  if (!ws_pb_decode(stream, ws_expander_B2D_fields, &b2d)) {
    WS_DEBUG_PRINTLN(
        "[expander] ERROR: Unable to decode expander B2D envelope");
    return false;
  }

  // A component change the saved checkin response may not have, see
  // CheckinModel::NoteStandaloneChange()
  if (b2d.which_payload == ws_expander_B2D_add_tag ||
      b2d.which_payload == ws_expander_B2D_remove_tag ||
      b2d.which_payload == ws_expander_B2D_modify_tag)
    CheckinModel::NoteStandaloneChange(ws_signal_BrokerToDevice_expander_tag);

  bool res = false;
  switch (b2d.which_payload) {
  case ws_expander_B2D_add_tag: {
    // Decode the Add as a standalone submessage so the nested i2c cfg's
    // settings callback survives — nanopb zeroes the oneof member, wiping
    // callbacks pre-set on b2d.payload.add.cfg_i2c (same issue as i2c).
    ws_expander_Add add = ws_expander_Add_init_zero;
    Ws->_i2c_controller->SetupAddDecodeCallbacks(&add.cfg_i2c);
    if (!ws_pb_decode_oneof_submsg(&saved_stream, ws_expander_B2D_add_tag,
                                   ws_expander_Add_fields, &add)) {
      WS_DEBUG_PRINTLN("[expander] ERROR: Failed to decode add with settings");
      return false;
    }
    res = Handle_Add(&add);
    break;
  }
  case ws_expander_B2D_remove_tag:
    res = Handle_Remove(&b2d.payload.remove);
    break;
  case ws_expander_B2D_modify_tag: {
    // Modify = Remove the old component, then Add the new one. Decoded
    // standalone so the nested Add's i2c settings callback survives.
    ws_expander_Modify modify = ws_expander_Modify_init_zero;
    Ws->_i2c_controller->SetupAddDecodeCallbacks(&modify.add.cfg_i2c);
    if (!ws_pb_decode_oneof_submsg(&saved_stream, ws_expander_B2D_modify_tag,
                                   ws_expander_Modify_fields, &modify)) {
      WS_DEBUG_PRINTLN(
          "[expander] ERROR: Failed to decode modify with settings");
      return false;
    }
    // Bail before removing anything if there is no Add to replace it with.
    if (!modify.has_add) {
      Ws->error_handler->publishComponentError(
          modify.has_remove && modify.remove.has_cfg_i2c
              ? modify.remove.cfg_i2c.descriptor
              : ws_i2c_Descriptor{},
          "Modify requires an Add, nothing was removed");
      return false;
    }
    if (modify.has_remove) {
      (void)Handle_Remove(&modify.remove);
    }
    res = Handle_Add(&modify.add);
    break;
  }
  default:
    WS_DEBUG_PRINTLN("[expander] WARNING: Unsupported expander payload");
    res = false;
    break;
  }
  return res;
}

/*!
 * @brief Adds an I2C expander hardware instance to the controller.
 * @param device_name Name of the expander device (e.g., "mcp23017").
 * @param i2c_addr I2C address of the expander.
 * @param wire Pointer to the TwoWire instance for I2C communication.
 * @return True if the expander was added successfully, false otherwise.
 */
bool ExpanderController::AddExpander(const char *device_name, uint8_t i2c_addr,
                                     TwoWire *wire) {
  // Create the appropriate driver for the expander
  ExpanderHardware *drv = nullptr;
  if (strcmp(device_name, "mcp23017") == 0) {
    drv = new ExpanderMCP23X17();
  } else if (strcmp(device_name, "mcp23008") == 0) {
    drv = new ExpanderMCP23X08();
  } else if (strcmp(device_name, "aw9523") == 0) {
    drv = new ExpanderAW9523();
  } else if (strcmp(device_name, "pca9554") == 0) {
    drv = new ExpanderPCA9554();
  } else if (strcmp(device_name, "pcf8574") == 0) {
    drv = new ExpanderPCF8574();
  } else if (strcmp(device_name, "pcf8575") == 0) {
    drv = new ExpanderPCF8575();
  } else if (strcmp(device_name, "tca8418") == 0) {
    drv = new ExpanderTCA8418();
  } else if (strcmp(device_name, "seesaw") == 0) {
    drv = new ExpanderSeesaw();
  } else if (strcmp(device_name, "ads1015") == 0) {
    drv = new ExpanderADS1015();
  } else if (strcmp(device_name, "ads1115") == 0) {
    drv = new ExpanderADS1115();
  } else {
    WS_DEBUG_PRINTLN("[expander] ERROR: Unsupported expander device type!");
    return false;
  }

  if (drv == nullptr) {
    WS_DEBUG_PRINTLN("[expander] ERROR: Unsupported expander device!");
    return false;
  }

  if (!drv->begin(i2c_addr, wire)) {
    WS_DEBUG_PRINTLN("[expander] ERROR: Failed to initialize expander!");
    delete drv;
    return false;
  }

  _expanders.push_back(drv);
  WS_DEBUG_PRINTLN("[expander] Expander hardware added successfully!");
  return true;
}

/*!
 * @brief Finds an expander by its I2C address.
 * @param addr The I2C address to search for.
 * @return Pointer to the ExpanderHardware, or nullptr if not found.
 */
ExpanderHardware *ExpanderController::GetDriver(uint8_t addr) {
  for (ExpanderHardware *drv : _expanders) {
    if (drv->getAddress() == addr)
      return drv;
  }
  return nullptr;
}

/*!
 * @brief Resolves a pin name to a pin number and, for expander pin names
 *        ("EXP_0xNN_P"), the owning expander driver. Handles BOTH pin
 *        domains so callers (digital, analog, pwm, ...) need a single
 *        call and no knowledge of the expander addressing scheme: a native
 *        name ("D5", "A0") resolves successfully with expander_drv left
 *        nullptr, an expander name must reference a registered expander.
 *        Analogous to DigitalController::QueryPinState() for pin-in-use
 *        queries.
 * @param pin_name     The pin name string, native ("D5", "A0") or expander
 *                     ("EXP_0x48_3").
 * @param pin_num      Out: the pin number — for expander pins this is the
 *                     pin (channel) index on that expander.
 * @param expander_drv Out: the owning expander driver, or nullptr for a
 *                     native MCU pin.
 * @return True if resolved. False if the pin name is malformed, out of
 *         range, or names an expander address with no registered driver.
 */
bool ExpanderController::ResolvePinName(const char *pin_name, uint8_t &pin_num,
                                        ExpanderHardware **expander_drv) {
  *expander_drv = nullptr; // Only set for expander-backed pins

  int32_t pin = WsPinNameToNum(pin_name);
  if (pin == WS_PIN_INVALID || pin > 0xFF)
    return false;

  // Expander pin name? The expander at that address must be registered.
  if (strncmp(pin_name, "EXP_", 4) == 0) {
    int32_t addr = WsPinNameToExpanderAddr(pin_name);
    if (addr == WS_PIN_INVALID)
      return false;
    *expander_drv = GetDriver((uint8_t)addr);
    if (*expander_drv == nullptr)
      return false;
  }

  pin_num = (uint8_t)pin;
  return true;
}

/// Pointer to an expander setter that applies one decoded setting value.
typedef bool (ExpanderHardware::*ExpanderSetterFn)(const ws_config_Value &);

/// Maps a broker setting key to the expander setter that applies it.
struct ExpanderSettingHandler {
  const char *key;         ///< Setting key name (e.g. "gain")
  ExpanderSetterFn setter; ///< Setter invoked with the decoded value
};

/// Dispatch table for expander settings.
/// NOTE: When you add a new setting key, add a row here AND declare the
/// matching virtual setter in ExpanderHardware (hardware.h).
static const ExpanderSettingHandler kExpanderSettingHandlers[] = {
    {"gain", &ExpanderHardware::setGain},
};

/*!
 * @brief Handles an expander Add message.
 * @param msg The Add message.
 * @return True if the expander was added successfully, False otherwise.
 */
bool ExpanderController::Handle_Add(ws_expander_Add *msg) {
  if (!msg->has_cfg_i2c) {
    Ws->error_handler->publishComponentError(ws_i2c_Descriptor{},
                                             "No configuration provided!");
    return false;
  }

  ws_i2c_Descriptor desc = msg->cfg_i2c.descriptor;
  uint8_t addr = (uint8_t)desc.address;

  // Check if this expander has already been added
  if (GetDriver(addr) != nullptr) {
    Ws->error_handler->publishComponentError(
        desc, "Expander exists at this address!");
    return false;
  }

  // Get or create the I2C bus for the expander
  TwoWire *wire = Ws->_i2c_controller->GetOrCreateI2cBus(
      desc.address_space.pin_scl, desc.address_space.pin_sda);
  if (wire == nullptr) {
    Ws->error_handler->publishComponentError(desc,
                                             "Failed to get/create I2C bus!");
    return false;
  }

  // Attempt to initialize the expander
  if (!AddExpander(msg->cfg_i2c.name, addr, wire)) {
    Ws->error_handler->publishComponentError(desc,
                                             "Failed to initialize expander!");
    return false;
  }

  // Apply device-specific settings
  if (msg->cfg_i2c.has_settings) {
    ExpanderHardware *drv = GetDriver(addr);
    DecodedSetting *settings = Ws->_i2c_controller->GetDecodedSettings();
    for (size_t i = 0; i < Ws->_i2c_controller->GetDecodedSettingsCount();
         i++) {
      if (!settings[i].has_value) {
        continue;
      }

      bool found = false;
      for (const ExpanderSettingHandler &handler : kExpanderSettingHandlers) {
        if (strcmp(settings[i].key, handler.key) != 0) {
          continue;
        }
        found = true;
        if (!(drv->*handler.setter)(DecodedSettingToValue(settings[i]))) {
          char err[64];
          snprintf(err, sizeof(err), "Failed to apply setting: %s",
                   settings[i].key);
          Ws->error_handler->publishComponentError(desc, err);
        }
        break;
      }

      if (!found) {
        char err[64];
        snprintf(err, sizeof(err), "Unknown setting key: %s", settings[i].key);
        Ws->error_handler->publishComponentError(desc, err);
      }
    }
  }
  return true;
}

/*!
 * @brief Handles an expander Remove message.
 * @param msg The Remove message.
 * @return True if the expander was removed successfully, False otherwise.
 */
bool ExpanderController::Handle_Remove(ws_expander_Remove *msg) {
  if (!msg->has_cfg_i2c) {
    Ws->error_handler->publishComponentError(
        ws_i2c_Descriptor{}, "No I2C config provided in Remove!");
    return false;
  }

  ws_i2c_Descriptor desc = msg->cfg_i2c.descriptor;
  uint8_t addr = (uint8_t)desc.address;
  bool did_remove = false;

  // Find and remove the expander by address
  for (size_t i = 0; i < _expanders.size(); i++) {
    if (_expanders[i]->getAddress() == addr) {
      // Pins on this expander hold its driver, remove them first
      Ws->digital_controller->RemovePinsOn(_expanders[i]);
      Ws->analog_controller->RemovePinsOn(_expanders[i]);
      Ws->_pwm_controller->RemovePinsOn(_expanders[i]);
      delete _expanders[i];
      _expanders.erase(_expanders.begin() + i);
      did_remove = true;
      break;
    }
  }

  if (!did_remove) {
    WS_DEBUG_PRINTLN("[expander] WARNING: Expander not found for removal!");
  }
  return did_remove;
}
