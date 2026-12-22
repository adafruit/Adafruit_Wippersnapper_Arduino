/*!
 * @file src/components/display/controller.cpp
 *
 * Implementation for the display API controller (V2).
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Tyeth Gundry 2025 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#include "controller.h"

DisplayController::DisplayController() {
  _num_displays = 0;
  _last_bar_update = 0;
}

DisplayController::~DisplayController() { RemoveAll(); }

/*!
    @brief  Removes every display, as a checkin that applies its
            response in full re-adds them.
*/
void DisplayController::RemoveAll() {
  for (int i = 0; i < _num_displays; i++) {
    // Deleting an EPD blanks it, which blocks for a full refresh
    Ws->_wdt->feed();
    delete _displays[i];
    _displays[i] = nullptr;
  }
  _num_displays = 0;
}

/*!
    @brief  Routes messages using the display.proto API to the
            appropriate controller functions.
    @param  stream  The nanopb input stream.
    @return True if the message was successfully routed, False otherwise.
*/
bool DisplayController::Router(pb_istream_t *stream) {
  ws_display_B2D b2d = ws_display_B2D_init_zero;
  if (!ws_pb_decode(stream, ws_display_B2D_fields, &b2d)) {
    WS_DEBUG_PRINTLN("[display] ERROR: Unable to decode Display B2D envelope");
    return false;
  }

  // A component change the saved checkin response may not have, see
  // CheckinModel::NoteStandaloneChange()
  if (b2d.which_payload == ws_display_B2D_add_tag ||
      b2d.which_payload == ws_display_B2D_remove_tag ||
      b2d.which_payload == ws_display_B2D_modify_tag)
    CheckinModel::NoteStandaloneChange(ws_signal_BrokerToDevice_display_tag);

  switch (b2d.which_payload) {
  case ws_display_B2D_add_tag:
    return Handle_Display_Add(&b2d.payload.add);
  case ws_display_B2D_remove_tag:
    return Handle_Display_Remove(&b2d.payload.remove);
  case ws_display_B2D_modify_tag: {
    // Modify = Remove the old component, then Add the new one. Bail before
    // removing anything if there is no Add to replace it with.
    auto &m = b2d.payload.modify;
    if (!m.has_add) {
      const char *err = "Modify requires an Add, nothing was removed";
      if (m.has_remove && m.remove.has_descriptor)
        PublishDisplayComponentError(m.remove.descriptor, err);
      else
        Ws->error_handler->publishComponentError("", err);
      return false;
    }
    if (m.has_remove) {
      (void)Handle_Display_Remove(&m.remove);
    }
    return Handle_Display_Add(&m.add);
  }
  case ws_display_B2D_write_tag:
    return Handle_Display_Write(&b2d.payload.write);
  default:
    WS_DEBUG_PRINTLN("[display] WARNING: Unsupported Display payload");
    return false;
  }
}

/*!
    @brief  Checks whether two interface descriptors identify the same
            display: the SPI chip-select pin, or the full I2C address
            (bus pins, address, mux address and channel).
    @param  a  First interface descriptor.
    @param  b  Second interface descriptor.
    @return True if both descriptors identify the same display.
*/
static bool sameDisplayDescriptor(const ws_display_Descriptor *a,
                                  const ws_display_Descriptor *b) {
  if (!a || !b || a->which_descriptor != b->which_descriptor)
    return false;
  switch (a->which_descriptor) {
  case ws_display_Descriptor_spi_tag: {
    const ws_spi_Descriptor *sa = &a->descriptor.spi.spi;
    const ws_spi_Descriptor *sb = &b->descriptor.spi.spi;
    // ws.spi.Descriptor has no bus number since Wippersnapper_Protobuf#247,
    // a display on the shared SPI bus is identified by its CS pin
    if (sa->has_pin_cs != sb->has_pin_cs)
      return false;
    return !sa->has_pin_cs || strcmp(sa->pin_cs, sb->pin_cs) == 0;
  }
  case ws_display_Descriptor_i2c_tag:
    return a->descriptor.i2c.address == b->descriptor.i2c.address &&
           strcmp(a->descriptor.i2c.address_space.pin_scl,
                  b->descriptor.i2c.address_space.pin_scl) == 0 &&
           strcmp(a->descriptor.i2c.address_space.pin_sda,
                  b->descriptor.i2c.address_space.pin_sda) == 0 &&
           a->descriptor.i2c.address_space.mux_address ==
               b->descriptor.i2c.address_space.mux_address &&
           a->descriptor.i2c.address_space.mux_channel ==
               b->descriptor.i2c.address_space.mux_channel;
  default:
    return false;
  }
}

/*!
    @brief  Copies only the fields of an interface descriptor that identify
            a display (the ones sameDisplayDescriptor() compares): the SPI
            CS pin, or the whole I2C descriptor. Used as the display's
            checkin Remove key, so a changed non-identifying pin (e.g. the
            reset pin) replaces the display instead of adding a second one.
    @param  desc  The full interface descriptor from a display Add.
    @return The identity-only descriptor.
*/
ws_display_Descriptor
DisplayController::identityDescriptor(const ws_display_Descriptor &desc) {
  ws_display_Descriptor id = ws_display_Descriptor_init_zero;
  id.which_descriptor = desc.which_descriptor;
  switch (desc.which_descriptor) {
  case ws_display_Descriptor_spi_tag:
    id.descriptor.spi.has_spi = true;
    id.descriptor.spi.spi.has_pin_cs = desc.descriptor.spi.spi.has_pin_cs;
    strncpy(id.descriptor.spi.spi.pin_cs, desc.descriptor.spi.spi.pin_cs,
            sizeof(id.descriptor.spi.spi.pin_cs) - 1);
    break;
  case ws_display_Descriptor_i2c_tag:
    id.descriptor.i2c = desc.descriptor.i2c;
    break;
  default:
    break;
  }
  return id;
}

/*!
    @brief  Resolves component-name based driver/mode defaults for EPD displays.
            Called before passing the Add message to hardware so that the
            controller owns the "what driver" decision and hardware just inits.
    @param  msg  The Display Add message (may be modified in place).
    @param  name  The unique name for the display to add or replace.
    @return True if defaults were resolved, False otherwise.
*/
static bool resolveEpdDefaults(ws_display_Add *msg, const char *name) {
  if (!msg->has_descriptor ||
      msg->descriptor.which_descriptor != ws_display_Descriptor_spi_tag)
    return false;
  if (msg->which_config != ws_display_Add_config_epd_tag)
    return false;

  ws_display_EPDConfig *config = &msg->config.config_epd;

  // MagTag (Adafruit PID 4800) auto-detection is handled at hardware level
  // (needs SPI probing). Clear any placeholder driver from the payload so
  // hardware knows to probe, and set the mode default.
  if (strcmp(name, "adafruit-4800") == 0) {
    msg->driver[0] = '\0';
    if (config->mode == ws_display_EPDMode_EPD_MODE_UNSPECIFIED)
      config->mode = ws_display_EPDMode_EPD_MODE_GRAYSCALE4;
    return true;
  }

  // Map specific component names to driver + default mode
  struct EpdMapping {
    const char *component;
    const char *driver;
    ws_display_EPDMode mode;
  } mappings[] = {
      {"eink-29-flexible-monochrome-296x128", "UC8151",
       ws_display_EPDMode_EPD_MODE_MONO},
      {"eink-37-monochrome-416x240", "UC8253",
       ws_display_EPDMode_EPD_MODE_MONO},
      {"eink-42-grayscale-300x400", "SSD1683",
       ws_display_EPDMode_EPD_MODE_GRAYSCALE4},
      {"eink-583-monochrome-648x480", "UC8179",
       ws_display_EPDMode_EPD_MODE_MONO},
  };

  for (const EpdMapping &m : mappings) {
    if (strcmp(name, m.component) == 0) {
      strncpy(msg->driver, m.driver, sizeof(msg->driver) - 1);
      msg->driver[sizeof(msg->driver) - 1] = '\0';
      if (config->mode == ws_display_EPDMode_EPD_MODE_UNSPECIFIED)
        config->mode = m.mode;
      WS_DEBUG_PRINT("[display] Resolved component '");
      WS_DEBUG_PRINTVAR(name);
      WS_DEBUG_PRINT("' -> driver '");
      WS_DEBUG_PRINTVAR(msg->driver);
      WS_DEBUG_PRINTLN("'");
      return true;
    }
  }

  WS_DEBUG_PRINT("[display] No specific driver/mode defaults for component '");
  WS_DEBUG_PRINTVAR(name);
  WS_DEBUG_PRINTLN("'");
  return false;
}

#if WS_DISPLAY_PARALLEL_INTERFACES
/*!
    @brief  Resolves component-name based driver/panel defaults for RGB666
            dotclock displays (Qualia).
    @param  msg  The Display Add message (may be modified in place).
    @param  name  The unique name for the display to add or replace.
    @return True if defaults were resolved, False otherwise.
*/
static bool resolveRgb666Defaults(ws_display_Add *msg, const char *name) {
  if (!msg->has_descriptor ||
      msg->descriptor.which_descriptor != ws_display_Descriptor_ttl_rgb666_tag)
    return false;
  if (msg->which_config != ws_display_Add_config_display_tag)
    return false;

  struct Rgb666DefaultMapping {
    const char *component;
    const char *driver;
    const char *panel;
  } mappings[] = {
      {"qualia-round-21-480x480", "ST7701S", "TL021WVC02"},
      {"qualia-bar-32-320x820", "ST7701S", "TL032FWV01"},
  };

  for (const Rgb666DefaultMapping &m : mappings) {
    if (strcmp(name, m.component) == 0) {
      strncpy(msg->driver, m.driver, sizeof(msg->driver) - 1);
      msg->driver[sizeof(msg->driver) - 1] = '\0';
      strncpy(msg->panel, m.panel, sizeof(msg->panel) - 1);
      msg->panel[sizeof(msg->panel) - 1] = '\0';
      WS_DEBUG_PRINT("[display] Resolved component '");
      WS_DEBUG_PRINTVAR(name);
      WS_DEBUG_PRINT("' -> driver '");
      WS_DEBUG_PRINTVAR(msg->driver);
      WS_DEBUG_PRINT("', panel '");
      WS_DEBUG_PRINTVAR(msg->panel);
      WS_DEBUG_PRINTLN("'");
      return true;
    }
  }
  WS_DEBUG_PRINT("[display] No specific driver/panel defaults for component '");
  WS_DEBUG_PRINTVAR(name);
  WS_DEBUG_PRINTLN("'");
  return false;
}
#endif // WS_DISPLAY_PARALLEL_INTERFACES

/*!
    @brief  Handles a request to add or replace a display.
    @param  msg  The Display Add message.
    @return True if successful, False otherwise.
*/
bool DisplayController::Handle_Display_Add(ws_display_Add *msg) {
  if (msg == nullptr || msg->name == nullptr) {
    WS_DEBUG_PRINTLN("[display] ERROR: Display name is null!");
    return false;
  }

  WS_DEBUG_PRINT("[display] Adding display: ");
  WS_DEBUG_PRINTLNVAR(msg->name);

  bool foundDefaults = false;
  // Resolve component-name defaults before passing to hardware
  if (msg->type == ws_display_DisplayClass_DC_EPD) {
    foundDefaults = resolveEpdDefaults(msg, msg->name);
  }
#if WS_DISPLAY_PARALLEL_INTERFACES
  else if (msg->type == ws_display_DisplayClass_DC_TFT &&
           (msg->has_descriptor && msg->descriptor.which_descriptor ==
                                       ws_display_Descriptor_ttl_rgb666_tag)) {
    foundDefaults = resolveRgb666Defaults(msg, msg->name);
  }
#endif
  if (!foundDefaults) {
    // The resolve defaults funcs are not mandatory (come in proto)
    WS_DEBUG_PRINTLN("[display] No defaults resolved for this display");
  }

  if (!msg->has_descriptor) {
    WS_DEBUG_PRINTLN("[display] ERROR: Add request has no descriptor!");
    Ws->error_handler->publishComponentError(
        "", "Display add request has no interface descriptor");
    return false;
  }

  // Remove and Write identify a display by its interface descriptor, so a
  // display already on the same interface (SPI CS pin / I2C address) is
  // replaced. Identical components on other pins or addresses stay. The old
  // display is kept until the new one has begun, so a rejected Add leaves it
  // in place.
  // TODO: RGB666/i8080 (WS_DISPLAY_PARALLEL_INTERFACES) may not be able to
  // claim the panel bus while the old display still holds it; revisit this
  // order when those paths are re-enabled.
  int8_t existingIdx = findDisplayIndexByDescriptor(&msg->descriptor);

  if (existingIdx < 0 && _num_displays >= MAX_DISPLAYS) {
    WS_DEBUG_PRINTLN("[display] ERROR: Maximum number of displays reached!");
    PublishDisplayComponentError(
        msg->descriptor, "Failed to add. Maximum number of displays reached");
    return false;
  }

  // Create and initialize new display hardware
  DisplayHardware *hw = new DisplayHardware();
  if (!hw->begin(msg)) {
    WS_DEBUG_PRINTLN("[display] ERROR: Failed to initialize display hardware!");
    delete hw;
    PublishDisplayComponentError(
        msg->descriptor,
        "Failed to initialize display hardware for add request");
    return false;
  }

  if (existingIdx >= 0) {
    // The new display has taken over the panel: delete the old one without
    // its shutdown (blank, display off, backlight off), before the splash.
    WS_DEBUG_PRINT("[display] Replacing existing display on the same "
                   "interface as '");
    WS_DEBUG_PRINTVAR(msg->name);
    WS_DEBUG_PRINTLN("'");
    _displays[existingIdx]->skipShutdownOnDelete();
    delete _displays[existingIdx];
    _displays[existingIdx] = hw;
  } else {
    _displays[_num_displays] = hw;
    _num_displays++;
  }

  // Show splash screen and status bar
  hw->initialise(Ws->_configV2.aio_user);

  // Handle optional initial write. It targets the display being added and
  // usually carries no descriptor, so it goes straight to that display. An
  // Add.write with no content is skipped rather than reported as invalid.
  if (msg->has_write &&
      msg->write.which_content == ws_display_Write_message_tag) {
    WS_DEBUG_PRINTLN("[display] Processing initial write...");
    hw->write(&msg->write);
  } else if (msg->has_write) {
    WS_DEBUG_PRINTLN("[display] Initial write has no content, skipped");
  }

  WS_DEBUG_PRINT("[display] Display added successfully: ");
  WS_DEBUG_PRINTLNVAR(msg->name);
  return true;
}

/*!
    @brief  Publishes a component error related to a display add request.
    @param  iface  The Interface descriptor for the display that caused the
   error.
    @param  error The error message to publish.
*/
void DisplayController::PublishDisplayComponentError(
    ws_display_Descriptor iface, const char *error) {
  switch (iface.which_descriptor) {
  case ws_display_Descriptor_spi_tag:
    Ws->error_handler->publishComponentError(iface.descriptor.spi.spi, error);
    break;
  case ws_display_Descriptor_i2c_tag:
    Ws->error_handler->publishComponentError(iface.descriptor.i2c, error);
    break;
#if WS_DISPLAY_PARALLEL_INTERFACES
  case ws_display_Descriptor_ttl_rgb666_tag:
    Ws->error_handler->publishComponentError(iface.descriptor.ttl_rgb666.pin_b0,
                                             error);
    break;
  case ws_display_Descriptor_i8080_tag:
    Ws->error_handler->publishComponentError(iface.descriptor.i8080.pin_d0,
                                             error);
    break;
  case ws_display_Descriptor_dsi_tag:
    Ws->error_handler->publishComponentError(iface.descriptor.dsi.pin_rst,
                                             error);
    break;
#endif
  default:
    WS_DEBUG_PRINTLN(
        "[display] WARNING: Unknown interface type in add request");
    Ws->error_handler->publishComponentError("Unknown interface", error);
    break;
  }
}

/*!
    @brief  Removes an existing display, identified by its interface
            descriptor. Only for Remove requests: an Add on an occupied
            interface replaces the old display itself.
    @param  desc  The interface descriptor of the display.
    @return True if a display was removed, False if none matched.
*/
bool DisplayController::removeExistingDisplay(
    const ws_display_Descriptor *desc) {
  int8_t existingIdx = findDisplayIndexByDescriptor(desc);
  if (existingIdx >= 0) {
    WS_DEBUG_PRINT("[display] Removed display: ");
    WS_DEBUG_PRINTLNVAR(_displays[existingIdx]->getName());
    delete _displays[existingIdx];
    // Shift remaining displays down
    for (int i = existingIdx; i < _num_displays - 1; i++) {
      _displays[i] = _displays[i + 1];
    }
    _displays[_num_displays - 1] = nullptr;
    _num_displays--;
    return true;
  }
  return false;
}

/*!
    @brief  Handles a request to remove a display.
    @param  msg  The Display Remove proto message identifying the display.
    @return True if successful, False otherwise.
*/
bool DisplayController::Handle_Display_Remove(ws_display_Remove *msg) {
  if (!msg || !msg->has_descriptor) {
    WS_DEBUG_PRINTLN("[display] ERROR: Remove request has no descriptor!");
    Ws->error_handler->publishComponentError(
        "", "Display remove request has no interface descriptor");
    return false;
  }
  WS_DEBUG_PRINTLN("[display] Removing display");
  // Removing an EPD blanks it, which blocks for a full refresh
  Ws->_wdt->feed();
  bool did_remove = removeExistingDisplay(&msg->descriptor);
  Ws->_wdt->feed();
  if (!did_remove) {
    WS_DEBUG_PRINTLN("[display] WARNING: Display not found");
    PublishDisplayComponentError(msg->descriptor,
                                 "Display not found for remove request");
  }
  return did_remove;
}

/*!
    @brief  Handles a request to write to a display.
    @param  msg  The Display Write message.
    @return True if successful, False otherwise.
*/
bool DisplayController::Handle_Display_Write(ws_display_Write *msg) {
  if (!msg || !msg->has_descriptor) {
    WS_DEBUG_PRINTLN("[display] ERROR: Write request has no descriptor!");
    Ws->error_handler->publishComponentError(
        "", "Display write request has no interface descriptor");
    return false;
  }

  int8_t idx = findDisplayIndexByDescriptor(&msg->descriptor);
  if (idx < 0) {
    WS_DEBUG_PRINTLN("[display] ERROR: Display not found for write request!");
    PublishDisplayComponentError(msg->descriptor,
                                 "Display not found for write request");
    return false;
  }

  WS_DEBUG_PRINT("[display] Writing to display: ");
  WS_DEBUG_PRINTLNVAR(_displays[idx]->getName());
  return _displays[idx]->write(msg);
}

/*!
    @brief  Shows content drawn since the last call on the EPDs, at most one
            panel per call, and updates the status bar on all displays every
            60 seconds. The Add and Write handlers only draw into an EPD's
            buffer: they run inside the MQTT callback, where a refresh per
            handler kept the loop blocked until the watchdog reset the board.
    @param  rssi  The current WiFi RSSI.
    @param  is_connected  Whether MQTT is currently connected.
*/
void DisplayController::update(int32_t rssi, bool is_connected) {
  if (_num_displays == 0)
    return;

  // TODO: Get actual battery level if available
  uint8_t battery_charge_level = 100;

  for (uint8_t i = 0; i < _num_displays; i++) {
    if (_displays[i] && _displays[i]->isRefreshPending()) {
      // The icons can be brought up to date in the same refresh
      _displays[i]->updateStatusBar(rssi, battery_charge_level, is_connected);
      _displays[i]->refresh();
      // Let the loop service MQTT before another panel blocks it
      return;
    }
  }

  unsigned long now = millis();
  if (now - _last_bar_update < ONE_MINUTE_IN_MS)
    return;
  _last_bar_update = now;
  for (uint8_t i = 0; i < _num_displays; i++) {
    if (_displays[i]) {
      WS_DEBUG_PRINTLN("[display] Updating status bar...");
      _displays[i]->updateStatusBar(rssi, battery_charge_level, is_connected);
    }
  }
}

/*!
    @brief  Shows everything drawn but not yet on an EPD. Called before
            sleep, as update() only runs while awake.
*/
void DisplayController::flush() {
  for (uint8_t i = 0; i < _num_displays; i++) {
    if (_displays[i] && _displays[i]->isRefreshPending())
      _displays[i]->refresh();
  }
}

/*!
    @brief  Finds a display by its interface descriptor (SPI CS pin or I2C
            address), so identical components on different pins are
            distinct displays.
    @param  desc  The interface descriptor to search for.
    @return Index of the display, or -1 if not found.
*/
int8_t DisplayController::findDisplayIndexByDescriptor(
    const ws_display_Descriptor *desc) {
  if (!desc)
    return -1;
  for (uint8_t i = 0; i < _num_displays; i++) {
    if (_displays[i] &&
        sameDisplayDescriptor(_displays[i]->getDescriptor(), desc)) {
      return i;
    }
  }
  return -1;
}
