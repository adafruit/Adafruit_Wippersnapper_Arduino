/*!
 * @file src/components/display/hardware.cpp
 *
 * Implementation for the display hardware (V2).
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

/*!
    @brief  Constructs a DisplayHardware with no active driver.
*/
DisplayHardware::DisplayHardware() {}

/*!
    @brief  Destructor. Tears down the underlying display driver, if any.
*/
DisplayHardware::~DisplayHardware() {
  if (_drvDisp) {
    delete _drvDisp;
    _drvDisp = nullptr;
  }
  if (_last_message) {
    free(_last_message);
    _last_message = nullptr;
  }
}

/*!
    @brief  Leaves the panel as it is when this display is deleted (no
            blank, display off or backlight off). Called on the display
            being replaced once its replacement has begun on the same panel.
*/
void DisplayHardware::skipShutdownOnDelete() {
  if (_drvDisp)
    _drvDisp->skipShutdownOnDelete();
}

/*!
    @brief  Turns this display's panel on or off (backlight for TFTs, a
            display on/off command for OLEDs). Does nothing if the display
            has no driver.
    @param  on  True to turn the panel on, False to turn it off.
*/
void DisplayHardware::setPower(bool on) {
  if (_drvDisp)
    _drvDisp->setPower(on);
}

/*!
    @brief  Re-initializes this display after a light-sleep wake and
            redraws its status bar and last message. A panel on a power
            rail cut during sleep has reset and lost its setup; the wake
            checkin skips an unchanged display Add, so it is re-created
            here from the stored Add message. EPDs are skipped: e-ink keeps
            its image without power, and a re-begin would force a slow
            full refresh on every wake.
    @param  aio_user  Adafruit IO username to draw on the status bar.
    @return True if the display was re-initialized (or skipped), False if
            the driver failed to begin.
*/
bool DisplayHardware::reinitFromLightSleep(const char *aio_user) {
  if (_class == ws_display_DisplayClass_DC_EPD)
    return true;

  // The panel has already reset, don't send it blank/off commands
  if (_drvDisp) {
    _drvDisp->skipShutdownOnDelete();
    delete _drvDisp;
    _drvDisp = nullptr;
  }

  // Same driver begin() as a fresh Add, which clears the panel
  if (!begin(&_addMsg)) {
    publishAndLogError(
        F("[display] ERROR: Failed to re-initialize display after light "
          "sleep"));
    return false;
  }

  drawStatusBar(aio_user);
  if (_last_message != nullptr)
    _drvDisp->writeMessage(_last_message);
  return true;
}

/*!
    @brief  Gets the stored Display Add message for this display instance.
    @return The Display Add message struct.
*/
ws_display_Add DisplayHardware::getAddMsg() { return _addMsg; }

/*!
    @brief  Gets the interface descriptor this display was added with. It
            identifies the display for Remove and Write requests.
    @return Pointer to the stored interface descriptor.
*/
const ws_display_Descriptor *DisplayHardware::getDescriptor() {
  return &_addMsg.descriptor;
}

/*!
    @brief  Returns the name of this display instance.
    @return Pointer to the display's name string.
*/
const char *DisplayHardware::getName() { return _name; }

/*!
    @brief  Parses a "D<n>" pin string into an integer pin number.
    @param  pinStr  Null-terminated pin string (e.g. "D5"), or nullptr for
                    an optional pin that is not set.
    @return The parsed pin number, or -1 if the input is invalid or null.
*/
int16_t DisplayHardware::parsePin(const char *pinStr) {
  if (!pinStr || strlen(pinStr) < 2 || pinStr[0] != 'D') {
    return -1;
  }
  return atoi(pinStr + 1);
}

/*!
    @brief  Initializes the underlying display driver from a Display Add
            message.
    @param  addMsg  The Display Add message describing the display.
    @return True if initialization succeeded, False otherwise.
*/
bool DisplayHardware::begin(ws_display_Add *addMsg) {
  if (!addMsg) {
    WS_DEBUG_PRINTLN("[display] ERROR: Null add message!");
    return false;
  } else if (!addMsg->has_descriptor) {
    WS_DEBUG_PRINTLN(
        "[display] ERROR: No interface type specified in add message!");
    return false;
  }

  // Store the add message for potential future reference.
  // reinitFromLightSleep() passes &_addMsg back in, so skip the self-copy.
  if (addMsg != &_addMsg)
    _addMsg = *addMsg;
  snprintf(_name, sizeof(_name), "%s", addMsg->name ? addMsg->name : "");
  _class = addMsg->type;

  WS_DEBUG_PRINT("[display] Type: ");
  WS_DEBUG_PRINTLNVAR(_class);
  WS_DEBUG_PRINT("[display] Driver: ");
  WS_DEBUG_PRINTLNVAR(addMsg->driver);
  WS_DEBUG_PRINT("[display] Panel: ");
  WS_DEBUG_PRINTLNVAR(addMsg->panel);

  switch (addMsg->descriptor.which_descriptor) {
  case ws_display_Descriptor_spi_tag:
    // EPD and TFT share one SPI descriptor, Add.type selects the driver class
    if (addMsg->type == ws_display_DisplayClass_DC_TFT)
      return beginSpiTft(addMsg);
    if (addMsg->type == ws_display_DisplayClass_DC_EPD)
      return beginSpiEpd(addMsg);
    WS_DEBUG_PRINTLN("[display] ERROR: SPI display type must be EPD or TFT!");
    return false;
  case ws_display_Descriptor_i2c_tag:
    return beginI2cDisplay(addMsg);
#if WS_DISPLAY_PARALLEL_INTERFACES
  case ws_display_Descriptor_ttl_rgb666_tag:
    return beginTtlRgb666(addMsg);
  case ws_display_Descriptor_i8080_tag:
    return beginI8080(addMsg);
#endif
  default:
    // RGB666, i8080 and DSI are compiled out until the ParallelPinDescriptor
    // protobuf lands, see WS_DISPLAY_PARALLEL_INTERFACES
    WS_DEBUG_PRINTLN("[display] ERROR: Unsupported display interface type!");
    return false;
  }
}

/*!
    @brief  Initializes an SPI TFT display driver from an Add message.
    @param  msg  The Display Add message with SPI TFT interface and config.
    @return True on success, False on failure.
*/
bool DisplayHardware::beginSpiTft(ws_display_Add *msg) {
  ws_display_SpiDescriptor *spi = &msg->descriptor.descriptor.spi;
  ws_spi_Descriptor *dev = &spi->spi;

  int16_t cs = parsePin(dev->has_pin_cs ? dev->pin_cs : nullptr);
  int16_t dc = parsePin(spi->pin_dc);
  int16_t mosi = parsePin(dev->has_pin_mosi ? dev->pin_mosi : nullptr);
  int16_t sck = parsePin(dev->pin_sck);

  int16_t rst = parsePin(spi->has_pin_rst ? spi->pin_rst : nullptr);
  int16_t miso = parsePin(dev->has_pin_miso ? dev->pin_miso : nullptr);

#ifdef CORE_LOG_LEVEL
#if CORE_LOG_LEVEL > 1
  WS_DEBUG_PRINT("[display] SPI TFT pins - CS:");
  WS_DEBUG_PRINTVAR(cs);
  WS_DEBUG_PRINT(" DC:");
  WS_DEBUG_PRINTVAR(dc);
  WS_DEBUG_PRINT(" MOSI:");
  WS_DEBUG_PRINTVAR(mosi);
  WS_DEBUG_PRINT(" SCK:");
  WS_DEBUG_PRINTVAR(sck);
  WS_DEBUG_PRINT(" RST:");
  WS_DEBUG_PRINTVAR(rst);
  WS_DEBUG_PRINT(" MISO:");
  WS_DEBUG_PRINTLNVAR(miso);
#endif
#endif
  if (cs < 0 || dc < 0 || mosi < 0 || sck < 0) {
    WS_DEBUG_PRINT("[display] ERROR: Invalid SPI TFT pin configuration! ");
    return false;
  }

  if (msg->which_config != ws_display_Add_config_display_tag) {
    WS_DEBUG_PRINTLN("[display] ERROR: Expected display config for SPI TFT!");
    return false;
  }
  ws_display_DisplayProperties *config = &msg->config.config_display;

  if (_drvDisp) {
    delete _drvDisp;
    _drvDisp = nullptr;
  }

  if (strcmp(msg->driver, "ST7789") == 0) {
    _drvDisp = new dispDrvSt7789(cs, dc, mosi, sck, rst, miso);
  } else if (strcmp(msg->driver, "ST7735") == 0) {
    _drvDisp = new dispDrvSt7735(cs, dc, mosi, sck, rst, miso);
  } else {
    WS_DEBUG_PRINT("[display] ERROR: Unsupported TFT driver: ");
    WS_DEBUG_PRINTLNVAR(msg->driver);
    return false;
  }

  if (!_drvDisp) {
    WS_DEBUG_PRINTLN("[display] ERROR: Failed to allocate TFT driver!");
    return false;
  }

  // The display Add carries no backlight since Wippersnapper_Protobuf#247,
  // so an on-board backlight comes from the board (ws_boards.h / variant).
  // Boards without one leave bl_pin at -1 and the driver has no backlight.
  int16_t bl_pin = -1;
  bool bl_active_low = false;
#if defined(TFT_BACKLITE)
  bl_pin = TFT_BACKLITE;
#elif defined(TFT_BACKLIGHT)
  bl_pin = TFT_BACKLIGHT;
#elif defined(FH_TFT_BACKLIGHT)
  // This is a patch for FunHouse as the backlight defined in the vairant is a
  // static const, not a define
  bl_pin = FH_TFT_BACKLIGHT;
#elif defined(TFT_BACKLIGHT_PIN)
  // Backlight pin from ws_boards.h, optionally active-low (e.g. the LilyGO
  // T-Dongle C5 drives LCD_BL LOW = on)
  bl_pin = TFT_BACKLIGHT_PIN;
#if defined(TFT_BACKLIGHT_ACTIVE_LOW)
  bl_active_low = true;
#endif
#endif
  if (bl_pin != -1)
    _drvDisp->setBacklightPin(bl_pin, bl_active_low);

  _drvDisp->setWidth(config->width);
  _drvDisp->setHeight(config->height);
  _drvDisp->setRotation(config->rotation);
  if (config->text_size > 0) {
    _drvDisp->setTextSize(config->text_size);
  }

  if (!_drvDisp->begin()) {
    WS_DEBUG_PRINTLN("[display] ERROR: Failed to begin TFT driver!");
    delete _drvDisp;
    _drvDisp = nullptr;
    return false;
  }

  WS_DEBUG_PRINTLN("[display] SPI TFT initialized successfully!");
  return true;
}

// ---------------------------------------------------------------------------
// Bit-bang SPI helper for EPD auto-detection
// ---------------------------------------------------------------------------
/*!
    @brief  Bit-bangs an SPI read of a single register on an EPD before any
            hardware SPI driver is bound, used to probe the panel for
            auto-detection.
    @param  cmd     The command/register byte to issue.
    @param  config  EPD SPI pin configuration to use for the probe.
    @return The byte returned by the panel.
*/
uint8_t
DisplayHardware::EpdBitBangReadRegister(uint8_t cmd,
                                        ws_display_SpiDescriptor *config) {
  int16_t mosi =
      parsePin(config->spi.has_pin_mosi ? config->spi.pin_mosi : nullptr);
  int16_t miso =
      parsePin(config->spi.has_pin_miso ? config->spi.pin_miso : nullptr);
  int16_t sck = parsePin(config->spi.pin_sck);
  int16_t cs = parsePin(config->spi.has_pin_cs ? config->spi.pin_cs : nullptr);
  int16_t dc = parsePin(config->pin_dc);
  int16_t rst = parsePin(config->has_pin_rst ? config->pin_rst : nullptr);

  pinMode(mosi, OUTPUT);
  pinMode(sck, OUTPUT);
  pinMode(cs, OUTPUT);
  pinMode(dc, OUTPUT);
  pinMode(rst, OUTPUT);

  // Reset the display
  digitalWrite(cs, HIGH);
  digitalWrite(rst, HIGH);
  delay(10);
  digitalWrite(rst, LOW);
  delay(10);
  digitalWrite(rst, HIGH);
  delay(200);

  // Begin transaction
  digitalWrite(cs, LOW);
  digitalWrite(dc, LOW);
  digitalWrite(mosi, LOW);
  digitalWrite(rst, HIGH);
  digitalWrite(sck, LOW);

  // Write command
  for (int i = 0; i < 8; i++) {
    digitalWrite(mosi, (cmd & (1 << (7 - i))) != 0);
    digitalWrite(sck, HIGH);
    digitalWrite(sck, LOW);
  }

  // Switch read pin to input
  pinMode(miso, INPUT_PULLUP);
  digitalWrite(dc, HIGH);

  // Read response
  uint8_t status = 0;
  for (int i = 0; i < 8; i++) {
    status <<= 1;
    if (digitalRead(miso))
      status |= 1;
    digitalWrite(sck, HIGH);
    digitalWrite(sck, LOW);
  }

  digitalWrite(cs, HIGH);
  pinMode(mosi, OUTPUT);
  return status;
}

/*!
    @brief  Probes for an SSD1680 EPD controller.
    @param  config  EPD SPI pin configuration to probe.
    @return True if the panel responds as an SSD1680.
*/
bool DisplayHardware::detect_ssd1680(ws_display_SpiDescriptor *config) {
  uint8_t status = EpdBitBangReadRegister(0x71, config);
  return status == 0xFF;
}

/*!
    @brief  Probes for an SSD1683 EPD controller.
    @param  config  EPD SPI pin configuration to probe.
    @return True if the panel responds as an SSD1683.
*/
bool DisplayHardware::detect_ssd1683(ws_display_SpiDescriptor *config) {
  uint8_t status = EpdBitBangReadRegister(0x2F, config);
  return (status & 0x03) == 0x01;
}

/*!
    @brief  Probes for a UC8151D EPD controller.
    @param  config  EPD SPI pin configuration to probe.
    @return True if the panel responds as a UC8151D.
*/
bool DisplayHardware::detect_uc8151d(ws_display_SpiDescriptor *config) {
  uint8_t rev = EpdBitBangReadRegister(0x70, config);
  return rev != 0xFF;
}

/*!
    @brief  Probes for a UC8179 EPD controller.
    @param  config  EPD SPI pin configuration to probe.
    @return True if the panel responds as a UC8179.
*/
bool DisplayHardware::detect_uc8179(ws_display_SpiDescriptor *config) {
  uint8_t dualspi = EpdBitBangReadRegister(0x15, config);
  return dualspi != 0xFF;
}

/*!
    @brief  Probes for a UC8253 EPD controller.
    @param  config  EPD SPI pin configuration to probe.
    @return True if the panel responds as a UC8253.
*/
bool DisplayHardware::detect_uc8253(ws_display_SpiDescriptor *config) {
  uint8_t status = EpdBitBangReadRegister(0x71, config);
  return status != 0xFF;
}

// ---------------------------------------------------------------------------
// SPI EPD initialization
// ---------------------------------------------------------------------------
/*!
    @brief  Initializes an SPI eInk display driver from an Add message,
            including MagTag auto-detection of the underlying panel.
    @param  msg  The Display Add message with SPI EPD interface and config.
    @return True on success, False on failure.
*/
bool DisplayHardware::beginSpiEpd(ws_display_Add *msg) {
  if (!msg->has_descriptor) {
    WS_DEBUG_PRINTLN(
        "[display] ERROR: No interface type specified for SPI EPD!");
    return false;
  }
  ws_display_SpiDescriptor *spi_epd_config = &msg->descriptor.descriptor.spi;
  ws_spi_Descriptor *spi_pin_config = &spi_epd_config->spi;

  // Optional pins (proto3 `optional`) that are not set parse to -1
  int16_t mosi = parsePin(
      spi_pin_config->has_pin_mosi ? spi_pin_config->pin_mosi : nullptr);
  int16_t sck = parsePin(spi_pin_config->pin_sck);
  int16_t miso = parsePin(
      spi_pin_config->has_pin_miso ? spi_pin_config->pin_miso : nullptr);
  int16_t sram_cs = parsePin(
      spi_epd_config->has_pin_sram_cs ? spi_epd_config->pin_sram_cs : nullptr);
  int16_t busy = parsePin(
      spi_epd_config->has_pin_busy ? spi_epd_config->pin_busy : nullptr);
  int16_t dc = parsePin(spi_epd_config->pin_dc);
  int16_t rst =
      parsePin(spi_epd_config->has_pin_rst ? spi_epd_config->pin_rst : nullptr);
  int16_t cs =
      parsePin(spi_pin_config->has_pin_cs ? spi_pin_config->pin_cs : nullptr);

#ifdef CORE_LOG_LEVEL
#if CORE_LOG_LEVEL > 1
  WS_DEBUG_PRINT("[display] SPI EPD pins - DC:");
  WS_DEBUG_PRINTVAR(dc);
  WS_DEBUG_PRINT(" RST:");
  WS_DEBUG_PRINTVAR(rst);
  WS_DEBUG_PRINT(" CS:");
  WS_DEBUG_PRINTVAR(cs);
  WS_DEBUG_PRINT(" MOSI:");
  WS_DEBUG_PRINTVAR(mosi);
  WS_DEBUG_PRINT(" SCK:");
  WS_DEBUG_PRINTVAR(sck);
  WS_DEBUG_PRINT(" MISO:");
  WS_DEBUG_PRINTVAR(miso);
  WS_DEBUG_PRINT(" SRAM_CS:");
  WS_DEBUG_PRINTVAR(sram_cs);
  WS_DEBUG_PRINT(" BUSY:");
  WS_DEBUG_PRINTLNVAR(busy);
#endif
#endif

  // EPD drivers currently use the default hardware SPI bus/pins.
  // Reject explicit non-default SPI pins from the payload.
  if ((mosi >= 0 && mosi != MOSI) || (sck >= 0 && sck != SCK) ||
      (miso >= 0 && miso != MISO)) {
    // TODO: report back to broker so user and team sees this!
    WS_DEBUG_PRINTLN(
        "[display] ERROR: SPI EPD only supports default MOSI/SCK/MISO pins!");
    return false;
  }

  if (msg->which_config != ws_display_Add_config_epd_tag) {
    WS_DEBUG_PRINTLN("[display] ERROR: Expected EPD config for SPI EPD!");
    return false;
  }
  ws_display_EPDConfig *config = &msg->config.config_epd;

  // Parse EPD mode
  if (config->mode == ws_display_EPDMode_EPD_MODE_UNSPECIFIED) {
    WS_DEBUG_PRINTLN("[display] ERROR: EPD mode is unspecified!");
    return false;
  }
  // Tri-colour and quad-colour modes exist in the protobuf but have no
  // driver here yet, so reject them rather than drawing them as mono
  if (config->mode != ws_display_EPDMode_EPD_MODE_GRAYSCALE4 &&
      config->mode != ws_display_EPDMode_EPD_MODE_MONO) {
    WS_DEBUG_PRINTLN("[display] ERROR: Unsupported EPD mode!");
    return false;
  }

  if (_drvDisp) {
    delete _drvDisp;
    _drvDisp = nullptr;
  }

  // MagTag hardware auto-detection (requires SPI probing)
  const char *driver = msg->driver;
  if (strncmp(_name, "eink-magtag", sizeof("eink-magtag") - 1) == 0 &&
      strlen(driver) == 0) {
    if (EpdBitBangReadRegister(0x71, spi_epd_config) == 0xFF) {
      driver = "SSD1680";
    } else {
      driver = "ILI0373";
    }
    WS_DEBUG_PRINT("[display] MagTag auto-detected driver: ");
    WS_DEBUG_PRINTLNVAR(driver);
  }

  // Create driver based on driver string (component-name resolution
  // already done by controller)
  if (strcmp(driver, "SSD1680") == 0) {
    _drvDisp = new drvDispThinkInkGrayscale4Eaamfgn(dc, rst, cs, sram_cs, busy);
  } else if (strcmp(driver, "ILI0373") == 0) {
    _drvDisp = new dispDrvThinkInkGrayscale4T5(dc, rst, cs, sram_cs, busy);
  } else if (strcmp(driver, "SSD1683") == 0) {
    _drvDisp = new dispDrvThinkInkGrayscale4MFGN(dc, rst, cs, sram_cs, busy);
  } else if (strcmp(driver, "UC8179") == 0) {
    _drvDisp = new dispDrvThinkInkMonoAAAMFGN(dc, rst, cs, sram_cs, busy);
  } else if (strcmp(driver, "UC8253") == 0) {
    _drvDisp = new dispDrvThinkInkMonoBAAMFGN(dc, rst, cs, sram_cs, busy);
  } else if (strcmp(driver, "UC8151") == 0) {
    _drvDisp = new dispDrvThinkInkMonoM06(dc, rst, cs, sram_cs, busy);
  } else {
    WS_DEBUG_PRINT("[display] ERROR: Unsupported EPD driver: ");
    WS_DEBUG_PRINTLNVAR(driver);
    return false;
  }

  if (!_drvDisp) {
    WS_DEBUG_PRINTLN("[display] ERROR: Failed to allocate EPD driver!");
    return false;
  }

  thinkinkmode_t epd_mode;
  if (config->mode == ws_display_EPDMode_EPD_MODE_GRAYSCALE4)
    epd_mode = THINKINK_GRAYSCALE4;
  else
    epd_mode = THINKINK_MONO;

  _drvDisp->setWidth(config->properties.width);
  _drvDisp->setHeight(config->properties.height);
  if (config->properties.text_size > 0)
    _drvDisp->setTextSize(config->properties.text_size);

  if (!_drvDisp->begin(epd_mode)) {
    WS_DEBUG_PRINTLN("[display] ERROR: Failed to begin EPD driver!");
    delete _drvDisp;
    _drvDisp = nullptr;
    return false;
  }

  WS_DEBUG_PRINTLN("[display] SPI EPD initialized successfully!");
  return true;
}

#if WS_DISPLAY_PARALLEL_INTERFACES
// TODO(Wippersnapper_Protobuf): RGB666 and i8080 are compiled out until the
// ParallelPinDescriptor protobuf PR lands, see WS_DISPLAY_PARALLEL_INTERFACES
// in hardware.h. The message names below are the ones #247 commented out.

// ---------------------------------------------------------------------------
// TTL RGB666 initialization (Qualia ESP32-S3)
// ---------------------------------------------------------------------------
/*!
    @brief  Initializes a TTL RGB666 panel driver (Qualia ESP32-S3 only).
    @param  msg  The Display Add message with RGB666 interface and config.
    @return True on success, False on failure or when unsupported on this
            board.
*/
bool DisplayHardware::beginTtlRgb666(ws_display_Add *msg) {
#ifdef ARDUINO_ADAFRUIT_QUALIA_S3_RGB666
  if (msg->which_config != ws_display_Add_config_display_tag) {
    WS_DEBUG_PRINTLN("[display] ERROR: Expected display config for RGB666!");
    return false;
  }
  ws_display_DisplayProperties *config = &msg->config.config_display;

  if (_drvDisp) {
    delete _drvDisp;
    _drvDisp = nullptr;
  }

  WS_DEBUG_PRINT("[display] RGB666 panel: ");
  WS_DEBUG_PRINTLNVAR(msg->panel);

  _drvDisp = new dispDrvRgb666(msg->panel);
  if (!_drvDisp)
    return false;

  int16_t width = config->width;
  int16_t height = config->height;

  // No controller payloads may omit RGB666 dimensions.
  if (width <= 0 || height <= 0) {
    WS_DEBUG_PRINTLN("[display] ERROR: RGB666 config missing dimensions, "
                     "failed to initialise display.");
    delete _drvDisp;
    _drvDisp = nullptr;
    return false;
  }

  _drvDisp->setWidth(width);
  _drvDisp->setHeight(height);
  _drvDisp->setRotation(config->rotation);
  if (config->text_size > 0)
    _drvDisp->setTextSize(config->text_size);

  if (!_drvDisp->begin()) {
    WS_DEBUG_PRINTLN("[display] ERROR: Failed to begin RGB666 driver!");
    delete _drvDisp;
    _drvDisp = nullptr;
    return false;
  }

  WS_DEBUG_PRINTLN("[display] TTL RGB666 initialized successfully!");
  return true;
#else
  WS_DEBUG_PRINTLN("[display] ERROR: TTL RGB666 not supported on this board!");
  return false;
#endif
}

// ---------------------------------------------------------------------------
// i8080 8-bit parallel TFT initialization (LilyGo T-Display-S3, etc.)
// ---------------------------------------------------------------------------
/*!
    @brief  Initializes an ST7789 TFT driven over an i8080 8-bit parallel bus.
    @param  msg  The Display Add message with i8080 interface and config.
    @return True on success, False on failure or when unsupported on this
            board.
*/
bool DisplayHardware::beginI8080(ws_display_Add *msg) {
#if defined(ESP32) && defined(CONFIG_IDF_TARGET_ESP32S3)
  ws_display_I8080Descriptor *i8080 = &msg->descriptor.descriptor.i8080;

  int16_t dc = parsePin(i8080->pin_dc);
  int16_t cs = parsePin(i8080->pin_cs);
  int16_t rst = parsePin(i8080->pin_rst);
  int16_t d[8] = {parsePin(i8080->pin_d0), parsePin(i8080->pin_d1),
                  parsePin(i8080->pin_d2), parsePin(i8080->pin_d3),
                  parsePin(i8080->pin_d4), parsePin(i8080->pin_d5),
                  parsePin(i8080->pin_d6), parsePin(i8080->pin_d7)};

  // WR/RD strobes come from the Add message like every other display pin —
  // no board-hardcoded pins. RD is optional (-1 when not wired).
  int16_t wr = parsePin(i8080->pin_write);
  int16_t rd = parsePin(i8080->pin_read);

  if (dc < 0 || cs < 0 || wr < 0) {
    publishAndLogError(F("[display] ERROR: Invalid i8080 control pins!"));
    return false;
  }
  for (int i = 0; i < 8; i++) {
    if (d[i] < 0) {
      publishAndLogError(F("[display] ERROR: Invalid i8080 data pin!"));
      return false;
    }
  }

  if (strcmp(msg->driver, "ST7789") != 0) {
    WS_DEBUG_PRINT("[display] ERROR: Unsupported i8080 driver: ");
    WS_DEBUG_PRINTLNVAR(msg->driver);
    return false;
  }

  if (msg->which_config != ws_display_Add_config_display_tag) {
    WS_DEBUG_PRINTLN("[display] ERROR: Expected display config for i8080!");
    return false;
  }
  ws_display_DisplayProperties *config = &msg->config.config_display;

  if (_drvDisp) {
    delete _drvDisp;
    _drvDisp = nullptr;
  }

  dispDrvSt7789I8080 *drv = new dispDrvSt7789I8080(
      dc, cs, wr, rd, d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], rst);
  _drvDisp = drv;
  if (!_drvDisp) {
    WS_DEBUG_PRINTLN("[display] ERROR: Failed to allocate i8080 driver!");
    return false;
  }

  // TODO: Add.backlight and Add.power were removed in Wippersnapper_Protobuf
  // #247 (8ebd2bb); take them from the board or a separate component when
  // this path is re-enabled.
  // Backlight comes from the Add's shared BacklightConfig (digital or pwm
  // pin). TODO: route it through the digital/pwm controllers so it stays
  // runtime-controllable; for now the driver drives the pin directly.
  if (msg->has_backlight) {
    int16_t bl = -1;
    bool bl_active_low = false;
    if (msg->backlight.which_backlight_add ==
        ws_display_BacklightConfig_backlight_digital_tag) {
      bl = parsePin(msg->backlight.backlight_add.backlight_digital.pin);
      bl_active_low =
          msg->backlight.backlight_add.backlight_digital.is_inverted;
    } else if (msg->backlight.which_backlight_add ==
               ws_display_BacklightConfig_backlight_pwm_tag) {
      bl = parsePin(msg->backlight.backlight_add.backlight_pwm.pin);
    }
    if (bl >= 0)
      _drvDisp->setBacklightPin(bl, bl_active_low);
  }
  // Optional prerequisite digital output — a panel power-enable rail —
  // carried as a full ws.digital.Add so it composes like any other pin
  // (direction/inversion/initial write).
  //
  // Ownership rules: if the pin is already registered with the digital
  // controller (added by the user as a component), the display must not
  // claim, drive, or release it — pass through only when it is already an
  // OUTPUT driving the panel's enable level, else fail the Add. Otherwise
  // the DISPLAY owns the rail: the driver drives it to the enable level
  // before init and releases it in its destructor (display Remove/replace).
  if (msg->has_power) {
    int16_t power = parsePin(msg->power.pin);
    if (power >= 0) {
      bool enable_level = !msg->power.is_inverted;
      ws_digital_Direction dir;
      bool value;
      if (Ws->digital_controller->QueryPinState((uint8_t)power, &dir, &value)) {
        if (dir == ws_digital_Direction_D_OUTPUT && value == enable_level) {
          WS_DEBUG_PRINTLN("[display] Power-enable pin already driven by "
                           "digital at the enable level - passing through "
                           "(display does not take ownership)");
        } else {
          publishAndLogError(
              F("[display] ERROR: Power-enable pin unavailable - already in "
                "use with an incompatible direction or level!"));
          delete _drvDisp;
          _drvDisp = nullptr;
          return false;
        }
      } else {
        drv->setPowerPin(power, enable_level);
      }
    }
  }

  _drvDisp->setWidth(config->width);
  _drvDisp->setHeight(config->height);
  _drvDisp->setRotation(config->rotation);
  if (config->text_size > 0)
    _drvDisp->setTextSize(config->text_size);

  if (!_drvDisp->begin()) {
    WS_DEBUG_PRINTLN("[display] ERROR: Failed to begin i8080 driver!");
    delete _drvDisp;
    _drvDisp = nullptr;
    return false;
  }

  WS_DEBUG_PRINTLN("[display] i8080 ST7789 initialized successfully!");
  return true;
#else
  WS_DEBUG_PRINTLN(
      "[display] ERROR: i8080 parallel displays are only supported on "
      "ESP32-S3!");
  return false;
#endif
}
#endif // WS_DISPLAY_PARALLEL_INTERFACES

// ---------------------------------------------------------------------------
// I2C display initialization (OLED, CharLCD, LED backpack, etc.)
// ---------------------------------------------------------------------------
/*!
    @brief  Initializes an I2C display driver (OLED, CharLCD, LED backpack)
            from an Add message.
    @param  msg  The Display Add message with I2C interface and config.
    @return True on success, False on failure.
*/
bool DisplayHardware::beginI2cDisplay(ws_display_Add *msg) {
  if (!msg) {
    WS_DEBUG_PRINTLN("[display] ERROR: Null add message for I2C display!");
    return false;
  }

  if (!msg->has_descriptor ||
      msg->descriptor.which_descriptor != ws_display_Descriptor_i2c_tag) {
    WS_DEBUG_PRINTLN(
        "[display] ERROR: Expected I2C interface for I2C display!");
    return false;
  }
  ws_i2c_Descriptor *i2c_cfg = &msg->descriptor.descriptor.i2c;
  uint16_t addr = (uint16_t)i2c_cfg->address;

  if (_drvDisp) {
    delete _drvDisp;
    _drvDisp = nullptr;
  }

  WS_DEBUG_PRINT("[display] I2C driver: ");
  WS_DEBUG_PRINTVAR(msg->driver);
  WS_DEBUG_PRINT(" addr: 0x");
  WS_DEBUG_PRINTLNVAR(addr, HEX);

  TwoWire *i2c = Ws->_i2c_controller->GetOrCreateI2cBus(
      i2c_cfg->address_space.pin_scl, i2c_cfg->address_space.pin_sda);
  if (i2c == nullptr) {
    WS_DEBUG_PRINTLN("[display] ERROR: I2C bus not found for Display device!");
    return false;
  }

  // Create the appropriate I2C display driver based on driver string
  dispDrvBaseI2c *drv = nullptr;
  const char *driverName = msg->driver;
  if (strcasecmp(driverName, "SSD1306") == 0) {
    drv = new dispDrvSsd1306(i2c, addr, 0, driverName, msg->panel);
  } else if (strcasecmp(driverName, "SH1107") == 0) {
    drv = new dispDrvSh1107(i2c, addr, 0, driverName, msg->panel);
  } else if (strcasecmp(driverName, "charlcd") == 0) {
    drv = new dispDrvCharLcd(i2c, addr, 0, driverName, msg->panel);
  } else if (strcasecmp(driverName, "HT16K33") == 0) {
    if (strcasecmp(msg->panel, "4digit-7seg") == 0) {
      WS_DEBUG_PRINTLN("[display] Driver: HT16K33, panel: 4digit-7seg");
      drv = new dispDrv7Seg(i2c, addr, 0, driverName, msg->panel);
    } else if (strcasecmp(msg->panel, "quadalphanum") == 0) {
      WS_DEBUG_PRINTLN("[display] Driver: HT16K33, panel: quadalphanum");
      drv = new dispDrvQuadAlphaNum(i2c, addr, 0, driverName, msg->panel);
    } else {
      WS_DEBUG_PRINT("[display] ERROR: Unsupported HT16K33 panel: ");
      WS_DEBUG_PRINTLNVAR(msg->panel);
      return false;
    }
  } else {
    WS_DEBUG_PRINT("[display] ERROR: Unsupported I2C display driver: ");
    WS_DEBUG_PRINTLNVAR(driverName);
    return false;
  }

  if (!drv) {
    WS_DEBUG_PRINTLN("[display] ERROR: Failed to allocate I2C display driver!");
    return false;
  }

  // Configure based on config type
  pb_size_t config = msg->which_config;
  WS_DEBUG_PRINT("[display] I2C config tag: ");
  WS_DEBUG_PRINTLNVAR(config);
  if (config == ws_display_Add_config_display_tag) { // OLED/TFT
    ws_display_DisplayProperties *cfg = &msg->config.config_display;
    WS_DEBUG_PRINT("[display] OLED config: ");
    WS_DEBUG_PRINTVAR(cfg->width);
    WS_DEBUG_PRINT("x");
    WS_DEBUG_PRINTLNVAR(cfg->height);
    drv->ConfigureSSD1306(cfg->width, cfg->height,
                          cfg->text_size > 0 ? cfg->text_size : 1);
  } else if (config == ws_display_Add_config_char_lcd_tag) {
    ws_display_CharLcdConfig *cfg = &msg->config.config_char_lcd;
    drv->ConfigureCharLcd(cfg->rows, cfg->columns, true);
  } else if (config == ws_display_Add_config_led_tag) {
    ws_display_LedBackpackConfig *cfg = &msg->config.config_led;
    WS_DEBUG_PRINT("[display] LED backpack config: brightness=");
    WS_DEBUG_PRINTVAR(cfg->brightness);
    WS_DEBUG_PRINT(" alignment=");
    WS_DEBUG_PRINTLNVAR((uint32_t)cfg->alignment);
    drv->ConfigureI2CBackpack(cfg->brightness, cfg->alignment);
  } else {
    WS_DEBUG_PRINTLN(
        "[display] ERROR: Unsupported config type for I2C display!");
    delete drv;
    return false;
  }

  if (!drv->begin()) {
    WS_DEBUG_PRINTLN("[display] ERROR: Failed to begin I2C display driver!");
    delete drv;
    return false;
  }

  _drvDisp = drv;
  WS_DEBUG_PRINTLN("[display] I2C display initialized successfully!");
  return true;
}

/*!
    @brief  Shows the driver's splash screen, if supported.
*/
void DisplayHardware::showSplash() {
  if (_drvDisp)
    _drvDisp->showSplash();
}

/*!
    @brief  Draws the status bar and the Adafruit IO username.
    @param  io_username  Adafruit IO username to display.
*/
void DisplayHardware::drawStatusBar(const char *io_username) {
  if (_drvDisp)
    _drvDisp->drawStatusBar(io_username);
}

/*!
    @brief  Updates status bar icons based on current state.
    @param  rssi            Current WiFi RSSI value.
    @param  bat             Current battery level (0-100).
    @param  mqtt_connected  True if MQTT is connected.
*/
void DisplayHardware::updateStatusBar(int8_t rssi, uint8_t bat,
                                      bool mqtt_connected) {
  if (_drvDisp)
    _drvDisp->updateStatusBar(rssi, bat, mqtt_connected);
}

/*!
    @brief  Initializes the display hardware, showing the splash screen and
   status bar.
    @param  aio_user  Adafruit IO username to display on the status bar.
*/
void DisplayHardware::initialise(const char *aio_user) {
  showSplash();
  drawStatusBar(aio_user);
}

/*!
    @brief  Writes a Display Write message to the display.
    @param  msg  The Display Write message to render.
    @return True if the write succeeded, False otherwise.
*/
bool DisplayHardware::write(ws_display_Write *msg) {
  if (!_drvDisp) {
    publishAndLogError(F("[display] ERROR: No display driver initialized!"));
    return false;
  }
  // Text is the only Write content type so far
  if (!msg || msg->which_content != ws_display_Write_message_tag) {
    publishAndLogError(F("[display] ERROR: Invalid write message!"));
    return false;
  }

  WS_DEBUG_PRINT("[display] Writing message: ");
  WS_DEBUG_PRINTLNVAR(msg->content.message);
  _drvDisp->writeMessage(msg->content.message);

  // Keep a heap copy so reinitFromLightSleep() can redraw it after a wake
  if (_last_message)
    free(_last_message);
  _last_message = strdup(msg->content.message);
  return true;
}

/*!
    @brief  Publishes an error related to this display hardware back to the
            broker.
    @param  error   The error message to publish.
*/
void DisplayHardware::publishAndLogError(const char *error) {
  WS_DEBUG_PRINTVAR(error);
  WS_DEBUG_PRINTLN("");
  Ws->_display_controller->PublishDisplayComponentError(*getDescriptor(),
                                                        error);
}

/*!
    @brief  Publishes an error related to this display hardware back to the
            broker.
    @param  error   The flash-resident error message to publish.
*/
void DisplayHardware::publishAndLogError(const __FlashStringHelper *error) {
  WS_DEBUG_PRINTVAR(error);
  WS_DEBUG_PRINTLN("");
  Ws->_display_controller->PublishDisplayComponentError(*getDescriptor(),
                                                        (const char *)error);
}