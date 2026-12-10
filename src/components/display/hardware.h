/*!
 * @file src/components/display/hardware.h
 *
 * Hardware interface for display components (V2).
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
#ifndef WS_DISPLAY_HARDWARE_H
#define WS_DISPLAY_HARDWARE_H
#include "drivers/dispDrv7Seg.h"
#include "drivers/dispDrvBase.h"
#include "drivers/dispDrvBaseI2c.h"
#include "drivers/dispDrvBaseRgb666.h"
#include "drivers/dispDrvCharLcd.h"
#include "drivers/dispDrvQuadAlphaNum.h"
#include "drivers/dispDrvSh1107.h"
#include "drivers/dispDrvSsd1306.h"
#include "drivers/dispDrvSt7735.h"
#include "drivers/dispDrvSt7789.h"
#include "drivers/dispDrvSt7789I8080.h"
#include "wippersnapper.h"
#ifdef ARDUINO_ADAFRUIT_QUALIA_S3_RGB666
#include "drivers/dispDrvRgb666.h"
#endif
#include "drivers/dispDrvThinkInkGrayscale4Eaamfgn.h"
#include "drivers/dispDrvThinkInkGrayscale4MFGN.h"
#include "drivers/dispDrvThinkInkGrayscale4T5.h"
#include "drivers/dispDrvThinkInkMonoAAAMFGN.h"
#include "drivers/dispDrvThinkInkMonoBAAMFGN.h"
#include "drivers/dispDrvThinkInkMonoM06.h"

// TODO(Wippersnapper_Protobuf): parallel display interfaces are compiled out.
// Wippersnapper_Protobuf#247 (api-v2 @ 7e536f8, commit f21beca) commented out
// TtlRgb666Descriptor (Qualia RGB666 dot-clock), I8080Descriptor (LilyGo
// T-Display-S3 8-bit parallel) and DsiDescriptor (Metro ESP32-P4 MIPI DSI) in
// display.proto, and removed Add.backlight / Add.power. They come back in a
// follow-up protobuf PR as a ParallelPinDescriptor list. Until then the RGB666
// and i8080 code paths below are kept but not built: an Add for those panels
// cannot be expressed, and the boards still build without them. Re-enable
// (and port to ParallelPinDescriptor) when that proto PR lands; the guarded
// code still uses the #247-commented message names and will not compile
// against the current generated protos.
/// 1 = build the RGB666/i8080 paths (needs ParallelPinDescriptor protos).
#define WS_DISPLAY_PARALLEL_INTERFACES 0

/*!
    @brief  High-level wrapper that owns the active display driver and routes
            display Add/Write requests to the appropriate concrete driver
            (SPI TFT, SPI EPD or I2C; RGB666/i8080 when
            WS_DISPLAY_PARALLEL_INTERFACES is enabled).
*/
class DisplayHardware {
public:
  DisplayHardware();
  ~DisplayHardware();
  bool begin(ws_display_Add *addMsg);
  void skipShutdownOnDelete();
  void setPower(bool on);
  bool reinitFromLightSleep(const char *aio_user);
  bool write(ws_display_Write *msg);
  const char *getName();
  ws_display_Add getAddMsg();
  const ws_display_Descriptor *getDescriptor();
  void showSplash();
  void drawStatusBar(const char *io_username);
  void updateStatusBar(int8_t rssi, uint8_t bat, bool mqtt_connected);
  void initialise(const char *aio_user);
  void publishAndLogError(const char *error);
  void publishAndLogError(const __FlashStringHelper *error);

protected:
  char _name[64] = {0}; ///< Display name from add message
  /// Display class requested by the add message.
  ws_display_DisplayClass _class = ws_display_DisplayClass_DC_UNSPECIFIED;
  /// Active concrete display driver.
  dispDrvBase *_drvDisp = nullptr;
  ws_display_Add _addMsg = ws_display_Add_init_default;
  ///< Store the add message for interface descriptor
  /// Copy of the last message, used by reinitFromLightSleep() during light
  /// sleep to restore the message to the display.
  char *_last_message = nullptr;

  bool beginSpiTft(ws_display_Add *msg);
  bool beginSpiEpd(ws_display_Add *msg);
#if WS_DISPLAY_PARALLEL_INTERFACES
  bool beginTtlRgb666(ws_display_Add *msg);
  bool beginI8080(ws_display_Add *msg);
#endif
  bool beginI2cDisplay(ws_display_Add *msg);
  static int16_t parsePin(const char *pinStr);
  static uint8_t EpdBitBangReadRegister(uint8_t cmd,
                                        ws_display_SpiDescriptor *config);

  // EPD auto-detection helpers
  bool detect_ssd1680(ws_display_SpiDescriptor *config);
  bool detect_ssd1683(ws_display_SpiDescriptor *config);
  bool detect_uc8151d(ws_display_SpiDescriptor *config);
  bool detect_uc8179(ws_display_SpiDescriptor *config);
  bool detect_uc8253(ws_display_SpiDescriptor *config);
};
#endif // WS_DISPLAY_HARDWARE_H
