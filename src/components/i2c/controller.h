/*!
 * @file src/components/i2c/controller.h
 *
 * Routing controller for WipperSnapper's I2C component.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2025 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#ifndef WS_I2C_CONTROLLER_H
#define WS_I2C_CONTROLLER_H

#define WS_I2C_MUX_CHANNEL_ANY 0xFFFFFFFF ///< Match any MUX channel

#include "hardware.h"
#include "model.h"
#include "wippersnapper.h"
// I2C Drivers
#include "drivers/drvAdt7410.h"
#include "drivers/drvAhtx0.h"
#include "drivers/drvApds9999.h"
#include "drivers/drvAs5600.h"
#include "drivers/drvAs7331.h"
#include "drivers/drvAs7343.h"
#include "drivers/drvBase.h" ///< Base i2c input driver class
#include "drivers/drvBh1750.h"
#include "drivers/drvBme280.h"
#include "drivers/drvBme680.h"
#include "drivers/drvBmp280.h"
#include "drivers/drvBmp3xx.h"
#include "drivers/drvBmp5xx.h"
#include "drivers/drvD6t1a.h"
#include "drivers/drvDps310.h"
#include "drivers/drvDs2484.h"
#include "drivers/drvEns160.h"
#include "drivers/drvGenericSensorMock.h"
#include "drivers/drvHdc302x.h"
#include "drivers/drvHts221.h"
#include "drivers/drvHtu21d.h"
#include "drivers/drvHtu31d.h"
#include "drivers/drvIna219.h"
#include "drivers/drvIna228.h"
#include "drivers/drvIna237.h"
#include "drivers/drvIna238.h"
#include "drivers/drvIna260.h"
#include "drivers/drvLc709203f.h"
#include "drivers/drvLps22hb.h"
#include "drivers/drvLps25hb.h"
#include "drivers/drvLps28dfw.h"
#include "drivers/drvLps3xhw.h"
#include "drivers/drvLtr329_Ltr303.h"
#include "drivers/drvLtr390.h"
#include "drivers/drvMCP9808.h"
#include "drivers/drvMax1704x.h"
#include "drivers/drvMax44009.h"
#include "drivers/drvMcp3421.h"
#include "drivers/drvMlx90632.h"
#include "drivers/drvMpl115a2.h"
#include "drivers/drvMprls.h"
#include "drivers/drvMs8607.h"
#include "drivers/drvNau7802.h"
#include "drivers/drvPct2075.h"
#include "drivers/drvPm25.h"
#include "drivers/drvQmc5883p.h"
#include "drivers/drvScd30.h"
#include "drivers/drvScd4x.h"
#include "drivers/drvSen5x.h"
#include "drivers/drvSen6x.h"
#include "drivers/drvSgp30.h"
#include "drivers/drvSgp40.h"
#include "drivers/drvSgp41.h"
#include "drivers/drvSht3x.h"
#include "drivers/drvSht4x.h"
#include "drivers/drvShtc3.h"
#include "drivers/drvSi7021.h"
#include "drivers/drvSpa06_003.h"
#include "drivers/drvStcc4.h"
#include "drivers/drvStemmaSoil.h"
#include "drivers/drvTmp117.h"
#include "drivers/drvTmp119.h"
#include "drivers/drvTsl2591.h"
#include "drivers/drvVcnl4020.h"
#include "drivers/drvVcnl4030.h"
#include "drivers/drvVcnl4040.h"
#include "drivers/drvVcnl4200.h"
#include "drivers/drvVeml7700.h"
#include "drivers/drvVl53l0x.h"
#include "drivers/drvVl53l1x.h"
#include "drivers/drvVl53l4cd.h"
#include "drivers/drvVl53l4cx.h"
#include "drivers/drvVl6180x.h"

class wippersnapper;   ///< Forward declaration
class I2cModel;        ///< Forward declaration
class I2cHardware;     ///< Forward declaration
struct DecodedSetting; ///< Forward declaration

/*!
    @brief  Routes messages using the i2c.proto API to the
            appropriate hardware, model, and device driver classes.
*/
class I2cController {
public:
  I2cController();
  ~I2cController();
  // Routing //
  bool Router(pb_istream_t *stream);
  void RemoveAll();
  bool Handle_Add(ws_i2c_Add *msg);
  bool Handle_Probe(pb_istream_t *stream);
  bool Handle_Remove(ws_i2c_Remove *msg);
  bool Handle_Modify(ws_i2c_Modify *msg);
  // Publishing //
  bool publishProbed();
  // Update //
  void update(bool force = false);
  bool UpdateComplete();
  void ResetFlags();
  // Settings //
  void SetupAddDecodeCallbacks(ws_i2c_Add *add);
  DecodedSetting *GetDecodedSettings();
  size_t GetDecodedSettingsCount();
  // Helpers //
  TwoWire *GetOrCreateI2cBus(const char *pin_scl, const char *pin_sda);
  bool InitMux(I2cHardware *bus, const char *name, uint32_t address);
  bool RemoveDriver(uint32_t address, const char *pin_scl, const char *pin_sda,
                    uint32_t mux_address,
                    uint32_t mux_channel = WS_I2C_MUX_CHANNEL_ANY);
  size_t GetI2cBusCount();
  TwoWire *GetI2cBusByIndex(size_t index);

private:
  bool Handle_Add(pb_istream_t *stream);
  bool Handle_Modify(pb_istream_t *stream);
  I2cHardware *findOrCreateBus(const char *pin_scl, const char *pin_sda);
  bool IsBusStatusOK(I2cHardware *bus);
  void BackoffDriverRead(drvBase *drv, const char *reason);
  void SelectDriverMux(drvBase *drv);
  TwoWire *GetI2cBus(const char *pin_scl, const char *pin_sda);
  I2cModel *_i2c_model = nullptr; ///< Pointer to an I2C model object
  std::vector<I2cHardware *>
      _i2c_buses;                      ///< Vector of ptrs to I2C hardware buses
  std::vector<drvBase *> _i2c_drivers; ///< Vector of ptrs to I2C drivers
};
extern wippersnapper *Ws; ///< Wippersnapper V2 instance
#endif                    // WS_I2C_CONTROLLER_H
