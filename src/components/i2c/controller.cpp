/*!
 * @file src/components/i2c/controller.cpp
 *
 * Controller for the i2c.proto API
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
#include "controller.h"
#include "drivers/drvBase.h"

/*!
    @brief     Function pointer to create a drvBase driver instance
      @param    i2c
                  The desired I2C interface.
      @param    addr
                  The desired i2c device address.
      @param    mux_channel
                  The desired I2C multiplexer channel.
      @param    driver_name
                  The i2c driver's name.
*/
using FnCreateI2CSensorDriver = drvBase *(*)(TwoWire *, uint16_t, uint32_t,
                                             const char *);

/// Maps an I2C sensor driver name to its constructor.
struct I2cSensorFactoryEntry {
  char name[DRV_BASE_NAME_LEN];   ///< Driver name, stored inline in flash.
  FnCreateI2CSensorDriver create; ///< Driver constructor.
};

// Factory for creating a new I2C SENSOR drivers
// NOTE: When you add a new SENSOR driver, make sure to add it to the factory!
// Store names and constructor pointers in flash without startup allocations.
static const I2cSensorFactoryEntry I2cFactorySensor[] PROGMEM = {
    {"sensor_mock",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvGenericSensorMock(i2c, addr, mux_channel, driver_name);
     }},
    {"bme280",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvBme280(i2c, addr, mux_channel, driver_name);
     }},
    {"adt7410",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvAdt7410(i2c, addr, mux_channel, driver_name);
     }},
    {"aht20",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvAhtx0(i2c, addr, mux_channel, driver_name);
     }},
    {"aht21",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvAhtx0(i2c, addr, mux_channel, driver_name);
     }},
    {"am2301b",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvAhtx0(i2c, addr, mux_channel, driver_name);
     }},
    {"am2315c",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvAhtx0(i2c, addr, mux_channel, driver_name);
     }},
    {"dht20",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvAhtx0(i2c, addr, mux_channel, driver_name);
     }},
    {"apds9999",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvApds9999(i2c, addr, mux_channel, driver_name);
     }},
    {"as5600",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvAs5600(i2c, addr, mux_channel, driver_name);
     }},
    {"as7331",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvAs7331(i2c, addr, mux_channel, driver_name);
     }},
    {"as7343",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvAs7343(i2c, addr, mux_channel, driver_name);
     }},
    {"bmp580",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvBmp5xx(i2c, addr, mux_channel, driver_name);
     }},
    {"bmp581",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvBmp5xx(i2c, addr, mux_channel, driver_name);
     }},
    {"bmp585",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvBmp5xx(i2c, addr, mux_channel, driver_name);
     }},
    {"max44009",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvMax44009(i2c, addr, mux_channel, driver_name);
     }},
    {"qmc5883p",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvQmc5883p(i2c, addr, mux_channel, driver_name);
     }},
    {"sgp41",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSgp41(i2c, addr, mux_channel, driver_name);
     }},
    {"spa06_003",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSpa06_003(i2c, addr, mux_channel, driver_name);
     }},
    {"stcc4",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvStcc4(i2c, addr, mux_channel, driver_name);
     }},
    {"tmp119",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvTmp119(i2c, addr, mux_channel, driver_name);
     }},
    {"vcnl4030",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvVcnl4030(i2c, addr, mux_channel, driver_name);
     }},
    {"bh1750",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvBh1750(i2c, addr, mux_channel, driver_name);
     }},
    {"bme680",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvBme680(i2c, addr, mux_channel, driver_name);
     }},
    {"bme688",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvBme680(i2c, addr, mux_channel, driver_name);
     }},
    {"bmp388",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvBmp3xx(i2c, addr, mux_channel, driver_name);
     }},
    {"bmp390",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvBmp3xx(i2c, addr, mux_channel, driver_name);
     }},
    {"bmp280",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvBmp280(i2c, addr, mux_channel, driver_name);
     }},
    {"dps310",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvDps310(i2c, addr, mux_channel, driver_name);
     }},
    {"ds2484",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvDs2484(i2c, addr, mux_channel, driver_name);
     }},
    {"d6t1a",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvD6t1a(i2c, addr, mux_channel, driver_name);
     }},
    {"ens160",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvEns160(i2c, addr, mux_channel, driver_name);
     }},
    {"ens161",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvEns160(i2c, addr, mux_channel, driver_name);
     }},
    {"hdc302x",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvHdc302x(i2c, addr, mux_channel, driver_name);
     }},
    {"hts221",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvHts221(i2c, addr, mux_channel, driver_name);
     }},
    {"htu21d",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvHtu21d(i2c, addr, mux_channel, driver_name);
     }},
    {"htu31d",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvHtu31d(i2c, addr, mux_channel, driver_name);
     }},
    {"ina219",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvIna219(i2c, addr, mux_channel, driver_name);
     }},
    {"ina228",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvIna228(i2c, addr, mux_channel, driver_name);
     }},
    {"ina237",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvIna237(i2c, addr, mux_channel, driver_name);
     }},
    {"ina238",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvIna238(i2c, addr, mux_channel, driver_name);
     }},
    {"ina260",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvIna260(i2c, addr, mux_channel, driver_name);
     }},
    {"lc709203f",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvLc709203f(i2c, addr, mux_channel, driver_name);
     }},
    {"lps3xhw",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvLps3xhw(i2c, addr, mux_channel, driver_name);
     }},
    {"lps33hw",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvLps3xhw(i2c, addr, mux_channel, driver_name);
     }},
    {"lps35hw",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvLps3xhw(i2c, addr, mux_channel, driver_name);
     }},
    {"lps22hb",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvLps22hb(i2c, addr, mux_channel, driver_name);
     }},
    {"lps25hb",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvLps25hb(i2c, addr, mux_channel, driver_name);
     }},
    {"lps28dfw",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvLps28dfw(i2c, addr, mux_channel, driver_name);
     }},
    {"ltr329",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvLtr329_Ltr303(i2c, addr, mux_channel, driver_name);
     }},
    {"ltr303",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvLtr329_Ltr303(i2c, addr, mux_channel, driver_name);
     }},
    {"ltr390",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvLtr390(i2c, addr, mux_channel, driver_name);
     }},
    {"max17048",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvMax1704x(i2c, addr, mux_channel, driver_name);
     }},
    {"mcp3421",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvMax1704x(i2c, addr, mux_channel, driver_name);
     }},
    {"mcp9808",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvMcp9808(i2c, addr, mux_channel, driver_name);
     }},
    {"mlx90632b",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvMLX90632(i2c, addr, mux_channel, driver_name);
     }},
    {"mlx90632d_med",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvMLX90632(i2c, addr, mux_channel, driver_name);
     }},
    {"mlx90632d_ext",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       // Extended temperature range variant (vs. the default medical range)
       drvMLX90632 *drv = new drvMLX90632(i2c, addr, mux_channel, driver_name);
       drv->ConfigureAndPrintSensorInfo(true);
       return drv;
     }},
    {"mpl115a2",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvMpl115a2(i2c, addr, mux_channel, driver_name);
     }},
    {"mprls",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvMprls(i2c, addr, mux_channel, driver_name);
     }},
    {"ms8607",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvMs8607(i2c, addr, mux_channel, driver_name);
     }},
    {"nau7802",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvNau7802(i2c, addr, mux_channel, driver_name);
     }},
    {"pct2075",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvPct2075(i2c, addr, mux_channel, driver_name);
     }},
    {"tc74a0",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvPct2075(i2c, addr, mux_channel, driver_name);
     }},
    {"pmsa003i",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvPm25(i2c, addr, mux_channel, driver_name);
     }},
    {"scd30",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvScd30(i2c, addr, mux_channel, driver_name);
     }},
    {"scd40",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvScd4x(i2c, addr, mux_channel, driver_name);
     }},
    {"scd41",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvScd4x(i2c, addr, mux_channel, driver_name);
     }},
    {"scd43",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvScd4x(i2c, addr, mux_channel, driver_name);
     }},
    {"sgp30",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSgp30(i2c, addr, mux_channel, driver_name);
     }},
    {"sgp40",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSgp40(i2c, addr, mux_channel, driver_name);
     }},
    {"sht3x",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSht3x(i2c, addr, mux_channel, driver_name);
     }},
    {"sht30_shell",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSht3x(i2c, addr, mux_channel, driver_name);
     }},
    {"sht30_mesh",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSht3x(i2c, addr, mux_channel, driver_name);
     }},
    {"sht40",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSht4x(i2c, addr, mux_channel, driver_name);
     }},
    {"sht41",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSht4x(i2c, addr, mux_channel, driver_name);
     }},
    {"sht45",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSht4x(i2c, addr, mux_channel, driver_name);
     }},
    {"sen5x",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSen5x(i2c, addr, mux_channel, driver_name);
     }},
    {"sen55",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSen5x(i2c, addr, mux_channel, driver_name);
     }},
    {"sen54",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSen5x(i2c, addr, mux_channel, driver_name);
     }},
    {"sen50",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSen5x(i2c, addr, mux_channel, driver_name);
     }},
    {"sen66",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSen6x(i2c, addr, mux_channel, driver_name);
     }},
    {"shtc3",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvShtc3(i2c, addr, mux_channel, driver_name);
     }},
    {"si7021",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSi7021(i2c, addr, mux_channel, driver_name);
     }},
    {"sht20",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSi7021(i2c, addr, mux_channel, driver_name);
     }},
    {"stemma_soil",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvSen5x(i2c, addr, mux_channel, driver_name);
     }},
    {"tmp117",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvTmp117(i2c, addr, mux_channel, driver_name);
     }},
    {"tsl2591",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvTsl2591(i2c, addr, mux_channel, driver_name);
     }},
    {"vcnl4020",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvVcnl4020(i2c, addr, mux_channel, driver_name);
     }},
    {"veml7700",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvVeml7700(i2c, addr, mux_channel, driver_name);
     }},
    {"vcnl4040",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvVcnl4040(i2c, addr, mux_channel, driver_name);
     }},
    {"vcnl4200",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvVcnl4200(i2c, addr, mux_channel, driver_name);
     }},
    {"vl53l0x",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvVl53l0x(i2c, addr, mux_channel, driver_name);
     }},
    {"vl53l1x",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvVl53l1x(i2c, addr, mux_channel, driver_name);
     }},
    {"vl53l4cd",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvVl53l4cd(i2c, addr, mux_channel, driver_name);
     }},
    {"vl53l4cx",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvVl53l4cx(i2c, addr, mux_channel, driver_name);
     }},
    {"vl6180x",
     [](TwoWire *i2c, uint16_t addr, uint32_t mux_channel,
        const char *driver_name) -> drvBase * {
       return new drvVl6180x(i2c, addr, mux_channel, driver_name);
     }}}; ///< I2C driver factory

/*!
    @brief  Creates an I2C driver by name
    @param    driver_name
                The name of the I2C driver.
    @param    i2c
                The I2C bus.
    @param    addr
                The I2C device address.
    @param    i2c_mux_channel
                The I2C MUX channel.
    @returns  A pointer to the I2C driver.
*/
drvBase *CreateI2cSensorDrv(const char *driver_name, TwoWire *i2c,
                            uint16_t addr, uint32_t i2c_mux_channel) {
  if (driver_name == nullptr)
    return nullptr;

  for (const auto &entry : I2cFactorySensor) {
    if (strcmp_P(driver_name, entry.name) == 0) {
      FnCreateI2CSensorDriver create;
      memcpy_P(&create, &entry.create, sizeof(create));
      return create(i2c, addr, i2c_mux_channel, driver_name);
    }
  }

  return nullptr;
}

/*!
    @brief  I2cController constructor
*/
I2cController::I2cController() { _i2c_model = new I2cModel(); }

/*!
    @brief  I2cController destructor
*/
I2cController::~I2cController() {
  RemoveAll();
  if (_i2c_model)
    delete _i2c_model;
}

/*!
    @brief  Removes every I2C driver and MUX, as a checkin that applies its
            response in full re-adds them. The buses are kept, other
            components may hold them.
*/
void I2cController::RemoveAll() {
  for (drvBase *driver : _i2c_drivers)
    delete driver;
  _i2c_drivers.clear();
  for (I2cHardware *bus : _i2c_buses)
    bus->RemoveMux();
}

/*!
    @brief    Sets up nanopb decode callbacks for settings on an Add message.
    @param    add
              Pointer to the ws_i2c_Add message to wire callbacks on.
*/
void I2cController::SetupAddDecodeCallbacks(ws_i2c_Add *add) {
  _i2c_model->SetupAddDecodeCallbacks(add);
}

/*!
    @brief    Gets a pointer to the array of decoded settings from the model.
    @returns  Pointer to the array of decoded settings from the model.
*/
DecodedSetting *I2cController::GetDecodedSettings() {
  return _i2c_model->GetDecodedSettings();
}

/*!
    @brief    Gets the count of decoded settings from the model.
    @returns  The count of decoded settings from the model.
*/
size_t I2cController::GetDecodedSettingsCount() {
  return _i2c_model->GetDecodedSettingsCount();
}

/******************************************************************************/
/*!                             Routing                                       */
/******************************************************************************/

/*!
    @brief  Routes messages using the i2c.proto API to the
            appropriate controller functions.
    @param  stream
            The nanopb input stream.
    @return True if the message was successfully routed, False otherwise.
*/
bool I2cController::Router(pb_istream_t *stream) {
  // Save stream before decoding — Handle_Probe and the add case need to
  // re-decode with callbacks, and ws_pb_decode consumes the stream.
  pb_istream_t saved_stream = *stream;

  // Decode B2D without callbacks to determine which payload is active.
  // Do NOT pre-initialize probe callbacks here — payload is a union, so
  // writing to the probe member clobbers add/remove storage.
  ws_i2c_B2D b2d = ws_i2c_B2D_init_zero;
  if (!ws_pb_decode(stream, ws_i2c_B2D_fields, &b2d)) {
    WS_DEBUG_PRINTLN("[i2c] ERROR: Unable to decode I2C B2D envelope");
    return false;
  }

  // A component change the saved checkin response may not have, see
  // CheckinModel::NoteStandaloneChange()
  if (b2d.which_payload == ws_i2c_B2D_add_tag ||
      b2d.which_payload == ws_i2c_B2D_remove_tag ||
      b2d.which_payload == ws_i2c_B2D_modify_tag)
    CheckinModel::NoteStandaloneChange(ws_signal_BrokerToDevice_i2c_tag);

  // Route based on payload type
  bool res = false;
  switch (b2d.which_payload) {
  case ws_i2c_B2D_probe_tag:
    // Pass the saved_stream to Handle_Probe since ws_pb_decode above has
    // already consumed the stream.
    res = Handle_Probe(&saved_stream);
    break;
  case ws_i2c_B2D_add_tag:
    res = Handle_Add(&saved_stream);
    break;
  case ws_i2c_B2D_remove_tag:
    res = Handle_Remove(&b2d.payload.remove);
    break;
  case ws_i2c_B2D_modify_tag:
    res = Handle_Modify(&saved_stream);
    break;
  default:
    WS_DEBUG_PRINTLN("[i2c] WARNING: Unsupported I2C payload");
    res = false;
    break;
  }

  return res;
}

/*!
    @brief Decodes and handles Add separately from Router.
    @details Keeps the decoded Add local out of Router's stack frame so other
             routes, especially Probe, do not carry its stack cost. This reduces
             stack pressure on the ESP8266 during nested protobuf decoding.
    @param stream I2C B2D stream containing the Add request.
    @return True if decoding and handling succeeded, false otherwise.
*/
bool I2cController::Handle_Add(pb_istream_t *stream) {
  // Decode standalone so nanopb's oneof initialization cannot clear callbacks.
  ws_i2c_Add add = ws_i2c_Add_init_zero;
  _i2c_model->SetupAddDecodeCallbacks(&add);
  if (!ws_pb_decode_oneof_submsg(stream, ws_i2c_B2D_add_tag, ws_i2c_Add_fields,
                                 &add)) {
    Ws->error_handler->publishComponentError(
        add.descriptor, "Failed to decode I2C add message settings!");
    return false;
  }
  return Handle_Add(&add);
}

/*!
    @brief Decodes and handles Modify separately from Router.
    @details Keeps the decoded Modify local out of Router's stack frame so other
             routes, especially Probe, do not carry its stack cost. This reduces
             stack pressure on the ESP8266 during nested protobuf decoding.
    @param stream I2C B2D stream containing the Modify request.
    @return True if decoding and handling succeeded, false otherwise.
*/
bool I2cController::Handle_Modify(pb_istream_t *stream) {
  // The nested Add settings use the same standalone decoding as an Add request.
  ws_i2c_Modify modify = ws_i2c_Modify_init_zero;
  _i2c_model->SetupAddDecodeCallbacks(&modify.add);
  if (!ws_pb_decode_oneof_submsg(stream, ws_i2c_B2D_modify_tag,
                                 ws_i2c_Modify_fields, &modify)) {
    Ws->error_handler->publishComponentError(
        modify.add.descriptor, "Failed to decode I2C modify message!");
    return false;
  }
  return Handle_Modify(&modify);
}

/*!
    @brief    Implements handling for an I2C Modify message, a Remove of the
              old component followed by an Add of the new one.
    @param    msg
              Pointer to the I2C Modify message.
    @returns  True if the new component was added, False otherwise. A failed
              Remove is reported but does not prevent the Add, since the old
              component may no longer exist (e.g. after a reboot).
*/
bool I2cController::Handle_Modify(ws_i2c_Modify *msg) {
  if (msg == nullptr) {
    return false;
  }
  // Bail before removing anything if there is no Add to replace it with.
  if (!msg->has_add) {
    WS_DEBUG_PRINTLN("[i2c] ERROR: I2C modify message has no add!");
    Ws->error_handler->publishComponentError(
        msg->has_remove ? msg->remove.descriptor : ws_i2c_Descriptor{},
        "Modify requires an Add, nothing was removed");
    return false;
  }
  if (msg->has_remove && !Handle_Remove(&msg->remove)) {
    WS_DEBUG_PRINTLN("[i2c] WARNING: Remove failed in modify, adding anyway");
  }
  return Handle_Add(&msg->add);
}

/*!
    @brief    Implements handling for a I2cDeviceAddOrReplace message
    @param    msg
              Pointer to the I2cDeviceAddOrReplace message.
    @returns  True if the I2cDeviceAddOrReplace message was handled
              (created or replaced), False otherwise.
*/
bool I2cController::Handle_Add(ws_i2c_Add *msg) {
  // Validate the message and its fields
  if (msg == nullptr) {
    WS_DEBUG_PRINTLN("[i2c] ERROR: Nullptr in I2C add message!");
    Ws->error_handler->publishComponentError(ws_i2c_Descriptor{},
                                             "No I2C add message provided!");
    return false;
  }
  if (strlen(msg->name) == 0) {
    Ws->error_handler->publishComponentError(
        ws_i2c_Descriptor{}, "Empty device name in I2C add message!");
    return false;
  }
  if (msg->descriptor.address == 0) {
    Ws->error_handler->publishComponentError(
        msg->descriptor, "Invalid device address in I2C add message!");
    return false;
  }
  if (!drvBase::ValidateSensorTypes(msg->types, msg->types_count)) {
    Ws->error_handler->publishComponentError(
        msg->descriptor, "Unspecified sensor type in I2C add message!");
    return false;
  }

  // Parse out device name and descriptor
  char name[16];
  if (strlen(msg->name) >= sizeof(name)) {
    Ws->error_handler->publishComponentError(
        msg->descriptor, "Name in Add message exceeds length!");
    return false;
  }
  strcpy(name, msg->name);
  ws_i2c_Descriptor descriptor = msg->descriptor;

  // Should we use the MUX for this device? We determine this based on if the
  // mux_address field is set in the descriptor
  bool use_mux = (descriptor.address_space.mux_address != 0x00);

  // Attempt to remove any existing driver at this address (or mux_channel).
  RemoveDriver(descriptor.address, descriptor.address_space.pin_scl,
               descriptor.address_space.pin_sda,
               descriptor.address_space.mux_address,
               descriptor.address_space.mux_channel);

  // Attempt to find/create the I2C bus specified by the device descriptor
  I2cHardware *bus = findOrCreateBus(descriptor.address_space.pin_scl,
                                     descriptor.address_space.pin_sda);
  if (bus == nullptr) {
    Ws->error_handler->publishComponentError(
        descriptor, "Failed to find/create I2C bus for device!");
    return false;
  }

  // Before we do anything on the bus - was the bus initialized correctly?
  if (!IsBusStatusOK(bus)) {
    Ws->error_handler->publishComponentError(
        descriptor, "I2C bus is not operational, reset the board!");
    return false;
  }

  // Attempt to fetch the TwoWire bus from the hardware object
  TwoWire *wire = bus->GetBus();
  // Validate pointer
  if (wire == nullptr) {
    Ws->error_handler->publishComponentError(descriptor,
                                             "Failed to fetch TwoWire object!");
    return false;
  }

  // Check we are trying to add a new MUX - if so, just initialize and return
  if (strcmp(name, "pca9546") == 0 || strcmp(name, "pca9548") == 0) {
    if (InitMux(bus, name, descriptor.address_space.mux_address)) {
      return true;
    }
    Ws->error_handler->publishComponentError(
        descriptor, "Failed to initialize MUX for device!");
    return false;
  }

  // Check if we need to configure the MUX channel for this device - if so,
  // configure it before creating the driver
  if (use_mux) {
    if (bus->HasMux()) {
      bus->ClearMuxChannel();
      if (!bus->SelectMuxChannel(descriptor.address_space.mux_channel)) {
        Ws->error_handler->publishComponentError(
            descriptor, "Invalid MUX channel, exceeds MUX's channel count!");
        return false;
      }
    } else {
      Ws->error_handler->publishComponentError(descriptor,
                                               "No MUX found on bus!");
      return false;
    }
  }

  // Attempt to initialize a new sensor driver
  WS_DEBUG_PRINTLN("[i2c] Creating sensor driver...");
  drvBase *drv = CreateI2cSensorDrv(name, wire, descriptor.address,
                                    descriptor.address_space.mux_channel);
  if (drv == nullptr) {
    Ws->error_handler->publishComponentError(descriptor,
                                             "Failed to create driver!");
    if (use_mux) {
      bus->ClearMuxChannel();
    }
    return false;
  }

  // Store the bus pin names on the driver so we can query it
  if (!drv->SetPins(descriptor.address_space.pin_scl,
                    descriptor.address_space.pin_sda)) {
    Ws->error_handler->publishComponentError(descriptor,
                                             "Invalid I2C bus pin name(s)!");
    if (use_mux) {
      bus->ClearMuxChannel();
    }
    delete drv;
    return false;
  }

  // Configure sensor driver settings
  drv->EnableSensorReads(msg->types, msg->types_count);
  drv->SetSensorPeriod(msg->period);

  // Optionally configure the driver's MUX address
  if (use_mux) {
    drv->SetMuxAddress(descriptor.address_space.mux_address);
  }

  // Attempt to communicate with the driver
  if (!drv->begin()) {
    WS_DEBUG_PRINTLN("[i2c] ERROR: Failed to initialize I2C driver!");
    Ws->error_handler->publishComponentError(
        descriptor, "Failed to initialize driver, check wiring + address!");
    if (use_mux) {
      bus->ClearMuxChannel();
    }
    delete drv;
    return false;
  }

  WS_DEBUG_PRINTLN("[i2c] Driver initialized: ");
  WS_DEBUG_PRINTLNVAR(name);
  _i2c_drivers.push_back(drv);

  // Apply settings if provided, otherwise apply defaults
  DecodedSetting *settings = nullptr;
  size_t cnt_settings = 0;
  if (msg->has_settings) {
    settings = _i2c_model->GetDecodedSettings();
    cnt_settings = _i2c_model->GetDecodedSettingsCount();
  }
  if (!drv->configure(settings, cnt_settings)) {
    // configure() already published a per-setting error for each failure;
    // avoid double-reporting here.
    WS_DEBUG_PRINTLN("[i2c] ERROR: Failed to apply one or more settings!");
  }

  // If we're using a MUX, lets clear the channel for any subsequent bus
  // operations that may not involve the MUX
  if (use_mux) {
    bus->ClearMuxChannel();
  }

  // The MAX44009 component was briefly published with a "light"
  // subcomponent before moving to "lux". The driver still serves T_LIGHT so
  // those devices keep publishing, but nudge the user to re-add it.
  if (strcmp(name, "max44009") == 0) {
    for (size_t i = 0; i < msg->types_count; i++) {
      if (msg->types[i].value == ws_sensor_Type_T_LIGHT) {
        Ws->error_handler->publishComponentError(
            descriptor,
            "You're using an older component configuration for the MAX44009 "
            "(light instead of lux). Delete and re-add the component to "
            "switch to lux - warning: the old light feed's data will not "
            "carry over to the new lux feed.");
        break;
      }
    }
  }

  return true;
}

/*!
    @brief    Handles an I2C Probe request. Decodes the B2D envelope with
              probe callbacks to capture repeated fields, then iterates
              each address space, probes the listed addresses on each,
              and publishes the Probed results.
    @param    stream
              Saved copy of the nanopb input stream (pre-decode).
    @returns  True if probe completed and results published, False otherwise.
*/
bool I2cController::Handle_Probe(pb_istream_t *stream) {
  I2cModel::ProbeContext buffers; // Stack owner; scan arrays live on the heap.
  // address_spaces/addresses are nanopb *callback* fields inside the ws_i2c_B2D
  // `payload` oneof. nanopb zeroes the oneof member when it first sets the
  // union tag, wiping callbacks pre-set on b2d.payload.probe — so decoding the
  // whole B2D silently drops the repeated fields (0 address spaces, empty scan,
  // no error). Decode the Probe as a standalone submessage instead, where the
  // callbacks survive.
  ws_i2c_Probe probe = ws_i2c_Probe_init_zero;
  if (!_i2c_model->beginProbe(buffers, &probe)) {
    Ws->error_handler->publishComponentError(ws_i2c_Descriptor{},
                                             "An I2C probe is already active!");
    return false;
  }
  if (!ws_pb_decode_oneof_submsg(stream, ws_i2c_B2D_probe_tag,
                                 ws_i2c_Probe_fields, &probe)) {
    bool allocation_failed = _i2c_model->probeAllocationFailed();
    _i2c_model->endProbe();
    Ws->error_handler->publishComponentError(
        ws_i2c_Descriptor{}, allocation_failed
                                 ? "Not enough memory for I2C probe!"
                                 : "Failed to decode Probe message!");
    return false;
  }

  ws_i2c_AddressSpace *spaces = _i2c_model->GetProbeAddressSpaces();
  size_t spaces_count = _i2c_model->GetProbeAddressSpacesCount();
  // (A) debug: confirms the repeated address_spaces callback actually populated
  WS_DEBUG_PRINT("[i2c] Probe decoded, address spaces=");
  WS_DEBUG_PRINTLNVAR(spaces_count);
  uint32_t *addresses = _i2c_model->GetProbeAddresses();
  size_t addresses_count = _i2c_model->GetProbeAddressesCount();

  if (!_i2c_model->prepareProbeResults()) {
    _i2c_model->endProbe();
    Ws->error_handler->publishComponentError(
        ws_i2c_Descriptor{}, "Not enough memory for I2C probe results!");
    return false;
  }

  for (size_t i = 0; i < spaces_count; i++) {
    ws_i2c_AddressSpaceResult *result = _i2c_model->GetNextProbedResult();
    if (result == nullptr) {
      Ws->error_handler->publishDeviceError(
          spaces[i], "Too many address spaces to probe!");
      break;
    }

    // Find or create the bus for this address space
    I2cHardware *bus = findOrCreateBus(spaces[i].pin_scl, spaces[i].pin_sda);
    if (bus == nullptr) {
      Ws->error_handler->publishDeviceError(
          spaces[i], "Failed to find or create I2C bus!");
      continue;
    }

    // Get the found-addresses buffer for this result index
    size_t result_idx = i;
    uint8_t *found_buf = _i2c_model->GetFoundAddressBuf(result_idx);
    size_t *found_count = _i2c_model->GetFoundAddressCount(result_idx);
    if (found_buf == nullptr || found_count == nullptr) {
      Ws->error_handler->publishDeviceError(
          spaces[i], "Internal error: probe buffer overflow!");
      continue;
    }

    // Probe the addresses on this bus/mux channel
    ws_i2c_probe_err_t probe_err = bus->ProbeAddresses(
        &spaces[i], addresses, addresses_count, result, found_buf, found_count);
    if (probe_err != WS_I2C_PROBE_OK) {
      Ws->error_handler->publishDeviceError(
          spaces[i], I2cHardware::ProbeErrorToString(probe_err));
      continue;
    }

    WS_DEBUG_PRINT("[i2c] Probed address space ");
    WS_DEBUG_PRINTVAR(i);
    WS_DEBUG_PRINT(", found ");
    WS_DEBUG_PRINTVAR(*found_count);
    WS_DEBUG_PRINTLN(" devices.");
  }

  bool published = publishProbed();
  _i2c_model->endProbe();
  if (!published) {
    Ws->error_handler->publishComponentError(
        ws_i2c_Descriptor{}, "Failed to publish Probed results!");
    return false;
  }

  return true;
}

/*!
    @brief    Implements handling for a I2cDeviceRemove message
    @param    msg
              Pointer to the I2cDeviceRemove message.
    @returns  True if the I2cDeviceRemove message was handled, False
              otherwise.
*/
bool I2cController::Handle_Remove(ws_i2c_Remove *msg) {
  // Validate message
  if (msg->descriptor.address == 0) {
    Ws->error_handler->publishComponentError(msg->descriptor,
                                             "I2c address required for remove");
    return false;
  }
  if (msg->descriptor.address_space.pin_scl[0] == '\0' ||
      msg->descriptor.address_space.pin_sda[0] == '\0') {
    Ws->error_handler->publishComponentError(msg->descriptor,
                                             "SCL/SDA required for remove");
    return false;
  }

  I2cHardware *bus = findOrCreateBus(msg->descriptor.address_space.pin_scl,
                                     msg->descriptor.address_space.pin_sda);
  if (bus == nullptr) {
    Ws->error_handler->publishComponentError(
        msg->descriptor, "Failed to find I2C bus for remove");
    return false;
  }

  // Removing the MUX itself — tear down all devices on it first. Match on
  // each driver's stored MUX address and bus pins rather than scanning the
  // channels: main-bus devices answer on every channel, and children that
  // aren't responding right now would be missed by a scan.
  if (msg->descriptor.address == msg->descriptor.address_space.mux_address) {
    std::vector<drvBase *>::iterator it = _i2c_drivers.begin();
    while (it != _i2c_drivers.end()) {
      drvBase *driver = *it;
      if (driver != nullptr &&
          driver->GetMuxAddress() == msg->descriptor.address &&
          strcmp(driver->GetPinSCL(), msg->descriptor.address_space.pin_scl) ==
              0 &&
          strcmp(driver->GetPinSDA(), msg->descriptor.address_space.pin_sda) ==
              0) {
        it = _i2c_drivers.erase(it);
        delete driver;
      } else {
        ++it;
      }
    }
    bus->RemoveMux();
    // Removing a device behind a MUX
  } else if (msg->descriptor.address_space.mux_address != 0) {
    bus->SelectMuxChannel(msg->descriptor.address_space.mux_channel);
    if (!RemoveDriver(msg->descriptor.address,
                      msg->descriptor.address_space.pin_scl,
                      msg->descriptor.address_space.pin_sda,
                      msg->descriptor.address_space.mux_address,
                      msg->descriptor.address_space.mux_channel)) {
      Ws->error_handler->publishComponentError(
          msg->descriptor, "Failed to remove I2C device from MUX channel");
      return false;
    }
    // Removing a device on the bare bus
  } else {
    // mux_address is 0 here, so RemoveDriver only matches main-bus drivers
    // and ignores the channel
    if (!RemoveDriver(msg->descriptor.address,
                      msg->descriptor.address_space.pin_scl,
                      msg->descriptor.address_space.pin_sda, 0)) {
      Ws->error_handler->publishComponentError(
          msg->descriptor, "Failed to remove I2C device from bus");
      return false;
    }
  }

  return true;
}

/******************************************************************************/
/*!                            Publishing                                     */
/******************************************************************************/

/*!
    @brief    Publishes the ws_i2c_Probed message to IO.
    @returns  True if published successfully, False otherwise.
*/
bool I2cController::publishProbed() {
  if (Ws->_sdCardV2->isModeOffline())
    return true;

  if (!_i2c_model->EncodeProbed()) {
    WS_DEBUG_PRINTLN("[i2c] ERROR: Unable to encode ws_i2c_Probed message!");
    return false;
  }

  if (!Ws->PublishD2b(ws_signal_DeviceToBroker_i2c_tag,
                      _i2c_model->GetI2cD2B())) {
    WS_DEBUG_PRINTLN("[i2c] ERROR: Unable to publish ws_i2c_Probed message!");
    return false;
  }

  return true;
}

/******************************************************************************/
/*!                              Update                                       */
/******************************************************************************/

/*!
    @brief    Schedules a retry for a driver whose read pass produced no
              publishable data. Carries the v1 update() retry semantics
              forward: a few quick retries (~1s apart), then wait out a full
              period, instead of re-polling the device every loop iteration.
              The backoff is honoured even when update() is forced.
    @param    drv
              The I2C device driver that failed to read.
    @param    reason
              Short description of the failure, for the debug log.
*/
void I2cController::BackoffDriverRead(drvBase *drv, const char *reason) {
  ulong retry_in = drv->SampleDone(false);
  WS_DEBUG_PRINT("[i2c] Driver read failed (");
  WS_DEBUG_PRINTVAR(reason);
  WS_DEBUG_PRINT("), retrying in ");
  WS_DEBUG_PRINTVAR(retry_in);
  WS_DEBUG_PRINTLN("ms");
}

/*!
    @brief    Selects the driver's channel on its bus's I2C MUX, if the device
              sits behind one. No-op for devices wired directly to the bus.
    @param    drv
              The I2C device driver about to use the bus.
*/
void I2cController::SelectDriverMux(drvBase *drv) {
  if (!drv->HasMux())
    return;
  I2cHardware *drv_bus = findOrCreateBus(drv->GetPinSCL(), drv->GetPinSDA());
  if (drv_bus == nullptr)
    return;
  drv_bus->ClearMuxChannel();
  drv_bus->SelectMuxChannel(drv->GetMuxChannel());
}

/*!
    @brief    Handles polling, reading, and logger for i2c devices
              attached to the I2C controller.
    @param    force
                True to force an update regardless of sensor period,
                False to respect existing sensor period.
*/
void I2cController::update(bool force) {
  if (_i2c_drivers.empty())
    return; // bail out if no drivers exist

  for (auto *drv : _i2c_drivers) {
    // Does this driver have any enabled sensors?
    size_t sensor_count = drv->GetEnabledSensorCnt();
    if (sensor_count == 0)
      continue; // bail out if driver has no sensors enabled

    ulong cur_time = millis();

    // Per-driver background tick, on the driver's own cadence: either always
    // (SGP gas-index ~1 Hz sampling) or only in the lead window before a read
    // is due (VL53 ranging). Select the MUX channel first so the tick talks to
    // the right device.
    if (drv->FastTickDue(cur_time, force)) {
      SelectDriverMux(drv);
      drv->fastTick();
    }

    // (force only, sleep mode) - bail out if this driver already completed its
    // read/send for this wake cycle. The flag is only reset between sleep
    // cycles, so it must not gate periodic reads in continuous mode.
    if (drv->GetDidReadSend() && force)
      continue;

    // Period elapsed (or forced) and not waiting out a read backoff?
    if (!drv->ReadDue(cur_time, force))
      continue;

    // Optionally configure the I2C MUX
    SelectDriverMux(drv);

    // Read the device once, up-front - drivers that override ReadSensorData()
    // cache all metrics from one transaction so the getEvent accessors below
    // stay in sync and cause no further bus traffic (base impl is a no-op).
    if (!drv->AttemptRead()) {
      // No new sample (sensor not ready, or the read failed)
      BackoffDriverRead(drv, "no valid sample");
      continue;
    }

    // Read the driver's sensors
    _i2c_model->ClearI2cDeviceEvent();
    size_t events_added = 0;
    for (size_t i = 0; i < sensor_count; i++) {
      sensors_event_t event = {0};
      // Attempt to call driver's read handler function
      if (!drv->GetSensorEvent(drv->_sensors[i], &event)) {
        // Metric unavailable this pass (e.g. still warming up, or an override
        // didn't recognize entry.key) - publish the metrics that did read
        // rather than dropping the whole device event. Print key as well as
        // type since a device may carry multiple entries of the same type.
        WS_DEBUG_PRINT("[i2c] WARNING: Failed to read sensor key=");
        WS_DEBUG_PRINTVAR(drv->_sensors[i].key);
        WS_DEBUG_PRINT(" type=");
        WS_DEBUG_PRINTLNVAR(drv->_sensors[i].value);
        continue;
      }

      // Check if this is a battery monitor reporting percentage
      if (Ws->_sdCardV2 != nullptr &&
          drv->_sensors[i].value == ws_sensor_Type_T_UNITLESS_PERCENT &&
          (strcmp(drv->GetDrvName(), "max17048") == 0 ||
           strcmp(drv->GetDrvName(), "lc709203f") == 0 ||
           strcmp(drv->GetDrvName(), "sensor_mock") == 0)) {
        Ws->_sdCardV2->SetBatteryPercent(event.unitless_percent);
      }

      // Fill the I2cDeviceEvent's sensor_event array submsg.
      _i2c_model->AddI2cDeviceSensorEvent(event, drv->_sensors[i]);
      events_added++;
    }

    if (events_added == 0) {
      BackoffDriverRead(drv, "all sensor reads failed");
      continue;
    }

    // Configure the DeviceEvent's DeviceDescription sub-msg
    _i2c_model->SetI2cDeviceEventDeviceDescripton(
        drv->GetPinSCL(), drv->GetPinSDA(), (uint32_t)drv->GetAddress(),
        drv->GetMuxAddress(), drv->GetMuxChannel());
    _i2c_model->EncodeI2cDeviceEvent();

    if (!Ws->_sdCardV2->isModeOffline()) {
      // Online: wrap the device event in the i2c D2B envelope and publish it to
      // IO (mirrors publishProbed()'s D2B publish path).
      if (!_i2c_model->EncodeI2cDeviceEventD2B() ||
          !Ws->PublishD2b(ws_signal_DeviceToBroker_i2c_tag,
                          _i2c_model->GetI2cD2B())) {
        WS_DEBUG_PRINTLN("[i2c] ERROR: Unable to publish the I2cDeviceEvent!");
      }
    } else {
      if (!Ws->_sdCardV2->LogI2cDeviceEvent(_i2c_model->GetI2cDeviceEvent())) {
        WS_DEBUG_PRINTLN(
            "[i2c] ERROR: Unable to log the I2cDeviceEvent to SD!");
        statusLEDSolid(WS_LED_STATUS_FS_WRITE);
      }
    }
    drv->SetDidReadSend(true);
    // The cached sample has been consumed; the next pass needs a fresh one
    drv->SampleDone(true);
    drv->SetSensorPeriodPrv(millis());
  }
}

/*!
    @brief    Checks if all I2C drivers have completed their read/send cycle.
    @returns  True if all drivers have completed their read/send cycle,
              False otherwise.
*/
bool I2cController::UpdateComplete() {
  for (auto *drv : _i2c_drivers) {
    if (drv->GetEnabledSensorCnt() == 0)
      continue; // skip drivers with no enabled sensors

    if (!drv->GetDidReadSend())
      return false; // found a driver that hasn't completed its read/send
  }
  return true; // all drivers have completed their read/send
}

/*!
    @brief  Resets all I2C drivers' did_read_send flags to false.
*/
void I2cController::ResetFlags() {
  for (auto *drv : _i2c_drivers) {
    drv->SetDidReadSend(false);
  }
}

/******************************************************************************/
/*!                             Helpers                                       */
/******************************************************************************/

/*!
    @brief  Finds or creates an I2C bus by SCL/SDA pin names, validates it,
            and returns the underlying TwoWire instance.
    @param  pin_scl
            The SCL pin name, e.g. "D22", "SCL".
    @param  pin_sda
            The SDA pin name, e.g. "D21", "SDA".
    @returns  Pointer to the TwoWire bus, or nullptr if the bus could not
              be found/created or failed validation.
*/
TwoWire *I2cController::GetOrCreateI2cBus(const char *pin_scl,
                                          const char *pin_sda) {
  I2cHardware *bus = findOrCreateBus(pin_scl, pin_sda);
  if (bus == nullptr) {
    WS_DEBUG_PRINTLN("[i2c] ERROR: Failed to find or create I2C bus!");
    return nullptr;
  }
  if (!IsBusStatusOK(bus)) {
    WS_DEBUG_PRINTLN("[i2c] ERROR: I2C bus is not operational!");
    return nullptr;
  }
  return bus->GetBus();
}

/*!
    @brief    Attempts to initialize a MUX on the bus.
    @param    bus
                Pointer to the I2C hardware bus.
    @param    name
                The device name - checks if this is a supported MUX type.
    @param    address
                The MUX's I2C address.
    @returns  True if the MUX was initialized successfully, False if it failed
   to initialize.
*/
bool I2cController::InitMux(I2cHardware *bus, const char *name,
                            uint32_t address) {
  WS_DEBUG_PRINT("[i2c] Initializing MUX driver...");
  if (bus == nullptr) {
    WS_DEBUG_PRINTLN("Failure - bus is nullptr!");
    return false;
  }
  if (bus->HasMux()) {
    WS_DEBUG_PRINTLN("OK (already initialized)");
    return true;
  }
  if (!bus->AddMuxToBus(address, name)) {
    WS_DEBUG_PRINTLN("Failure - unable to add MUX to bus!");
    return false;
  }
  return true;
}

/*!
    @brief  Removes an I2C driver from the controller and frees memory.
    @param    address
                The desired I2C device's address.
    @param    pin_scl
                The SCL pin name of the bus the device is on.
    @param    pin_sda
                The SDA pin name of the bus the device is on.
    @param    mux_address
                The MUX address the device sits behind, or 0 for a device
                on the main bus.
    @param    mux_channel
                The MUX channel (use 0xFFFFFFFF to match any channel).
                Ignored when mux_address is 0.
    @returns True if the driver was removed, False otherwise.
*/
bool I2cController::RemoveDriver(uint32_t address, const char *pin_scl,
                                 const char *pin_sda, uint32_t mux_address,
                                 uint32_t mux_channel) {
  for (drvBase *driver : _i2c_drivers) {
    if (driver == nullptr)
      continue;
    if (driver->GetAddress() != address)
      continue;
    // Only match drivers on the same bus
    if (strcmp(driver->GetPinSCL(), pin_scl) != 0 ||
        strcmp(driver->GetPinSDA(), pin_sda) != 0)
      continue;
    // Main-bus drivers store mux address 0, MUX children store the MUX's
    // address - this keeps the two address spaces apart
    if (driver->GetMuxAddress() != mux_address)
      continue;
    // The channel only means something when the device is behind a MUX
    if (mux_address != 0 && mux_channel != WS_I2C_MUX_CHANNEL_ANY &&
        driver->GetMuxChannel() != mux_channel)
      continue;

    std::vector<drvBase *>::iterator it =
        std::find(_i2c_drivers.begin(), _i2c_drivers.end(), driver);
    if (it != _i2c_drivers.end()) {
      _i2c_drivers.erase(it);
    }
    delete driver;
    return true;
  }

  // We didn't find the driver to remove
  return false;
}

/*!
    @brief  Returns the number of I2C buses.
    @returns  The number of I2C buses.
*/
size_t I2cController::GetI2cBusCount() { return _i2c_buses.size(); }

/*!
    @brief  Returns a pointer to the I2C bus by index.
    @param  index
            The index of the bus.
    @returns  Pointer to the TwoWire bus, or nullptr if the index is invalid.
*/
TwoWire *I2cController::GetI2cBusByIndex(size_t index) {
  if (index < _i2c_buses.size() && _i2c_buses[index] != nullptr) {
    return _i2c_buses[index]->GetBus();
  }
  return nullptr;
}

/******************************************************************************/
/*!                             Private                                       */
/******************************************************************************/

/*!
    @brief    Finds an existing I2C bus by SCL/SDA pin names, or creates a
              new one. Pin names are resolved to pin numbers before
              comparison, so "SCL" and its pin number match the same bus.
    @param    pin_scl
              The SCL pin name, e.g. "D22", "SCL".
    @param    pin_sda
              The SDA pin name, e.g. "D21", "SDA".
    @returns  Pointer to the I2cHardware bus, or nullptr if initialization
              failed.
*/
I2cHardware *I2cController::findOrCreateBus(const char *pin_scl,
                                            const char *pin_sda) {
  // Validate the pin names and resolve them to pin numbers, once
  WsPinName scl, sda;
  if (!scl.Set(pin_scl) || !sda.Set(pin_sda)) {
    WS_DEBUG_PRINTLN("[i2c] ERROR: Invalid SCL/SDA pin name!");
    return nullptr;
  }

  // Search existing buses
  for (I2cHardware *bus : _i2c_buses) {
    if (bus == nullptr)
      continue;
    if (scl.num == (int32_t)bus->getSCL() &&
        sda.num == (int32_t)bus->getSDA()) {
      return bus;
    }
  }

  // Bus not found, create new one
  WS_DEBUG_PRINTLN("[i2c] Initializing new I2C bus...");
  WS_DEBUG_PRINT("SCL Pin: ");
  WS_DEBUG_PRINTLNVAR(pin_scl);
  WS_DEBUG_PRINT("SDA Pin: ");
  WS_DEBUG_PRINTLNVAR(pin_sda);

  uint8_t bus_instance = 0;
#ifdef I2C_STEMMA_WIRE1
  // On boards whose STEMMA QT / Qwiic connector is wired to the secondary I2C
  // peripheral (Wire1), ws_boards.h defines I2C_STEMMA_WIRE1. Use bus instance
  // 1 so probes/devices reach the STEMMA bus instead of the (empty) primary
  // Wire.
  bus_instance = 1;
#endif
  I2cHardware *new_bus = new I2cHardware(sda.num, scl.num, bus_instance);
  if (!new_bus->begin()) {
    WS_DEBUG_PRINTLN("[i2c] ERROR: Failed to initialize I2C bus!");
    delete new_bus;
    return nullptr;
  }
  _i2c_buses.push_back(new_bus);
  WS_DEBUG_PRINTLN("[i2c] I2C bus initialized successfully!");
  return new_bus;
}

/*!
    @brief    Returns if the I2C bus has been created successfully.
    @param    bus
              Pointer to the I2C hardware bus to check.
    @returns  True if the I2C bus has already been created, False otherwise.
*/
bool I2cController::IsBusStatusOK(I2cHardware *bus) {
  if (bus == nullptr)
    return false;
  return bus->isBusInitialized();
}

/*!
    @brief  Returns a pointer to the I2C bus by SCL/SDA pin names
    @param  pin_scl
            The SCL pin name, e.g. "D22", "SCL".
    @param  pin_sda
            The SDA pin name, e.g. "D21", "SDA".
    @returns  Pointer to the TwoWire bus, or nullptr if the bus doesn't exist.
*/
TwoWire *I2cController::GetI2cBus(const char *pin_scl, const char *pin_sda) {
  WsPinName scl, sda;
  if (!scl.Set(pin_scl) || !sda.Set(pin_sda))
    return nullptr;
  for (I2cHardware *bus : _i2c_buses) {
    if (bus == nullptr)
      continue;
    if (scl.num == (int32_t)bus->getSCL() &&
        sda.num == (int32_t)bus->getSDA()) {
      return bus->GetBus();
    }
  }
  return nullptr;
}
