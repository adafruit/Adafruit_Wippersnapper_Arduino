<p align="center">
  <img src="https://i.imgur.com/EsMTDH1.png" />
</p>

# Adafruit WipperSnapper
![Build CI](https://github.com/adafruit/Adafruit_Wippersnapper_Arduino/actions/workflows/build-clang-doxy.yml/badge.svg)[![Documentation](https://github.com/adafruit/ci-arduino/blob/master/assets/doxygen_badge.svg)](http://adafruit.github.io/Adafruit_Wippersnapper_Arduino/html/index.html)[![MemBrowse](https://membrowse.com/badge.svg)](https://membrowse.com/public/adafruit/Adafruit_Wippersnapper_Arduino)

Adafruit.io WipperSnapper is a firmware designed to turn any Wi-Fi capable board into an Internet-of-Things (IoT) device. No code required!

WipperSnapper works with [multiple microcontroller architectures](https://github.com/adafruit/Adafruit_Wippersnapper_Arduino/?tab=readme-ov-file#supported-platforms) and development boards. It is designed to be easily extensible to support new sensors, inputs, and outputs.

A **free** [Adafruit IO](https://io.adafruit.com) account is required to use WipperSnapper.

# Get Started
[Learn how to install and use WipperSnapper by following this guide on the Adafruit Learning System - QuickStart: Adafruit IO WipperSnapper](https://learn.adafruit.com/quickstart-adafruit-io-wippersnapper).


## Get WipperSnapper
Pre-compiled binaries and UF2 files for supported hardware are provided on the [releases page](https://github.com/adafruit/Adafruit_Wippersnapper_Arduino/releases) of this repository.

## Supported Platforms

|Platform| MCU(s) |
|--|--|
|[ESP32-x](https://github.com/espressif/arduino-esp32)| ESP32, ESP32-S2, ESP32-S3, ESP32-C3, ESP32-C6 |
|[ESP8266](https://github.com/esp8266/Arduino)| ESP8266 |
|[RP2350](https://github.com/earlephilhower/arduino-pico)| Raspberry Pi Pico RP2350 (i.e: Pico 2W) |
|[RP2040](https://github.com/earlephilhower/arduino-pico)| Raspberry Pi Pico RP2040 (i.e: Pico W) |
|[ATSAMD](https://github.com/adafruit/ArduinoCore-samd/)|  SAMD51 MCU w/separate WiFi Co-Processor (i.e: Adafruit "AirLift")|

ESP8266 supports online operation only. SD-card offline logging and its
`config.json` configuration are excluded to conserve memory. WiFi and Adafruit
IO credentials are still loaded from `secrets.json` in LittleFS.

## Contributing to Adafruit.io and WipperSnapper

If you have a sensor, input, or output you'd like to add Adafruit IO support for it - [we have a guide for contributing a new sensor to Adafruit.io and WipperSnapper here](https://learn.adafruit.com/how-to-add-a-new-component-to-adafruit-io-wippersnapper).

If you have a WiFi-enabled development board with a compatible microcontroller (see: "Supported Hardware" section above) and would like to add Adafruit IO support for it - [we have a guide for adding a new board to Adafruit.io and WipperSnapper here](https://learn.adafruit.com/how-to-add-a-new-board-to-wippersnapper).

## Building WipperSnapper

 -  (Preferred Method) [Build WipperSnapper with PlatformIO](https://learn.adafruit.com/how-to-add-a-new-component-to-adafruit-io-wippersnapper/build-wippersnapper-with-platformio)
 - Build WipperSnapper with Arduino

For ESP8266 memory diagnostics, build with `-DWS_DEBUG_HEAP=1`. This logs heap
statistics and startup checkpoints at 115200 baud, including before `setup()`.
It uses the core's `preinit()` hook and ROM serial output without allocating a
logging buffer. The reported `cont_free` is the sketch stack high-water mark;
it is not free system-stack space. Diagnostics are disabled by default.

The PlatformIO diagnostic environment is `huzzah8266_heap_debug`. Both it and
`huzzah8266` use DIO flash mode and the 4 MB / 2 MB LittleFS layout used by the
web installer: the application starts at `0x0`, and LittleFS at `0x200000`.
For an app-only update, upload only `firmware.bin` at `0x0`; do not erase flash
or upload a filesystem image. These environments use Arduino CI's separate
continuation stack to avoid the observed early startup watchdog reset.

On ESP8266, the GPS model is allocated only when a GPS is configured.
I2C scans use a stack-local `I2cModel::ProbeContext`. The controller calls
`beginProbe()` and `endProbe()` on the model; scan arrays allocate on the heap
only while needed and are released at the end of the scan. Results store 7-bit
addresses as bytes; the supported scan limits and protobuf encoding are unchanged.
