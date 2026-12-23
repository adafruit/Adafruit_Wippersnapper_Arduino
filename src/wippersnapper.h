/*!
 * @file wippersnapper.h
 *
 * This is the documentation for Adafruit's Wippersnapper firmware for the
 * Arduino platform. It is designed specifically to work with
 * Adafruit IO Wippersnapper IoT platform.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * @copyright Copyright (c) Brent Rubell 2020-2026 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 */

#ifndef WIPPERSNAPPER_H
#define WIPPERSNAPPER_H

#if defined(ARDUINO_ARCH_ESP8266) &&                                         \
    (defined(BUILD_OFFLINE_ONLY) || defined(OFFLINE_MODE_DEBUG) ||             \
     defined(OFFLINE_MODE_WOKWI))
#error "Offline mode is not supported on ESP8266."
#endif

// Debug Flags
// #DEBUG_PROFILE 1 ///< Enable debug output for function profiling
// Debug Flags
#define WS_DEBUG          /**< Define to enable debugging to serial terminal */
#define WS_PRINTER Serial /**< Where debug messages will be printed */
// Set WS_DEBUG_PROTO to 1 (e.g. -DWS_DEBUG_PROTO=1, requires WS_DEBUG) to
// hex-dump the raw protobuf payload of every incoming BrokerToDevice message
// and every outgoing DeviceToBroker message to the serial port.
#ifndef WS_DEBUG_PROTO
#define WS_DEBUG_PROTO 0 ///< 1 = hex-dump B2D/D2B payloads
#endif

#define ONE_MINUTE_IN_MS 60000     ///< One minute expressed in milliseconds
#define ONE_SECOND_IN_MS 1000      ///< One second expressed in milliseconds
#define ONE_SECOND_IN_US 1000000   ///< One second expressed in microseconds
#define TEN_SECONDS_IN_MS 10000    ///< Ten seconds expressed in milliseconds
#define TEN_SECONDS_IN_US 10000000 ///< Ten seconds expressed in microseconds

/*!
    @brief  Debug print macros for WipperSnapper debugging output
    @details These macros provide debug output functionality when WS_DEBUG is
   defined. On ESP8266, string literals are wrapped with F() to store them in
   Flash (PROGMEM) instead of RAM to save memory.
*/
#ifdef WS_DEBUG

#ifdef ARDUINO_ARCH_ESP8266
// ESP8266: Use F() macro to store string literals in Flash (PROGMEM)
#define WS_DEBUG_PRINT(x)                                                      \
  {                                                                            \
    WS_PRINTER.print(F(x));                                                    \
  } /**< Print debug message to serial (Flash) */
#define WS_DEBUG_PRINTLN(x)                                                    \
  {                                                                            \
    WS_PRINTER.println(F(x));                                                  \
  } /**< Print debug message with newline (Flash)                              \
     */
#else
// Other platforms: Standard variadic macros
#define WS_DEBUG_PRINT(...)                                                    \
  {                                                                            \
    WS_PRINTER.print(__VA_ARGS__);                                             \
  } /**< Print debug message to serial */
#define WS_DEBUG_PRINTLN(...)                                                  \
  {                                                                            \
    WS_PRINTER.println(__VA_ARGS__);                                           \
  } /**< Print debug message with newline                                      \
     */
#endif

// Variable printing macros - use for non-string-literal arguments
#define WS_DEBUG_PRINTVAR(...)                                                 \
  {                                                                            \
    WS_PRINTER.print(__VA_ARGS__);                                             \
  } /**< Print variable to serial */
#define WS_DEBUG_PRINTLNVAR(...)                                               \
  {                                                                            \
    WS_PRINTER.println(__VA_ARGS__);                                           \
  } /**< Print variable with newline */
#define WS_DEBUG_PRINTHEX(...)                                                 \
  {                                                                            \
    WS_PRINTER.print(__VA_ARGS__, HEX);                                        \
  } /**< Print in hexadecimal */

#else
#define WS_DEBUG_PRINT(...)                                                    \
  {                                                                            \
  } /**< Debug print disabled */
#define WS_DEBUG_PRINTLN(...)                                                  \
  {                                                                            \
  } /**< Debug println disabled */
#define WS_DEBUG_PRINTVAR(...)                                                 \
  {                                                                            \
  } /**< Debug print variable disabled */
#define WS_DEBUG_PRINTLNVAR(...)                                               \
  {                                                                            \
  } /**< Debug println variable disabled */
#define WS_DEBUG_PRINTHEX(...)                                                 \
  {                                                                            \
  } /**< Debug print hex disabled */
#endif

/*!
    @brief  delay() function for use with a watchdog timer
    @param  timeout
            Delay duration in milliseconds
*/
#define WS_DELAY_WITH_WDT(timeout)                                             \
  {                                                                            \
    unsigned long start = millis();                                            \
    while (millis() - start < timeout) {                                       \
      delay(10);                                                               \
      yield();                                                                 \
      Ws->_wdt->feed();                                                        \
      if (millis() < start) {                                                  \
        start = millis();                                                      \
      }                                                                        \
    }                                                                          \
  }

// Cpp STD
#include <algorithm>
#include <functional>
#include <map>
#include <string>
#include <vector>

// Nanopb messages and dependencies
#include "protos/signal.pb.h"
#include <nanopb/pb_common.h>
#include <nanopb/pb_decode.h>
#include <nanopb/pb_encode.h>
#include <nanopb/ws_pb_helpers.h>

// External libraries
#include "Adafruit_MQTT.h" // MQTT Client
#include "Arduino.h"       // Wiring
#include <SPI.h>           // SPI
#include <Wire.h>          // I2C

// Wippersnapper API Helpers
#include "components/statusLED/Wippersnapper_StatusLED.h"
#include "helpers/ws_helper_pins.h"
#include "helpers/ws_helper_heap.h"
#include "helpers/ws_helper_status.h"
#include "helpers/ws_wdt.h"
#include "ws_boards.h"
#ifdef ARDUINO_ARCH_ESP32
#include "helpers/ws_helper_esp.h"
#endif

// Components (API v2)
#include "components/analog/controller.h"
#include "components/checkin/model.h"
#include "components/components/controller.h"
#include "components/digital/controller.h"
#include "components/display/controller.h"
#include "components/ds18x20/controller.h"
#include "components/error/handler.h"
#include "components/expander/controller.h"
#include "components/gps/controller.h"
#include "components/i2c/controller.h"
#include "components/pixels/controller.h"
#include "components/pwm/controller.h"
#include "components/sensor/model.h"
#include "components/servo/controller.h"
#include "components/sleep/controller.h"
#include "components/telemetry/controller.h"
#include "components/uart/controller.h"

#include "provisioning/ConfigJson.h"
#ifndef ARDUINO_ARCH_ESP8266
#include "provisioning/sdcard/ws_sdcard.h"
#endif
#if defined(USE_TINYUSB)
#include "provisioning/tinyusb/Wippersnapper_FS.h"
#endif
#if defined(USE_LITTLEFS)
#include "provisioning/littlefs/WipperSnapper_LittleFS.h"
#endif

#define WS_VERSION                                                             \
  "2.0.0-beta.1" ///< WipperSnapper app. version (semver-formatted)

// Timeouts and intervals
#define WS_BROKER_KEEPALIVE_MS                                                 \
  11000 ///< Maximum time without a ping before broker disconnects (ms)
#define WS_DEVICE_PING_MS                                                      \
  5000 ///< Interval at which device sends ping to broker, in milliseconds
#define WS_TIMEOUT_WDT 60000 ///< App WDT timeout, in milliseconds
#define WS_TIMEOUT_WAKE_CHECKIN                                                \
  30000 ///< Max wait for a checkin response after a light sleep wake, in
        ///< milliseconds. Must be below WS_TIMEOUT_WDT.
#define WS_MQTT_POLL_TIMEOUT_MS                                                \
  10 ///< MQTT polling (processPackets()) timeout, in milliseconds
#define WS_MQTT_BUFFER_SZ                                                      \
  2048 ///< MQTT packet buffer (TX+RX) and B2D subscription buffer size, bytes
#define WS_DEFAULT_OFFLINE_HEARTBEAT_INTERVAL_MS                               \
  60000 ///< Default offline mode heartbeat interval, in milliseconds

#define WS_MAX_ALT_WIFI_NETWORKS 3 ///< Maximum number of alternative networks
#define WS_TOPIC_PREFIX_LEN 9      ///< (i.e: "/ws-d2b/")

// Forward declarations
class Wippersnapper_FS;
class WipperSnapper_LittleFS;
class ws_sdcard;
class CheckinModel;
class ComponentsController;
class ErrorHandler;
class ExpanderController;
class SensorModel;
class DigitalController;
class DisplayController;
class AnalogController;
class DS18X20Controller;
class GPSController;
class I2cController;
class PixelsController;
class PWMController;
class TelemetryController;
class ServoController;
class UARTController;
class SleepController;

/*!
    @brief  Class that provides storage and functions for the Adafruit IO
            Wippersnapper interface.
*/
class wippersnapper {
public:
  wippersnapper();
  virtual ~wippersnapper();
  void provision();
  void run();

  // Adapter capability helpers
  bool isWiFiAdapterInstance();
  /*!
  @brief  Returns the type of network connection used by Wippersnapper,
          overridden by adapter implementations.
  @return BASE
  */
  virtual const char *connectionType() { return "BASE"; }

  // Global flags for the status led
  bool
      lockStatusNeoPixelV2; ///< True if status LED is using the status neopixel
  bool lockStatusDotStarV2; ///< True if status LED is using the status dotstar
  bool lockStatusLEDV2;     ///< True if status LED is using the built-in LED
  float status_pixel_brightnessV2 =
      STATUS_PIXEL_BRIGHTNESS_DEFAULT; ///< Global status pixel's brightness
                                       ///< (from 0.0 to 1.0)

  // Network interface virtual functions
  virtual void set_user_key();
  virtual void set_ssid_pass(const char *ssid, const char *ssidPassword);
  virtual void set_ssid_pass();
  virtual ws_ssid_scan_t check_valid_ssid();
  virtual void _connect();
  virtual bool _disconnect(bool wifi_off = true);
  void connect();
  bool checkin(uint32_t timeout_ms = 0, bool wake = false);
  bool disconnect(bool wifi_off = true);
  virtual void getMacAddr();
  virtual int32_t getRSSI();
  virtual void setupMQTTClient(const char *clientID);
  virtual ws_status_t networkStatus();

  // Generators for device UID and MQTT topics
  bool generateDeviceUID();
  char *generateMQTTClientID();
  bool generateWSTopics();

  // High-level MQTT Publish
  bool PublishD2b(pb_size_t which_payload, void *payload);

  // run() loop
  void ProcessPackets();

  // Networking helpers
  void pingBrokerV2();
  void NetworkFSM(bool initial_connect = false);

  // WDT wrapper
  ws_wdt *_wdt = nullptr; ///< Instance of WDT wrapper class

  void BlinkKATStatus();

  // Error handling helpers
  void haltErrorV2(const char *error,
                   ws_led_status_t ledStatusColor = WS_LED_STATUS_ERROR_RUNTIME,
                   bool reboot = true);
  void errorWriteHangV2(const char *error);

#ifndef ARDUINO_ARCH_ESP8266
  bool _is_offline_mode; ///< Global flag for if the device is in offline mode
#endif

  // TODO: Do we need this?
  ws_board_status_t _boardStatusV2 =
      WS_BOARD_DEF_IDLE; ///< Hardware's registration status

  // TODO: We really should look at making these static definitions, not dynamic
  // to free up space on the heap
  Wippersnapper_FS *_fileSystemV2; ///< Instance of Filesystem (native USB)
  WipperSnapper_LittleFS
      *_littleFSV2;     ///< Instance of LittleFS Filesystem (non-native USB)
#ifndef ARDUINO_ARCH_ESP8266
  ws_sdcard *_sdCardV2; ///< Instance of SD card class
#endif

  // API v2 Components
  CheckinModel *CheckInModel = nullptr;  ///< Instance of CheckinModel class
  ErrorHandler *error_handler = nullptr; ///< Instance of ErrorHandler class
  ComponentsController *_components_controller =
      nullptr;                         ///< Instance of Components controller
  SensorModel *sensor_model = nullptr; ///< Instance of SensorModel class
  DigitalController *digital_controller =
      nullptr; ///< Instance of Digital controller class
  AnalogController *analog_controller =
      nullptr; ///< Instance of Analog controller
  DisplayController *_display_controller =
      nullptr; ///< Instance of Display controller
  DS18X20Controller *_ds18x20_controller =
      nullptr; ///< Instance of DS18X20 controller
  ExpanderController *_expander_controller =
      nullptr;                              ///< Instance of Expander controller
  GPSController *_gps_controller = nullptr; ///< Instance of GPS controller
  I2cController *_i2c_controller = nullptr; ///< Instance of I2C controller
  TelemetryController *_telemetry_controller =
      nullptr; ///< Instance of Telemetry controller
  PixelsController *_pixels_controller =
      nullptr;                              ///< Instance of Pixels controller
  PWMController *_pwm_controller = nullptr; ///< Instance of PWM controller
  ServoController *_servo_controller =
      nullptr;                                ///< Instance of Servo controller
  UARTController *_uart_controller = nullptr; ///< Instance of UART controller
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
  SleepController *_sleep_controller =
      nullptr; ///< Instance of sleep controller
#endif

  // TODO: does this really need to be global?
  uint8_t _macAddrV2[6];  /*!< Unique network iface identifier */
  char sUIDV2[13];        /*!< Unique hardware identifier */
  const char *_boardIdV2; /*!< Adafruit IO+ board string */
  const char *_airlift_version = "unknown"; /*!< AirLift Firmware version */
  Adafruit_MQTT *_mqttV2; /*!< Reference to Adafruit_MQTT, _mqtt. */

  // TODO: Audit this, does it need to be here?
  secretsConfig _configV2; /*!< Wippersnapper secrets.json as a struct. */
  networkConfig _multiNetworksV2[3]; /*!< Wippersnapper networks as structs. */
  bool _isWiFiMultiV2 = false; /*!< True if multiple networks are defined. */

  // TODO: Does this need to be within this class?
  int32_t totalDigitalPinsV2; /*!< Total number of digital-input capable pins */

  // TODO: Do these need to be here or can they sit within their function?
  char *throttleMessageV2; /*!< Pointer to throttle message data. */
  int throttleTimeV2;      /*!< Total amount of time to throttle the device, in
                            milliseconds. */
  uint16_t _brokerKeepAliveIntervalSeconds =
      0; /*!< Cached MQTT broker keepalive interval, in seconds. */

#ifndef ARDUINO_ARCH_ESP8266
  std::vector<std::vector<uint8_t>>
      _sharedConfigBuffers; ///< Shared JSON config buffers for offline mode
  JsonDocument _config_doc; ///< Storage for the config.json file
  uint8_t pin_sd_cs;        ///< SD card chip select pin
#endif
private:
  void _init();

  // Separate loop() functions, depending on power mode
  void loop();
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
  void loopSleep();
  void ResetAllControllerFlags();
  unsigned long _loop_start_time =
      0; ///< millis() when the current loopSleep() cycle started
  bool _loop_timer_started =
      false; ///< True once the current loopSleep() cycle's timer is armed
#endif
#ifndef ARDUINO_ARCH_ESP8266
  void blinkOfflineHeartbeat();
#endif

  // MQTT topics
  char *_topicB2d;
  char *_topicD2b;

  // Adafruit_MQTT Subscription objects
  Adafruit_MQTT_Subscribe *_subscribeB2d =
      nullptr; ///< MQTT subscription object for B2D topic

protected:
  ws_status_t _statusV2 = WS_IDLE; ///< Wippersnapper status

  uint32_t _last_mqtt_connectV2 = 0; /*!< Previous time when client connected to
                                          Adafruit IO, in milliseconds. */
  uint32_t _prv_pingV2 = 0; /*!< Previous time when client pinged Adafruit IO's
                             MQTT broker, in milliseconds. */
  uint32_t _prvKATBlinkV2 = 0; /*!< Previous time when client pinged Adafruit
                             IO's MQTT broker, in milliseconds. */

  // Device information
  const char *_deviceIdV2; /*!< Adafruit IO+ device identifier string */
  char *_device_uidV2;     /*!< Unique device identifier  */
  char *_mqtt_client_id;   /*!< MQTT client ID with "io-wipper" prefix */
};
extern wippersnapper *Ws; ///< Global member variable for callbacks

#endif // WIPPERSNAPPER_H
