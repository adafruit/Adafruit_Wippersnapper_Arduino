/*!
 * @file airlift_wifi.h
 *
 * This is a driver for using the Adafruit AirLift
 * ESP32 Co-Processor's network interface with Wippersnapper.
 *
 * The ESP32 AirLift uses SPI to communicate. Three lines (CS, ACK, RST) are
 * required to communicate with the ESP32 AirLift.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2020-2025 for Adafruit Industries.
 *
 * MIT license, all text here must be included in any redistribution.
 *
 */

#ifndef AIRLIFT_WIFI_H
#define AIRLIFT_WIFI_H

#include "../helpers/ws_helper_macros.h"
#include "Adafruit_MQTT.h"
#include "Adafruit_MQTT_Client.h"
#include "Arduino.h"
#include "SPI.h"
#include "WiFiNINA.h"
#include "wippersnapper.h"

#if defined(ARDUINO_ADAFRUIT_FRUITJAM_RP2350)
#define NINAFWVER                                                              \
  "3.3.0" /*!< Fruit Jam's ESP32-C6 requires nina-fw version 3.3.0+ to work    \
             with this library. */
#else
#define NINAFWVER                                                              \
  "2.0.0-rc.0+adafruit" /*!< min. nina-fw version compatible with this         \
                           library. */
#endif
#define AIRLIFT_CONNECT_TIMEOUT_MS 20000   /*!< Connection timeout (in ms) */
#define AIRLIFT_CONNECT_RETRY_DELAY_MS 200 /*!< delay time between retries. */

#define SPIWIFI SPI /*!< Instance of SPI interface used by an AirLift. */

extern wippersnapper *Ws; ///< Wippersnapper client instance
/*!
    @brief  Class for using the AirLift Co-Processor network iface.
*/
class airlift_wifi : public wippersnapper {

public:
  /*!
  @brief  Initializes the Adafruit IO class for AirLift devices.
  */
  airlift_wifi() : wippersnapper() {
    _ssPin = SPIWIFI_SS;   // 10;
    _ackPin = SPIWIFI_ACK; // 7;
#ifdef ESP32_RESETN
    _rstPin = ESP32_RESETN; // FruitJam
#else
    _rstPin = SPIWIFI_RESET; // 5; // should be 7 on PyPortals
#endif // ESP32_RESETN
#ifdef ESP32_GPIO0
    _gpio0Pin = ESP32_GPIO0;
#else
    _gpio0Pin = -1;
#endif
    _wifi = &SPIWIFI;
    _ssid = 0;
    _pass = 0;
    _mqtt_client = new WiFiSSLClient;

    // setup ESP32 co-processor pins during init.
    WiFi.setPins(_ssPin, _ackPin, _rstPin, _gpio0Pin, _wifi);
  }

  /*!
  @brief  Destructor for the Adafruit IO AirLift class.
  */
  ~airlift_wifi() {
    disconnect();
    if (_mqttV2)
      delete _mqttV2;
  }

  /*!
  @brief  Sets the WiFi client's ssid and password.
  @param  ssid
            Wireless network's SSID.
  @param  ssidPassword
            Wireless network's password.
  */
  void set_ssid_pass(const char *ssid, const char *ssidPassword) {
    _ssid = ssid;
    _pass = ssidPassword;
  }

  /*!
  @brief  Sets the WiFi client's ssid and password from the
            secrets.json provisioning file.
  */
  void set_ssid_pass() {
    _ssid = Ws->_configV2.network.ssid;
    _pass = Ws->_configV2.network.pass;
  }

  /*!
  @brief   Performs a scan of local WiFi networks.
  @note    nina-fw's scan never reports hidden networks, so a
           missing `_ssid` is not treated as fatal.
  @returns WS_SSID_SCAN_SSID_FOUND, a connection is always attempted.
  */
  ws_ssid_scan_t check_valid_ssid() {
    // Disconnect WiFi from an AP if it was previously connected
    WiFi.disconnect();
    delay(100);

    // nina-fw has no command to set the WiFi country
    if (strlen(Ws->_configV2.network_country) > 0) {
      WS_DEBUG_PRINTLN("WARNING: network_country isn't supported on AirLift, "
                       "ignoring it.");
    }

    // Perform a network scan
    int n = WiFi.scanNetworks();
    if (n <= 0) {
      WS_DEBUG_PRINTLN("WARNING: No visible WiFi networks found, the "
                       "network may be hidden. Attempting to connect...");
      return WS_SSID_SCAN_SSID_FOUND;
    }

    // Was the network within secrets.json found?
    for (int i = 0; i < n; ++i) {
      if (strcmp(_ssid, WiFi.SSID(i)) == 0) {
        WS_DEBUG_PRINT("SSID found! RSSI: ");
        WS_DEBUG_PRINTLNVAR(WiFi.RSSI(i));
        return WS_SSID_SCAN_SSID_FOUND;
      }
    }

    // User-set network not found, print scan results to serial console
    WS_DEBUG_PRINTLN("WipperSnapper found these WiFi networks: ");
    for (int i = 0; i < n; ++i) {
      WS_DEBUG_PRINTVAR(WiFi.SSID(i));
      WS_DEBUG_PRINT(" ");
      WS_DEBUG_PRINTVAR(WiFi.RSSI(i));
      WS_DEBUG_PRINTLN("dB");
    }

    // nina-fw can't scan for hidden networks, so try connecting anyway
    WS_DEBUG_PRINTLN("WARNING: Your requested WiFi network was not found, "
                     "it may be hidden. Attempting to connect...");
    return WS_SSID_SCAN_SSID_FOUND;
  }

  /*!
  @brief  Sets the WiFi client.
  @param  wifi
          Instance of SPIClass.
  */
  void set_wifi(SPIClass *wifi) {
    _wifi = wifi;
    _mqtt_client = new WiFiSSLClient;
  }

  /*!
  @brief  Configures ESP32 "AirLift" pins.
  @param  ssPin
            ESP32 S.S. pin.
  @param  ackPin
            ESP32 ACK pin.
  @param  rstPin
            ESP32 RST pin.
  @param  gpio0Pin
            ESP32 GPIO0 pin.
  */
  void set_airlift_pins(int ssPin, int ackPin, int rstPin, int gpio0Pin) {
    _ssPin = ssPin;
    _ackPin = ackPin;
    _rstPin = rstPin;
    _gpio0Pin = gpio0Pin;
  }

  /*!
  @brief    Checks the version of an ESP32 module running
            nina-fw.
  @returns  True if matches min. required to run
            WipperSnapper, False otherwise.
  */
  bool firmwareCheck() {
    _fv = WiFi.firmwareVersion();
    if (_fv == nullptr || _fv[0] == '\0')
      return false; // co-processor unresponsive or returned no version
    Ws->_airlift_version = _fv;
    return compareVersions(_fv, NINAFWVER);
  }

  /*!
  @brief  Compares two version strings.
  @param  currentVersion
          Current version string.
  @param  requiredVersion
          Required version string.
  @returns True if the current version is greater than or
          equal to the required version, False otherwise.
  */
  bool compareVersions(const char *currentVersion,
                       const char *requiredVersion) {
    int curMajor = 0, curMinor = 0, curPatch = 0;
    int reqMajor = 0, reqMinor = 0, reqPatch = 0;

    if (!sscanf(currentVersion, "%d.%d.%d", &curMajor, &curMinor, &curPatch) ||
        !sscanf(requiredVersion, "%d.%d.%d", &reqMajor, &reqMinor, &reqPatch)) {
      WS_DEBUG_PRINTLN("Error parsing firmware version strings");
      WS_PRINTER.flush();
      WS_DEBUG_PRINT("Required version: ");
      WS_DEBUG_PRINTLNVAR(requiredVersion);
      WS_PRINTER.flush();
      WS_DEBUG_PRINT("Current version: ");
      WS_DEBUG_PRINTLNVAR(currentVersion);
      WS_PRINTER.flush();
      return false;
    }

    if (curMajor != reqMajor)
      return curMajor > reqMajor;
    if (curMinor != reqMinor)
      return curMinor > reqMinor;
    return curPatch >= reqPatch;
  }

  /*!
  @brief  Gets the ESP32's unique client identifier.
  @note   For the ESP32, the UID is the MAC address.
  */
  void getMacAddr() {
    uint8_t mac[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    WiFi.macAddress(mac);
    memcpy(Ws->_macAddrV2, mac, sizeof(mac));
    // Runs before the filesystem is provisioned, so the version is
    // valid by the time the bootlog is written. Keeps the "unknown"
    // default if the co-processor doesn't answer.
    const char *fv = WiFi.firmwareVersion();
    if (fv != nullptr && fv[0] != '\0')
      Ws->_airlift_version = fv;
  }

  /*!
  @brief  Gets the current network RSSI value
  @return int32_t RSSI value
  */
  int32_t getRSSI() { return WiFi.RSSI(); }

  /*!
  @brief  Initializes the MQTT client.
  @param  clientID
          MQTT client identifier
  */
  void setupMQTTClient(const char *clientID) {
    Ws->_mqttV2 = new Adafruit_MQTT_Client(
        _mqtt_client, Ws->_configV2.aio_url, Ws->_configV2.io_port, clientID,
        Ws->_configV2.aio_user, Ws->_configV2.aio_key, WS_MQTT_BUFFER_SZ);
  }

  /*!
  @brief  Returns the network status of an ESP32 module.
  @return ws_status_t
  */
  ws_status_t networkStatus() {
    switch (WiFi.status()) {
    case WL_CONNECTED:
      return WS_NET_CONNECTED;
    case WL_CONNECT_FAILED:
      return WS_NET_CONNECT_FAILED;
    case WL_IDLE_STATUS:
      return WS_IDLE;
    default:
      return WS_NET_DISCONNECTED;
    }
  }

  /*!
  @brief  Returns the type of network connection used by Wippersnapper
  @return AIRLIFT
  */
  const char *connectionType() { return "AIRLIFT"; }

protected:
  const char *_ssid;           /*!< Network SSID. */
  const char *_pass;           /*!< Network password. */
  const char *_fv = "0.0.1";   /*!< nina-fw firmware version. (placeholder) */
  int _ssPin = -1;             /*!< SPI S.S. pin. */
  int _ackPin = -1;            /*!< SPI ACK pin. */
  int _rstPin = -1;            /*!< SPI RST pin. */
  int _gpio0Pin = -1;          /*!< SPI GPIO0 pin, unused. */
  WiFiSSLClient *_mqtt_client; /*!< Instance of a secure WiFi client. */
  SPIClass *_wifi; /*!< Instance of the SPI bus used by the AirLift. */

  /*!
  @brief  Establishes a connection with the wireless network.
  */
  void _connect() {
    if (strlen(_ssid) == 0) {
      _statusV2 = WS_SSID_INVALID; // possibly unneccesary  as already checking
                                   // elsewhere
    } else {
      // disconnect from possible previous connection
      _disconnect();
      delay(100);
      WiFi.end();
      _wifi->end();
      delay(100);
      _wifi->begin();
      Ws->_wdt->feed();
      // reset the esp32 if possible
      resetAirLift();
      Ws->_wdt->feed();

      WS_DEBUG_PRINT("ESP32 booted, version: ");
      WS_PRINTER.flush();
      WS_DEBUG_PRINTLNVAR(WiFi.firmwareVersion());
      WS_PRINTER.flush();
      Ws->_wdt->feed();

      // validate co-processor's firmware version
      if (!firmwareCheck()) {
        WS_DEBUG_PRINTLN("WARNING: Unable to read nina-fw version or "
                         "incompatible version detected!");
        WS_DEBUG_PRINT("Required nina-fw version: ");
        WS_DEBUG_PRINTLNVAR(NINAFWVER);
        WS_PRINTER.flush();
      }

      WS_DEBUG_PRINT("Connecting to ");
      WS_DEBUG_PRINTLNVAR(_ssid);
      WS_PRINTER.flush();
      Ws->_wdt->feed();
      WiFi.begin(_ssid, _pass);
      _statusV2 = WS_NET_DISCONNECTED;

      // Use the macro to retry the status check until connected / timed out
      int lastResult = -1;
      RETRY_FUNCTION_UNTIL_TIMEOUT(
          []() -> int { return WiFi.status(); }, // Function call each cycle
          lastResult,                            // return variable
          [](int status) { return status == WL_CONNECTED; }, // check
          AIRLIFT_CONNECT_TIMEOUT_MS,      // timeout interval (ms)
          AIRLIFT_CONNECT_RETRY_DELAY_MS); // interval between retries

      if (lastResult == WL_CONNECTED) {
        _statusV2 = WS_NET_CONNECTED;
        // wait 2seconds for connection to stabilize
        WS_DELAY_WITH_WDT(2 * ONE_SECOND_IN_MS);
      } else {
        _statusV2 = WS_NET_DISCONNECTED; // maybe connect failed instead?
      }
    }
  }

  /*!
      @brief  Resets the ESP32 module.
  */
  void resetAirLift() {
    if (_rstPin != -1) {
      WS_DEBUG_PRINTLN("Resetting ESP32...");
      WS_PRINTER.flush();
      // Chip select for esp32
      pinMode(_ssPin, OUTPUT);
      digitalWrite(_ssPin, HIGH); // Do we need to set SS low again?
      if (_gpio0Pin != -1) {
        pinMode(_gpio0Pin, OUTPUT);
        digitalWrite(_gpio0Pin, LOW);
      }
      pinMode(_rstPin, OUTPUT);
      digitalWrite(_rstPin, LOW);
      delay(50);
      digitalWrite(_rstPin, HIGH);
      delay(10);
      if (_gpio0Pin != -1) {
        pinMode(_gpio0Pin, INPUT);
      }
      // wait for the ESP32 to boot
      delay(2 * ONE_SECOND_IN_MS);
    }
  }

  /*!
      @brief  Disconnects from the wireless network.
      @param  wifi_off  Unused on this platform.
      @return  True if disconnected from the network, False otherwise.
  */
  bool _disconnect(bool wifi_off = true) {
    (void)wifi_off;
    // WiFiNINA returns 1 when the co-processor acknowledged the command
    int disconnect_rc = WiFi.disconnect();
    if (disconnect_rc != 1) {
      return false;
    }
    delay(500);
    return WiFi.status() != WL_CONNECTED;
  }
};

#endif //  AIRLIFT_WIFI_H