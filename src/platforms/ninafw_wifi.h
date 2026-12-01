/*!
 * @file ninafw_wifi.h
 *
 * Network interface for the ublox wifi module on the
 * Arduino MKR WiFi 1010, Arduino Nano 33 IoT and Arduino UNO WiFi Rev.2.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2021 for Adafruit Industries.
 *
 * MIT license, all text here must be included in any redistribution.
 *
 */

#ifndef NINAFW_WIFI_H
#define NINAFW_WIFI_H
#include <Adafruit_MQTT.h>
#include <Adafruit_MQTT_Client.h>
#include <Arduino.h>
#include <SPI.h>
#include <WiFiNINA.h>

#include "wippersnapper.h"

#define SPIWIFI                                                                \
  SPI /*!< Instance of SPI interface used by an external uBlox module. */

extern Wippersnapper *Ws; ///< Global Wippersnapper instance
/*!
    @brief  Class for using the AirLift Co-Processor network iface.
*/
class ninafw_wifi : public Wippersnapper {

public:
  /*!
  @brief  Initializes the Adafruit IO class for ublox devices.
  @param  aioUsername
          Adafruit IO username
  @param  aioKey
          Adafruit IO key
  @param  netSSID
          Wireless Network SSID
  @param  netPass
          Wireless Network password
  */
  ninafw_wifi(const char *aioUsername, const char *aioKey, const char *netSSID,
              const char *netPass)
      : Wippersnapper() {
    _ssid = netSSID;
    _pass = netPass;
    _username = aioUsername;
    _key = aioKey;
    Ws = this;
    _wifi = &SPIWIFI;
    _mqtt_client = new WiFiSSLClient;
  }

  /*!
  @brief  Destructor for the Adafruit IO ublox class.
  */
  ~ninafw_wifi() {
    disconnect();
    if (_mqtt)
      delete _mqtt;
  }

  /*!
      @brief    Configures the device's Adafruit IO credentials. This method
                should be used only if filesystem-backed provisioning is
                not avaliable.
  */
  void set_user_key() {
    strlcpy(Ws->_config.aio_user, _username, sizeof(Ws->_config.aio_user));
    strlcpy(Ws->_config.aio_key, _key, sizeof(Ws->_config.aio_key));
  }

  /*!
  @brief  Sets the WiFi client's ssid and password.
  @param  ssid
            Wireless network's SSID.
  @param  ssidPassword
            Wireless network's password.
  */
  void set_ssid_pass(const char *ssid, const char *ssidPassword) {
    strlcpy(Ws->_config.network.ssid, ssid, sizeof(Ws->_config.network.ssid));
    strlcpy(Ws->_config.network.pass, ssidPassword,
            sizeof(Ws->_config.network.pass));
  }

  /*!
  @brief  Sets the WiFi client's ssid and password from the
          header file's credentials.
  */
  void set_ssid_pass() {
    strlcpy(Ws->_config.network.ssid, _ssid, sizeof(Ws->_config.network.ssid));
    strlcpy(Ws->_config.network.pass, _pass, sizeof(Ws->_config.network.pass));
  }

  /*!
  @brief   Performs a scan of local WiFi networks.
  @note    nina-fw's scan never reports hidden networks, so a
           missing `_ssid` is not treated as fatal.
  @returns WS_SSID_SCAN_SSID_FOUND, a connection is always attempted.
  */
  ws_ssid_scan_t check_valid_ssid() {
    // Set WiFi to station mode and disconnect from an AP if it was previously
    // connected
    WiFi.disconnect();
    delay(100);

    // nina-fw has no command to set the WiFi country
    if (strlen(Ws->_config.network_country) > 0) {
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
  @brief   Checks the nina-fw version on the module.
  @return  True if firmware on the ublox module matches
           the latest version of the library, False otherwise.
  */
  bool firmwareCheck() {
    String fv = WiFi.firmwareVersion();
    if (fv < WIFI_FIRMWARE_LATEST_VERSION)
      return false;
    return true;
  }

  /*!
  @brief  Gets the ESP32's unique client identifier.
  @note   For the ESP32, the UID is the MAC address.
  */
  void getMacAddr() {
    uint8_t mac[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    WiFi.macAddress(mac);
    memcpy(Ws->_macAddr, mac, sizeof(mac));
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
    Ws->_mqtt = new Adafruit_MQTT_Client(
        _mqtt_client, Ws->_config.aio_url, Ws->_config.io_port, clientID,
        Ws->_config.aio_user, Ws->_config.aio_key, WS_MQTT_BUFFER_SZ);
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
  const char *_ssid;     /*!< Network SSID. */
  const char *_pass;     /*!< Network password. */
  const char *_username; /*!< Adafruit IO username. */
  const char *_key;      /*!< Adafruit IO key. */

  WiFiSSLClient *_mqtt_client; /*!< Instance of a secure WiFi client. */
  SPIClass *_wifi; /*!< Instance of the SPI bus used by the ublox. */

  /*!
  @brief  Establishes a connection with the wireless network.
  */
  void _connect() {

    // check if co-processor connected first
    if (WiFi.status() == WL_NO_MODULE)
      errorWriteHang("No WiFi Module Detected!");

    // validate the nina-fw version
    if (!firmwareCheck())
      errorWriteHang("Please upgrade the firmware on the ESP module to the "
                     "latest version.");

    if (strlen(_ssid) == 0) {
      _status = WS_SSID_INVALID;
    } else {
      // disconnect from possible previous connection
      _disconnect();

      WiFi.begin(_ssid, _pass);
      _status = WS_NET_DISCONNECTED;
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

#endif // NINAFW_WIFI_H