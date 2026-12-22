/*!
 * @file esp32_wifi.h
 *
 * This is a driver for using the ESP32's network interface
 * with Adafruit IO Wippersnapper.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2025 for Adafruit Industries.
 *
 * MIT license, all text here must be included in any redistribution.
 *
 */

#ifndef ESP32_WIFI_H
#define ESP32_WIFI_H

#ifdef ARDUINO_ARCH_ESP32
#include "wippersnapper.h"

#include "../helpers/ws_helper_wifi_country.h"
#include "Adafruit_MQTT.h"
#include "Adafruit_MQTT_Client.h"
#include "Arduino.h"
#include "WiFi.h"
#include "WiFiMulti.h"
#include "esp_wifi.h"
#include <NetworkClient.h>
#include <NetworkClientSecure.h>
extern wippersnapper *Ws; ///< Wippersnapper client instance

/*!
    @brief  Class for using the ESP32 network interface.
*/
class esp32_wifi : public wippersnapper {

public:
  /*!
  @brief  Initializes the Adafruit IO class for ESP32 devices.
  */
  esp32_wifi() : wippersnapper() {
    _ssid = 0;
    _pass = 0;
  }

  /*!
  @brief  Overload for ESP32 devices without filesystem-backed provisioning.
    @param  aioUsername
                Adafruit IO username.
    @param  aioKey
                Adafruit IO key.
    @param  netSSID
                WiFi network's SSID.
    @param  netPass
                WiFi network's password.
    @param  brokerURL
                Adafruit IO broker URL.
    @param  brokerPort
                Adafruit IO broker port.
  */
  esp32_wifi(const char *aioUsername, const char *aioKey, const char *netSSID,
             const char *netPass, const char *brokerURL, uint16_t brokerPort)
      : wippersnapper() {
    _ssid = netSSID;
    _pass = netPass;

    // Move credentials to the config struct
    strncpy(_configV2.network.ssid, _ssid, sizeof(_configV2.network.ssid));
    strncpy(_configV2.network.pass, _pass, sizeof(_configV2.network.pass));
    strncpy(_configV2.aio_key, aioKey, sizeof(_configV2.aio_key));
    strncpy(_configV2.aio_user, aioUsername, sizeof(_configV2.aio_user));
    strncpy(_configV2.aio_url, brokerURL, sizeof(_configV2.aio_url));
    _configV2.io_port = brokerPort;
    _configV2.network_country[0] = '\0';
  }

  /*!
  @brief  Destructor for the Adafruit IO ESP32 class.
  */
  ~esp32_wifi() {
    disconnect();
    if (_mqtt_client_secure)
      delete _mqtt_client_secure;
    if (_mqtt_client_insecure)
      delete _mqtt_client_insecure;
  }

  /*!
  @brief  Sets the WiFi client's ssid and password.
  @param  ssid
            WiFi network's SSID.
  @param  ssidPassword
            WiFi network's password.
  */
  void set_ssid_pass(const char *ssid, const char *ssidPassword) {
    _ssid = ssid;

    // set the AP password
    // check if ssidPassword was "" in secrets.json
    if ((ssidPassword != NULL) && (strlen(ssidPassword) == 0)) {
      _pass = NULL; // Set as NULL for open networks
    } else {
      _pass = ssidPassword;
    }
  }

  /*!
  @brief  Sets the WiFi client's ssid and password.
  */
  void set_ssid_pass() {
    _ssid = Ws->_configV2.network.ssid;
    _pass = Ws->_configV2.network.pass;
  }

  /*!
  @brief   Performs a scan of local WiFi networks.
  @returns ws_ssid_scan_t result of the SSID scan.
  */
  ws_ssid_scan_t check_valid_ssid() {
    // Set WiFi to station mode and disconnect from an AP if it was previously
    // connected
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    delay(100);
    set_wifi_country();
    _hiddenIdx = -1;

    // Perform a network scan, including hidden networks
    int n = WiFi.scanNetworks(/*async=*/false, /*show_hidden=*/true);
    if (n == 0) {
      WS_DEBUG_PRINTLN("ERROR: No WiFi networks found!");
      WiFi.scanDelete(); // Free the scan result memory
      return WS_SSID_SCAN_NO_NETWORKS;
    }

    // Was the network within secrets.json found?
    bool foundHidden = false;
    for (int i = 0; i < n; ++i) {
      if (WiFi.SSID(i).length() == 0) {
        // hidden networks don't broadcast their SSID
        foundHidden = true;
        continue;
      }
      if (strcmp(_ssid, WiFi.SSID(i).c_str()) == 0) {
        WS_DEBUG_PRINT("SSID (");
        WS_DEBUG_PRINTVAR(_ssid);
        WS_DEBUG_PRINT(") found! RSSI: ");
        WS_DEBUG_PRINTLNVAR(WiFi.RSSI(i));
        WiFi.scanDelete(); // Free the scan result memory
        return WS_SSID_SCAN_SSID_FOUND;
      }
      if (Ws->_isWiFiMultiV2) {
        // multi network mode
        for (int j = 0; j < WS_MAX_ALT_WIFI_NETWORKS; j++) {
          if (strlen(Ws->_multiNetworksV2[j].ssid) > 0 &&
              strcmp(Ws->_multiNetworksV2[j].ssid, WiFi.SSID(i).c_str()) == 0) {
            WS_DEBUG_PRINT("SSID (");
            WS_DEBUG_PRINTVAR(Ws->_multiNetworksV2[j].ssid);
            WS_DEBUG_PRINT(") found! RSSI: ");
            WS_DEBUG_PRINTLNVAR(WiFi.RSSI(i));
            WiFi.scanDelete(); // Free the scan result memory
            return WS_SSID_SCAN_SSID_FOUND;
          }
        }
      }
    }

    // Print scan results before a directed scan replaces them
    WS_DEBUG_PRINTLN("WipperSnapper found these WiFi networks: ");
    for (int i = 0; i < n; ++i) {
      if (WiFi.SSID(i).length() == 0) {
        WS_DEBUG_PRINT("<hidden>");
      } else {
        WS_DEBUG_PRINTVAR(WiFi.SSID(i));
      }
      WS_DEBUG_PRINT(" ");
      WS_DEBUG_PRINTVAR(WiFi.RSSI(i));
      WS_DEBUG_PRINTLN("dB");
    }

    // Hidden networks only reveal their SSID in reply to a directed probe
    if (foundHidden) {
      if (scan_hidden_ssid(_ssid)) {
        _hiddenIdx = 0;
      } else if (Ws->_isWiFiMultiV2) {
        for (int j = 0; j < WS_MAX_ALT_WIFI_NETWORKS; j++) {
          if (scan_hidden_ssid(Ws->_multiNetworksV2[j].ssid)) {
            _hiddenIdx = j + 1;
            break;
          }
        }
      }
    }

    WiFi.scanDelete(); // Free the scan result memory

    if (_hiddenIdx >= 0)
      return WS_SSID_SCAN_SSID_FOUND;

    // User-set network not found
    WS_DEBUG_PRINTLN("ERROR: Your requested WiFi network was not found!");
    return WS_SSID_SCAN_SSID_NOT_FOUND;
  }

  /*!
  @brief   Sets the WiFi regulatory country from secrets.json, which
           decides the channels scanned and joined (e.g. 12-13 in "GB").
  @note    ESP-IDF stores the country in flash, so it is reset to the
           default "01" (world safe, channels 1-11) when unset. Codes
           outside the list shared with ESP8266 get "01" too.
  */
  void set_wifi_country() {
    const char *country = "01";
    if (strlen(Ws->_configV2.network_country) == 2) {
      if (ws_wifi_country_channels(Ws->_configV2.network_country) > 0) {
        country = Ws->_configV2.network_country;
      } else {
        WS_DEBUG_PRINT("ERROR: Unsupported WiFi country code: ");
        WS_DEBUG_PRINTLNVAR(Ws->_configV2.network_country);
      }
    }

    // Only write when it differs, as IDF stores it in flash
    char current[4] = {0}; // IDF doesn't state its write size, allow cc[3]
    if (esp_wifi_get_country_code(current) != ESP_OK ||
        strncmp(current, country, 2) != 0) {
      // 802.11d stays on, so a connected AP's country info still applies
      if (esp_wifi_set_country_code(country, true) != ESP_OK) {
        WS_DEBUG_PRINT("ERROR: Unable to set WiFi country: ");
        WS_DEBUG_PRINTLNVAR(country);
        // Don't keep a country left in flash by an earlier boot
        if (strncmp(current, "01", 2) != 0)
          esp_wifi_set_country_code("01", true);
      }
    }

    wifi_country_t info = {};
    if (esp_wifi_get_country(&info) == ESP_OK)
      ws_print_wifi_country(info.cc, info.schan, info.nchan);
  }

  /*!
  @brief   Performs a directed scan (probe request) for a hidden network.
  @note    A `show_hidden` scan only reports hidden networks with an empty
           SSID, so it can't tell which hidden network (if any) is ours.
           A directed scan puts `ssid` in the probe request, and only an
           AP with that SSID answers. This keeps a wrong SSID failing at
           scan time, and picks which multi-network credentials to join.
  @param   ssid
           The SSID of the hidden network to scan for.
  @returns True if an access point responded to `ssid`, False otherwise.
  */
  bool scan_hidden_ssid(const char *ssid) {
    if (ssid == NULL || strlen(ssid) == 0)
      return false;

    WS_DEBUG_PRINT("Scanning for hidden WiFi network: ");
    WS_DEBUG_PRINTLNVAR(ssid);
    Ws->_wdt->feed();
    int n = WiFi.scanNetworks(/*async=*/false, /*show_hidden=*/true,
                              /*passive=*/false, /*max_ms_per_chan=*/300,
                              /*channel=*/0, ssid);
    Ws->_wdt->feed();
    for (int i = 0; i < n; i++) {
      // directed scans only report APs answering to `ssid`
      if (WiFi.SSID(i).length() == 0 ||
          strcmp(WiFi.SSID(i).c_str(), ssid) == 0) {
        WS_DEBUG_PRINT("Found hidden WiFi network on ch");
        WS_DEBUG_PRINTLNVAR(WiFi.channel(i));
        return true;
      }
    }
    return false;
  }

  /*!
  @brief  Sets the ESP32's unique client identifier
  @note   On ESP32, the UID is the MAC address.
  */
  void getMacAddr() {
    uint8_t mac[6] = {0};
    Network.macAddress(mac);
    memcpy(Ws->_macAddrV2, mac, sizeof(mac));
  }

  /*!
  @brief  Gets the current network RSSI value
  @return int32_t RSSI value
  */
  int32_t getRSSI() { return WiFi.RSSI(); }

  /*!
  @brief  Initializes the MQTT client
  @param  clientID
          MQTT client identifier
  */
  void setupMQTTClient(const char *clientID) {
    if (strcmp(Ws->_configV2.aio_url, "io.adafruit.com") == 0 ||
        strcmp(Ws->_configV2.aio_url, "io.adafruit.us") == 0) {
      _mqtt_client_secure = new NetworkClientSecure();
      _mqtt_client_secure->setCACert(
          strcmp(Ws->_configV2.aio_url, "io.adafruit.com") == 0
              ? _aio_root_ca_prod
              : _aio_root_ca_staging);
      Ws->_mqttV2 = new Adafruit_MQTT_Client(
          _mqtt_client_secure, Ws->_configV2.aio_url, Ws->_configV2.io_port,
          clientID, Ws->_configV2.aio_user, Ws->_configV2.aio_key,
          WS_MQTT_BUFFER_SZ);
    } else {
      // Insecure connections require a NetworkClient object rather than a
      // NetworkClientSecure object
      _mqtt_client_insecure = new NetworkClient();
      Ws->_mqttV2 = new Adafruit_MQTT_Client(
          _mqtt_client_insecure, Ws->_configV2.aio_url, Ws->_configV2.io_port,
          clientID, Ws->_configV2.aio_user, Ws->_configV2.aio_key,
          WS_MQTT_BUFFER_SZ);
    }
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
  @return ESP32
  */
  const char *connectionType() { return "ESP32"; }

  /*!
  @brief  Sets the AIO key from the configuration.
  */
  void set_user_key() {
    // For ESP32, the key is already set in the constructor or from config
    // This method exists to satisfy the pure virtual function requirement
  }

protected:
  const char *_ssid; ///< WiFi SSID
  const char *_pass; ///< WiFi password
  NetworkClientSecure *_mqtt_client_secure =
      nullptr; ///< Pointer to a secure network client object
  NetworkClient *_mqtt_client_insecure =
      nullptr;            ///< Pointer to an insecure network client object
  WiFiMulti _wifiMulti;   ///< WiFiMulti object for multi-network mode
  int8_t _hiddenIdx = -1; ///< Hidden network found by a directed scan: -1
                          ///< none, 0 `_ssid`, n `_multiNetworksV2[n-1]`

  const char *_aio_root_ca_staging =
      "-----BEGIN CERTIFICATE-----\n"
      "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\n"
      "-----END CERTIFICATE-----\n"; ///< Root certificate for io.adafruit.us

  const char *_aio_root_ca_prod =
      "-----BEGIN CERTIFICATE-----\n"
      "MIIEjTCCA3WgAwIBAgIQDQd4KhM/xvmlcpbhMf/ReTANBgkqhkiG9w0BAQsFADBh\n"
      "MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3\n"
      "d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH\n"
      "MjAeFw0xNzExMDIxMjIzMzdaFw0yNzExMDIxMjIzMzdaMGAxCzAJBgNVBAYTAlVT\n"
      "MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j\n"
      "b20xHzAdBgNVBAMTFkdlb1RydXN0IFRMUyBSU0EgQ0EgRzEwggEiMA0GCSqGSIb3\n"
      "DQEBAQUAA4IBDwAwggEKAoIBAQC+F+jsvikKy/65LWEx/TMkCDIuWegh1Ngwvm4Q\n"
      "yISgP7oU5d79eoySG3vOhC3w/3jEMuipoH1fBtp7m0tTpsYbAhch4XA7rfuD6whU\n"
      "gajeErLVxoiWMPkC/DnUvbgi74BJmdBiuGHQSd7LwsuXpTEGG9fYXcbTVN5SATYq\n"
      "DfbexbYxTMwVJWoVb6lrBEgM3gBBqiiAiy800xu1Nq07JdCIQkBsNpFtZbIZhsDS\n"
      "fzlGWP4wEmBQ3O67c+ZXkFr2DcrXBEtHam80Gp2SNhou2U5U7UesDL/xgLK6/0d7\n"
      "6TnEVMSUVJkZ8VeZr+IUIlvoLrtjLbqugb0T3OYXW+CQU0kBAgMBAAGjggFAMIIB\n"
      "PDAdBgNVHQ4EFgQUlE/UXYvkpOKmgP792PkA76O+AlcwHwYDVR0jBBgwFoAUTiJU\n"
      "IBiV5uNu5g/6+rkS7QYXjzkwDgYDVR0PAQH/BAQDAgGGMB0GA1UdJQQWMBQGCCsG\n"
      "AQUFBwMBBggrBgEFBQcDAjASBgNVHRMBAf8ECDAGAQH/AgEAMDQGCCsGAQUFBwEB\n"
      "BCgwJjAkBggrBgEFBQcwAYYYaHR0cDovL29jc3AuZGlnaWNlcnQuY29tMEIGA1Ud\n"
      "HwQ7MDkwN6A1oDOGMWh0dHA6Ly9jcmwzLmRpZ2ljZXJ0LmNvbS9EaWdpQ2VydEds\n"
      "b2JhbFJvb3RHMi5jcmwwPQYDVR0gBDYwNDAyBgRVHSAAMCowKAYIKwYBBQUHAgEW\n"
      "HGh0dHBzOi8vd3d3LmRpZ2ljZXJ0LmNvbS9DUFMwDQYJKoZIhvcNAQELBQADggEB\n"
      "AIIcBDqC6cWpyGUSXAjjAcYwsK4iiGF7KweG97i1RJz1kwZhRoo6orU1JtBYnjzB\n"
      "c4+/sXmnHJk3mlPyL1xuIAt9sMeC7+vreRIF5wFBC0MCN5sbHwhNN1JzKbifNeP5\n"
      "ozpZdQFmkCo+neBiKR6HqIA+LMTMCMMuv2khGGuPHmtDze4GmEGZtYLyF8EQpa5Y\n"
      "jPuV6k2Cr/N3XxFpT3hRpt/3usU/Zb9wfKPtWpoznZ4/44c1p9rzFcZYrWkj3A+7\n"
      "TNBJE0GmP2fhXhP1D/XVfIW/h0yCJGEiV9Glm/uGOa3DXHlmbAcxSyCRraG+ZBkA\n"
      "7h4SeM6Y8l/7MBRpPCz6l8Y=\n"
      "-----END CERTIFICATE-----\n"; ///< Root certificate for io.adafruit.com

  /*!
  @brief  Establishes a connection with the wireless network.
  */
  void _connect() {

    if (WiFi.status() == WL_CONNECTED)
      return;

    if (strlen(_ssid) == 0) {
      _statusV2 = WS_SSID_INVALID;
    } else {
      WiFi.setAutoReconnect(false);
      _disconnect();
      delay(100);
      if (Ws->_isWiFiMultiV2 && _hiddenIdx < 0) {
        // multi network mode
        _wifiMulti.APlistClean();
        _wifiMulti.setAllowOpenAP(false);
        // add default network
        _wifiMulti.addAP(_ssid, _pass);
        // add array of alternative networks
        for (int i = 0; i < WS_MAX_ALT_WIFI_NETWORKS; i++) {
          if (strlen(Ws->_multiNetworksV2[i].ssid) > 0) {
            _wifiMulti.addAP(Ws->_multiNetworksV2[i].ssid,
                             Ws->_multiNetworksV2[i].pass);
          }
        }
        if (_wifiMulti.run(20 * ONE_SECOND_IN_MS) == WL_CONNECTED) {
          _statusV2 = WS_NET_CONNECTED;
        } else {
          _statusV2 = WS_NET_DISCONNECTED;
        }
      } else if (_hiddenIdx > 0) {
        // hidden alternative network found by check_valid_ssid(), WiFiMulti
        // can't see it
        WiFi.begin(Ws->_multiNetworksV2[_hiddenIdx - 1].ssid,
                   Ws->_multiNetworksV2[_hiddenIdx - 1].pass);
        _statusV2 = WS_NET_DISCONNECTED;
        Ws->_wdt->feed();
        delay(5 * ONE_SECOND_IN_MS);
      } else {
        // single network mode, or the hidden default network
        WiFi.begin(_ssid, _pass);
        _statusV2 = WS_NET_DISCONNECTED;
        Ws->_wdt->feed();
        delay(5 * ONE_SECOND_IN_MS);
      }
      Ws->_wdt->feed();
    }
  }

  /*!
      @brief  Disconnects from the wireless network.
      @param  wifi_off  If true, turns off WiFi radio. If false, keeps WiFi
                        driver initialized for quick reconnection.
      @return  True if disconnected from the network, False otherwise.
  */
  bool _disconnect(bool wifi_off = true) {
    // Wait up to 500ms for the link to drop so the core reaches STA.end()
    bool is_disconnected = WiFi.disconnect(wifi_off, false, 500);
    delay(500);
    return is_disconnected;
  }
};

#endif // ARDUINO_ARCH_ESP32_H
#endif // WS_WIFI_ESP32_H
