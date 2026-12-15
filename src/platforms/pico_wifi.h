/*!
 * @file pico_wifi.h
 *
 * This is a driver for using the Raspberry Pi Pico (RP2040)
 * network interface with Adafruit IO Wippersnapper.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2023 for Adafruit Industries.
 *
 * MIT license, all text here must be included in any redistribution.
 *
 */

#ifndef PICO_WIFI_H
#define PICO_WIFI_H

#if defined(ARDUINO_RASPBERRY_PI_PICO_W) ||                                    \
    defined(ARDUINO_RASPBERRY_PI_PICO_2W) || defined(PICO_CYW43_SUPPORTED)

// The WDT is fed throughout this wait, so it can be long: busy or slow APs
// can take 14-30 s to hand out a lease. joinAndWait() joins again when the
// link is up but no address arrives within 20 s, until this runs out.
#define PICO_CONNECT_TIMEOUT_MS 45000   /*!< Wait for an IP address (in ms) */
#define PICO_CONNECT_RETRY_DELAY_MS 100 /*!< delay time between retries. */

#include "wippersnapper.h"

#include "Adafruit_MQTT.h"
#include "Adafruit_MQTT_Client.h"
#include "Arduino.h"
#include <WiFiClient.h>
#include <WiFiClientSecure.h>
#if defined(PICO_CYW43_SUPPORTED)
#include <pico/cyw43_arch.h>
#endif
extern wippersnapper *Ws;

/*!
    @brief  Class for using the Raspberry Pi Pico network interface.
*/
class pico_wifi : public wippersnapper {

public:
  /*!
  @brief  Initializes the WipperSnapper class for RPi Pico.
  */
  pico_wifi() : wippersnapper() {
    _ssid = 0;
    _pass = 0;
  }

  /*!
  @brief  Destructor
  */
  ~pico_wifi() {
    disconnect();
    if (_mqtt_client_secure)
      delete _mqtt_client_secure;
    if (_mqtt_client_secure)
      delete _mqtt_client_secure;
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

    // Perform a network scan, CYW43 reports hidden networks with no SSID
    int n = scanNetworksFed();
    if (n <= 0) {
      // a hidden network may still answer the directed scan below
      WS_DEBUG_PRINTLN("No visible WiFi networks found!");
    }

    // Was the network within secrets.json found?
    for (int i = 0; i < n; ++i) {
      const char *scanSsid = WiFi.SSID(i);
      if (scanSsid == NULL || scanSsid[0] == '\0') {
        // hidden networks don't broadcast their SSID
        continue;
      }
      if (strcmp(_ssid, scanSsid) == 0) {
        WS_DEBUG_PRINT("SSID (");
        WS_DEBUG_PRINTVAR(_ssid);
        WS_DEBUG_PRINT(") found! RSSI: ");
        WS_DEBUG_PRINTLNVAR(WiFi.RSSI(i));
        return WS_SSID_SCAN_SSID_FOUND;
      }
      if (Ws->_isWiFiMultiV2) {
        // multi network mode
        for (int j = 0; j < WS_MAX_ALT_WIFI_NETWORKS; j++) {
          if (strlen(Ws->_multiNetworksV2[j].ssid) > 0 &&
              strcmp(Ws->_multiNetworksV2[j].ssid, scanSsid) == 0) {
            WS_DEBUG_PRINT("SSID (");
            WS_DEBUG_PRINTVAR(Ws->_multiNetworksV2[j].ssid);
            WS_DEBUG_PRINT(") found! RSSI: ");
            WS_DEBUG_PRINTLNVAR(WiFi.RSSI(i));
            return WS_SSID_SCAN_SSID_FOUND;
          }
        }
      }
    }

    // Print scan results to serial console
    WS_DEBUG_PRINTLN("WipperSnapper found these WiFi networks: ");
    for (int i = 0; i < n; ++i) {
      const char *scanSsid = WiFi.SSID(i);
      if (scanSsid == NULL || scanSsid[0] == '\0') {
        WS_DEBUG_PRINT("<hidden>");
      } else {
        WS_DEBUG_PRINTVAR(scanSsid);
      }
      WS_DEBUG_PRINT(" ");
      WS_DEBUG_PRINTVAR(WiFi.RSSI(i));
      WS_DEBUG_PRINTLN("dB");
    }

    // Hidden networks only reveal their SSID in reply to a directed probe.
    // Not gated on seeing a hidden network above, CYW43 support is unverified.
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
    if (_hiddenIdx >= 0)
      return WS_SSID_SCAN_SSID_FOUND;

    if (n <= 0) {
      WS_DEBUG_PRINTLN("ERROR: No WiFi networks found!");
      return WS_SSID_SCAN_NO_NETWORKS;
    }
    // User-set network not found
    WS_DEBUG_PRINTLN("ERROR: Your requested WiFi network was not found!");
    return WS_SSID_SCAN_SSID_NOT_FOUND;
  }

  /*!
  @brief   Sets the WiFi regulatory country from secrets.json.
  @note    arduino-pico only takes a country at build time (WIFICC), so
           this sends the "country" iovar the CYW43 driver itself sends
           when the radio powers on, then reads it back. The core never
           powers the radio off, so it holds until reset. Unset keeps
           the build-time default, which is RAM-only.
  */
  void set_wifi_country() {
#if defined(PICO_CYW43_SUPPORTED)
    if (strlen(Ws->_configV2.network_country) != 2)
      return;
    // The iovar needs the radio on, as scanNetworks() would do
    if ((cyw43_state.itf_state & (1 << CYW43_ITF_STA)) == 0)
      cyw43_arch_enable_sta_mode();

    // Layout matches cyw43_ll_wifi_on(): abbrev, revision (-1 = any), code
    uint32_t country = CYW43_COUNTRY(Ws->_configV2.network_country[0],
                                     Ws->_configV2.network_country[1], 0);
    uint32_t rev = (uint32_t)-1;
    uint8_t buf[20] = "country";
    memcpy(buf + 8, &country, 4);
    memcpy(buf + 12, &rev, 4);
    memcpy(buf + 16, &country, 4);
    if (cyw43_ioctl(&cyw43_state, CYW43_IOCTL_SET_VAR, sizeof(buf), buf,
                    CYW43_ITF_STA) != 0) {
      WS_DEBUG_PRINT("ERROR: Unable to set WiFi country: ");
      WS_DEBUG_PRINTLNVAR(Ws->_configV2.network_country);
      return;
    }
    delay(50); // the driver waits the same after setting it

    // Read back: char abbrev[4], int32 rev, char ccode[4]
    uint8_t readback[20] = "country";
    if (cyw43_ioctl(&cyw43_state, CYW43_IOCTL_GET_VAR, sizeof(readback),
                    readback, CYW43_ITF_STA) == 0) {
      char ccode[3] = {(char)readback[8], (char)readback[9], '\0'};
      int32_t ccrev;
      memcpy(&ccrev, readback + 4, 4);
      WS_DEBUG_PRINT("WiFi country set to: ");
      WS_DEBUG_PRINTVAR(ccode);
      WS_DEBUG_PRINT(" rev ");
      WS_DEBUG_PRINTLNVAR(ccrev);
    }
#endif
  }

  /*!
  @brief   Performs a directed scan (probe request) for a hidden network.
  @note    arduino-pico's scanNetworks() can't take an SSID, so this
           calls the CYW43 driver directly.
  @param   ssid
           The SSID of the hidden network to scan for.
  @returns True if an access point responded to `ssid`, False otherwise.
  */
  bool scan_hidden_ssid(const char *ssid) {
#if defined(PICO_CYW43_SUPPORTED)
    if (ssid == NULL || strlen(ssid) == 0)
      return false;

    WS_DEBUG_PRINT("Scanning for hidden WiFi network: ");
    WS_DEBUG_PRINTLNVAR(ssid);
    cyw43_wifi_scan_options_t scan_options;
    memset(&scan_options, 0, sizeof(scan_options));
    scan_options.ssid_len = strnlen(ssid, sizeof(scan_options.ssid));
    memcpy(scan_options.ssid, ssid, scan_options.ssid_len);
    _hiddenScan.ssid = ssid;
    _hiddenScan.ssid_len = scan_options.ssid_len;
    _hiddenScan.found = false;
    Ws->_wdt->feed();
    if (cyw43_wifi_scan(&cyw43_state, &scan_options, &_hiddenScan,
                        _hiddenScanCB) != 0) {
      return false;
    }
    uint32_t start = millis();
    while (cyw43_wifi_scan_active(&cyw43_state) &&
           millis() - start < TEN_SECONDS_IN_MS) {
      // RP2040/RP2350 hardware WDT maxes out at ~8.3s
      Ws->_wdt->feed();
      delay(10);
    }
    Ws->_wdt->feed();
    if (_hiddenScan.found) {
      WS_DEBUG_PRINT("Found hidden WiFi network on ch");
      WS_DEBUG_PRINTLNVAR(_hiddenScan.channel);
    }
    return _hiddenScan.found;
#else
    (void)ssid;
    return false;
#endif
  }

  /*!
  @brief  Sets the RPi Pico's unique client identifier
  @note   On RPi Pico, the UID is the MAC address.
  */
  void getMacAddr() {
    uint8_t mac[6] = {0};
    WiFi.macAddress(mac);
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
    // TLS is only used on the secure port (8883); any other port is plain MQTT.
    if (Ws->_configV2.io_port == 8883) {
      _mqtt_client_secure = new WiFiClientSecure();
      if (strcmp(Ws->_configV2.aio_url, "io.adafruit.com") == 0) {
        // Production: validate against the pinned root CA
        _mqtt_client_secure->setCACert(_aio_root_ca_prod);
      } else {
        // Staging or a custom broker: TLS without certificate validation
        _mqtt_client_secure->setInsecure();
      }
      Ws->_mqttV2 = new Adafruit_MQTT_Client(
          _mqtt_client_secure, Ws->_configV2.aio_url, Ws->_configV2.io_port,
          clientID, Ws->_configV2.aio_user, Ws->_configV2.aio_key,
          WS_MQTT_BUFFER_SZ);
    } else {
      _mqtt_client_insecure = new WiFiClient();
      Ws->_mqttV2 = new Adafruit_MQTT_Client(
          _mqtt_client_insecure, Ws->_configV2.aio_url, Ws->_configV2.io_port,
          clientID, Ws->_configV2.aio_user, Ws->_configV2.aio_key,
          WS_MQTT_BUFFER_SZ);
    }
  }

  /*!
  @brief  Returns the network status of an RPi Pico.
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
  @return Pico
  */
  const char *connectionType() { return "PICO_CYW43"; }

protected:
  const char *_ssid; ///< WiFi SSID
  const char *_pass; ///< WiFi password
  WiFiClient
      *_mqtt_client_insecure; ///< Pointer to an insecure WiFi client object
  WiFiClientSecure
      *_mqtt_client_secure; ///< Pointer to a secure WiFi client object
  int8_t _hiddenIdx = -1;   ///< Hidden network found by a directed scan: -1
                            ///< none, 0 `_ssid`, n `_multiNetworksV2[n-1]`

#if defined(PICO_CYW43_SUPPORTED)
  /** Directed scan state, written from the CYW43 scan callback */
  struct {
    const char *ssid;          ///< SSID being scanned for
    size_t ssid_len;           ///< Length of `ssid`
    volatile bool found;       ///< True once an AP answered to `ssid`
    volatile uint16_t channel; ///< Channel of the AP that answered
  } _hiddenScan = {};

  /*!
  @brief  CYW43 scan callback, matches results against `_hiddenScan.ssid`.
  @param  env
          Pointer to `_hiddenScan`.
  @param  result
          A single scan result from the CYW43 driver.
  @return 0, to keep scanning.
  */
  static int _hiddenScanCB(void *env, const cyw43_ev_scan_result_t *result) {
    auto *scan = (decltype(_hiddenScan) *)env;
    if (result && result->ssid_len == scan->ssid_len &&
        memcmp(result->ssid, scan->ssid, scan->ssid_len) == 0) {
      scan->found = true;
      scan->channel = result->channel;
    }
    return 0;
  }
#endif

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
  @brief  Waits for the network started by WiFi.beginNoBlock() to hand out
          an IP address, feeding the WDT while it polls.
  @note   On arduino-pico up to at least 6.5.0, beginNoBlock() returns as
          soon as the join starts and DHCP's first DISCOVER is lost, so the
          address can take lwIP's DHCP backoff (2, 4, 8, 16 s) to arrive.
          Don't use WiFi.begin() or WiFiMulti::run(): they wait for it
          without feeding the WDT, and the RP2040/RP2350 hardware WDT tops
          out at ~8.4 s/~16.8 s whatever WS_TIMEOUT_WDT asks for.
  @param  beginResult
          The value WiFi.beginNoBlock() returned.
  @param  timeoutMs
          How long to wait for the address.
  @return 1 once connected, 0 if no address arrived within timeoutMs while
          the link stayed up, -1 if the join failed, the link dropped or
          the interface stopped.
  */
  int waitForConnection(int beginResult, uint32_t timeoutMs) {
    Ws->_wdt->feed();
    // beginNoBlock() returns WL_IDLE_STATUS when the join failed
    if (beginResult != WL_CONNECTED && beginResult != WL_DISCONNECTED)
      return -1;
    uint32_t waitStart = millis();
    uint32_t linkLostAt = 0;
    while (millis() - waitStart < timeoutMs) {
      int status = WiFi.status();
      if (status == WL_CONNECTED)
        return 1;
      if (status != WL_DISCONNECTED)
        return -1; // the interface stopped
#if defined(PICO_CYW43_SUPPORTED)
      // Don't wait out DHCP if the join was lost
      if (cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) !=
          CYW43_LINK_JOIN) {
        if (linkLostAt == 0)
          linkLostAt = millis() | 1;
        else if (millis() - linkLostAt > ONE_SECOND_IN_MS)
          return -1;
      } else {
        linkLostAt = 0;
      }
#endif
      WS_DELAY_WITH_WDT(PICO_CONNECT_RETRY_DELAY_MS);
    }
    return 0;
  }

  /*!
  @brief  Scans for WiFi networks, feeding the WDT while the scan runs.
  @note   WiFi.scanNetworks() waits up to 10 s for the scan without feeding
          the WDT, longer than the RP2040's ~8.4 s hardware WDT.
  @return Number of networks found, 0 if none or the scan failed.
  */
  int scanNetworksFed() {
    Ws->_wdt->feed();
    if (WiFi.scanNetworks(true) == 0)
      return 0; // the scan didn't start
    uint32_t scanStart = millis();
    int n;
    while ((n = WiFi.scanComplete()) < 0 &&
           millis() - scanStart < TEN_SECONDS_IN_MS) {
      WS_DELAY_WITH_WDT(10);
    }
    Ws->_wdt->feed();
    return n < 0 ? 0 : n;
  }

  /*!
  @brief  Joins a network and waits for its IP address.
  @note   On arduino-pico 6.5.0, WiFi.beginNoBlock() returns as soon as the
          join has started. Its CYW43::begin() has a last-attempt wait with no
          timeout, reached only if the join's AUTH event arrives between the
          join starting and its first check; it can't feed the WDT, and only
          arduino-pico can bound it.
  @param  ssid
          The network's SSID.
  @param  pass
          The network's password, NULL for an open network.
  @note   If the link is up but no address arrives within 20 s, joins
          again: on a bench router a stuck connect that waited 45 s got an
          address 3-5 s after a fresh join. Gives up after
          PICO_CONNECT_TIMEOUT_MS in all, or at once if the join fails.
  @param  bssid
          The access point to join, NULL for any with this SSID.
  @return True once connected, False otherwise.
  */
  bool joinAndWait(const char *ssid, const char *pass,
                   const uint8_t *bssid = NULL) {
    WS_DEBUG_PRINT("[wifi] Joining ");
    WS_DEBUG_PRINTVAR(ssid);
    WS_DEBUG_PRINT(" via ");
    printBssid(bssid);
    WS_DEBUG_PRINTLN("");
    // Join again when the link is up but no address arrives in this long
    const uint32_t rejoinAfterMs = 20 * ONE_SECOND_IN_MS;
    uint32_t joinStart = millis();
    int result = 0;
    bool firstJoin = true;
    while (result == 0) {
      uint32_t elapsed = millis() - joinStart;
      if (elapsed >= PICO_CONNECT_TIMEOUT_MS)
        break;
      if (!firstJoin) {
        WS_DEBUG_PRINT("[wifi] No IP address after ");
        WS_DEBUG_PRINTVAR(elapsed);
        WS_DEBUG_PRINTLN(" ms, joining again");
      }
      firstJoin = false;
      uint32_t left = PICO_CONNECT_TIMEOUT_MS - elapsed;
      Ws->_wdt->feed();
      int beginResult = WiFi.beginNoBlock(ssid, pass, bssid);
      result = waitForConnection(beginResult,
                                 left < rejoinAfterMs ? left : rejoinAfterMs);
    }
    bool connected = (result == 1);
    WS_DEBUG_PRINT(connected ? "[wifi] Got an IP address after "
                             : "[wifi] No IP address after ");
    WS_DEBUG_PRINTVAR(millis() - joinStart);
    if (connected) {
      // The access point actually joined, also when any one was allowed
      uint8_t joined[6] = {0};
      WiFi.BSSID(joined);
      WS_DEBUG_PRINT(" ms via ");
      printBssid(joined);
      WS_DEBUG_PRINT(" ch ");
      WS_DEBUG_PRINTVAR(WiFi.channel());
      WS_DEBUG_PRINT(", RSSI ");
      WS_DEBUG_PRINTLNVAR(WiFi.RSSI());
    } else {
      WS_DEBUG_PRINTLN(" ms");
    }
    return connected;
  }

  /*!
  @brief  Prints an access point's BSSID to the debug output.
  @param  bssid
          The BSSID (6 bytes), NULL for "any access point".
  */
  void printBssid(const uint8_t *bssid) {
#ifdef WS_DEBUG
    if (bssid == NULL) {
      WS_DEBUG_PRINT("any access point");
      return;
    }
    char buf[18];
    snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X", bssid[0],
             bssid[1], bssid[2], bssid[3], bssid[4], bssid[5]);
    WS_DEBUG_PRINTVAR(buf);
#else
    (void)bssid;
#endif
  }

  /*!
  @brief  Connects to the strongest configured access point in range, then
          the next strongest on failure, including other access points with
          the same SSID. Replaces WiFiMulti::run(), which waits for the
          connection past the hardware WDT period without feeding it.
  @return True if connected, False if no configured network connected.
  */
  bool connectStrongest() {
    /** An access point from the scan with a configured SSID */
    struct {
      int8_t cred;      ///< 0 default network, k _multiNetworksV2[k-1]
      int32_t rssi;     ///< Signal strength
      uint8_t bssid[6]; ///< Access point MAC address
      uint8_t channel;  ///< WiFi channel
    } aps[8];           // strongest first
    const int maxAps = sizeof(aps) / sizeof(aps[0]);
    int nAps = 0;

    // Copy the matches out first, a join may clear the scan results
    int n = scanNetworksFed();
    for (int i = 0; i < n; i++) {
      const char *scanSsid = WiFi.SSID(i);
      if (scanSsid == NULL || scanSsid[0] == '\0')
        continue; // hidden networks don't broadcast their SSID
      int cred = -1;
      for (int k = 0; k <= WS_MAX_ALT_WIFI_NETWORKS && cred < 0; k++) {
        const char *ssid = (k == 0) ? _ssid : Ws->_multiNetworksV2[k - 1].ssid;
        if (strlen(ssid) > 0 && strcmp(ssid, scanSsid) == 0)
          cred = k;
      }
      if (cred < 0)
        continue;
      // Insert by RSSI, dropping the weakest when full
      int32_t rssi = WiFi.RSSI(i);
      int pos = nAps;
      while (pos > 0 && aps[pos - 1].rssi < rssi)
        pos--;
      if (pos >= maxAps)
        continue;
      if (nAps < maxAps)
        nAps++;
      for (int j = nAps - 1; j > pos; j--)
        aps[j] = aps[j - 1];
      aps[pos].cred = cred;
      aps[pos].rssi = rssi;
      WiFi.BSSID(i, aps[pos].bssid);
      aps[pos].channel = WiFi.channel(i);
    }

    WS_DEBUG_PRINT("[wifi] Configured access points in range: ");
    WS_DEBUG_PRINTLNVAR(nAps);
    for (int i = 0; i < nAps; i++) {
      WS_DEBUG_PRINT("[wifi]   ");
      printBssid(aps[i].bssid);
      WS_DEBUG_PRINT(" ch ");
      WS_DEBUG_PRINTVAR(aps[i].channel);
      WS_DEBUG_PRINT(" RSSI ");
      WS_DEBUG_PRINTVAR(aps[i].rssi);
      WS_DEBUG_PRINT(" ");
      WS_DEBUG_PRINTLNVAR((aps[i].cred == 0)
                              ? _ssid
                              : Ws->_multiNetworksV2[aps[i].cred - 1].ssid);
    }

    for (int i = 0; i < nAps; i++) {
      const char *ssid = (aps[i].cred == 0)
                             ? _ssid
                             : Ws->_multiNetworksV2[aps[i].cred - 1].ssid;
      const char *pass = (aps[i].cred == 0)
                             ? _pass
                             : Ws->_multiNetworksV2[aps[i].cred - 1].pass;
      if (joinAndWait(ssid, pass, aps[i].bssid))
        return true;
    }
    return false;
  }

  /*!
  @brief  Establishes a connection with the wireless network.
  */
  void _connect() {

    if (WiFi.status() == WL_CONNECTED)
      return;

    WiFi.mode(WIFI_STA);
    Ws->_wdt->feed();
    // Not the DHCP wait (that's PICO_CONNECT_TIMEOUT_MS, WDT-fed). This only
    // bounds the waits that can't feed the WDT: the CYW43 join retries inside
    // beginNoBlock() and WiFi.hostByName(), so keep it well under the RP2040's
    // ~8.4 s hardware WDT
    WiFi.setTimeout(5 * ONE_SECOND_IN_MS);
    Ws->_wdt->feed();

    if (strlen(_ssid) == 0) {
      _statusV2 = WS_SSID_INVALID;
    } else {
      _disconnect();
      if (Ws->_isWiFiMultiV2 && _hiddenIdx < 0) {
        // multi network mode
        if (connectStrongest()) {
          _statusV2 = WS_NET_CONNECTED;
          return;
        }
      } else {
        bool connected;
        if (_hiddenIdx > 0) {
          // hidden alternative network found by check_valid_ssid(), a scan
          // can't see it
          connected = joinAndWait(Ws->_multiNetworksV2[_hiddenIdx - 1].ssid,
                                  Ws->_multiNetworksV2[_hiddenIdx - 1].pass);
        } else {
          // single network mode, or the hidden default network
          connected = joinAndWait(_ssid, _pass);
        }
        if (connected) {
          _statusV2 = WS_NET_CONNECTED;
          return;
        }
      }
      _statusV2 = WS_NET_DISCONNECTED;
    }
  }

  /*!
      @brief  Disconnects from the wireless network.
      @param  wifi_off  Unused on this platform.
      @return  True if disconnected from the network, False otherwise.
  */
  bool _disconnect(bool wifi_off = true) {
    (void)wifi_off;
    Ws->_wdt->feed();
    WiFi.disconnect();
    // let the CYW43 send the deauth before a sleep or a new join
    WS_DELAY_WITH_WDT(500);
    // disconnect() always returns WL_DISCONNECTED, check the link status
    return WiFi.status() != WL_CONNECTED;
  }
};

#endif // RASPBERRY_PI_PICO_W
#endif // PICO_WIFI_H