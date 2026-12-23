/*!
 * @file provisioning.cpp
 *
 * WipperSnapper shared provisioning
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2024 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#include "provisioning.h"
#include "wippersnapper.h"

namespace {
String diagnostic(const char *prefix, String message) {
  message.trim();
  if (message.startsWith("ERROR: "))
    message.remove(0, 7);
  else if (message.startsWith("WARNING: "))
    message.remove(0, 9);
  else if (message.startsWith("FATAL ERROR: "))
    message.remove(0, 13);
  return String(prefix) + message;
}
} // namespace

void provisioningWarning(filesystemAdapter &adapter, const String &message) {
  String line = diagnostic("WARNING: ", message);
  adapter.appendDiagnostic(line.c_str());
  WS_DEBUG_PRINTLNVAR(line.c_str());
}

[[noreturn]] void provisioningHalt(filesystemAdapter &adapter,
                                   const String &message,
                                   ws_led_status_t status) {
  adapter.prepareForHalt();
  statusLEDSolid(status);
  String line = diagnostic("ERROR: ", message);
  adapter.appendDiagnostic(line.c_str());
  for (;;) {
    WS_DEBUG_PRINTLNVAR(line.c_str());
    delay(5 * ONE_SECOND_IN_MS);
    yield();
  }
}

void Provisioning::getSdCsPin() {
  Ws->pin_sd_cs = 255;
  JsonReadResult result = _adapter.readJson("/config.json", Ws->_config_doc);
  if (result.status != JsonReadStatus::Ok) {
    Ws->_config_doc.clear();
    return;
  }
  Ws->pin_sd_cs = Ws->_config_doc["exportedFromDevice"]["sd_cs_pin"] | 255;
}

void Provisioning::parseSecrets() {
  JsonDocument doc;
  JsonReadResult result = _adapter.readJson("/secrets.json", doc);
  if (result.status == JsonReadStatus::Missing)
    provisioningHalt(
        _adapter,
        "No secrets.json found on filesystem - did you upload credentials?");
  if (result.status == JsonReadStatus::OpenFailed)
    provisioningHalt(_adapter, "Could not open secrets.json file for reading!");
  if (result.status == JsonReadStatus::InvalidJson)
    provisioningHalt(_adapter, String("Unable to parse secrets.json: ") +
                                   result.error.c_str());
  Ws->_isWiFiMultiV2 = false;
  memset(Ws->_multiNetworksV2, 0, sizeof(Ws->_multiNetworksV2));
  if (doc.containsKey("network_type_wifi")) {
    // set default network config
    convertFromJson(doc["network_type_wifi"], Ws->_configV2.network);

    if (!doc["network_type_wifi"].containsKey("alternative_networks")) {
      // do nothing extra, we already have the only network
      WS_DEBUG_PRINTLN("Found single wifi network in secrets.json");

    } else if (doc["network_type_wifi"]["alternative_networks"]
                   .is<JsonArray>()) {

      WS_DEBUG_PRINTLN("Found multiple wifi networks in secrets.json");
      // Parse network credentials from array in secrets
      JsonArray altnetworks = doc["network_type_wifi"]["alternative_networks"];
      size_t altNetworkCount = altnetworks.size();
      WS_DEBUG_PRINT("Network count: ");
      WS_DEBUG_PRINTLNVAR(altNetworkCount);
      if (altNetworkCount == 0) {
        provisioningHalt(
            _adapter,
            "ERROR: No alternative network entries found under "
            "network_type_wifi.alternative_networks in secrets.json!");
      }
      // check if over 3, warn user and take first three
      for (size_t i = 0; i < altNetworkCount; i++) {
        if (i >= WS_MAX_ALT_WIFI_NETWORKS) {
          String msg = String("WARNING: More than 3 networks in secrets.json, "
                              "only the first 3 will be used. Not using ") +
                       (altnetworks[i]["network_ssid"] | "") + "\n";
          provisioningWarning(_adapter, msg);
          break;
        }
        convertFromJson(altnetworks[i], Ws->_multiNetworksV2[i]);
        WS_DEBUG_PRINT("Added SSID: ");
        WS_DEBUG_PRINTLNVAR(Ws->_multiNetworksV2[i].ssid);
        WS_DEBUG_PRINT("PASS: (");
        WS_DEBUG_PRINTVAR(strlen(Ws->_multiNetworksV2[i].pass));
        WS_DEBUG_PRINTLN(" chars)");
      }
      Ws->_isWiFiMultiV2 = true;
    } else {
      provisioningHalt(
          _adapter, "ERROR: Unrecognised value type for "
                    "network_type_wifi.alternative_networks in secrets.json!");
    }
  } else {
    provisioningHalt(
        _adapter, "ERROR: Could not find network_type_wifi in secrets.json!");
  }

  // Extract a config struct from the JSON document
  Ws->_configV2 = doc.as<secretsConfig>();

  // Parse the optional WiFi country, an invalid one is ignored
  JsonVariantConst country = doc["network_type_wifi"]["network_country"];
  // TODO: if the v1 write-only-if-changed boot file
  // (adafruit/Adafruit_Wippersnapper_Arduino#656) comes to v2, warnings
  // must be part of the content it compares, not appended each boot
  if (!parseCountryCode(country, Ws->_configV2.network_country)) {
    String msg =
        String("WARNING: network_country in secrets.json must be a "
               "two letter ISO 3166 code, such as \"GB\". Ignoring: ") +
        (country | "(not a string)") + "\n";
    provisioningWarning(_adapter, msg);
  }

  // Validate the config struct is not filled with default values
  if (strcmp(Ws->_configV2.aio_user, "YOUR_IO_USERNAME_HERE") == 0 ||
      strcmp(Ws->_configV2.aio_key, "YOUR_IO_KEY_HERE") == 0) {
    provisioningHalt(
        _adapter,
        "ERROR: Invalid IO credentials in secrets.json! TO FIX: Please change "
        "io_username and io_key to match your Adafruit IO credentials!\n");
  }

  if (strcmp(Ws->_configV2.network.ssid, "YOUR_WIFI_SSID_HERE") == 0 ||
      strcmp(Ws->_configV2.network.pass, "YOUR_WIFI_PASS_HERE") == 0) {
    provisioningHalt(_adapter,
                     "ERROR: Invalid network credentials in secrets.json! TO "
                     "FIX: Please change network_ssid and network_password to "
                     "match your Adafruit IO credentials!\n");
  }

  _adapter.secretsComplete();
}
