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

ProvisioningError convertJsonErrorToProvisioningError(DeserializationError error) {
  switch (error.code()) {
  case DeserializationError::Ok:
    return ProvisioningError::None;
  case DeserializationError::EmptyInput:
    return ProvisioningError::JsonEmptyInput;
  case DeserializationError::IncompleteInput:
    return ProvisioningError::JsonIncompleteInput;
  case DeserializationError::NoMemory:
    return ProvisioningError::JsonNoMemory;
  case DeserializationError::TooDeep:
    return ProvisioningError::JsonTooDeep;
  default:
    return ProvisioningError::InvalidJson;
  }
}

String provisioningErrorMessage(ProvisioningError error) {
  const char *jsonError = nullptr;
  switch (error) {
  case ProvisioningError::None:
    return "";
  case ProvisioningError::FileMissing:
    return "Failed to find secrets.json!";
  case ProvisioningError::FileOpenFailed:
    return "Failed to open secrets.json for reading!";
  case ProvisioningError::JsonEmptyInput:
    jsonError = "EmptyInput";
    break;
  case ProvisioningError::JsonIncompleteInput:
    jsonError = "IncompleteInput";
    break;
  case ProvisioningError::InvalidJson:
    jsonError = "InvalidInput";
    break;
  case ProvisioningError::JsonNoMemory:
    jsonError = "NoMemory";
    break;
  case ProvisioningError::JsonTooDeep:
    jsonError = "TooDeep";
    break;
  case ProvisioningError::MissingNetwork:
    return "Could not find network_type_wifi in secrets.json!";
  case ProvisioningError::EmptyAlternativeNetworks:
    return "No alternative network entries found under "
           "network_type_wifi.alternative_networks in secrets.json!";
  case ProvisioningError::InvalidAlternativeNetworks:
    return "Unrecognised value type for "
           "network_type_wifi.alternative_networks in secrets.json!";
  case ProvisioningError::InvalidIoCredentials:
    return "Invalid IO credentials in secrets.json; set io_username and io_key.";
  case ProvisioningError::InvalidNetworkCredentials:
    return "Invalid WiFi credentials in secrets.json; set network_ssid and "
           "network_password.";
  default:
    return "Unknown provisioning error.";
  }
  return String("Unable to parse secrets.json: ") + jsonError;
}

/*!
    @brief    Formats a provisioning error message with a given prefix.
    @param    prefix
                Prefix to prepend to the message (e.g., "ERROR: ").
    @param    text
                Original message text.
    @returns  Formatted message string.
*/
String formatProvisioningError(const char *prefix, const String &text) {
  String message = text;
  message.trim();
  if (message.startsWith("ERROR: "))
    message.remove(0, 7);
  else if (message.startsWith("WARNING: "))
    message.remove(0, 9);
  else if (message.startsWith("FATAL ERROR: "))
    message.remove(0, 13);
  return String(prefix) + message;
}

/*!
    @brief    Logs a warning message to the serial console.
    @param    message
                Warning message to print.
*/
void warnViaSerial(const String &message) {
  if (!message.length())
    return;
  String line = formatProvisioningError("WARNING: ", message);
  WS_DEBUG_PRINTLNVAR(line.c_str());
}

/*!
    @brief    Halts execution and logs an error message to the serial console.
    @param    message
                Error message to print.
    @param    status
                LED status to display before halting.
*/
void haltWithSerialError(const String &message, ws_led_status_t status) {
  statusLEDSolid(status);
  String line = formatProvisioningError("ERROR: ", message);
  for (;;) {
    WS_DEBUG_PRINTLNVAR(line.c_str());
    delay(5 * ONE_SECOND_IN_MS);
    yield();
  }
}

/*!
    @brief    Reads the SD CS pin from the config.json file.
*/
void Provisioning::getSdCsPinFromConfigFile() {
  Ws->pin_sd_cs = 255;
  ProvisioningError error = readJson("/config.json", Ws->_config_doc);
  if (error != ProvisioningError::None) {
    Ws->_config_doc.clear();
    return;
  }
  Ws->pin_sd_cs = Ws->_config_doc["exportedFromDevice"]["sd_cs_pin"] | 255;
}

/*!
    @brief    Parses the secrets.json file and populates the internal configuration.
    @returns  ProvisioningError indicating success or failure.
*/
ProvisioningError Provisioning::parseSecretsFile() {
  JsonDocument doc;
  ProvisioningError error = readJson("/secrets.json", doc);
  if (error != ProvisioningError::None)
    return error;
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
        return ProvisioningError::EmptyAlternativeNetworks;
      }
      // check if over 3, warn user and take first three
      for (size_t i = 0; i < altNetworkCount; i++) {
        if (i >= WS_MAX_ALT_WIFI_NETWORKS) {
          String msg = String("WARNING: More than 3 networks in secrets.json, "
                              "only the first 3 will be used. Not using ") +
                       (altnetworks[i]["network_ssid"] | "") + "\n";
          reportWarning(msg);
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
      return ProvisioningError::InvalidAlternativeNetworks;
    }
  } else {
    return ProvisioningError::MissingNetwork;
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
    reportWarning(msg);
  }

  // Validate the config struct is not filled with default values
  if (strcmp(Ws->_configV2.aio_user, "YOUR_IO_USERNAME_HERE") == 0 ||
      strcmp(Ws->_configV2.aio_key, "YOUR_IO_KEY_HERE") == 0) {
    return ProvisioningError::InvalidIoCredentials;
  }

  if (strcmp(Ws->_configV2.network.ssid, "YOUR_WIFI_SSID_HERE") == 0 ||
      strcmp(Ws->_configV2.network.pass, "YOUR_WIFI_PASS_HERE") == 0) {
    return ProvisioningError::InvalidNetworkCredentials;
  }

  return ProvisioningError::None;
}
