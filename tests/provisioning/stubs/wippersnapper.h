#pragma once
#include "provisioning/ConfigJson.h"
#include <string>
#include <vector>
#define WS_MAX_ALT_WIFI_NETWORKS 3
#define ONE_SECOND_IN_MS 1000
extern std::vector<std::string> serialLines;
#define WS_DEBUG_PRINT(x) ((void)0)
#define WS_DEBUG_PRINTVAR(x) ((void)0)
#define WS_DEBUG_PRINTLN(x) ((void)0)
#define WS_DEBUG_PRINTLNVAR(x) ((void)0)
// Capture variable diagnostics while allowing numeric debug fields.
void capture(const char *s);
template <class T> void capture(T) {}
#undef WS_DEBUG_PRINTLNVAR
#define WS_DEBUG_PRINTLNVAR(x) capture(x)
struct wippersnapper {
  secretsConfig _configV2{};
  networkConfig _multiNetworksV2[WS_MAX_ALT_WIFI_NETWORKS]{};
  bool _isWiFiMultiV2 = false;
  unsigned char pin_sd_cs = 255;
  JsonDocument _config_doc;
};
extern wippersnapper *Ws;
