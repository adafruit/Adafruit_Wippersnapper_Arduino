#include "provisioning/littlefs/WipperSnapper_LittleFS.h"
#include "provisioning/provisioning.h"
#include "wippersnapper.h"
#include <cassert>
#include <iostream>
LittleFSState fsState;
LittleFSClass LittleFS;

wippersnapper state;
wippersnapper *Ws = &state;
std::vector<std::string> serialLines;
std::vector<unsigned long> delays;
std::vector<std::string> events;
ws_led_status_t led;
struct Halt {};
void capture(const char *s) {
  events.emplace_back("serial");
  serialLines.emplace_back(s);
}
void statusLEDSolid(ws_led_status_t s) {
  events.emplace_back("led");
  led = s;
}
void delay(unsigned long ms) {
  delays.push_back(ms);
  if (delays.size() == 2)
    throw Halt{}; // observe two iterations, then stop
}
void yield() {}
struct Fake : Provisioning {
  std::string input;
  std::vector<std::string> warnings;
  void reportWarning(const String &message) override {
    warnings.emplace_back(message.c_str());
    warnViaSerial(message);
  }
  ProvisioningError readError = ProvisioningError::None;
  ProvisioningError readJson(const char *, JsonDocument &doc) override {
    doc.clear();
    if (readError != ProvisioningError::None)
      return readError;
    auto error = deserializeJson(doc, input);
    if (error)
      doc.clear();
    return convertJsonErrorToProvisioningError(error);
  }
};
std::string valid =
    R"({"io_username":"tester","io_key":"private-key","network_type_wifi":{"network_ssid":"test","network_password":"private-pass"}})";
void reset() {
  serialLines.clear();
  delays.clear();
  events.clear();
}
void expectError(Fake &f, ProvisioningError expected) {
  reset();
  auto result = f.parseSecretsFile();
  assert(result == expected);
  assert(delays.empty());
  assert(std::string(provisioningErrorMessage(result).c_str())
             .find("private-key") == std::string::npos);
  assert(std::string(provisioningErrorMessage(result).c_str())
             .find("private-pass") == std::string::npos);
  for (auto &line : serialLines) {
    assert(line.find("private-key") == std::string::npos);
    assert(line.find("private-pass") == std::string::npos);
    assert(line.find("ERROR: ") != 0);
  }
}
struct TrackingAllocator : ArduinoJson::Allocator {
  int live = 0;
  void *allocate(size_t n) override {
    void *p = malloc(n);
    if (p)
      ++live;
    return p;
  }
  void deallocate(void *p) override {
    if (p)
      --live;
    free(p);
  }
  void *reallocate(void *p, size_t n) override {
    bool fresh = p == nullptr;
    void *result = realloc(p, n);
    if (result && fresh)
      ++live;
    return result;
  }
};
void checkHandoffRelease() {
  TrackingAllocator allocator;
  JsonDocument handoff(&allocator);
  deserializeJson(handoff, R"({"exportedFromDevice":{"sd_cs_pin":10}})");
  int live = allocator.live;
  assert(live > 0);
  {
    JsonDocument consumed;
    swap(consumed, handoff);
    assert(handoff.isNull() && allocator.live == live);
    assert(consumed["exportedFromDevice"]["sd_cs_pin"] == 10);
  }
  assert(allocator.live == 0);
  deserializeJson(handoff, "{}");
  handoff.clear();
}
struct TestLittleFS : WipperSnapper_LittleFS {
  using WipperSnapper_LittleFS::readJson;
};
void checkLittleFS() {
  JsonDocument doc;
  {
    TestLittleFS adapter;
    fsState.contents = R"({"value":42})";
    assert(adapter.readJson("/config.json", doc) == ProvisioningError::None);
    assert(doc["value"] == 42 && fsState.closes == 1);
    fsState.contents = R"({"value":42,)";
    assert(adapter.readJson("/config.json", doc) ==
           ProvisioningError::JsonIncompleteInput);
    assert(doc.isNull() && fsState.closes == 2);
    fsState.present = false;
    assert(adapter.readJson("/config.json", doc) ==
           ProvisioningError::FileMissing);
    fsState.present = true;
    fsState.readable = false;
    assert(adapter.readJson("/config.json", doc) ==
           ProvisioningError::FileOpenFailed);
  }
  assert(fsState.mounts == 1 && fsState.unmounts == 1);
}
int main() {
  checkLittleFS();
  checkHandoffRelease();
  Fake f;
  f.input = valid;
  assert(f.parseSecretsFile() == ProvisioningError::None);
  assert(!state._isWiFiMultiV2);
  for (auto error :
       {ProvisioningError::FileMissing, ProvisioningError::FileOpenFailed,
        ProvisioningError::JsonNoMemory}) {
    Fake bad;
    bad.input = valid;
    bad.readError = error;
    expectError(bad, error);
  }
  assert(convertJsonErrorToProvisioningError(DeserializationError::NoMemory) ==
         ProvisioningError::JsonNoMemory);
  struct InvalidSecrets {
    const char *input;
    ProvisioningError expected;
  };
  for (
      auto failure :
      {InvalidSecrets{"", ProvisioningError::JsonEmptyInput},
       InvalidSecrets{"{", ProvisioningError::JsonIncompleteInput},
       InvalidSecrets{"!", ProvisioningError::InvalidJson},
       InvalidSecrets{"{}", ProvisioningError::MissingNetwork},
       InvalidSecrets{R"({"network_type_wifi":{}})",
                      ProvisioningError::InvalidIoCredentials},
       InvalidSecrets{
           R"({"io_username":"u","io_key":"k","network_type_wifi":{"network_ssid":"YOUR_WIFI_SSID_HERE"}})",
           ProvisioningError::InvalidNetworkCredentials}}) {
    Fake bad;
    bad.input = failure.input;
    expectError(bad, failure.expected);
  }
  Fake tooDeep;
  tooDeep.input = std::string(12, '[') + "0" + std::string(12, ']');
  expectError(tooDeep, ProvisioningError::JsonTooDeep);
  assert(std::string(provisioningErrorMessage(ProvisioningError::JsonNoMemory)
                         .c_str()) == "Unable to parse secrets.json: NoMemory");
  for (const char *alternatives : {"[]", "false", "null", "{}"}) {
    JsonDocument doc;
    deserializeJson(doc, valid);
    JsonDocument alt;
    deserializeJson(alt, alternatives);
    doc["network_type_wifi"]["alternative_networks"].set(alt);
    Fake bad;
    serializeJson(doc, bad.input);
    expectError(bad, std::string(alternatives) == "[]"
                         ? ProvisioningError::EmptyAlternativeNetworks
                         : ProvisioningError::InvalidAlternativeNetworks);
  }
  for (int count : {1, 3, 4, 128}) {
    JsonDocument doc;
    deserializeJson(doc, valid);
    auto arr = doc["network_type_wifi"]["alternative_networks"].to<JsonArray>();
    for (int i = 0; i < count; ++i)
      arr.add<JsonObject>()["network_ssid"] = std::to_string(i);
    Fake multi;
    serializeJson(doc, multi.input);
    auto result = multi.parseSecretsFile();
    assert(state._isWiFiMultiV2 && result == ProvisioningError::None);
    assert(std::string(state._multiNetworksV2[0].ssid) == "0");
    assert(multi.warnings.size() == (count > 3 ? 1u : 0u));
  }
  for (const char *country : {"gb", "USA"}) {
    JsonDocument doc;
    deserializeJson(doc, valid);
    doc["network_type_wifi"]["network_country"] = country;
    Fake cc;
    serializeJson(doc, cc.input);
    auto result = cc.parseSecretsFile();
    assert(std::string(state._configV2.network_country) ==
           (std::string(country) == "gb" ? "GB" : ""));
    assert(result == ProvisioningError::None);
    assert(cc.warnings.size() == (std::string(country) == "USA" ? 1u : 0u));
  }
  Fake pin;
  pin.input = R"({"exportedFromDevice":{"sd_cs_pin":10}})";
  pin.getSdCsPinFromConfigFile();
  assert(state.pin_sd_cs == 10 && !state._config_doc.isNull());
  pin.readError = ProvisioningError::JsonIncompleteInput;
  pin.getSdCsPinFromConfigFile();
  assert(state.pin_sd_cs == 255 && state._config_doc.isNull());
  reset();
  warnViaSerial("");
  assert(serialLines.empty());
  warnViaSerial("WARNING: sample\n");
  assert(serialLines == std::vector<std::string>({"WARNING: sample"}));
  reset();
  try {
    haltWithSerialError("FATAL ERROR: sample", WS_LED_STATUS_FS_WRITE);
  } catch (Halt &) {
  }
  assert(led == WS_LED_STATUS_FS_WRITE);
  assert(serialLines ==
         std::vector<std::string>({"ERROR: sample", "ERROR: sample"}));
  assert(delays == std::vector<unsigned long>({5000, 5000}));
  assert(events == std::vector<std::string>({"led", "serial", "serial"}));

  // Report both warnings during parsing, before a subsequent credential error.
  JsonDocument doc;
  deserializeJson(doc, valid);
  doc["network_type_wifi"]["network_country"] = "USA";
  auto alternatives =
      doc["network_type_wifi"]["alternative_networks"].to<JsonArray>();
  for (int i = 0; i < 4; ++i)
    alternatives.add<JsonObject>()["network_ssid"] = "alternate";
  doc["io_key"] = "YOUR_IO_KEY_HERE";
  Fake badCredentials;
  serializeJson(doc, badCredentials.input);
  auto result = badCredentials.parseSecretsFile();
  assert(result == ProvisioningError::InvalidIoCredentials);
  assert(badCredentials.warnings.size() == 2);
  assert(badCredentials.warnings[0].find("WARNING: More than 3 networks") == 0);
  assert(badCredentials.warnings[1].find("WARNING: network_country") == 0);
  {
    WipperSnapper_LittleFS adapter;
    reset();
    auto good = f.parseSecretsFile();
    reset();
    adapter.handleProvisioningResult(good);
    assert(serialLines.empty() && delays.empty());
    fsState.readable = true;
    fsState.contents = badCredentials.input;
    auto error = adapter.parseSecretsFile();
    assert(error == ProvisioningError::InvalidIoCredentials && delays.empty());
    std::vector<std::string> diagnostics;
    for (auto &line : serialLines) {
      if (line.find("WARNING: ") == 0)
        diagnostics.push_back(line);
      assert(line.find("ERROR: ") != 0);
    }
    assert(diagnostics.size() == 2);
    assert(diagnostics[0].find("WARNING: More than 3 networks") == 0);
    assert(diagnostics[1].find("WARNING: network_country") == 0);
    size_t beforeHalt = serialLines.size();
    try {
      adapter.handleProvisioningResult(error);
      assert(false);
    } catch (Halt &) {
    }
    assert(serialLines.size() == beforeHalt + 2);
    assert(serialLines[beforeHalt].find("ERROR: Invalid IO credentials") == 0);
    assert(serialLines[beforeHalt + 1] == serialLines[beforeHalt]);
    assert(led == WS_LED_STATUS_ERROR_RUNTIME);
    assert(delays == std::vector<unsigned long>({5000, 5000}));
  }
  std::cout << "Provisioning regression checks passed\n";
}
