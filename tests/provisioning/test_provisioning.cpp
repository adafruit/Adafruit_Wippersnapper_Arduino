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
struct Fake : filesystemAdapter {
  std::string input;
  JsonReadStatus status = JsonReadStatus::Ok;
  DeserializationError error = DeserializationError::NoMemory;
  JsonReadResult readJson(const char *, JsonDocument &doc) override {
    doc.clear();
    auto err = deserializeJson(doc, input);
    if (status != JsonReadStatus::Ok)
      return {status, error};
    return err ? JsonReadResult(JsonReadStatus::InvalidJson, err)
               : JsonReadResult(JsonReadStatus::Ok);
  }
};
std::string valid =
    R"({"io_username":"tester","io_key":"private-key","network_type_wifi":{"network_ssid":"test","network_password":"private-pass"}})";
void reset() {
  serialLines.clear();
  delays.clear();
  events.clear();
}
void expectError(Fake &f) {
  reset();
  auto result = Provisioning(f).parseSecrets();
  assert(!result.ok());
  assert(delays.empty());
  assert(std::string(result.error.c_str()).find("private-key") ==
         std::string::npos);
  assert(std::string(result.error.c_str()).find("private-pass") ==
         std::string::npos);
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
void checkLittleFS() {
  JsonDocument doc;
  {
    WipperSnapper_LittleFS adapter;
    fsState.contents = R"({"value":42})";
    assert(adapter.readJson("/config.json", doc).status == JsonReadStatus::Ok);
    assert(doc["value"] == 42 && fsState.closes == 1);
    fsState.contents = R"({"value":42,)";
    assert(adapter.readJson("/config.json", doc).status ==
           JsonReadStatus::InvalidJson);
    assert(doc.isNull() && fsState.closes == 2);
    fsState.present = false;
    assert(adapter.readJson("/config.json", doc).status ==
           JsonReadStatus::Missing);
    fsState.present = true;
    fsState.readable = false;
    assert(adapter.readJson("/config.json", doc).status ==
           JsonReadStatus::OpenFailed);
  }
  assert(fsState.mounts == 1 && fsState.unmounts == 1);
}
int main() {
  checkLittleFS();
  checkHandoffRelease();
  Fake f;
  f.input = valid;
  assert(Provisioning(f).parseSecrets().ok());
  assert(!state._isWiFiMultiV2);
  for (auto status : {JsonReadStatus::Missing, JsonReadStatus::OpenFailed,
                      JsonReadStatus::InvalidJson}) {
    Fake bad;
    bad.input = valid;
    bad.status = status;
    expectError(bad);
  }
  for (
      const char *input :
      {"{", "{}", R"({"network_type_wifi":{}})",
       R"({"io_username":"u","io_key":"k","network_type_wifi":{"network_ssid":"YOUR_WIFI_SSID_HERE"}})"}) {
    Fake bad;
    bad.input = input;
    expectError(bad);
  }
  for (const char *alternatives : {"[]", "false", "null", "{}"}) {
    JsonDocument doc;
    deserializeJson(doc, valid);
    JsonDocument alt;
    deserializeJson(alt, alternatives);
    doc["network_type_wifi"]["alternative_networks"].set(alt);
    Fake bad;
    serializeJson(doc, bad.input);
    expectError(bad);
  }
  for (int count : {1, 3, 4, 128}) {
    JsonDocument doc;
    deserializeJson(doc, valid);
    auto arr = doc["network_type_wifi"]["alternative_networks"].to<JsonArray>();
    for (int i = 0; i < count; ++i)
      arr.add<JsonObject>()["network_ssid"] = std::to_string(i);
    Fake multi;
    serializeJson(doc, multi.input);
    auto result = Provisioning(multi).parseSecrets();
    assert(state._isWiFiMultiV2 && result.ok());
    assert(std::string(state._multiNetworksV2[0].ssid) == "0");
    assert((result.alternativeNetworksWarning.length() > 0) == (count > 3));
  }
  for (const char *country : {"gb", "USA"}) {
    JsonDocument doc;
    deserializeJson(doc, valid);
    doc["network_type_wifi"]["network_country"] = country;
    Fake cc;
    serializeJson(doc, cc.input);
    auto result = Provisioning(cc).parseSecrets();
    assert(std::string(state._configV2.network_country) ==
           (std::string(country) == "gb" ? "GB" : ""));
    assert(result.ok());
    assert((result.countryWarning.length() > 0) ==
           (std::string(country) == "USA"));
  }
  Fake pin;
  pin.input = R"({"exportedFromDevice":{"sd_cs_pin":10}})";
  Provisioning(pin).getSdCsPin();
  assert(state.pin_sd_cs == 10 && !state._config_doc.isNull());
  pin.status = JsonReadStatus::InvalidJson;
  Provisioning(pin).getSdCsPin();
  assert(state.pin_sd_cs == 255 && state._config_doc.isNull());
  reset();
  provisioningWarning("");
  assert(serialLines.empty());
  provisioningWarning("WARNING: sample\n");
  assert(serialLines == std::vector<std::string>({"WARNING: sample"}));
  reset();
  try {
    provisioningHalt("FATAL ERROR: sample", WS_LED_STATUS_FS_WRITE);
  } catch (Halt &) {
  }
  assert(led == WS_LED_STATUS_FS_WRITE);
  assert(serialLines ==
         std::vector<std::string>({"ERROR: sample", "ERROR: sample"}));
  assert(delays == std::vector<unsigned long>({5000, 5000}));
  assert(events == std::vector<std::string>({"led", "serial", "serial"}));

  // Retain both warnings if credential validation subsequently fails.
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
  auto result = Provisioning(badCredentials).parseSecrets();
  assert(!result.ok() && result.countryWarning.length() &&
         result.alternativeNetworksWarning.length());
  {
    WipperSnapper_LittleFS adapter;
    reset();
    assert(!ProvisioningResult{}.ok());
    auto good = Provisioning(f).parseSecrets();
    reset();
    adapter.handleProvisioningResult(good);
    assert(serialLines.empty() && delays.empty());
    try {
      adapter.handleProvisioningResult(result);
      assert(false);
    } catch (Halt &) {
    }
    assert(serialLines.size() == 4);
    assert(serialLines[0].find("WARNING: More than 3 networks") == 0);
    assert(serialLines[1].find("WARNING: network_country") == 0);
    assert(serialLines[2].find("ERROR: Invalid IO credentials") == 0);
    assert(serialLines[3] == serialLines[2]);
    assert(led == WS_LED_STATUS_ERROR_RUNTIME);
    assert(delays == std::vector<unsigned long>({5000, 5000}));
  }
  std::cout << "Provisioning regression checks passed\n";
}
