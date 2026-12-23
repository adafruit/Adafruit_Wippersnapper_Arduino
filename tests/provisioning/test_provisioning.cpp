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
  int completed = 0, prepared = 0, appendAttempts = 0;
  bool writable = true;
  std::vector<std::string> stored;
  JsonReadResult readJson(const char *, JsonDocument &doc) override {
    doc.clear();
    auto err = deserializeJson(doc, input);
    if (status != JsonReadStatus::Ok)
      return {status, error};
    return err ? JsonReadResult(JsonReadStatus::InvalidJson, err)
               : JsonReadResult(JsonReadStatus::Ok);
  }
  void appendDiagnostic(const char *s) override {
    events.emplace_back("append");
    ++appendAttempts;
    if (writable)
      stored.emplace_back(s);
  }
  void prepareForHalt() override {
    events.emplace_back("prepare");
    ++prepared;
  }
  void secretsComplete() override { ++completed; }
};
std::string valid =
    R"({"io_username":"tester","io_key":"private-key","network_type_wifi":{"network_ssid":"test","network_password":"private-pass"}})";
void reset() {
  serialLines.clear();
  delays.clear();
  events.clear();
}
void expectFatal(Fake &f) {
  reset();
  try {
    Provisioning(f).parseSecrets();
    assert(false);
  } catch (Halt &) {
  }
  assert(f.completed == 0 && f.prepared == 1 && f.stored.size() == 1);
  assert(led == WS_LED_STATUS_ERROR_RUNTIME);
  assert(delays == std::vector<unsigned long>({5000, 5000}));
  assert(f.stored[0].find("ERROR: ") == 0);
  for (auto &line : serialLines) {
    assert(line.find("private-key") == std::string::npos);
    assert(line.find("private-pass") == std::string::npos);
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
  Provisioning(f).parseSecrets();
  assert(f.completed == 1 && !state._isWiFiMultiV2);
  for (auto status : {JsonReadStatus::Missing, JsonReadStatus::OpenFailed,
                      JsonReadStatus::InvalidJson}) {
    Fake bad;
    bad.input = valid;
    bad.status = status;
    expectFatal(bad);
  }
  for (
      const char *input :
      {"{", "{}", R"({"network_type_wifi":{}})",
       R"({"io_username":"u","io_key":"k","network_type_wifi":{"network_ssid":"YOUR_WIFI_SSID_HERE"}})"}) {
    Fake bad;
    bad.input = input;
    expectFatal(bad);
  }
  for (const char *alternatives : {"[]", "false", "null", "{}"}) {
    JsonDocument doc;
    deserializeJson(doc, valid);
    JsonDocument alt;
    deserializeJson(alt, alternatives);
    doc["network_type_wifi"]["alternative_networks"].set(alt);
    Fake bad;
    serializeJson(doc, bad.input);
    expectFatal(bad);
  }
  for (int count : {1, 3, 4, 128}) {
    JsonDocument doc;
    deserializeJson(doc, valid);
    auto arr = doc["network_type_wifi"]["alternative_networks"].to<JsonArray>();
    for (int i = 0; i < count; ++i)
      arr.add<JsonObject>()["network_ssid"] = std::to_string(i);
    Fake multi;
    serializeJson(doc, multi.input);
    Provisioning(multi).parseSecrets();
    assert(state._isWiFiMultiV2 && multi.completed == 1);
    assert(std::string(state._multiNetworksV2[0].ssid) == "0");
    assert(multi.stored.size() == (count > 3 ? 1 : 0));
  }
  for (const char *country : {"gb", "USA"}) {
    JsonDocument doc;
    deserializeJson(doc, valid);
    doc["network_type_wifi"]["network_country"] = country;
    Fake cc;
    serializeJson(doc, cc.input);
    Provisioning(cc).parseSecrets();
    assert(std::string(state._configV2.network_country) ==
           (std::string(country) == "gb" ? "GB" : ""));
    assert(cc.completed == 1);
  }
  Fake pin;
  pin.input = R"({"exportedFromDevice":{"sd_cs_pin":10}})";
  Provisioning(pin).getSdCsPin();
  assert(state.pin_sd_cs == 10 && !state._config_doc.isNull());
  pin.status = JsonReadStatus::InvalidJson;
  Provisioning(pin).getSdCsPin();
  assert(state.pin_sd_cs == 255 && state._config_doc.isNull());
  reset();
  Fake diag;
  provisioningWarning(diag, "WARNING: sample\n");
  assert(diag.stored[0] == "WARNING: sample" &&
         serialLines[0] == diag.stored[0]);
  reset();
  Fake overridden;
  try {
    provisioningHalt(overridden, "FATAL ERROR: sample", WS_LED_STATUS_FS_WRITE);
  } catch (Halt &) {
  }
  assert(led == WS_LED_STATUS_FS_WRITE &&
         overridden.stored[0] == "ERROR: sample");
  reset();
  Fake unavailableLog;
  unavailableLog.writable = false;
  try {
    provisioningHalt(unavailableLog, "sample");
  } catch (Halt &) {
  }
  assert(unavailableLog.stored.empty() && unavailableLog.appendAttempts == 1);
  assert(serialLines ==
         std::vector<std::string>({"ERROR: sample", "ERROR: sample"}));
  assert(events == std::vector<std::string>(
                       {"prepare", "led", "append", "serial", "serial"}));
  reset();
  provisioningWarning(unavailableLog, "sample");
  assert(serialLines == std::vector<std::string>({"WARNING: sample"}) &&
         delays.empty());
  std::cout << "Provisioning regression checks passed\n";
}
