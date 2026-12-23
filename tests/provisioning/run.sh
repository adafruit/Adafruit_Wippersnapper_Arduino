#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../.."
json_src=${ARDUINOJSON_SRC:-.pio/libdeps/featheresp32v2/ArduinoJson/src}
test_bin=$(mktemp /tmp/ws-provisioning-test.XXXXXX)
trap 'rm -f "$test_bin"' EXIT
c++ -fsanitize=address,undefined -fno-omit-frame-pointer -std=c++17 -DARDUINO_FEATHER_ESP32 -Wall -Wextra -Wno-deprecated-declarations -Itests/provisioning/stubs -Isrc -I"$json_src" tests/provisioning/test_provisioning.cpp src/provisioning/provisioning.cpp src/provisioning/ConfigJson.cpp src/provisioning/littlefs/WipperSnapper_LittleFS.cpp -o "$test_bin"
"$test_bin"
