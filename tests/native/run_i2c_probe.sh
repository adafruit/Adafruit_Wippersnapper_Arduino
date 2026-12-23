#!/usr/bin/env bash
set -euo pipefail
repo_dir="$(cd "$(dirname "$0")/../.." && pwd)"
test_build_dir="$(mktemp -d "${TMPDIR:-/tmp}/ws-i2c-probe.XXXXXX")"
trap 'rm -rf "$test_build_dir"' EXIT
cd "$repo_dir"
sensor_dir="${ADAFRUIT_SENSOR_DIR:-$repo_dir/.pio/libdeps/huzzah8266/Adafruit Unified Sensor}"
if [[ ! -f "$sensor_dir/Adafruit_Sensor.h" ]]; then
  echo "Set ADAFRUIT_SENSOR_DIR to the Adafruit Unified Sensor library directory." >&2
  exit 1
fi
flags=(-Itests/native/stubs -I"$sensor_dir" -g -O1 -fsanitize=address,undefined -fno-omit-frame-pointer -Isrc -Isrc/nanopb)
for source in src/nanopb/{pb_common,pb_decode,pb_encode}.c src/protos/{i2c,config,sensor}.pb.c; do
  "${CC:-clang}" "${flags[@]}" -c "$source" -o "$test_build_dir/$(basename "$source").o"
done
"${CXX:-clang++}" -std=c++11 "${flags[@]}" tests/native/test_i2c_probe.cpp \
  src/components/i2c/model.cpp "$test_build_dir"/*.o -o "$test_build_dir/test_i2c_probe"
UBSAN_OPTIONS=halt_on_error=1 "$test_build_dir/test_i2c_probe"
