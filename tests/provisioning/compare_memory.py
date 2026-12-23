"""Compare two local `membrowse report --json` outputs (no uploads)."""
import argparse
import json
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("before", type=Path)
parser.add_argument("after", type=Path)
args = parser.parse_args()
before, after = (json.loads(p.read_text()) for p in (args.before, args.after))
if before["architecture"] != after["architecture"]:
    raise SystemExit("Cannot compare reports from different architectures")
print("| Region | Before bytes | After bytes | Delta | After free bytes |")
print("| --- | ---: | ---: | ---: | ---: |")
a, b = before["memory_layout"], after["memory_layout"]
for region in sorted(a.keys() | b.keys()):
    old, new = a.get(region, {}), b.get(region, {})
    if old.get("limit_size") != new.get("limit_size"):
        raise SystemExit(f"Region limits differ for {region}; check build inputs")
    used_before, used_after = old.get("used_size", 0), new.get("used_size", 0)
    print(f"| {region} | {used_before} | {used_after} | {used_after-used_before:+d} | {new.get('free_size', 0)} |")

def relevant(report):
    result = {}
    for symbol in report["symbols"]:
        name = symbol["name"]
        # Include the former TinyUSB class name when comparing older builds.
        if any(token in name for token in ("Provisioning", "provisioning", "Wippersnapper_FS", "WipperSnapper_TinyUSB", "WipperSnapper_LittleFS", "parseConfigFile")):
            result[name] = result.get(name, 0) + symbol["size"]
    return result

print("\nProvisioning symbol sizes (bytes; symbols may be inlined or folded):\n")
a, b = relevant(before), relevant(after)
for name in sorted(a.keys() | b.keys()):
    if a.get(name, 0) != b.get(name, 0):
        print(f"- `{name}`: {a.get(name, 0)} → {b.get(name, 0)} ({b.get(name, 0)-a.get(name, 0):+d})")
