# Provisioning regression tests

Run `bash tests/provisioning/run.sh` from a machine with a C++17 compiler and
AddressSanitizer/UndefinedBehaviorSanitizer. Set `ARDUINOJSON_SRC` to an
ArduinoJson 7 `src` directory if the default PlatformIO dependency is absent.

The tests compile the production shared parser and ConfigJson converters against
small Arduino/application/LittleFS shims and the real ArduinoJson implementation.
A test subclass supplies JSON through the protected readJson() method on
Provisioning and captures warnings through reportWarning(). The tests cover
error enum returns (including JSON read failures), credential validation,
alternative networks up to 128 entries, country codes, partial-document SD
fallback, diagnostic formatting/cadence/LED overrides, warnings reported before
validation failure,
LittleFS result reporting, JSON handoff allocation release, and LittleFS adapter
handle closure/unmounting. The halt loop is interrupted by a test-only exception
from the delay shim after two prints.

These host tests do not emulate native filesystems or USB. Hardware validation
must still cover file closure, LittleFS unmount on online/offline exits, USB
attachment and boot-log readiness during initialization failures, continued USB
host access/runtime logging, and SD components/sleep after JSON release.

## Local memory analysis

Use the Membrowse package pinned in `.github/actions/membrowse-report/action.yml`
in an isolated Python environment. Build the base and changed sources using the
same target, toolchain, library versions, flags, and generated build metadata.
Run the report command on each ELF and its exact linker script:

```sh
python -m membrowse --verbose INFO report firmware.elf memory.ld --json > report.json
python tests/provisioning/compare_memory.py before.json after.json
```

Apply `--limits` and `--skip-section` from `.github/membrowse-targets.json`
when appropriate. Save the ELF, linker inputs, logs, and reports alongside the
comparison. These commands perform local analysis only. Static section/symbol
reports do not measure runtime heap release; use the allocator tests and device
heap observations for that.
