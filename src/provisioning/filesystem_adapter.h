/*!
 * @file filesystem_adapter.h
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
#pragma once
#include "ConfigJson.h"
#include <Arduino.h>

enum class JsonReadStatus { Ok, Missing, OpenFailed, InvalidJson };
struct JsonReadResult {
  JsonReadStatus status;
  DeserializationError error;
  JsonReadResult(JsonReadStatus s,
                 DeserializationError e = DeserializationError::Ok)
      : status(s), error(e) {}
};

/** Non-owning provisioning backend. Native handles never escape readJson(). */
class filesystemAdapter {
public:
  virtual ~filesystemAdapter() = default;
  /** Clear doc before reading; close the file and clear partial JSON on error. */
  virtual JsonReadResult readJson(const char *path, JsonDocument &doc) = 0;
  /** Storage only: never print to serial, halt, or recursively report failures. */
  virtual void appendDiagnostic(const char *) {}
  /** Prepare backend services before the shared fatal diagnostic is emitted. */
  virtual void prepareForHalt() {}
  /** Called only after credentials have been parsed and validated. */
  virtual void secretsComplete() {}
};
