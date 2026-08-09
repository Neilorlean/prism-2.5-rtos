#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------------------
// Types shared across the whole sketch.
//
// These live in a header (not in the .ino) on purpose: arduino-builder
// auto-generates function prototypes and inserts them immediately after the
// last #include line of the .ino file -- above any struct/enum defined
// later in that same .ino -- which breaks for functions whose signature
// uses a sketch-local type (e.g. "SharedState stateSnapshot()"). Defining
// the types here and #include-ing this header keeps them visible before
// the prototype-insertion point.
// ---------------------------------------------------------------------------

enum class SysStatus : uint8_t { WARMUP, GOOD, NORMAL, BAD };

struct StatusMeta {
  uint16_t    color;
  const char *label;
};

struct BuzzPattern {
  uint8_t  count;
  uint16_t onMs;
  uint16_t offMs;
  uint16_t freqHz;
};

struct SharedState {
  float     pm25       = 0.0f;
  bool      pm25Valid  = false;
  uint32_t  lastPmsMs  = 0;
  SysStatus status     = SysStatus::WARMUP;  // stable, hysteresis-applied
  bool      relayState = false;
  uint8_t   fanDuty    = 0;
};
