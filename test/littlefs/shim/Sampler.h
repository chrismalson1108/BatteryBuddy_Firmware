// Host overlay for src/Sampler.h: the two calls Store makes, plus the real
// CrankRecord (pure). The harness copies this over the real header in its
// build directory; the real Sampler is Arduino- and FreeRTOS-bound.
#pragma once
#include <Arduino.h>
#include "CrankRecord.h"

struct Aggregates {
  float    volts;
  float    amps;
  float    v_mean;
  uint32_t samples;
  uint32_t dropped;
  bool     cranking;
};

class SamplerClass {
 public:
  Aggregates snapshot() const;
  bool inCrank() const;
};
extern SamplerClass Sampler;
