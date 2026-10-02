// Host overlay for src/TempSense.h: Store stamps each log row with this.
#pragma once
class TempSenseClass {
 public:
  float readCelsius();
};
extern TempSenseClass TempSense;
