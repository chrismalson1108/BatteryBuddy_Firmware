// Host overlay for src/TempSense.h: Store stamps each log row with this.
// Since 0.34.0 Store takes the cached median (cachedCelsius); there is no
// readCelsius here, so a Store that went back to a fresh read fails to build.
#pragma once
class TempSenseClass {
 public:
  float cachedCelsius() const;
};
extern TempSenseClass TempSense;
