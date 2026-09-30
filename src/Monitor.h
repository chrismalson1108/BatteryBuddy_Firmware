// Monitor - the status block on the serial console.
//
//   [    61234] ----------------------------------------
//   [    61234] ADC: online   Volts: 12.63   Amps: -0.12
//   [    61234]   car    resting 12 min - OCV windows end at 65 min
//   [    61234]   SOC    78.2 %   SOH --
//   [    61234]   app    connected
//   [    61234] ----------------------------------------
//
// ⚠️ THIS IS THE BLOCK AdcSense::poll() USED TO PRINT, AND IT WENT SILENT ON
// 2026-09-24. When the Sampler took the ADC, loop() stopped calling
// AdcSense.poll() - two masters on one SPI bus corrupt each other's frames -
// and nothing replaced the one thing on the console that said what the battery
// was doing. From then on the voltage appeared only when asked for (`read`,
// `sampler`) or in the one-line "Car: a -> b" message on a state change.
//
// Printed at most once a second, and only when something moved: the voltage by
// kDeadbandV (the same 0.05 V AdcSense used), the car state, the app link or a
// fault. Otherwise once a minute, so a quiet console still shows a live board.
// `mon off` pauses it along with the rest of the background logging.
//
// READ-ONLY. It takes Sampler.snapshot() and what the estimators publish in
// Live.h. It never touches SPI or I2C, and never calls intervalMean(): that
// call empties the accumulator, so a second caller would take conversions out
// of telemetry's average and leave it noisier.
//
//   void loop() { if (Console.monitorEnabled()) Monitor.poll(); }

#pragma once
#include <Arduino.h>

struct Aggregates;   // Sampler.h

class MonitorClass {
 public:
  void poll();    // call every loop(); limits itself to once a second

 private:
  void print(const Aggregates &a, bool converting);

  uint32_t last_poll_ms_  = 0;
  uint32_t last_print_ms_ = 0;
  bool     printed_       = false;   // false forces the next poll to print
  uint32_t last_samples_  = 0;

  // What the last block showed, so the next one prints only on a change.
  float    shown_v_         = NAN;
  uint8_t  shown_car_       = 0;
  bool     shown_connected_ = false;
  uint16_t shown_faults_    = 0;
};

extern MonitorClass Monitor;
