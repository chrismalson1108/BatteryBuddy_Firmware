// Fault - see Fault.h.

#include "Fault.h"

#include <Log.h>

FaultRegistry Fault;   // the shared instance declared in Fault.h

namespace {
uint16_t bitOf(FaultId id) {
  return static_cast<uint16_t>(1u << static_cast<uint8_t>(id));
}
}  // namespace

const char *faultName(FaultId id) {
  switch (id) {
    case FaultId::TempSense: return "temperature sensor";
    case FaultId::Ble:       return "bluetooth";
    case FaultId::Adc:       return "ADC";
    case FaultId::CurrentSign: return "current sign reversed?";
    default:                 return "unknown";
  }
}

void FaultRegistry::set(FaultId id, bool active) {
  const uint16_t bit  = bitOf(id);
  const uint16_t next = active ? static_cast<uint16_t>(bits_ | bit)
                               : static_cast<uint16_t>(bits_ & ~bit);
  if (next == bits_)
    return;
  bits_ = next;
  char mask[24];
  snprintf(mask, sizeof(mask), "(mask 0x%04X)", (unsigned)bits_);
  LOG.field("FAULT", faultName(id), active ? "raised" : "cleared", mask);
}

bool FaultRegistry::raised(FaultId id) const {
  return (bits_ & bitOf(id)) != 0;
}
