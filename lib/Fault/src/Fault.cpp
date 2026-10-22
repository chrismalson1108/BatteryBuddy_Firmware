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
  const uint32_t bit  = bitOf(id);
  // One atomic read-modify-write; the edge is judged from the value it replaced.
  const uint32_t prev = active ? bits_.fetch_or(bit) : bits_.fetch_and(~bit);
  const uint32_t next = active ? (prev | bit) : (prev & ~bit);
  if (next == prev)
    return;
  char mask[24];
  snprintf(mask, sizeof(mask), "(mask 0x%04X)", (unsigned)(next & 0xFFFFu));
  LOG.field("FAULT", faultName(id), active ? "raised" : "cleared", mask);
}

bool FaultRegistry::raised(FaultId id) const {
  return (bits_.load() & bitOf(id)) != 0;
}
