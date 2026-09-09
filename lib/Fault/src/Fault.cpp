// Fault - see Fault.h.

#include "Fault.h"

#include <Log.h>

FaultRegistry Fault;   // the shared instance declared in Fault.h

namespace {
uint16_t bitOf(FaultId id) {
  return static_cast<uint16_t>(1u << static_cast<uint8_t>(id));
}
}  // namespace

void FaultRegistry::set(FaultId id, bool active) {
  const uint16_t bit  = bitOf(id);
  const uint16_t next = active ? static_cast<uint16_t>(bits_ | bit)
                               : static_cast<uint16_t>(bits_ & ~bit);
  if (next == bits_)
    return;
  bits_ = next;
  LOG("Fault:", active ? "raised" : "cleared", "id", static_cast<uint8_t>(id),
      " mask", Hex(bits_));
}

bool FaultRegistry::raised(FaultId id) const {
  return (bits_ & bitOf(id)) != 0;
}
