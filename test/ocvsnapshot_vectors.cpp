// The last OCV reading across a reboot (0.34.0, B5.2, OCV-12): src/OcvSnapshot.h.
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/ocvsnapshot_vectors.cpp -o /tmp/osv && /tmp/osv
//
// The codec, every refusal, the restore decision, and amendment C9 on the wire:
// a restored reading is published with RawState byte 2 bit 5 set and never
// anchors (the tracker stays unanchored, byte 1 stays 0x00). SocStore's NVS
// side runs in the socstore harness (test/socstore, "ocvsnap" boots); the
// main.cpp wiring is pinned as source text in mainwiring_vectors.cpp.
//
// The readings are 733a's own (estimator_state.json, board 441d644f733a), as
// the float32 words the board published - so every comparison is bit-exact and
// portable (no arithmetic on them).

#include "OcvSnapshot.h"
#include "../lib/Ble/src/BleWire.h"
#include "Soc.h"
#include "CarState.h"

#include <cmath>
#include <cstdio>
#include <cstring>

using wire::SIZE_RAW_STATE;
using wire::packRawState;

static int fails = 0;
static void ok(const char *what, bool v) {
  if (!v) ++fails;
  std::printf("  %-100s %s\n", what, v ? "ok" : "FAIL");
}

static bool sameBits(float a, float b) { uint32_t x, y; memcpy(&x, &a, 4); memcpy(&y, &b, 4); return x == y; }
static bool same(const ocvsnap::Snapshot &a, const ocvsnap::Snapshot &b) {
  return sameBits(a.volts, b.volts) && sameBits(a.tempC, b.tempC) && a.epoch == b.epoch && a.restedS == b.restedS
      && a.method == b.method && sameBits(a.v0, b.v0) && sameBits(a.v1, b.v1) && sameBits(a.v2, b.v2)
      && sameBits(a.extrapolated, b.extrapolated) && a.unanchored == b.unanchored && a.stampSynced == b.stampSynced;
}
static uint32_t u32At(const uint8_t *b, size_t at) { uint32_t v; memcpy(&v, b + at, 4); return v; }
static float f32At(const uint8_t *b, size_t at) { float v; memcpy(&v, b + at, 4); return v; }
/** Re-seal a hand-edited blob, so the CONTENT check is what refuses it, not the CRC. */
static void reseal(uint8_t *b) {
  const uint32_t c = ota::crc32Update(0, b, 40);
  b[40] = (uint8_t)c; b[41] = (uint8_t)(c >> 8); b[42] = (uint8_t)(c >> 16); b[43] = (uint8_t)(c >> 24);
}

// 733a, 2026-09-30 10:13Z: Extrapolated at 65 min, board 32.625 C.
static ocvsnap::Snapshot extrap() {
  ocvsnap::Snapshot s;
  s.volts = 12.6294775009155f; s.tempC = 32.625f; s.epoch = 1790681588u; s.restedS = 3900u; s.method = 1;
  s.v0 = 12.6334562301636f; s.v1 = 12.6324787139893f; s.v2 = 12.6294775009155f; s.extrapolated = 12.6294775009155f;
  s.unanchored = false; s.stampSynced = true;
  return s;
}
// 733a, 2026-10-03 14:42Z: TrueRested (12 h), no extrapolation kept (NaN), board 26.375 C.
static ocvsnap::Snapshot trueRested() {
  ocvsnap::Snapshot s;
  s.volts = 12.5317649841309f; s.tempC = 26.375f; s.epoch = 1791044122u; s.restedS = 43200u; s.method = 2;
  s.v0 = 12.6513061523438f; s.v1 = 12.6403760910034f; s.v2 = 12.6295938491821f; s.extrapolated = NAN;
  s.unanchored = true; s.stampSynced = false;
  return s;
}

int main() {
  const uint32_t E = 1791044122u;   // the TrueRested reading's epoch

  std::puts("-- the codec: 44 bytes, magic 'OCVS', version 1, CRC-32 over bytes 0-39 --");
  {
    uint8_t b[ocvsnap::kBytes];
    ocvsnap::encode(extrap(), b);
    ok("bytes 0-3 are 'O' 'C' 'V' 'S', byte 4 the version (1), byte 5 the method",
       b[0] == 'O' && b[1] == 'C' && b[2] == 'V' && b[3] == 'S' && b[4] == 1 && b[5] == 1);
    ok("the fields sit at the documented offsets (volts 8, temp 12, epoch 16, rested 20, V0-V2 24-32, extrap 36)",
       sameBits(f32At(b, 8), 12.6294775009155f) && sameBits(f32At(b, 12), 32.625f) && u32At(b, 16) == 1790681588u
       && u32At(b, 20) == 3900u && sameBits(f32At(b, 24), 12.6334562301636f) && sameBits(f32At(b, 32), 12.6294775009155f)
       && sameBits(f32At(b, 36), 12.6294775009155f));
    ok("flags byte 6: stamp synced (bit 1), anchored (bit 0 clear); reserved byte 7 zero", b[6] == 0x02 && b[7] == 0);
    ok("CRC-32 in bytes 40-43 is crc32Update over 0-39", u32At(b, 40) == ota::crc32Update(0, b, 40));
    ocvsnap::Snapshot out;
    ok("Extrapolated reading round-trips bit for bit", ocvsnap::decode(b, sizeof(b), &out) == ocvsnap::Decode::Ok && same(out, extrap()));
    ocvsnap::encode(trueRested(), b);
    ok("TrueRested with a NaN extrapolation and the unanchored flag round-trips bit for bit",
       ocvsnap::decode(b, sizeof(b), &out) == ocvsnap::Decode::Ok && same(out, trueRested()) && std::isnan(out.extrapolated));
    ocvsnap::Snapshot nanT = extrap(); nanT.tempC = NAN; nanT.unanchored = true;   // refused for no temperature (D6)
    ocvsnap::encode(nanT, b);
    ok("a reading with no measured temperature (NaN) round-trips: NaN is the reason it did not anchor",
       ocvsnap::decode(b, sizeof(b), &out) == ocvsnap::Decode::Ok && std::isnan(out.tempC) && out.unanchored);
  }

  std::puts("\n-- every damaged blob is refused, and a refusal leaves the output untouched --");
  {
    uint8_t good[ocvsnap::kBytes], b[ocvsnap::kBytes + 1];
    ocvsnap::encode(extrap(), good);
    ocvsnap::Snapshot out, sentinel; sentinel.epoch = 77; out = sentinel;
    ok("no key (0 bytes): Absent", ocvsnap::decode(good, 0, &out) == ocvsnap::Decode::Absent);
    ok("43 bytes: BadLength", ocvsnap::decode(good, 43, &out) == ocvsnap::Decode::BadLength);
    memcpy(b, good, 44); b[44] = 0;
    ok("45 bytes (a longer, newer format): BadLength", ocvsnap::decode(b, 45, &out) == ocvsnap::Decode::BadLength);
    memcpy(b, good, 44); b[0] ^= 0x01;
    ok("a corrupt magic: BadMagic", ocvsnap::decode(b, 44, &out) == ocvsnap::Decode::BadMagic);
    memcpy(b, good, 44); b[4] = 2; reseal(b);
    ok("version 2 (resealed): BadVersion", ocvsnap::decode(b, 44, &out) == ocvsnap::Decode::BadVersion);
    bool everyByte = true;
    for (size_t i = 5; i < 44; ++i) {
      memcpy(b, good, 44); b[i] ^= 0x10;
      everyByte = everyByte && ocvsnap::decode(b, 44, &out) == ocvsnap::Decode::BadCrc;
    }
    ok("one flipped bit in any of bytes 5-43: BadCrc (39 of 39)", everyByte);
    memcpy(b, good, 44); b[5] = 0; reseal(b);
    ok("method 0 (None) with a valid CRC: BadValue", ocvsnap::decode(b, 44, &out) == ocvsnap::Decode::BadValue);
    memcpy(b, good, 44); b[5] = 4; reseal(b);
    {
      ocvsnap::Snapshot p4;   // its own output: `out` must stay untouched by the refusals around it
      ok("method 4 (Projected12h, 0.41.0) with a valid CRC: Ok", ocvsnap::decode(b, 44, &p4) == ocvsnap::Decode::Ok && p4.method == 4);
    }
    memcpy(b, good, 44); b[5] = 5; reseal(b);
    ok("method 5 (unknown) with a valid CRC: BadValue", ocvsnap::decode(b, 44, &out) == ocvsnap::Decode::BadValue);
    {
      ocvsnap::Snapshot s = extrap(); s.volts = NAN; ocvsnap::encode(s, b);
      const bool nanV = ocvsnap::decode(b, 44, &out) == ocvsnap::Decode::BadValue;
      s.volts = 5.99f; ocvsnap::encode(s, b);
      const bool low = ocvsnap::decode(b, 44, &out) == ocvsnap::Decode::BadValue;
      s.volts = 20.01f; ocvsnap::encode(s, b);
      const bool high = ocvsnap::decode(b, 44, &out) == ocvsnap::Decode::BadValue;
      ok("volts NaN, 5.99 V or 20.01 V: BadValue (a restored value must be a battery reading)", nanV && low && high);
    }
    memcpy(b, good, 44); b[7] = 1; reseal(b);
    ok("a non-zero reserved byte: BadValue", ocvsnap::decode(b, 44, &out) == ocvsnap::Decode::BadValue);
    memcpy(b, good, 44); b[6] |= 0x04; reseal(b);
    ok("an unknown flag bit: BadValue", ocvsnap::decode(b, 44, &out) == ocvsnap::Decode::BadValue);
    ok("after all of those, the output still holds what the caller put there", same(out, sentinel));
  }

  std::puts("\n-- the restore decision: floor, then the stamp's own clock, then this boot's clock (deferred), then the future --");
  {
    using ocvsnap::Restore;
    ok("epoch 0 (never stamped): refused, even before the clock syncs",
       ocvsnap::restoreDecision(0, true, 0, false) == Restore::RejectImplausible);
    ok("epoch 1577836799 (one second before 2020): refused", ocvsnap::restoreDecision(1577836799u, true, E, true) == Restore::RejectImplausible);
    ok("epoch 1577836800 (2020-01-01, the floor) on a synced clock after it: applied",
       ocvsnap::restoreDecision(1577836800u, true, E, true) == Restore::Apply);
    ok("epoch 0xFFFFFFFF (an erased word): refused", ocvsnap::restoreDecision(0xFFFFFFFFu, true, E, true) == Restore::RejectImplausible);
    ok("epoch 4102444800 (2100, the ceiling): refused", ocvsnap::restoreDecision(4102444800u, true, E, true) == Restore::RejectImplausible);
    ok("a good epoch on a clock NOT synced this boot: deferred (the floor clock lacks the unpowered time)",
       ocvsnap::restoreDecision(E, true, E + 600, false) == Restore::Defer);
    ok("...deferred even when the unsynced clock reads BEHIND the epoch (could be a stale floor)",
       ocvsnap::restoreDecision(E, true, E - 86400, false) == Restore::Defer);
    ok("synced, but the clock reads 0: deferred", ocvsnap::restoreDecision(E, true, 0, true) == Restore::Defer);
    ok("synced, epoch one second in the future: refused", ocvsnap::restoreDecision(E + 1, true, E, true) == Restore::RejectFuture);
    ok("synced, epoch == now: applied", ocvsnap::restoreDecision(E, true, E, true) == Restore::Apply);
    ok("synced, a reading 9 days old: applied - no age limit, the app ages it by its own epoch",
       ocvsnap::restoreDecision(E, true, E + 9 * 86400, true) == Restore::Apply);
    // B5.2 review: a reading stamped on a boot the app never synced carries a floor-clock epoch (too early).
    ok("stamped on an UNSYNCED clock, now synced and after it: refused (its epoch is the floor clock's)",
       ocvsnap::restoreDecision(E, false, E + 600, true) == Restore::RejectUnsyncedStamp);
    ok("...refused at once, without waiting for this boot's sync (nothing a sync could fix)",
       ocvsnap::restoreDecision(E, false, E + 600, false) == Restore::RejectUnsyncedStamp);
    ok("...but an implausible epoch is still reported as implausible first",
       ocvsnap::restoreDecision(0, false, E, true) == Restore::RejectImplausible);
  }

  std::puts("\n-- C9 on the wire: boot with a valid snapshot and an unanchored tracker --");
  {
    soc::Tracker t;                         // a fresh boot whose SOC snapshot did not restore an anchor
    t.setCapacity(640.0f, 50.0f);
    live::RawState rs;                      // the struct as setup() leaves it
    rs.anchored = t.anchored() ? 1 : 0;
    rs.anchorKind = 1; rs.anchorAgeCode = 5;   // leftovers that must not reach the wire unanchored (C8)
    const ocvsnap::Snapshot s = extrap();   // it HAD anchored before the reboot (unanchored = false)
    ocvsnap::applyTo(s, rs);
    uint8_t w[SIZE_RAW_STATE];
    packRawState(rs, w);
    ok("byte 2 bit 5 (kRawOcvUnanchored) is SET, though the reading anchored before the reboot", (w[2] & 0x20) != 0);
    ok("byte 1 is exactly 0x00: no anchor claimed", w[1] == 0x00);
    ok("the tracker is still unanchored - nothing in the restore can reach it (no setSoc)", !t.anchored());
    ok("bytes 44-59 carry the reading: volts, temperature, ITS OWN epoch, the rest behind it",
       sameBits(f32At(w, 44), s.volts) && sameBits(f32At(w, 48), s.tempC) && u32At(w, 52) == s.epoch && u32At(w, 56) == s.restedS);
    ok("byte 72 the method; bytes 76-91 V0, V1, V2 and the extrapolation",
       w[72] == 1 && sameBits(f32At(w, 76), s.v0) && sameBits(f32At(w, 80), s.v1) && sameBits(f32At(w, 84), s.v2)
       && sameBits(f32At(w, 88), s.extrapolated));
  }
  {
    // An anchored tracker (its own anchor came back through socstore::applyTo):
    // the restored reading still says "did not anchor this boot".
    soc::Tracker t;
    t.setCapacity(640.0f, 50.0f);
    t.restoreSoc(81.0f, soc::AnchorKind::Rested12h, E - 3600);
    live::RawState rs;
    rs.anchored = t.anchored() ? 1 : 0;
    rs.anchorKind = t.wireKindBit();
    ocvsnap::applyTo(trueRested(), rs);
    uint8_t w[SIZE_RAW_STATE];
    packRawState(rs, w);
    ok("restored anchor + restored reading: bit 5 set, byte 1 bit 0 set and the kind bit 0 (restored, C8)",
       (w[2] & 0x20) != 0 && (w[1] & 0x01) && !(w[1] & 0x02));
  }
  {
    live::RawState rs;
    rs.restedS = 1234; rs.resting = 1; rs.parkAs = -5.0f; rs.anchored = 0; rs.anchorAgeCode = 0; rs.carState = 1;
    ocvsnap::applyTo(trueRested(), rs);
    ok("the rest clock (restedS, resting), the accumulators and byte 1 fields are untouched",
       rs.restedS == 1234 && rs.resting == 1 && rs.parkAs == -5.0f && rs.anchored == 0 && rs.anchorAgeCode == 0 && rs.carState == 1);
    ok("bit 0/1 of byte 2 kept as they were (only bit 5 added)",
       (rs.flags & live::kRawParkRestIsNet) && (rs.flags & live::kRawOcvUnanchored));
  }

  std::puts("\n-- what main.cpp saves is exactly what it published (fromRaw -> NVS -> applyTo) --");
  {
    live::RawState pub;
    const ocvsnap::Snapshot s = trueRested();
    pub.lastOcvVolts = s.volts; pub.lastOcvTempC = s.tempC; pub.lastOcvEpoch = s.epoch; pub.lastOcvRestedS = s.restedS;
    pub.ocvMethod = s.method; pub.ocvV0 = s.v0; pub.ocvV1 = s.v1; pub.ocvV2 = s.v2; pub.ocvExtrapolated = s.extrapolated;
    uint8_t b[ocvsnap::kBytes];
    ocvsnap::encode(ocvsnap::fromRaw(pub, true, false), b);
    ocvsnap::Snapshot back;
    live::RawState after;
    const bool dec = ocvsnap::decode(b, sizeof(b), &back) == ocvsnap::Decode::Ok;
    ocvsnap::applyTo(back, after);
    uint8_t w1[SIZE_RAW_STATE], w2[SIZE_RAW_STATE];
    pub.flags |= live::kRawOcvUnanchored;   // it did not anchor when published either
    packRawState(pub, w1);
    packRawState(after, w2);
    ok("the restored frame's reading bytes (44-59, 72, 76-91) equal the published frame's",
       dec && memcmp(w1 + 44, w2 + 44, 16) == 0 && w1[72] == w2[72] && memcmp(w1 + 76, w2 + 76, 16) == 0 && w1[2] == w2[2]);
  }

  std::puts("\n-- a reading older than the commissioned install date is dropped (battery swap; review round 2) --");
  {
    const uint32_t inst = 1792400000u;
    ok("uncommissioned (installedAt 0): never dropped on this ground", !ocvsnap::predatesInstall(1792300000u, 0u));
    ok("a reading one second before the install date: dropped (the old battery's)", ocvsnap::predatesInstall(inst - 1u, inst));
    ok("a reading at the install second: kept", !ocvsnap::predatesInstall(inst, inst));
    ok("a reading after the install date: kept", !ocvsnap::predatesInstall(inst + 3600u, inst));
  }

  std::puts("\n-- why the restore does NOT set g_last_ocv_method (deviation from C9's text) --");
  {
    car::Classifier c;
    const car::State first = c.update(12.60f, -0.05f, 0.05f);
    ok("the classifier returns Resting on its FIRST quiet update - no non-Resting pass resets the method to None,"
       " so a restored method would silence this boot's own first reading of that method", first == car::State::Resting);
  }

  std::printf("\n%s (%d failures)\n", fails ? "SOME CHECKS FAIL" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
