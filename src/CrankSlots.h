// Which waveform slot gets overwritten, and in what order the slots read back.
//
// Pure, so test/crankslots_vectors.cpp exercises it on the host:
//   c++ -std=c++17 -O1 -Wall -o /tmp/cs test/crankslots_vectors.cpp && /tmp/cs
//
// ⚠️ A DURABILITY-AWARE EVICTION POLICY WAS WRITTEN HERE AND THEN DELETED,
// BECAUSE IT PROVABLY CANNOT DO ANYTHING. The plan was: when the ring is full,
// overwrite a waveform the phone has confirmed is in the cloud in preference
// to one it has not. It reads as obviously right and it is a no-op.
//
// The proof is one line. "Durable" means seq <= durableSeq, and the oldest
// slot holds the SMALLEST seq - so if any slot is durable, the oldest one is.
// Non-durable cranks are always the NEWEST cranks, and evicting oldest-first
// already protects them perfectly. Checked exhaustively over 200,000 random
// ring states: zero cases where "oldest durable" differed from "oldest".
//
// So the policy stays oldest-first, which is what it always was, and the
// watermark is used for the thing it CAN do - telling the truth about what is
// about to be lost. Do not re-add the preference; it costs a scan and buys
// nothing.
//
// ⚠️ AND THE CAPACITY CEILING IS SPACE, NOT POLICY. 395 KB of waveform ring
// divided by 32 KB a waveform is twelve, and no eviction rule changes that
// arithmetic. The way to remember more STARTS is to stop storing 32 KB for
// each one - which is what the separate 96-byte history ring does, taking the
// device from twelve remembered cranks to five hundred. The way to remember
// more WAVEFORMS would be to decimate older ones (8192 points to 1024 is 8x
// the retention at a quarter of the time resolution), which is a real option
// and is not this file's job.

#pragma once
#include <stdint.h>

namespace slots {

/** Just enough of a stored record to decide about it. */
struct Entry {
  uint32_t seq = 0;      // 0 means the slot has never been written
  bool     valid = false;
};

/**
 * The slot the next waveform should take: an empty one, else the oldest.
 *
 * `victimIsBackedUp` reports whether what is about to be destroyed has been
 * confirmed in the cloud. It does not change the choice - see the note at the
 * top - but it is the difference between an overwrite that costs nothing and
 * one that loses the only copy of a measurement, and the caller says so.
 */
inline uint32_t pickSlot(const Entry *e, uint32_t n, uint32_t durableSeq,
                         bool *victimIsBackedUp) {
  if (victimIsBackedUp) *victimIsBackedUp = true;   // nothing lost by default
  if (!e || n == 0) return 0;

  for (uint32_t i = 0; i < n; i++) if (!e[i].valid) return i;   // an empty slot

  uint32_t oldest = 0, oldestSeq = 0xFFFFFFFFu;
  for (uint32_t i = 0; i < n; i++)
    if (e[i].seq < oldestSeq) { oldestSeq = e[i].seq; oldest = i; }

  // ⚠️ durableSeq OF 0 MEANS "NOTHING CONFIRMED", NOT "EVERYTHING CONFIRMED".
  // It is the value on a device that has never been told and on one whose NVS
  // was wiped, so it must report the loss rather than stay quiet.
  if (victimIsBackedUp) *victimIsBackedUp = (durableSeq != 0 && oldestSeq <= durableSeq);
  return oldest;
}

/**
 * Fill `order` with slot indices, newest seq first. Returns how many.
 *
 * ⚠️ DERIVED FROM seq RATHER THAN FROM THE HEAD POINTER, and that is not
 * defensive - it is what lets the ring be read correctly at all after the
 * migration that filled slots out of order, and after any future policy that
 * writes somewhere other than head. Presenting cranks out of order on the
 * phone looks like corrupted data, not like a missing sort.
 */
inline uint32_t orderByAge(const Entry *e, uint32_t n, uint32_t *order) {
  if (!e || !order) return 0;
  uint32_t seqs[64];
  uint32_t m = 0;
  for (uint32_t i = 0; i < n && m < 64; i++) {
    if (!e[i].valid) continue;
    uint32_t k = m++;
    while (k > 0 && seqs[k - 1] < e[i].seq) { seqs[k] = seqs[k - 1]; order[k] = order[k - 1]; --k; }
    seqs[k] = e[i].seq;
    order[k] = i;
  }
  return m;
}

/**
 * The slot holding `seq`, or -1.
 *
 * ⚠️ THE WAVEFORM TRANSFER USED TO FIND A SEQ BY LOADING EVERY RECORD. Twelve
 * 32.9 KB reads, each preceded by its own twelve-meta sort, to answer a
 * question the metas alone answer - and when the seq was no longer in the ring
 * (the normal case once the phone's history is deeper than twelve) every one of
 * the 156 opens ran to completion inside a single loop() pass. The caller reads
 * the twelve 96-byte metas once, asks this, and loads the ONE record it names.
 * seq 0 never matches: it is the "never written" value and an invalid slot's.
 */
inline int findSeq(const Entry *e, uint32_t n, uint32_t seq) {
  if (!e || seq == 0) return -1;
  for (uint32_t i = 0; i < n; i++)
    if (e[i].valid && e[i].seq == seq) return (int)i;
  return -1;
}

}  // namespace slots
