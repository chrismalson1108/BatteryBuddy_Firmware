// Which rested readings may anchor the coulomb counter (0.34.0, B2.6).
//
//   c++ -std=c++17 -O1 -Wall -Wextra -I src -o /tmp/oav test/ocvanchor_vectors.cpp && /tmp/oav
//
// est::ocvAnchorDecision (src/OcvAnchor.h) is the rule main.cpp's anchor block
// calls on every OCV-method change (test/mainwiring_vectors.cpp pins the call).
// Synthetic unit vectors, not real data: the in-sample replay of this rule over
// 733a's readings is in the B2.6 build notes, and B3.2 owns the app-side
// replay that scores it.
//
//   publish = m != None && isfinite(volts)
//   anchor  = publish && isfinite(tempC) && (m == TrueRested || !anchored)
//   kind    = TrueRested ? Rested12h : Rested65

#include "../src/OcvAnchor.h"
#include <cmath>
#include <cstdio>

static int fails = 0;
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-78s %s\n", what, got ? "ok" : "FAIL");
}

using est::AnchorReason;
using ocvw::Method;
using soc::AnchorKind;

static bool is(const est::OcvAnchorDecision& d, bool publish, bool anchor, AnchorKind k, AnchorReason r) {
  return d.publish == publish && d.anchor == anchor && d.kind == k && d.reason == r;
}

int main() {
  const float N = NAN;

  std::puts("-- the plan's acceptance rows ----------------------------------------------");
  yes("(Extrapolated, 12.60, NaN) -> published, NOT anchored (temperature)",
      is(est::ocvAnchorDecision(Method::Extrapolated, 12.60f, N, false),
         true, false, AnchorKind::Rested65, AnchorReason::RefusedTempInvalid));
  yes("(TrueRested, 12.60, 30.0) -> anchored, kind 12 h",
      is(est::ocvAnchorDecision(Method::TrueRested, 12.60f, 30.0f, true),
         true, true, AnchorKind::Rested12h, AnchorReason::Anchored));
  yes("(TrueRested, 12.60, 30.0, unanchored) -> anchored, kind 12 h",
      is(est::ocvAnchorDecision(Method::TrueRested, 12.60f, 30.0f, false),
         true, true, AnchorKind::Rested12h, AnchorReason::Anchored));
  yes("(Extrapolated, 12.6, 30, anchored) -> published, NOT anchored (65 while anchored)",
      is(est::ocvAnchorDecision(Method::Extrapolated, 12.6f, 30.0f, true),
         true, false, AnchorKind::Rested65, AnchorReason::Refused65WhileAnchored));
  yes("(Extrapolated, 12.6, 30, unanchored) -> anchored, kind 65",
      is(est::ocvAnchorDecision(Method::Extrapolated, 12.6f, 30.0f, false),
         true, true, AnchorKind::Rested65, AnchorReason::Anchored));
  yes("(SettledTerminal, 12.6, 30, anchored) -> NOT anchored: it is a 65-minute result too",
      is(est::ocvAnchorDecision(Method::SettledTerminal, 12.6f, 30.0f, true),
         true, false, AnchorKind::Rested65, AnchorReason::Refused65WhileAnchored));
  yes("(SettledTerminal, 12.6, 30, unanchored) -> anchored, kind 65",
      is(est::ocvAnchorDecision(Method::SettledTerminal, 12.6f, 30.0f, false),
         true, true, AnchorKind::Rested65, AnchorReason::Anchored));
  // 0.40.0: the 2-10 h projection is a prediction, so it plugs in exactly as the
  // 65-minute result does - kind 65, and never re-anchors an anchored counter.
  yes("(Projected12h, 12.6, 30, anchored) -> published, NOT anchored (a prediction)",
      is(est::ocvAnchorDecision(Method::Projected12h, 12.6f, 30.0f, true),
         true, false, AnchorKind::Rested65, AnchorReason::Refused65WhileAnchored));
  yes("(Projected12h, 12.6, 30, unanchored) -> anchored, kind 65",
      is(est::ocvAnchorDecision(Method::Projected12h, 12.6f, 30.0f, false),
         true, true, AnchorKind::Rested65, AnchorReason::Anchored));
  yes("(Projected12h, 12.6, NaN, unanchored) -> published, NOT anchored (temperature)",
      is(est::ocvAnchorDecision(Method::Projected12h, 12.6f, N, false),
         true, false, AnchorKind::Rested65, AnchorReason::RefusedTempInvalid));
  yes("(None, 12.6, 30) -> nothing",
      is(est::ocvAnchorDecision(Method::None, 12.6f, 30.0f, false),
         false, false, AnchorKind::None, AnchorReason::None));
  yes("(None, 12.6, 30, anchored) -> nothing",
      is(est::ocvAnchorDecision(Method::None, 12.6f, 30.0f, true),
         false, false, AnchorKind::None, AnchorReason::None));
  yes("(TrueRested, NaN volts, 30) -> nothing",
      is(est::ocvAnchorDecision(Method::TrueRested, N, 30.0f, false),
         false, false, AnchorKind::None, AnchorReason::None));
  yes("(Extrapolated, NaN volts, 30) -> nothing",
      is(est::ocvAnchorDecision(Method::Extrapolated, N, 30.0f, false),
         false, false, AnchorKind::None, AnchorReason::None));
  yes("(TrueRested, +Inf volts, 30) -> nothing",
      is(est::ocvAnchorDecision(Method::TrueRested, INFINITY, 30.0f, false),
         false, false, AnchorKind::None, AnchorReason::None));

  std::puts("\n-- the temperature refusal holds for every method and anchor state ----------");
  {
    const Method ms[] = { Method::Extrapolated, Method::TrueRested, Method::SettledTerminal };
    const float ts[] = { N, INFINITY, -INFINITY };
    bool all = true;
    for (Method m : ms)
      for (float t : ts)
        for (int a = 0; a < 2; ++a) {
          const est::OcvAnchorDecision d = est::ocvAnchorDecision(m, 12.5f, t, a != 0);
          all = all && d.publish && !d.anchor && d.reason == AnchorReason::RefusedTempInvalid;
        }
    yes("no anchor from a non-finite temperature, ever (3 methods x 3 x 2); still published", all);
  }
  {
    // Cold and hot are measurements, not refusals: the window and the curve
    // handle them; this rule only refuses what was not measured.
    yes("a measured -25 C anchors a TrueRested reading",
        est::ocvAnchorDecision(Method::TrueRested, 12.7f, -25.0f, true).anchor);
    yes("a measured 0 C anchors a TrueRested reading",
        est::ocvAnchorDecision(Method::TrueRested, 12.7f, 0.0f, true).anchor);
  }

  std::puts("\n-- mutation pins: each line fails if its operator is changed ----------------");
  // remove isfinite(volts): a NaN reading would be published (and anchored)
  yes("[isfinite(volts)] NaN volts is not published", !est::ocvAnchorDecision(Method::TrueRested, N, 20.0f, false).publish);
  // remove isfinite(tempC): a NaN temperature would anchor
  yes("[isfinite(tempC)] NaN temperature does not anchor", !est::ocvAnchorDecision(Method::TrueRested, 12.6f, N, false).anchor);
  // && -> || in publish: None with finite volts would publish
  yes("[publish &&] None with finite volts is not published", !est::ocvAnchorDecision(Method::None, 12.6f, 20.0f, false).publish);
  // && -> || in anchor: a 65-minute result while anchored would anchor
  yes("[anchor &&] 65-minute while anchored does not anchor", !est::ocvAnchorDecision(Method::Extrapolated, 12.6f, 20.0f, true).anchor);
  // the TrueRested exception dropped: a 12-hour reading would not re-anchor
  yes("[TrueRested ||] a 12-hour reading re-anchors an anchored counter", est::ocvAnchorDecision(Method::TrueRested, 12.6f, 20.0f, true).anchor);
  // the kind swapped
  yes("[kind] TrueRested is Rested12h, Extrapolated is Rested65",
      est::ocvAnchorDecision(Method::TrueRested, 12.6f, 20.0f, false).kind == AnchorKind::Rested12h
      && est::ocvAnchorDecision(Method::Extrapolated, 12.6f, 20.0f, false).kind == AnchorKind::Rested65);

  std::puts("\n-- the enum values are what the console and NVS store ----------------------");
  yes("AnchorKind None 0, Rested65 1, Rested12h 2 (NVS key anc_k)",
      (int)AnchorKind::None == 0 && (int)AnchorKind::Rested65 == 1 && (int)AnchorKind::Rested12h == 2);
  yes("every reason has a console name",
      est::anchorReasonName(AnchorReason::Anchored)[0] != '?' &&
      est::anchorReasonName(AnchorReason::RefusedTempInvalid)[0] != '?' &&
      est::anchorReasonName(AnchorReason::Refused65WhileAnchored)[0] != '?' &&
      est::anchorReasonName(AnchorReason::None)[0] != '?');

  std::printf("\n%s  (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
