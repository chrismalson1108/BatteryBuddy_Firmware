"""Tests for scripts/check_rtc_layout.py, on nm output shaped like the board's.
Run from the repo root: python3 scripts/test_check_rtc_layout.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_rtc_layout as c  # noqa: E402

GOOD = """50000200 A _rtc_noinit_start
50000200 00000020 b _ZN12_GLOBAL__N_18g_crumbsE
50000220 00000014 b _ZN12_GLOBAL__N_17g_savedE
50000238 00000008 b s_rtc_last_ticks
50000240 00000008 b s_esp_rtc_time_us
50000248 A _rtc_noinit_end
"""

# The 0.47.0 draft: a 4-byte marker linked first.
DRAFT = """50000200 A _rtc_noinit_start
50000200 00000004 b _ZN3clk12_GLOBAL__N_117g_rtc_phone_magicE
50000204 00000020 b _ZN12_GLOBAL__N_18g_crumbsE
50000224 00000014 b _ZN12_GLOBAL__N_17g_savedE
50000238 00000008 b s_rtc_last_ticks
50000240 00000008 b s_esp_rtc_time_us
50000248 A _rtc_noinit_end
"""

fails = 0


def expect(what, ok):
    global fails
    print("%-70s %s" % (what, "ok" if ok else "FAIL"))
    if not ok:
        fails += 1


expect("0.46.0's layout passes", c.check(GOOD) == [])
p = c.check(DRAFT)
expect("the 0.47.0 draft fails: g_crumbs moved", any("g_crumbs" in x and "MOVED" in x for x in p))
expect("...and g_saved moved", any("g_saved" in x and "MOVED" in x for x in p))
expect("...and the new symbol is named", any("g_rtc_phone_magic" in x for x in p))
moved_idf = GOOD.replace("50000238 00000008 b s_rtc_last_ticks", "50000240 00000008 b s_rtc_last_ticks")
expect("an IDF clock word that moved fails", any("s_rtc_last_ticks" in x for x in c.check(moved_idf)))
appended = GOOD.replace("50000248 A _rtc_noinit_end", "50000248 00000004 b g_new\n5000024c A _rtc_noinit_end")
expect("a new symbol AFTER every pinned one passes", c.check(appended) == [])
expect("no noinit markers: refused, not passed", c.check("50000200 00000020 b x\n") != [])
expect("a missing pinned symbol fails", any("missing" in x for x in c.check(GOOD.replace("s_esp_rtc_time_us", "zz"))))

print("\n%s (%d failure%s)" % ("FAILED" if fails else "all tests pass", fails, "" if fails == 1 else "s"))
sys.exit(1 if fails else 0)
