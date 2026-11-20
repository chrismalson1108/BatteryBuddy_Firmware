"""Pin every RTC_NOINIT symbol's address in the built firmware ELF.

WHY THIS EXISTS (0.47.0, review R-F2 of app OPEN_WORK E45 F2). RTC slow memory
keeps its contents through a software reset - a watchdog, a panic, a reboot
command and the reboot at the end of EVERY OTA. Three things live there, at
addresses fixed by the LINK ORDER of .rtc_noinit, not by name:

    g_crumbs           CrashReport.cpp - why the board last died (DeviceInfo 16-29)
    g_saved            TempSense.cpp   - TempStuck's stuck-sensor state
    s_rtc_last_ticks   ESP-IDF         - the RTC time carried through the reset,
    s_esp_rtc_time_us  ESP-IDF           so the clock survives an OTA reboot

An OTA reboots from the old image's layout into the new image's. If any of
these moved, the new image reads the old image's bytes at the wrong place: the
crash report after the update is garbage or lost, TempStuck forgets, and - for
the two IDF words - the clock comes up wrong after every OTA. Our objects link
before the IDF archives, so ANY RTC_NOINIT variable added to src/ or lib/ moves
the IDF words, unless alignment padding happens to absorb it; a 4-byte marker
added in a 0.47.0 draft moved g_crumbs and g_saved and only missed the IDF
words by that padding.

So: every symbol below must sit at exactly the address 0.46.0 put it at, and
nothing new may sit before any of them. A NEW RTC variable needs this table
changed, a stated one-time reset in its PR, and a reviewer's eyes.

USAGE. check_rtc_layout.py <firmware.elf> [--nm <nm>]. The nm defaults to
$NM, then the PlatformIO xtensa toolchain. CI runs it after `pio run`;
run_host_tests.sh runs it when a built ELF and an nm are present.

Pure ASCII, like every script here (check_ascii.py).
"""
import glob
import os
import subprocess
import sys

# 0.46.0 (ec6dca9), the layout every board in the field runs: name -> (address, size).
EXPECTED = {
    "_ZN12_GLOBAL__N_18g_crumbsE": (0x50000200, 0x20),
    "_ZN12_GLOBAL__N_17g_savedE": (0x50000220, 0x14),
    "s_rtc_last_ticks": (0x50000238, 0x8),
    "s_esp_rtc_time_us": (0x50000240, 0x8),
}


def parse_nm(text):
    """nm -n -S lines -> (symbols: {name: (addr, size)}, noinit_start, noinit_end)."""
    syms = {}
    start = end = None
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == "_rtc_noinit_start":
            start = int(parts[0], 16)
        elif len(parts) == 3 and parts[2] == "_rtc_noinit_end":
            end = int(parts[0], 16)
        elif len(parts) == 4:
            try:
                syms[parts[3]] = (int(parts[0], 16), int(parts[1], 16))
            except ValueError:
                pass
    return syms, start, end


def check(text):
    """Returns a list of problems; empty means the layout is 0.46.0's."""
    syms, start, end = parse_nm(text)
    problems = []
    if start is None or end is None:
        return ["no _rtc_noinit_start/_rtc_noinit_end in the nm output - not the board's ELF?"]
    for name, (addr, size) in sorted(EXPECTED.items(), key=lambda kv: kv[1][0]):
        got = syms.get(name)
        if got is None:
            problems.append("%s is missing from .rtc_noinit" % name)
        elif got[0] != addr:
            problems.append("%s MOVED: 0x%08x, was 0x%08x" % (name, got[0], addr))
        elif got[1] != size:
            problems.append("%s changed size: 0x%x, was 0x%x" % (name, got[1], size))
    last_end = max(a + s for a, s in EXPECTED.values())
    for name, (addr, size) in syms.items():
        if name in EXPECTED or not (start <= addr < end):
            continue
        if addr < last_end:
            problems.append("NEW RTC_NOINIT symbol %s at 0x%08x sits among the pinned ones" % (name, addr))
    return problems


def find_nm():
    if os.environ.get("NM"):
        return os.environ["NM"]
    hits = sorted(glob.glob(os.path.expanduser("~/.platformio/packages/toolchain-xtensa*/bin/xtensa-esp32-elf-nm"))) \
        + sorted(glob.glob(os.path.expanduser("~/.platformio/packages/toolchain-xtensa*/bin/xtensa-esp32-elf-gcc-nm")))
    return hits[0] if hits else None


def main(argv):
    if len(argv) < 2:
        print("usage: check_rtc_layout.py <firmware.elf> [--nm <nm>]")
        return 2
    elf = argv[1]
    nm = argv[argv.index("--nm") + 1] if "--nm" in argv else find_nm()
    if not nm:
        print("check_rtc_layout: no nm found (set NM or install the PlatformIO xtensa toolchain)")
        return 2
    out = subprocess.run([nm, "-n", "-S", elf], capture_output=True, text=True, check=True).stdout
    problems = check(out)
    if problems:
        print("RTC LAYOUT: FAIL - an OTA from 0.46.0 would read the wrong RTC bytes")
        for p in problems:
            print("  " + p)
        return 1
    print("RTC LAYOUT: PASS - every .rtc_noinit symbol where 0.46.0 put it")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
