"""Both partition tables, and the platformio.ini envs that use them (0.35.0).

Run from the repository root (scripts/run_host_tests.sh does):
    python3 scripts/test_partitions.py

!! WHAT THIS PROTECTS. A partition table cannot be fixed over the air - it
arrives only by USB - so a wrong offset or size ships to a board and stays
there. Two tables now exist:

  partitions_ota.csv     the 4 MB boards (every board in the field today)
  partitions_wifi16.csv  the 16 MB wifi16 build (docs/PLAN_WIFI_UPLINK.md)

and the second must not disturb the first, must keep LittleFS at exactly the
size FlashLayout.h and the storage harness prove the worst case against, and
must agree with what platformio.ini tells the size check and the uploader.
"""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
fails = 0


def check(what, ok):
    global fails
    if not ok:
        fails += 1
    print(f"{'ok  ' if ok else 'FAIL'} {what}")


def table(name):
    rows = {}
    for line in (ROOT / name).read_text(encoding="ascii").splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        cols = [c.strip() for c in line.split(",")]
        rows[cols[0]] = {"type": cols[1], "sub": cols[2],
                         "off": int(cols[3], 16), "size": int(cols[4], 16)}
    return rows


def contiguous_and_bounded(rows, flash_bytes, label):
    spans = sorted((r["off"], r["off"] + r["size"], n) for n, r in rows.items())
    check(f"{label}: first partition starts at 0x9000 (after the bootloader and table)", spans[0][0] == 0x9000)
    for (a0, a1, an), (b0, b1, bn) in zip(spans, spans[1:]):
        check(f"{label}: {an} ends where {bn} starts (no gap, no overlap)", a1 == b0)
    check(f"{label}: everything inside {flash_bytes // (1024 * 1024)} MB", spans[-1][1] <= flash_bytes)


def env_block(ini, name):
    m = re.search(r"^\[env:" + re.escape(name) + r"\]\n(.*?)(?=^\[|\Z)", ini, re.S | re.M)
    return m.group(1) if m else ""


def main():
    four = table("partitions_ota.csv")
    w16 = table("partitions_wifi16.csv")

    # ---- the 4 MB table: every board in the field. Unchanged by 0.35.0. ----
    check("4 MB: app0 at 0x10000, 1.5 MiB", four["app0"]["off"] == 0x10000 and four["app0"]["size"] == 0x180000)
    check("4 MB: app1 at 0x190000, 1.5 MiB", four["app1"]["off"] == 0x190000 and four["app1"]["size"] == 0x180000)
    check("4 MB: spiffs at 0x310000, 0xE0000", four["spiffs"]["off"] == 0x310000 and four["spiffs"]["size"] == 0xE0000)
    check("4 MB: coredump at 0x3F0000 (CLAUDE.md's esptool command)", four["coredump"]["off"] == 0x3F0000)
    contiguous_and_bounded(four, 4 * 1024 * 1024, "4 MB")

    # ---- the wifi16 table ----
    for n in ("nvs", "otadata"):
        check(f"wifi16: {n} identical to the 4 MB table", w16[n] == four[n])
    check("wifi16: two OTA slots, ota_0 and ota_1",
          w16["app0"]["sub"] == "ota_0" and w16["app1"]["sub"] == "ota_1")
    check("wifi16: both slots 3 MiB", w16["app0"]["size"] == w16["app1"]["size"] == 0x300000)
    check("wifi16: app slots 64 KB aligned", w16["app0"]["off"] % 0x10000 == 0 and w16["app1"]["off"] % 0x10000 == 0)
    flash_layout = (ROOT / "src/FlashLayout.h").read_text(encoding="utf-8")
    m = re.search(r"kPartitionBlocks\s*=\s*(0x[0-9A-Fa-f]+)u?\s*/\s*kBlockBytes", flash_layout)
    check("FlashLayout.h sizes its rings against a literal partition size", m is not None)
    if m:
        check("wifi16: spiffs is the size FlashLayout.h and the storage harness assume",
              w16["spiffs"]["size"] == int(m.group(1), 16))
    check("wifi16: spiffs keeps the label LittleFS mounts by", "spiffs" in w16 and w16["spiffs"]["sub"] == "spiffs")
    check("wifi16: coredump 64 KB at 0x6F0000 (PLAN_WIFI_UPLINK.md section 2)",
          w16["coredump"]["off"] == 0x6F0000 and w16["coredump"]["size"] == 0x10000)
    contiguous_and_bounded(w16, 16 * 1024 * 1024, "wifi16")

    # ---- platformio.ini agrees with both ----
    ini = (ROOT / "platformio.ini").read_text(encoding="ascii")
    base = env_block(ini, "batterybuddy")
    wifi = env_block(ini, "batterybuddy_wifi16")
    # 2026-10-23, Chris: a plain Upload flashes the 16 MB DevKit's WiFi build.
    # A 4 MB module is flashed with -e batterybuddy; CI and releases always name the env.
    check("default env is batterybuddy_wifi16", re.search(r"^default_envs\s*=\s*batterybuddy_wifi16\s*$", ini, re.M) is not None)
    check("the 4 MB env uses partitions_ota.csv", "board_build.partitions = partitions_ota.csv" in base)
    check("the 4 MB env never defines BB_WIFI", "BB_WIFI" not in base)
    check("wifi16 extends the 4 MB env (one platform pin, one library list)", "extends = env:batterybuddy" in wifi)
    check("wifi16 uses partitions_wifi16.csv", "board_build.partitions = partitions_wifi16.csv" in wifi)
    check("wifi16 tells the uploader 16MB", "board_upload.flash_size = 16MB" in wifi)
    mm = re.search(r"board_upload\.maximum_size\s*=\s*(\d+)", wifi)
    check("wifi16's size check is its app slot", mm is not None and int(mm.group(1)) == w16["app0"]["size"])
    check("wifi16 defines BB_WIFI=1 on top of the base flags",
          "build_flags = ${env:batterybuddy.build_flags} -DBB_WIFI=1" in wifi)

    # ---- the publisher's slot sizes ----
    pub = (ROOT / "scripts/release_publish.py").read_text(encoding="utf-8")
    check("release_publish.py defaults to the 4 MB slot (0x180000)", "0x180000" in pub)
    check("release_publish.py's wifi16 slot is partitions_wifi16.csv's app slot",
          f'"slot": {hex(w16["app0"]["size"])}' in pub)

    print(f"\n{'FAILED' if fails else 'all ok'} ({fails} failures)")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
