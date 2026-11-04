"""The partition table, and the platformio.ini env that uses it (0.42.0).

Run from the repository root (scripts/run_host_tests.sh does):
    python3 scripts/test_partitions.py

!! WHAT THIS PROTECTS. A partition table cannot be fixed over the air - it
arrives only by USB - so a wrong offset or size ships to a board and stays
there. partitions_wifi16.csv is the only table: it must keep LittleFS at exactly
the size FlashLayout.h and the storage harness prove the worst case against, and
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
    w16 = table("partitions_wifi16.csv")

    check("the 4 MB table is gone", not (ROOT / "partitions_ota.csv").exists())
    check("wifi16: nvs at 0x9000, 0x5000", (w16["nvs"]["off"], w16["nvs"]["size"]) == (0x9000, 0x5000))
    check("wifi16: otadata at 0xe000, 0x2000", (w16["otadata"]["off"], w16["otadata"]["size"]) == (0xE000, 0x2000))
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

    # ---- platformio.ini agrees ----
    ini = (ROOT / "platformio.ini").read_text(encoding="ascii")
    wifi = env_block(ini, "batterybuddy_wifi16")
    check("exactly one env, batterybuddy_wifi16", re.findall(r"^\[env:([^\]]+)\]", ini, re.M) == ["batterybuddy_wifi16"])
    check("default env is batterybuddy_wifi16", re.search(r"^default_envs\s*=\s*batterybuddy_wifi16\s*$", ini, re.M) is not None)
    check("wifi16 uses partitions_wifi16.csv", "board_build.partitions = partitions_wifi16.csv" in wifi)
    check("wifi16 tells the uploader 16MB", "board_upload.flash_size = 16MB" in wifi)
    mm = re.search(r"board_upload\.maximum_size\s*=\s*(\d+)", wifi)
    check("wifi16's size check is its app slot", mm is not None and int(mm.group(1)) == w16["app0"]["size"])
    check("wifi16 defines BB_WIFI=1", "build_flags = -Wall -Wextra -DBB_WIFI=1" in wifi)

    # ---- the publisher ----
    pub = (ROOT / "scripts/release_publish.py").read_text(encoding="utf-8")
    check("release_publish.py's slot is partitions_wifi16.csv's app slot",
          f'APP_PARTITION_BYTES = {hex(w16["app0"]["size"])}' in pub)
    check("release_publish.py reads this env's bin", '.pio/build/batterybuddy_wifi16/firmware.bin' in pub)
    for wf in ("firmware-test.yml", "firmware-release.yml"):
        y = (ROOT / ".github/workflows" / wf).read_text(encoding="utf-8")
        check(f"{wf} never names the retired env or table",
              not re.search(r"-e batterybuddy\s*$|build/batterybuddy/|^\s+- 'partitions_ota", y, re.M))

    print(f"\n{'FAILED' if fails else 'all ok'} ({fails} failures)")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
