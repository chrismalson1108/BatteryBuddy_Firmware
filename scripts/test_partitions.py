"""The partition tables, and the platformio.ini env that uses one (0.46.0).

Run from the repository root (scripts/run_host_tests.sh does):
    python3 scripts/test_partitions.py

!! WHAT THIS PROTECTS. A partition table cannot be fixed over the air - it
arrives only by USB - so a wrong offset or size ships to a board and stays
there. partitions_wifi16.csv is the env's table again from 0.45.1/0.46.0 (16 MB
header, WiFi compiled out); partitions_ota.csv stays because boards USB-flashed
with 0.45.0 run on it and take OTA. Both must keep LittleFS at exactly the size
FlashLayout.h and the storage harness prove the worst case against.

RE-PINNED for 0.46.0 (Chris, 2026-11-05): one image is published to BOTH
`stable-wifi16` and plain `stable` (beta likewise), so the image must fit the
SMALLER slot - partitions_ota.csv's 1.5 MiB - which release_publish.py
enforces, and the workflow must hand it both channels.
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
    flash_layout = (ROOT / "src/FlashLayout.h").read_text(encoding="utf-8")
    m = re.search(r"kPartitionBlocks\s*=\s*(0x[0-9A-Fa-f]+)u?\s*/\s*kBlockBytes", flash_layout)
    check("FlashLayout.h sizes its rings against a literal partition size", m is not None)

    # ---- the 4 MB table: 0.45.0's, and every board USB-flashed with it (they take 0.46.0 by OTA) ----
    check("4 MB: nvs at 0x9000, 0x5000", (four["nvs"]["off"], four["nvs"]["size"]) == (0x9000, 0x5000))
    check("4 MB: otadata at 0xe000, 0x2000", (four["otadata"]["off"], four["otadata"]["size"]) == (0xE000, 0x2000))
    check("4 MB: two OTA slots, ota_0 and ota_1",
          four["app0"]["sub"] == "ota_0" and four["app1"]["sub"] == "ota_1")
    check("4 MB: app0 at 0x10000, 1.5 MiB", four["app0"]["off"] == 0x10000 and four["app0"]["size"] == 0x180000)
    check("4 MB: app1 at 0x190000, 1.5 MiB", four["app1"]["off"] == 0x190000 and four["app1"]["size"] == 0x180000)
    check("4 MB: spiffs at 0x310000, 0xE0000", four["spiffs"]["off"] == 0x310000 and four["spiffs"]["size"] == 0xE0000)
    if m:
        check("4 MB: spiffs is the size FlashLayout.h and the storage harness assume",
              four["spiffs"]["size"] == int(m.group(1), 16))
    check("4 MB: spiffs keeps the label LittleFS mounts by", "spiffs" in four and four["spiffs"]["sub"] == "spiffs")
    check("4 MB: coredump 64 KB at 0x3F0000 (CLAUDE.md's esptool command)",
          four["coredump"]["off"] == 0x3F0000 and four["coredump"]["size"] == 0x10000)
    contiguous_and_bounded(four, 4 * 1024 * 1024, "4 MB")

    # ---- the wifi16 table: the env's from 0.45.1/0.46.0, and on every board flashed with 0.35-0.44 ----
    for n in ("nvs", "otadata"):
        check(f"wifi16: {n} identical to the 4 MB table", w16[n] == four[n])
    check("wifi16: two OTA slots, ota_0 and ota_1",
          w16["app0"]["sub"] == "ota_0" and w16["app1"]["sub"] == "ota_1")
    check("wifi16: both slots 3 MiB", w16["app0"]["size"] == w16["app1"]["size"] == 0x300000)
    check("wifi16: app slots 64 KB aligned", w16["app0"]["off"] % 0x10000 == 0 and w16["app1"]["off"] % 0x10000 == 0)
    if m:
        check("wifi16: spiffs is the size FlashLayout.h and the storage harness assume",
              w16["spiffs"]["size"] == int(m.group(1), 16))
    check("wifi16: spiffs keeps the label LittleFS mounts by", "spiffs" in w16 and w16["spiffs"]["sub"] == "spiffs")
    check("wifi16: coredump 64 KB at 0x6F0000 (PLAN_WIFI_UPLINK.md section 2)",
          w16["coredump"]["off"] == 0x6F0000 and w16["coredump"]["size"] == 0x10000)
    contiguous_and_bounded(w16, 16 * 1024 * 1024, "wifi16")
    check("an image that fits a 4 MB slot fits a wifi16 slot (OTA to a board still on that table)",
          four["app0"]["size"] <= w16["app0"]["size"])

    # ---- platformio.ini agrees ----
    ini = (ROOT / "platformio.ini").read_text(encoding="ascii")
    env = env_block(ini, "batterybuddy_wifi16")
    check("exactly one env, batterybuddy_wifi16", re.findall(r"^\[env:([^\]]+)\]", ini, re.M) == ["batterybuddy_wifi16"])
    check("default env is batterybuddy_wifi16", re.search(r"^default_envs\s*=\s*batterybuddy_wifi16\s*$", ini, re.M) is not None)
    # 0.46.0 (stage A's): the 16 MB table, with the upload guard that refuses a smaller chip.
    check("the env uses partitions_wifi16.csv", "board_build.partitions = partitions_wifi16.csv" in env)
    check("the env tells the uploader 16MB", "board_upload.flash_size = 16MB" in env)
    check("the env runs check_flash_size.py before an upload (a 16 MB header crash-loops a 4 MB chip)",
          "post:scripts/check_flash_size.py" in ini)
    mm = re.search(r"board_upload\.maximum_size\s*=\s*(\d+)", env)
    check("the env's size check is the wifi16 table's app slot", mm is not None and int(mm.group(1)) == w16["app0"]["size"])
    check("the env builds with BB_WIFI=0", "build_flags = -Wall -Wextra -DBB_WIFI=0" in env)

    # ---- the publisher ----
    pub = (ROOT / "scripts/release_publish.py").read_text(encoding="utf-8")
    check("release_publish.py's slot is partitions_ota.csv's app slot, the smaller of the two",
          f'APP_PARTITION_BYTES = {hex(four["app0"]["size"])}' in pub)
    check("release_publish.py reads this env's bin", '.pio/build/batterybuddy_wifi16/firmware.bin' in pub)
    check("release_publish.py publishes a tier to both channels (TIERS: -wifi16 and plain)",
          '"stable": ("stable-wifi16", "stable")' in pub and '"beta": ("beta-wifi16", "beta")' in pub)
    rel = (ROOT / ".github/workflows/firmware-release.yml").read_text(encoding="utf-8")
    both = "CHANNELS: ${{ format('{0}-wifi16 {0}', inputs.channel || 'stable') }}"
    check("firmware-release.yml gates AND publishes both channels of the tier (CHANNELS twice)",
          rel.count(both) == 2)
    check("...and no step still sets a single CHANNEL", not re.search(r"^\s+CHANNEL:", rel, re.M))
    check("...the version gate runs before the build",
          rel.find("scripts/release_check.py") < rel.find("pio run -e batterybuddy_wifi16")
          < rel.find("scripts/release_publish.py"))
    for wf in ("firmware-test.yml", "firmware-release.yml"):
        y = (ROOT / ".github/workflows" / wf).read_text(encoding="utf-8")
        check(f"{wf} never names the retired 4 MB env",
              not re.search(r"-e batterybuddy\s*$|build/batterybuddy/", y, re.M))

    print(f"\n{'FAILED' if fails else 'all ok'} ({fails} failures)")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
