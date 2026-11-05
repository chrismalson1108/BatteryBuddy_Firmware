#!/usr/bin/env python3
"""Upload firmware.bin to Supabase Storage and record the release.

ORDER IS DELIBERATE: the object is uploaded FIRST and the row inserted second.
A row pointing at a missing object is an update the app offers and cannot
deliver - it fails in the user's hand, halfway through a BLE transfer, in a car
park. An object with no row is invisible and costs 1.2 MB of storage. Only one
of those two is worth avoiding.

Two integrity values are recorded, and they do different jobs - do not confuse
them:

  crc32   is the check the DEVICE performs. It is computed here from the exact
          bytes uploaded, the app hands it to the board in OtaBegin, and the
          board streams a CRC-32 over the image as it arrives and refuses to
          swap partitions on a mismatch. BLE delivers the image in hundreds of
          chunks over minutes, and a truncated transfer that still boots is how
          a board is bricked in an engine bay; the length alone does not catch
          it. This is the only check the board makes.
  sha256  is PROVENANCE, not verification. It names the exact bytes a row refers
          to (it is also in the object path) so a published release can be
          matched to a build artifact later. The device never sees it and does
          not check it, so a row's sha256 protects nothing in the field. Neither
          value is a signature: both are computed by whoever holds the upload
          key, so they catch corruption, not tampering.
"""

import binascii
import hashlib
import json
import os
import sys
import urllib.error
import urllib.request
from pathlib import Path

BIN = Path(".pio/build/batterybuddy_wifi16/firmware.bin")
# app0/app1 are 0x300000 in partitions_wifi16.csv. With WiFi (stage B, 0.45.2)
# the image needs that slot. A board on partitions_ota.csv (0.45.0 by USB, or a
# 4 MB DevKit) runs a build with no GATT.WIFI, so its app asks plain `stable`
# and is never offered this channel; Ota.cpp's beginAllowed refuses an image
# bigger than the running slot all the same. An image over 0x300000 cannot be
# flashed, and finding out on the device wastes a whole BLE transfer.
APP_PARTITION_BYTES = 0x300000
STEM = "batterybuddy-wifi16"

# !! ONE BUILD SINCE 0.42.0, AND IT PUBLISHES ONLY TO THE CHANNELS THE APP ASKS
# OF A BOARD RUNNING IT. firmwareChannelFor() sends a board with CHR_WIFI to
# stable-wifi16 / beta-wifi16 and a board without it to plain stable, so a row on
# plain stable would never reach this build and would be offered to any board
# still on the retired 4 MB image, whose 1.5 MiB slot cannot hold it.
# !! FROM 0.45.0 (BB_WIFI=0) A BOARD RUNNING THIS BUILD HAS NO CHR_WIFI, so its
# app asks plain `stable` and will not see the next release published here.
# Decide that before the next release (CLAUDE.md, flash budget).
CHANNELS = ("stable-wifi16", "beta-wifi16")


def check_channel(channel: str) -> None:
    if channel not in CHANNELS:
        raise SystemExit(
            f"release_publish.py: refusing channel {channel!r}; this build publishes only to {CHANNELS}. "
            "Plain 'stable' / 'beta' are what the app offers a board WITHOUT WiFi firmware.")


def post(url: str, key: str, path: str, body: bytes, content_type: str, extra=None):
    headers = {
        "apikey": key,
        "Authorization": f"Bearer {key}",
        "Content-Type": content_type,
    }
    headers.update(extra or {})
    req = urllib.request.Request(f"{url}{path}", data=body, headers=headers, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=120) as r:
            return r.status, r.read().decode("utf-8", "replace")
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode("utf-8", "replace")


def main() -> None:
    url = os.environ["URL"].rstrip("/")
    key = os.environ["KEY"]
    channel = os.environ["CHANNEL"]
    version = os.environ["VERSION"]
    code = int(os.environ["CODE"])
    git_sha = os.environ["GIT_SHA"]
    notes = (os.environ.get("NOTES") or "").strip()[:2000]

    check_channel(channel)
    if not BIN.is_file():
        raise SystemExit(f"release_publish.py: {BIN} does not exist - did the build run?")

    blob = BIN.read_bytes()
    digest = hashlib.sha256(blob).hexdigest()
    # CRC-32/IEEE, the check the DEVICE performs. binascii.crc32 is the same
    # algorithm as crc32Update() in src/Ota.cpp - verified against it on the
    # host, including incremental chaining. Masked to unsigned because Postgres
    # `integer` is signed and a high bit would arrive negative.
    crc = binascii.crc32(blob) & 0xFFFFFFFF

    if len(blob) > APP_PARTITION_BYTES:
        raise SystemExit(
            f"release_publish.py: firmware is {len(blob)} bytes, over the "
            f"{APP_PARTITION_BYTES}-byte app partition. It cannot be flashed. "
            "Refusing here rather than letting a device discover it after a "
            "multi-minute BLE transfer."
        )

    # Path carries the version AND the sha, so two builds of one version can
    # never collide on a stale object - and the object name alone identifies
    # exactly which bytes it is.
    obj = f"{channel}/{STEM}-{version}-{digest[:12]}.bin"

    print(f"release_publish.py: {len(blob)} bytes, sha256 {digest}, crc32 {crc}")
    print(f"release_publish.py: -> firmware/{obj}")

    status, body = post(
        url, key, f"/storage/v1/object/firmware/{obj}", blob,
        "application/octet-stream", {"x-upsert": "true"},
    )
    if status >= 300:
        raise SystemExit(f"release_publish.py: upload failed ({status})\n{body[:600]}")

    row = {
        "version": version,
        "version_code": code,
        "git_sha": git_sha,
        "bin_path": obj,
        "size_bytes": len(blob),
        "sha256": digest,
        "crc32": crc,
        "channel": channel,
        "notes": notes or None,
    }
    status, body = post(
        url, key, "/rest/v1/firmware_releases", json.dumps(row).encode(),
        "application/json", {"Prefer": "return=representation"},
    )
    if status == 409:
        raise SystemExit(
            f"release_publish.py: {version} already exists on {channel} (409).\n"
            "The unique(version_code, channel) constraint caught what "
            "release_check.py is supposed to catch first - so the check was "
            "skipped or raced. The object is uploaded and harmless; bump the "
            "version in src/Version.h and push again.\n" + body[:400]
        )
    if status >= 300:
        raise SystemExit(
            f"release_publish.py: insert failed ({status})\n{body[:600]}\n\n"
            f"The object IS uploaded at firmware/{obj}. No row means the app "
            "will not offer it, which is the safe half of this failure."
        )

    print(f"release_publish.py: published {version} on {channel}")
    if (gh := os.environ.get("GITHUB_STEP_SUMMARY")):
        Path(gh).write_text(
            f"### Firmware {version} published to `{channel}`\n\n"
            f"- **{len(blob):,} bytes** ({len(blob)/APP_PARTITION_BYTES:.0%} of the app partition)\n"
            f"- `sha256:{digest}`\n"
            f"- commit `{git_sha[:12]}`\n\n"
            "The app will offer this to any board reporting a lower version.\n",
            encoding="utf-8",
        )


if __name__ == "__main__":
    main()
