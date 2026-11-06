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
# app0/app1 are 0x180000 on a board still on partitions_ota.csv (0.45.0's 4 MB
# table) and 0x300000 on partitions_wifi16.csv (0.46.0's), so the smaller one is
# what an image must fit. An image over it cannot be flashed, and finding out
# on the device wastes a whole BLE transfer. It is ALSO what makes plain
# `stable` safe: every board that asks that channel has at least this slot.
APP_PARTITION_BYTES = 0x180000
STEM = "batterybuddy-wifi16"

# !! FROM 0.46.0 ONE IMAGE GOES TO BOTH CHANNELS OF A TIER, IN ONE RUN.
# The app picks the channel from the board (firmwareChannelFor): a board with
# CHR_WIFI asks `stable-wifi16`, a board without it asks plain `stable`. 0.45.0
# and 0.46.0 are built with BB_WIFI=0 and have no CHR_WIFI, so a board running
# them asks `stable`; a board still on a 0.35-0.44 WiFi build asks
# `stable-wifi16`. Publishing to one of the two ships to half the fleet and
# tells the other half it is up to date, with no error anywhere - so a lone
# channel is REFUSED, and the pair is the only accepted shape.
# Plain `stable` has been frozen at 0.41.0 since 0.42.0 retired the 4 MB build.
# The no-WiFi image fits every board's slot (the check above), and an OTA never
# touches the bootloader or the table, so a board on the 4 MB table keeps its
# 4 MB header and boots it.
TIERS = {
    "stable": ("stable-wifi16", "stable"),
    "beta": ("beta-wifi16", "beta"),
}


def parse_channels(raw: str) -> tuple:
    """CHANNELS -> the tier's pair, in publish order; refuses anything else."""
    got = tuple(raw.replace(",", " ").split())
    for pair in TIERS.values():
        if sorted(got) == sorted(pair):
            return pair
    raise SystemExit(
        f"release_publish.py: refusing channels {got!r}; one image goes to BOTH channels of a tier: "
        + " or ".join(repr(" ".join(p)) for p in TIERS.values())
        + ". A board WITH CHR_WIFI asks the -wifi16 channel and one WITHOUT asks the plain one, "
        "so publishing to only one ships to half the boards and tells the rest they are up to date.")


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
    if os.environ.get("CHANNEL") and not os.environ.get("CHANNELS"):
        raise SystemExit("release_publish.py: CHANNEL is the old single-channel form; set CHANNELS "
                         "to both channels of the tier (see TIERS).")
    channels = parse_channels(os.environ.get("CHANNELS", ""))
    version = os.environ["VERSION"]
    code = int(os.environ["CODE"])
    git_sha = os.environ["GIT_SHA"]
    notes = (os.environ.get("NOTES") or "").strip()[:2000]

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

    print(f"release_publish.py: {len(blob)} bytes, sha256 {digest}, crc32 {crc}")

    # Path carries the channel, the version AND the sha, so two builds of one
    # version can never collide on a stale object - and the object name alone
    # identifies exactly which bytes it is. Every object first, then the rows.
    rows = []
    for channel in channels:
        obj = f"{channel}/{STEM}-{version}-{digest[:12]}.bin"
        print(f"release_publish.py: -> firmware/{obj}")
        status, body = post(
            url, key, f"/storage/v1/object/firmware/{obj}", blob,
            "application/octet-stream", {"x-upsert": "true"},
        )
        if status >= 300:
            raise SystemExit(f"release_publish.py: upload to {channel} failed ({status})\n{body[:600]}\n"
                             "No row was inserted on either channel.")
        rows.append({
            "version": version,
            "version_code": code,
            "git_sha": git_sha,
            "bin_path": obj,
            "size_bytes": len(blob),
            "sha256": digest,
            "crc32": crc,
            "channel": channel,
            "notes": notes or None,
        })

    # !! BOTH ROWS IN ONE INSERT. PostgREST runs a bulk insert as one statement,
    # so either both channels get the release or neither does: a half-published
    # tier is the silent failure this change exists to end.
    status, body = post(
        url, key, "/rest/v1/firmware_releases", json.dumps(rows).encode(),
        "application/json", {"Prefer": "return=representation"},
    )
    names = " and ".join(channels)
    if status == 409:
        raise SystemExit(
            f"release_publish.py: {version} already exists on {names} (409) - neither row was inserted.\n"
            "The unique(version_code, channel) constraint caught what "
            "release_check.py is supposed to catch first - so the check was "
            "skipped or raced. The objects are uploaded and harmless; bump the "
            "version in src/Version.h and push again.\n" + body[:400]
        )
    if status >= 300:
        raise SystemExit(
            f"release_publish.py: insert failed ({status}) - neither row was inserted\n{body[:600]}\n\n"
            "The objects ARE uploaded. No row means the app will not offer "
            "them, which is the safe half of this failure."
        )

    print(f"release_publish.py: published {version} on {names}")
    if (gh := os.environ.get("GITHUB_STEP_SUMMARY")):
        Path(gh).write_text(
            f"### Firmware {version} published to " + " and ".join(f"`{c}`" for c in channels) + "\n\n"
            f"- **{len(blob):,} bytes** ({len(blob)/APP_PARTITION_BYTES:.0%} of the 1.5 MiB app slot)\n"
            f"- `sha256:{digest}`\n"
            f"- commit `{git_sha[:12]}`\n\n"
            "The app will offer this to any board reporting a lower version, "
            "with or without WiFi firmware.\n",
            encoding="utf-8",
        )


if __name__ == "__main__":
    main()
