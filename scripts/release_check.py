#!/usr/bin/env python3
"""Refuse to publish a firmware version that is not newer than what is live.

Chris: "the master has to have an incremental version update for the firmware."

!! WHY THIS IS A HARD FAILURE AND NOT A WARNING. The app decides whether an
update exists by comparing integers: the board's fwver::packed() against the
newest version_code in the channel. Publish a new binary under a version that
is not higher and every phone compares equal-or-lower, reports "up to date",
and installs nothing. No error is raised anywhere - not on the phone, not in
the database, not in this workflow - so the build looks shipped and is not.
That is the failure this project keeps meeting in other forms, and the fix is
always the same: make the silent case loud.

A downgrade is refused for the same reason plus a worse one: the app takes the
NEWEST row, so republishing an old version does not roll anything back, it just
sits there being ignored. Rolling back is withdrawn_at, which is what that
column is for.
"""

import json
import os
import sys
import urllib.error
import urllib.request


def latest_code(url: str, key: str, channel: str) -> tuple[int | None, str | None]:
    q = (
        f"{url}/rest/v1/firmware_releases"
        f"?channel=eq.{channel}&withdrawn_at=is.null"
        "&select=version,version_code&order=version_code.desc&limit=1"
    )
    req = urllib.request.Request(q, headers={"apikey": key, "Authorization": f"Bearer {key}"})
    try:
        with urllib.request.urlopen(req, timeout=30) as r:
            rows = json.load(r)
    except urllib.error.HTTPError as e:
        body = e.read().decode("utf-8", "replace")[:400]
        raise SystemExit(
            f"release_check.py: could not read firmware_releases ({e.code}).\n{body}\n\n"
            "Failing rather than assuming the channel is empty: assuming would "
            "publish over whatever is live the first time this table is "
            "unreachable, which is exactly when you least want a guess."
        )
    if not rows:
        return None, None
    return int(rows[0]["version_code"]), rows[0]["version"]


def check_one(url: str, key: str, channel: str, code: int, version: str) -> bool:
    """True when `version` may go to `channel`; prints why not otherwise."""
    live_code, live_version = latest_code(url, key, channel)

    if live_code is None:
        print(f"release_check.py: {channel} channel is empty; {version} is the first release.")
        return True

    print(f"release_check.py: live {channel} is {live_version} (code {live_code}); "
          f"this build is {version} (code {code}).")

    if code > live_code:
        return True

    same = code == live_code
    print("::error::" + (
        f"Version {version} is already published on the {channel} channel."
        if same else
        f"Version {version} is OLDER than the live {live_version} on the {channel} channel."
    ))
    return False


def main() -> None:
    url = os.environ["URL"].rstrip("/")
    key = os.environ["KEY"]
    # !! FROM 0.46.0 A RELEASE GOES TO TWO CHANNELS (release_publish.py TIERS),
    # so CHANNELS names both and EACH is gated: the image is published to both
    # or to neither, and a version that is not newer on either one would be
    # invisible there. Every channel is checked before the verdict, so the log
    # names all that refuse. CHANNEL (one) is still read when CHANNELS is unset.
    channels = (os.environ.get("CHANNELS") or "").replace(",", " ").split() or [os.environ["CHANNEL"]]
    code = int(os.environ["CODE"])
    version = os.environ["VERSION"]

    ok = [check_one(url, key, ch, code, version) for ch in channels]
    if all(ok):
        return

    print(
        "\nBump kMajor/kMinor/kPatch in src/Version.h and push again."
        "\n\nThis is refused rather than warned about because the app compares"
        "\nversion codes: republishing at or below the live version makes every"
        "\nphone report 'up to date' and install nothing, with no error anywhere."
        "\nNothing was published on ANY channel."
        "\n\nTo withdraw a bad release instead, set withdrawn_at on its row - the"
        "\napp then takes the newest release that is not withdrawn.",
        file=sys.stderr,
    )
    sys.exit(1)


if __name__ == "__main__":
    main()
