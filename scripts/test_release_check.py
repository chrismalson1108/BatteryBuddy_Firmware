#!/usr/bin/env python3
"""Discrimination test for release_check.py and release_version.py.

The version gate is the one piece of the release pipeline whose failure is
INVISIBLE: publish at or below the live version and every phone reports "up to
date" while installing nothing. So it is tested rather than trusted.

  python3 scripts/test_release_check.py
"""
import io, json, os, runpy, sys, urllib.request
from contextlib import redirect_stdout, redirect_stderr
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
fails = []


class FakeResp:
    def __init__(self, payload): self._b = json.dumps(payload).encode()
    def read(self): return self._b
    def __enter__(self): return self
    def __exit__(self, *a): return False


def run_check(live_rows, code, version="9.9.9", channel="stable", http_error=None, channels=None):
    """Run release_check.py against a stubbed PostgREST. Returns (exit_code, output).

    live_rows is one channel's rows, or {channel: rows} to answer per channel."""
    real = urllib.request.urlopen
    asked.clear()

    def fake(req, timeout=None):
        if http_error:
            raise urllib.error.HTTPError(req.full_url, http_error, "boom", {}, io.BytesIO(b"{}"))
        ch = req.full_url.split("channel=eq.", 1)[1].split("&", 1)[0]
        asked.append(ch)
        return FakeResp(live_rows.get(ch, []) if isinstance(live_rows, dict) else live_rows)

    urllib.request.urlopen = fake
    os.environ.update(URL="https://x.supabase.co", KEY="k", CHANNEL=channel,
                      CODE=str(code), VERSION=version)
    os.environ.pop("CHANNELS", None)
    if channels is not None:
        os.environ["CHANNELS"] = channels
    buf = io.StringIO()
    try:
        with redirect_stdout(buf), redirect_stderr(buf):
            runpy.run_path(str(ROOT / "scripts" / "release_check.py"), run_name="__main__")
        return 0, buf.getvalue()
    except SystemExit as e:
        return (e.code if isinstance(e.code, int) else 1), buf.getvalue()
    finally:
        urllib.request.urlopen = real


asked = []
LIVE = [{"version": "0.6.0", "version_code": 1536}]

# 1. NEWER is allowed.
rc, out = run_check(LIVE, 1537, "0.6.1")
if rc != 0: fails.append(f"0.6.1 over 0.6.0 was REFUSED:\n{out}")

# 2. The SAME version is refused - this is the silent case.
rc, out = run_check(LIVE, 1536, "0.6.0")
if rc == 0: fails.append("republishing 0.6.0 was ALLOWED")
elif "already published" not in out: fails.append(f"unclear message:\n{out}")

# 3. An OLDER version is refused.
rc, out = run_check(LIVE, 1280, "0.5.0")
if rc == 0: fails.append("downgrade to 0.5.0 was ALLOWED")
elif "OLDER" not in out: fails.append(f"downgrade message unclear:\n{out}")

# 4. An EMPTY channel accepts the first release.
rc, out = run_check([], 1536, "0.6.0")
if rc != 0: fails.append(f"first release into an empty channel was REFUSED:\n{out}")

# 5. !! TEXT ORDERING WOULD GET THIS WRONG. 0.10.0 is newer than 0.9.0, but
#    "0.10.0" < "0.9.0" as a string. The integer code is what prevents the
#    pipeline offering a downgrade as an update.
rc, out = run_check([{"version": "0.9.0", "version_code": (0 << 16) | (9 << 8)}],
                    (0 << 16) | (10 << 8), "0.10.0")
if rc != 0: fails.append(f"0.10.0 over 0.9.0 was REFUSED - version_code ordering is wrong:\n{out}")

# 6. A READ FAILURE MUST NOT READ AS "the channel is empty". Assuming empty
#    would publish over whatever is live the first time the table is
#    unreachable, which is precisely when a guess is least welcome.
rc, out = run_check(LIVE, 1536, "0.6.0", http_error=500)
if rc == 0: fails.append("an unreachable firmware_releases table was treated as empty")

# 8-11. FROM 0.46.0 ONE RELEASE GOES TO TWO CHANNELS (CHANNELS), AND EACH IS
#    GATED. The case this exists for: plain `stable` is frozen at 0.41.0 and
#    `stable-wifi16` holds 0.45.0, so 0.46.0 is newer on both.
TWO = {"stable": [{"version": "0.41.0", "version_code": 0x002900}],
       "stable-wifi16": [{"version": "0.45.0", "version_code": 0x002D00}]}
rc, out = run_check(TWO, 0x002E00, "0.46.0", channels="stable-wifi16 stable")
if rc != 0: fails.append(f"0.46.0 over stable 0.41.0 / stable-wifi16 0.45.0 was REFUSED:\n{out}")
if sorted(asked) != ["stable", "stable-wifi16"]: fails.append(f"CHANNELS did not gate both channels: asked {asked}")
#    Newer on one channel, already live on the other: refused, and the
#    refusing channel is named. Publishing to one alone is the silent failure.
rc, out = run_check(TWO, 0x002D00, "0.45.0", channels="stable-wifi16 stable")
if rc == 0: fails.append("0.45.0 was ALLOWED although stable-wifi16 already has it")
elif "already published on the stable-wifi16 channel" not in out: fails.append(f"refusing channel not named:\n{out}")
#    Every channel is checked before the verdict, not just up to the first refusal.
if sorted(asked) != ["stable", "stable-wifi16"]: fails.append(f"the gate stopped early: asked {asked}")
#    A comma list works too, and an empty channel among two is still a first release.
rc, out = run_check({"beta": [{"version": "0.41.0", "version_code": 0x002900}]}, 0x002E00, "0.46.0",
                    channels="beta-wifi16,beta")
if rc != 0: fails.append(f"beta-wifi16 (empty) + beta (0.41.0) refused 0.46.0:\n{out}")
if sorted(asked) != ["beta", "beta-wifi16"]: fails.append(f"comma-separated CHANNELS not split: asked {asked}")

# 7. release_version.py must agree with fwver::packed() on the packing.
out_buf = io.StringIO()
try:
    with redirect_stdout(out_buf), redirect_stderr(io.StringIO()):
        runpy.run_path(str(ROOT / "scripts" / "release_version.py"), run_name="__main__")
except SystemExit:
    pass
got = dict(l.split("=", 1) for l in out_buf.getvalue().strip().splitlines() if "=" in l)
want = (int(got["major"]) << 16) | (int(got["minor"]) << 8) | int(got["patch"])
if int(got["version_code"]) != want:
    fails.append(f"version_code {got['version_code']} != major<<16|minor<<8|patch ({want})")
if got["version"] != f"{got['major']}.{got['minor']}.{got['patch']}":
    fails.append(f"version string {got['version']} does not match its parts")

print("FAIL:\n" + "\n".join(fails) if fails else "all 11 release-gate cases pass")
sys.exit(1 if fails else 0)
