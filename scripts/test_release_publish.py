#!/usr/bin/env python3
"""release_publish.py with two variants (0.35.0, docs/PLAN_WIFI_UPLINK.md).

The publisher is the one place a wifi16 image could be filed where a 4 MB board
would be offered it - an app that predates variants asks for channel 'stable'
only. So the VARIANT / CHANNEL pairing, the slot sizes and the object names are
tested against a stubbed Supabase rather than trusted.

  python3 scripts/test_release_publish.py
"""
import io, json, os, runpy, sys, tempfile, urllib.request
from contextlib import redirect_stdout, redirect_stderr
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / "scripts" / "release_publish.py"
fails = []


def check(what, ok):
    print(f"{'ok  ' if ok else 'FAIL'} {what}")
    if not ok:
        fails.append(what)


class FakeResp:
    def __init__(self, status=201, body=b"[]"): self.status = status; self._b = body
    def read(self): return self._b
    def __enter__(self): return self
    def __exit__(self, *a): return False


def publish(env_extra, bins):
    """Run release_publish.py in a temp tree holding `bins` {relpath: size}. Returns (code, out, requests)."""
    reqs = []
    real = urllib.request.urlopen

    def fake(req, timeout=None):
        reqs.append((req.full_url, req.data))
        return FakeResp()

    tmp = Path(tempfile.mkdtemp())
    for rel, size in bins.items():
        p = tmp / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(bytes((i * 7 + 3) & 0xFF for i in range(size)))
    old_cwd, old_env = os.getcwd(), dict(os.environ)
    os.environ.update(URL="https://x.supabase.co", KEY="k", VERSION="0.35.0", CODE=str(0x002300),
                      GIT_SHA="abc123", NOTES="test")
    for k in ("VARIANT", "CHANNEL", "GITHUB_STEP_SUMMARY"):
        os.environ.pop(k, None)
    os.environ.update(env_extra)
    urllib.request.urlopen = fake
    os.chdir(tmp)
    buf = io.StringIO()
    code = 0
    try:
        with redirect_stdout(buf), redirect_stderr(buf):
            runpy.run_path(str(SCRIPT), run_name="__main__")
    except SystemExit as e:
        code = e.code if isinstance(e.code, int) else 1
        if not isinstance(e.code, int) and e.code is not None:
            buf.write(str(e.code))
    finally:
        urllib.request.urlopen = real
        os.chdir(old_cwd)
        os.environ.clear()
        os.environ.update(old_env)
    return code, buf.getvalue(), reqs


FOUR = ".pio/build/batterybuddy/firmware.bin"
W16 = ".pio/build/batterybuddy_wifi16/firmware.bin"

# ---- the 4 MB default: unchanged behaviour --------------------------------------
code, out, reqs = publish({"CHANNEL": "stable"}, {FOUR: 1_400_000})
check("4 MB on stable publishes (exit 0)", code == 0)
check("4 MB object is stable/batterybuddy-0.35.0-<sha>.bin",
      any("/storage/v1/object/firmware/stable/batterybuddy-0.35.0-" in u for u, _ in reqs))
rows = [json.loads(d) for u, d in reqs if u.endswith("/rest/v1/firmware_releases")]
check("4 MB row is channel stable, size 1,400,000", len(rows) == 1 and rows[0]["channel"] == "stable"
      and rows[0]["size_bytes"] == 1_400_000)

code, out, reqs = publish({"CHANNEL": "stable"}, {FOUR: 0x180000 + 1})
check("4 MB image one byte over 1.5 MiB is refused before any upload", code != 0 and not reqs)

# ---- wifi16 ------------------------------------------------------------------------
code, out, reqs = publish({"VARIANT": "wifi16", "CHANNEL": "stable-wifi16"}, {W16: 2_000_000})
check("wifi16 on stable-wifi16 publishes (exit 0)", code == 0)
check("wifi16 object is stable-wifi16/batterybuddy-wifi16-0.35.0-<sha>.bin",
      any("/storage/v1/object/firmware/stable-wifi16/batterybuddy-wifi16-0.35.0-" in u for u, _ in reqs))
rows = [json.loads(d) for u, d in reqs if u.endswith("/rest/v1/firmware_releases")]
check("wifi16 row is channel stable-wifi16", len(rows) == 1 and rows[0]["channel"] == "stable-wifi16")
check("wifi16 reads ITS bin, not the 4 MB one", rows and rows[0]["size_bytes"] == 2_000_000)

code, out, reqs = publish({"VARIANT": "wifi16", "CHANNEL": "beta-wifi16"}, {W16: 2_000_000})
check("wifi16 on beta-wifi16 publishes", code == 0)

code, out, reqs = publish({"CHANNEL": "stable"}, {FOUR: 1_600_000})
check("a 1.6 MB image is refused as a 4 MB build...", code != 0 and not reqs)
code, out, reqs = publish({"VARIANT": "wifi16", "CHANNEL": "stable-wifi16"}, {W16: 1_600_000})
check("...and accepted as wifi16 (3 MiB slot)", code == 0)
code, out, reqs = publish({"VARIANT": "wifi16", "CHANNEL": "stable-wifi16"}, {W16: 0x300000 + 1})
check("wifi16 one byte over 3 MiB is refused", code != 0 and not reqs)

# ---- the crossings that would put a wifi16 image in front of a 4 MB board ----------
code, out, reqs = publish({"VARIANT": "wifi16", "CHANNEL": "stable"}, {W16: 2_000_000})
check("wifi16 to plain 'stable' is REFUSED, nothing uploaded", code != 0 and not reqs and "must publish" in out)
code, out, reqs = publish({"CHANNEL": "stable-wifi16"}, {FOUR: 1_400_000})
check("the 4 MB build to a -wifi16 channel is REFUSED", code != 0 and not reqs)
code, out, reqs = publish({"VARIANT": "wifi8", "CHANNEL": "stable-wifi8"}, {W16: 2_000_000})
check("an unknown VARIANT is refused", code != 0 and not reqs)
code, out, reqs = publish({"VARIANT": "wifi16", "CHANNEL": "stable-wifi16"}, {FOUR: 1_400_000})
check("wifi16 with only the 4 MB bin built is refused (never publishes the wrong bin)", code != 0 and not reqs)

print(f"\n{'FAILED' if fails else 'all ok'} ({len(fails)} failures)")
sys.exit(1 if fails else 0)
