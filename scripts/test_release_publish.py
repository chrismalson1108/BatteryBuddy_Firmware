#!/usr/bin/env python3
"""release_publish.py, the one build (0.42.0).

The publisher is the one place the image could be filed where the app would
never offer it to a board running it, or would offer it to a board without WiFi
firmware - the app asks for plain 'stable' only when the board has no CHR_WIFI.
So the channel, the slot size and the object name are tested against a stubbed
Supabase rather than trusted.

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
    for k in ("CHANNEL", "GITHUB_STEP_SUMMARY"):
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


W16 = ".pio/build/batterybuddy_wifi16/firmware.bin"
OLD_4MB = ".pio/build/batterybuddy/firmware.bin"

# ---- the two channels --------------------------------------------------------------
code, out, reqs = publish({"CHANNEL": "stable-wifi16"}, {W16: 1_400_000})
check("stable-wifi16 publishes (exit 0)", code == 0)
check("the object is stable-wifi16/batterybuddy-wifi16-0.35.0-<sha>.bin",
      any("/storage/v1/object/firmware/stable-wifi16/batterybuddy-wifi16-0.35.0-" in u for u, _ in reqs))
rows = [json.loads(b) for u, b in reqs if "/rest/v1/firmware_releases" in u]
check("the row is channel stable-wifi16, size 1,400,000",
      len(rows) == 1 and rows[0]["channel"] == "stable-wifi16" and rows[0]["size_bytes"] == 1_400_000)
code, out, reqs = publish({"CHANNEL": "beta-wifi16"}, {W16: 1_400_000})
check("beta-wifi16 publishes", code == 0)

# ---- the slot -----------------------------------------------------------------------
code, out, reqs = publish({"CHANNEL": "stable-wifi16"}, {W16: 0x180000})
check("an image exactly 1.5 MiB (partitions_ota.csv's slot) is accepted", code == 0)
code, out, reqs = publish({"CHANNEL": "stable-wifi16"}, {W16: 0x180000 + 1})
check("one byte over 1.5 MiB is refused before any upload", code != 0 and not reqs)

# ---- the crossings that would offer this image to the wrong board ------------------
for ch in ("stable", "beta", "stable-wifi8", ""):
    code, out, reqs = publish({"CHANNEL": ch}, {W16: 1_400_000})
    check(f"channel {ch!r} is REFUSED, nothing uploaded", code != 0 and not reqs and "refusing channel" in out)
code, out, reqs = publish({"CHANNEL": "stable-wifi16"}, {OLD_4MB: 1_400_000})
check("with only a stale 4 MB bin on disk it is refused (never publishes the wrong bin)", code != 0 and not reqs)

print(f"\n{'FAILED' if fails else 'all ok'} ({len(fails)} failures)")
sys.exit(1 if fails else 0)
