#!/usr/bin/env python3
"""release_publish.py: one image, both channels of a tier (0.46.0).

The publisher is the one place the image could be filed where the app would
never offer it to a board running it. The app asks `stable-wifi16` of a board
WITH CHR_WIFI and plain `stable` of one WITHOUT; 0.45.0 and 0.46.0 have no
CHR_WIFI, so publishing to the wifi16 channel alone shipped to nobody running
them. RE-PINNED for 0.46.0 (the decision changed, Chris 2026-11-05): plain
`stable` / `beta` used to be refused outright; now a release must go to BOTH
channels of its tier, a lone channel of either kind is refused, and both rows
go in one insert. The slot check (1.5 MiB, the smaller table's) is unchanged
and is what makes plain `stable` safe. Tested against a stubbed Supabase.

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
    for k in ("CHANNEL", "CHANNELS", "GITHUB_STEP_SUMMARY"):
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

def uploads(reqs):
    return [u for u, _ in reqs if "/storage/v1/object/firmware/" in u]


def inserts(reqs):
    return [json.loads(b) for u, b in reqs if "/rest/v1/firmware_releases" in u]


# ---- a push to main: one image, stable-wifi16 AND stable --------------------------
code, out, reqs = publish({"CHANNELS": "stable-wifi16 stable"}, {W16: 1_400_000})
check("stable-wifi16 + stable publishes (exit 0)", code == 0)
ups = uploads(reqs)
check("two objects: stable-wifi16/... and stable/..., the same image name",
      len(ups) == 2
      and any("/firmware/stable-wifi16/batterybuddy-wifi16-0.35.0-" in u for u in ups)
      and any("/firmware/stable/batterybuddy-wifi16-0.35.0-" in u for u in ups))
check("...the same bytes in both (one sha in both names)",
      len({u.rsplit("-", 1)[1] for u in ups}) == 1)
ins = inserts(reqs)
check("ONE insert carrying both rows (a bulk insert is one statement: both or neither)",
      len(ins) == 1 and isinstance(ins[0], list) and len(ins[0]) == 2)
if len(ins) == 1 and isinstance(ins[0], list) and len(ins[0]) == 2:
    a, b = ins[0]
    check("the rows are stable-wifi16 and stable", sorted([a["channel"], b["channel"]]) == ["stable", "stable-wifi16"])
    check("...identical but for channel and bin_path (same version, code, sha256, crc32, size)",
          all(a[k] == b[k] for k in ("version", "version_code", "sha256", "crc32", "size_bytes", "git_sha")))
    check("...each bin_path under its own channel", all(r["bin_path"].startswith(r["channel"] + "/") for r in (a, b)))
    check("...size 1,400,000", a["size_bytes"] == 1_400_000)
check("every object is uploaded BEFORE the insert (a row never points at a missing object)",
      [("/storage/" in u) for u, _ in reqs] == [True, True, False])
code, out, reqs = publish({"CHANNELS": "stable,stable-wifi16"}, {W16: 1_400_000})
check("order and commas do not matter (stable,stable-wifi16 accepted)", code == 0 and len(uploads(reqs)) == 2)

# ---- a manual run: beta-wifi16 AND beta ---------------------------------------------
code, out, reqs = publish({"CHANNELS": "beta-wifi16 beta"}, {W16: 1_400_000})
ins = inserts(reqs)
check("beta-wifi16 + beta publishes, both rows",
      code == 0 and len(ins) == 1 and sorted(r["channel"] for r in ins[0]) == ["beta", "beta-wifi16"])

# ---- the slot: the smaller table's, 1.5 MiB, for every channel ----------------------
code, out, reqs = publish({"CHANNELS": "stable-wifi16 stable"}, {W16: 0x180000})
check("an image exactly 1.5 MiB (partitions_ota.csv's slot) is accepted", code == 0)
code, out, reqs = publish({"CHANNELS": "stable-wifi16 stable"}, {W16: 0x180000 + 1})
check("one byte over 1.5 MiB is refused before any upload, on either channel", code != 0 and not reqs)

# ---- the shapes that would ship to half the boards, or to the wrong ones ------------
for chs in ("stable", "stable-wifi16", "beta", "beta-wifi16", "stable-wifi16 beta", "beta-wifi16 stable",
            "stable stable", "stable-wifi16 stable beta", "stable-wifi8 stable", ""):
    code, out, reqs = publish({"CHANNELS": chs}, {W16: 1_400_000})
    check(f"CHANNELS {chs!r} is REFUSED, nothing uploaded", code != 0 and not reqs and "refusing channels" in out)
code, out, reqs = publish({"CHANNEL": "stable-wifi16"}, {W16: 1_400_000})
check("the old single CHANNEL alone is refused (it would publish one half of the tier)",
      code != 0 and not reqs and "CHANNELS" in out)
code, out, reqs = publish({"CHANNELS": "stable-wifi16 stable"}, {OLD_4MB: 1_400_000})
check("with only a stale 4 MB bin on disk it is refused (never publishes the wrong bin)", code != 0 and not reqs)

print(f"\n{'FAILED' if fails else 'all ok'} ({len(fails)} failures)")
sys.exit(1 if fails else 0)
