"""Tests for scripts/check_shared_vectors.py (plan B2.4). Run from the repo root (run_host_tests.sh does).

Without the app checkout it proves the firmware side is self-consistent and that a one-character edit to
the header or to a declared hash is caught. With BB_APP_CHECKOUT=<app checkout> it also runs the full
cross-repo check and proves an edited app row is caught.
"""
import contextlib
import io
import json
import os
import pathlib
import shutil
import sys
import tempfile

sys.dont_write_bytecode = True
sys.path.insert(0, str(pathlib.Path("scripts").resolve()))
import check_shared_vectors as csv_  # noqa: E402

fails = []


def run(argv):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        code = csv_.main(argv)
    return code, buf.getvalue()


def copy_fw(tmp):
    """A minimal firmware root: test/*.cpp and test/shared_vectors.h."""
    (tmp / "test").mkdir()
    for p in pathlib.Path("test").glob("*.cpp"):
        shutil.copy(p, tmp / "test" / p.name)
    shutil.copy("test/shared_vectors.h", tmp / "test" / "shared_vectors.h")
    return tmp


# 1. The committed tree is self-consistent, and every suite that declares a hash is found.
code, out = run([])
if code != 0:
    fails.append(f"firmware self-check failed on the committed tree:\n{out}")
for name in ("ocvStretchVerdicts_733a.json", "ocvWindowVectors.json", "crankRVectors.json", "tempStuckVectors.json",
             "crankGateVectors.json"):
    if f": {name} " not in out:
        fails.append(f"no suite declared {name}:\n{out}")

# 2. One character of one row in the header: caught.
with tempfile.TemporaryDirectory() as d:
    root = copy_fw(pathlib.Path(d))
    h = root / "test" / "shared_vectors.h"
    text = h.read_text()
    i = text.index('"S,1790644338,')
    h.write_text(text[:i] + text[i:].replace("1531424", "1531425", 1))
    code, out = run(["--root", str(root)])
    if code == 0 or "FAIL" not in out:
        fails.append(f"an edited header row was not caught:\n{out}")

# 3. A declared hash that no longer matches: caught.
with tempfile.TemporaryDirectory() as d:
    root = copy_fw(pathlib.Path(d))
    p = root / "test" / "tempstuck_vectors.cpp"
    t = p.read_text()
    j = t.index('kSharedSha = "') + len('kSharedSha = "')
    p.write_text(t[:j] + ("0" if t[j] != "0" else "1") + t[j + 1:])
    code, out = run(["--root", str(root)])
    if code == 0 or "tempstuck_vectors.cpp" not in out:
        fails.append(f"an edited kSharedSha was not caught:\n{out}")

# 3b. A guard-ratchet row the parser cannot read (a suffixed literal, or an unknown direction word) is a
#     failure, not a silently skipped row. (A line break between fields still parses: PIN_ROW allows \s*.)
for label, edit in (
    ("a float suffix on the pinned value", lambda t: t.replace('{"ocvw.kMaxDecayRatio",        0.70,', '{"ocvw.kMaxDecayRatio",        0.70f,', 1)),
    ("an unknown direction word", lambda t: t.replace('"higher",     ocvw::kMaxDecayRatio', '"wider",      ocvw::kMaxDecayRatio', 1)),
):
    with tempfile.TemporaryDirectory() as d:
        root = copy_fw(pathlib.Path(d))
        p = root / "test" / "guardratchet_vectors.cpp"
        t = p.read_text()
        t2 = edit(t)
        if t2 == t:
            fails.append(f"guard-ratchet mutation '{label}' did not apply (the row text changed?)")
            continue
        p.write_text(t2)
        code, out = run(["--root", str(root)])
        if code == 0 or "only" not in out:
            fails.append(f"{label} in pins[] was not caught:\n{out}")

# 4. The Python canonical rows, by hand, on a small document.
doc = {"format": "bb-shared/railSliceVectors/1", "fullScaleA": 1200,
       "rows": [{"t": 10, "tBoard": 5, "mv": 12655, "da": -2, "dq": 282}, {"t": 20, "tBoard": 15, "mv": 11478, "da": 12000, "dq": 286}]}
want = "bb-shared/railSliceVectors/1\nfs,1200\nS,10,5,12655,-2,282\nS,20,15,11478,12000,286\n"
if csv_.canonical_text(doc) != want:
    fails.append(f"canonical rows differ:\n{csv_.canonical_text(doc)!r}")
try:
    csv_.canonical_text({**doc, "rows": [{"t": 10.5, "tBoard": 5, "mv": 1, "da": 1, "dq": 0}]})
    fails.append("a non-integer was accepted into canonical rows")
except ValueError:
    pass
if csv_.unescape_c(r'a\"b\\c\n') != 'a"b\\c\n':
    fails.append("unescape_c")

# 5. With the app checkout: the full check passes, and an edited app row is caught.
app = os.environ.get("BB_APP_CHECKOUT")
if app:
    code, out = run(["--app", app])
    if code != 0:
        fails.append(f"--app {app} failed:\n{out}")
    with tempfile.TemporaryDirectory() as d:
        tapp = pathlib.Path(d)
        (tapp / "__tests__" / "fixtures" / "shared").mkdir(parents=True)
        src = pathlib.Path(app) / "__tests__" / "fixtures"
        for p in (src / "shared").glob("*.json"):
            shutil.copy(p, tapp / "__tests__" / "fixtures" / "shared" / p.name)
        shutil.copy(src / "guardRatchet.lock.json", tapp / "__tests__" / "fixtures" / "guardRatchet.lock.json")
        sp = tapp / "__tests__" / "fixtures" / "shared" / "ocvStretchVerdicts_733a.json"
        doc = json.loads(sp.read_text())
        doc["rows"][0]["sumMv"][0] += 1
        sp.write_text(json.dumps(doc))
        code, out = run(["--app", str(tapp)])
        if code == 0 or "ocvStretchVerdicts_733a.json" not in out:
            fails.append(f"an edited app row was not caught:\n{out}")
else:
    print("skipped: the cross-repo half (set BB_APP_CHECKOUT=<app checkout> to run it)")

if fails:
    print("\n\n".join(fails))
    sys.exit(1)
print("check_shared_vectors: all tests pass")
