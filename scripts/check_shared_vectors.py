#!/usr/bin/env python3
"""Check the app/firmware shared vectors (plan B2.4) agree, byte for byte.

    python3 -I scripts/check_shared_vectors.py                  # firmware-only self-check
    python3 -I scripts/check_shared_vectors.py --app <checkout> # and against the app repo

The app repo (chrismalson1108/BatteryBuddy) holds the shared vectors as JSON in
__tests__/fixtures/shared/*.json, each with the sha256 of its CANONICAL ROWS. Its
scripts/backtest/emit-firmware-vectors.mjs writes the same canonical text into this repo's
test/shared_vectors.h, and each suite that uses a file declares

    static const char* kSharedSha = "<sha256>";  // shared: <name>.json

This script is a THIRD implementation of the canonical rows (the app's is
test-support/backtest/sharedCanon.js; the C++ suites hash the header text), so an edit to a row on
either side fails here as well as in that side's own tests.

Firmware-only, it checks that every declared kSharedSha names a file whose canonical text is in
test/shared_vectors.h and hashes to that sha. With --app it also rebuilds the canonical text from each
app JSON, and requires: the JSON's own sha256 == the rebuilt text's sha == the firmware's declared sha,
and the header text == the rebuilt text. It also compares test/guardratchet_vectors.cpp's pinned
constants with the app's __tests__/fixtures/guardRatchet.lock.json where an entry names its mirror.

Exit 0 when everything agrees, 1 otherwise. Reads files only.
"""
import argparse
import hashlib
import json
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
HEADER = ROOT / "test" / "shared_vectors.h"
DECL = re.compile(r'kSharedSha\s*=\s*"([0-9a-f]{64})";[^\n/]*//\s*shared:\s*(\S+\.json)')
CANON_START = re.compile(r'^// shared: (\S+\.json)\s+sha256 ([0-9a-f]{64})$')
PIN_ROW = re.compile(r'\{"([^"]+)",\s*([0-9.eE+-]+),\s*"(lower|higher|any-change)",\s*[^,]+,\s*"([^"]*)"\}')

FORMATS = {
    "bb-shared/ocvStretchVerdicts_733a/1": "ocvStretchVerdicts_733a.json",
    "bb-shared/ocvWindowVectors/1": "ocvWindowVectors.json",
    "bb-shared/crankRVectors/1": "crankRVectors.json",
    "bb-shared/tempStuckVectors/1": "tempStuckVectors.json",
    "bb-shared/railSliceVectors/1": "railSliceVectors.json",
    "bb-shared/crankGateVectors/1": "crankGateVectors.json",
}


def sha256(text):
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


# ------------------------------------------------------------------ canonical rows (Python implementation)
def _int(x, what):
    if isinstance(x, bool) or not isinstance(x, (int, float)) or int(x) != x:
        raise ValueError(f"canonical: {what} is not an integer ({x!r})")
    return str(int(x))


def _opt(x, what):
    return "-" if x is None else _int(x, what)


def _word(s, what):
    if not isinstance(s, str) or not re.fullmatch(r"[A-Za-z0-9:.-]+", s):
        raise ValueError(f"canonical: {what} is not a plain word ({s!r})")
    return s


def _hex(s, what):
    if not isinstance(s, str) or not re.fullmatch(r"0x[0-9a-f]{8}", s):
        raise ValueError(f"canonical: {what} is not a float32 pattern ({s!r})")
    return s


def _stretches(d):
    out = [d["format"], "cut," + _int(d["source"]["cutBoardS"], "cut")]
    for r in d["rows"]:
        b65 = f'{_int(r["board65"]["method"], "method")}:{_hex(r["board65"]["voltsF32"], "b65")}' if r["board65"] else "-"
        b12 = _hex(r["board12"]["voltsF32"], "b12") if r["board12"] else "-"
        out.append(",".join(["S", _int(r["q0"], "q0"), _int(r["endS"], "endS")]
                            + [_int(x, "n") for x in r["n"]] + [_int(x, "sumMv") for x in r["sumMv"]]
                            + [_word(r["verdict"], "verdict"), _opt(r["engineStopS"], "stop"), _opt(r["v12Uv"], "v12"), b65, b12]))
    return out


def _windows(d):
    out = [d["format"]]
    for b in d["boardReadings"]:
        out.append(",".join(["B", _int(b["epoch"], "epoch"), _int(b["method"], "method"), _hex(b["v0F32"], "v0"),
                             _hex(b["v1F32"], "v1"), _hex(b["v2F32"], "v2"), _hex(b["voltsF32"], "volts"),
                             _int(b["restedS"], "restedS"), _word(b["verdict"], "verdict")]))
    for r in d["refused"]:
        out.append(",".join(["R", _int(r["q0"], "q0")] + [_int(x, "n") for x in r["n"]]
                            + [_int(x, "sumMv") for x in r["sumMv"]] + [_word(r["verdict"], "verdict"), _word(r["why"], "why")]))
    g = d["drain"]
    out.append(",".join(["DP", _int(g["vinfUv"], "vinf"), _int(g["tauS"], "tau"), _int(g["sampleEveryS"], "every")]))
    for p in g["points"]:
        out.append(",".join(["D", _int(p["ampMv"], "amp"), _int(p["sign"], "sign"), _int(p["slopeDeciMvPerPct"], "slope"),
                             _int(p["drainMa"], "I"), _int(p["capacityAh"], "Ah"), _word(p["verdict"], "verdict")]))
    return out


def _crank(d):
    out = [d["format"]]
    for c in d["dip"]:
        out.append(",".join(["C", _int(c["seq"], "seq"), _int(c["vRestUv"], "vRest"), _int(c["vMinUv"], "vMin"),
                             _int(c["iAtVminMa"], "i"), _opt(c["rIntUohm"], "rInt"), _opt(c["captureRev"], "rev")]))
    for p in d["preCurrent"]:
        out.append(",".join(["P", _int(p["seq"], "seq"), _int(p["vRestUv"], "vRest"), _int(p["vMinUv"], "vMin"),
                             _int(p["iAtVminMa"], "i"), _int(p["rIntUohm"], "rInt"), _int(p["prePoints"], "pre"),
                             _int(p["take"], "take"), _int(p["sumVmv"], "sumV"), _int(p["sumIda"], "sumI")]))
    w = d["named"]["post031"]
    out.append(",".join(["W", _int(w["seq"], "seq"), _int(w["prePoints"], "pre"),
                         ";".join(_int(x, "vMv") for x in w["vMv"]), ";".join(_int(x, "iDa") for x in w["iDa"])]))
    out.append(",".join(["N", _int(d["named"]["single"], "single")] + [_int(x, "pair") for x in d["named"]["pair"]]
                        + [_int(w["seq"], "post031")]))
    return out


def _temp_row(tag, r):
    return ",".join([tag, _int(r["t"], "t"), _int(r["tBoard"], "tBoard"), _opt(r["count"], "count"), _int(r["mv"], "mv")])


def _temp(d):
    out = [d["format"]]
    out += [_temp_row("F", r) for r in d["freeze"]["rows"]]
    f = d["freeze"]
    out.append(",".join(["FE", _int(f["freezeStartT"], "start"), _int(f["firmwareTripT"], "fw"), _int(f["appFlagT"], "app")]))
    for run in d["natural"]:
        out.append(",".join(["NR", _word(run["id"], "id"), _int(run["runFromT"], "from"), _int(run["runToT"], "to"), _int(run["count"], "count")]))
        out += [_temp_row("N", r) for r in run["rows"]]
    return out


def _rail(d):
    out = [d["format"], "fs," + _int(d["fullScaleA"], "fs")]
    for r in d["rows"]:
        out.append(",".join(["S", _int(r["t"], "t"), _int(r["tBoard"], "tBoard"), _int(r["mv"], "mv"), _int(r["da"], "da"), _int(r["dq"], "dq")]))
    return out


def _crankgate(d):
    out = [d["format"]]
    for r in d["records"]:
        out.append(",".join(["G", _word(r["device"], "device"), _int(r["seq"], "seq"), _int(r["iAtVminMa"], "i"),
                             _int(r["vRestUv"], "vRest"), _int(r["vMinUv"], "vMin"), _word(r["verdict"], "verdict")]))
    return out


BUILDERS = {
    "bb-shared/ocvStretchVerdicts_733a/1": _stretches,
    "bb-shared/ocvWindowVectors/1": _windows,
    "bb-shared/crankRVectors/1": _crank,
    "bb-shared/tempStuckVectors/1": _temp,
    "bb-shared/railSliceVectors/1": _rail,
    "bb-shared/crankGateVectors/1": _crankgate,
}


def canonical_text(doc):
    b = BUILDERS.get(doc.get("format"))
    if not b:
        raise ValueError(f"unknown shared format {doc.get('format')!r}")
    return "".join(line + "\n" for line in b(doc))


# ------------------------------------------------------------------ the firmware side
def unescape_c(s):
    out, i = [], 0
    while i < len(s):
        c = s[i]
        if c == "\\" and i + 1 < len(s):
            n = s[i + 1]
            out.append({"n": "\n", "\\": "\\", '"': '"'}.get(n, "\\" + n))
            i += 2
        else:
            out.append(c)
            i += 1
    return "".join(out)


def header_canons(text):
    """{file name: (sha in the comment, canonical text)} from test/shared_vectors.h."""
    out, cur, buf = {}, None, []
    for line in text.splitlines():
        m = CANON_START.match(line)
        if m:
            cur, buf = (m.group(1), m.group(2)), []
            continue
        if cur is None:
            continue
        s = line.strip()
        if s.startswith("static const char"):
            continue
        lit = re.fullmatch(r'"(.*)"(;?)', s)
        if lit:
            buf.append(unescape_c(lit.group(1)))
            if lit.group(2):
                out[cur[0]] = (cur[1], "".join(buf))
                cur = None
    return out


def declarations(root):
    """[(test file, file name, sha)] for every kSharedSha declared in test/*.cpp."""
    out = []
    for p in sorted((root / "test").glob("*.cpp")):
        for m in DECL.finditer(p.read_text(encoding="utf-8")):
            out.append((p.name, m.group(2), m.group(1)))
    return out


def check_firmware(root, say):
    bad = 0
    hp = root / "test" / "shared_vectors.h"
    if not hp.exists():
        say(f"FAIL {hp} is missing")
        return 1, {}
    canons = header_canons(hp.read_text(encoding="utf-8"))
    decls = declarations(root)
    if not decls:
        say("FAIL no kSharedSha declaration in test/*.cpp")
        bad += 1
    for test, name, sha in decls:
        if name not in canons:
            say(f"FAIL {test}: declares {name}, which test/shared_vectors.h does not carry")
            bad += 1
            continue
        hsha, text = canons[name]
        got = sha256(text)
        if got != sha or hsha != sha:
            say(f"FAIL {test}: {name} kSharedSha {sha[:12]}..., header comment {hsha[:12]}..., header text hashes to {got[:12]}...")
            bad += 1
        else:
            say(f"ok   {test}: {name} {sha[:12]}...")
    for name in canons:
        if name not in {d[1] for d in decls}:
            say(f"note {name} is in the header but no suite declares it")
    return bad, canons


def check_app(root, app, canons, say):
    bad = 0
    shared = app / "__tests__" / "fixtures" / "shared"
    if not shared.is_dir():
        say(f"FAIL {shared} is not a directory - is {app} the app checkout?")
        return 1
    decl = {}
    for test, name, sha in declarations(root):
        decl.setdefault(name, set()).add(sha)
    for p in sorted(shared.glob("*.json")):
        doc = json.loads(p.read_text(encoding="utf-8"))
        text = canonical_text(doc)
        got = sha256(text)
        problems = []
        if doc.get("sha256") != got:
            problems.append(f"the JSON's sha256 {str(doc.get('sha256'))[:12]}... is not its rows' {got[:12]}...")
        if p.name not in canons:
            problems.append("the firmware header does not carry it")
        elif canons[p.name][1] != text:
            problems.append("the firmware header's text differs from the app rows")
        if p.name in decl and decl[p.name] != {got}:
            problems.append(f"the firmware suites declare {sorted(s[:12] for s in decl[p.name])}")
        if p.name not in decl and p.name in canons:
            say(f"note {p.name}: no firmware suite runs it yet")
        if problems:
            bad += 1
            say(f"FAIL {p.name}: " + "; ".join(problems))
        else:
            say(f"ok   {p.name} {got[:12]}... (app JSON = Python rows = firmware header)")
    # The loop above walks the app's files, so a vector the firmware carries or a suite declares but the app
    # has lost would never be compared (B5.3 hand-off).
    present = {p.name for p in shared.glob("*.json")}
    for name in sorted(set(canons) | set(decl)):
        if name not in present:
            bad += 1
            say(f"FAIL {name}: the firmware carries or declares it, but {shared} has no such file")
    return bad


PINS_BLOCK = re.compile(r"const Pin pins\[\]\s*=\s*\{(.*?)\n\s*\};", re.S)
PIN_ROWS_DECL = re.compile(r"const int kPinRows\s*=\s*(\d+);")


def ratchet_rows(root, say):
    """The pins[] rows of test/guardratchet_vectors.cpp, and a count of the ones PIN_ROW could not parse.

    Every row in pins[] must parse - a reformatted row, a new direction word or a line break inside a row would
    otherwise drop out of the cross-repo comparison silently - and the parsed count must equal the suite's own
    kPinRows (which the C++ checks against sizeof pins)."""
    p = root / "test" / "guardratchet_vectors.cpp"
    if not p.exists():
        say(f"FAIL {p} is missing")
        return [], 1
    cpp = p.read_text(encoding="utf-8")
    m = PINS_BLOCK.search(cpp)
    if not m:
        say("FAIL guardratchet_vectors.cpp: no `const Pin pins[] = {...};` block")
        return [], 1
    block = m.group(1)
    rows = PIN_ROW.findall(block)
    opened = len(re.findall(r'^\s*\{\s*"', block, re.M))
    decl = PIN_ROWS_DECL.search(cpp)
    bad = 0
    if len(rows) != opened:
        say(f"FAIL guardratchet_vectors.cpp: pins[] opens {opened} rows but only {len(rows)} parse")
        bad += 1
    if not decl:
        say("FAIL guardratchet_vectors.cpp: no `const int kPinRows = N;`")
        bad += 1
    elif int(decl.group(1)) != len(rows):
        say(f"FAIL guardratchet_vectors.cpp: kPinRows is {decl.group(1)}, {len(rows)} rows parse")
        bad += 1
    if not bad:
        say(f"ok   guardratchet_vectors.cpp: {len(rows)} pin rows, all parsed ({sum(1 for r in rows if r[3])} mirrored in the app lock)")
    return rows, bad


def check_ratchet(root, app, say):
    """test/guardratchet_vectors.cpp's pinned constants against the app's guard ratchet lock."""
    lock_path = app / "__tests__" / "fixtures" / "guardRatchet.lock.json"
    lock = {e["id"]: e for e in json.loads(lock_path.read_text(encoding="utf-8"))["entries"]}
    rows, bad = ratchet_rows(root, say)
    for fid, pinned, looser, mirror in rows:
        if not mirror:
            continue
        m = re.fullmatch(r"([\w.]+)(?:#(\d+))?(?:\*(\d+))?", mirror)
        key, idx, scale = m.group(1), m.group(2), m.group(3)
        e = lock.get(key)
        if e is None:
            say(f"FAIL {fid}: the app lock has no entry {key}")
            bad += 1
            continue
        v = e["value"]
        if idx is not None:                              # the k-th distinct window bound, minutes -> ms
            bounds = sorted({b for w in v for b in w})
            appv = bounds[int(idx)] * 60000
        else:
            appv = v * (int(scale) if scale else 1)
        if abs(float(appv) - float(pinned)) > 1e-9 * max(1.0, abs(float(pinned))):
            say(f"FAIL {fid} = {pinned} in the firmware, but the app's {key} gives {appv}")
            bad += 1
        elif e.get("looserIs") not in (looser, None) and not (looser == "any-change"):
            say(f"FAIL {fid}: looser is {looser} here, {e.get('looserIs')} in the app lock")
            bad += 1
        else:
            say(f"ok   {fid} = {pinned} = app {key}")
    return bad


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--app", type=pathlib.Path, help="the app repo checkout")
    ap.add_argument("--root", type=pathlib.Path, default=ROOT, help=argparse.SUPPRESS)
    a = ap.parse_args(argv)
    lines = []
    say = lines.append
    bad, canons = check_firmware(a.root, say)
    if a.app:
        bad += check_app(a.root, a.app, canons, say)
        bad += check_ratchet(a.root, a.app, say)
    else:
        bad += ratchet_rows(a.root, say)[1]
    print("\n".join(lines))
    print("SHARED VECTORS: " + ("PASS" if bad == 0 else f"FAIL ({bad})") + ("" if a.app else " (firmware only; pass --app <checkout> to compare with the app)"))
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
