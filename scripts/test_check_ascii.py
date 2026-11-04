import builtins, io, sys, shutil, tempfile, pathlib, traceback

SRC = pathlib.Path("scripts/check_ascii.py").read_text()

def run(tmp):
    """Execute check_ascii.py with PlatformIO's injected globals stubbed."""
    class Env:
        def subst(self, s): return str(tmp) if s == "$PROJECT_DIR" else s
        def BoardConfig(self):
            return {"build.partitions": "partitions_wifi16.csv"}
    class Exited(Exception): pass
    g = {"Import": lambda _n: None,
         "env": Env(),
         "Exit": lambda c: (_ for _ in ()).throw(Exited(c)),
         "__name__": "check_ascii"}
    buf = io.StringIO(); old = sys.stdout; sys.stdout = buf
    try:
        exec(compile(SRC, "check_ascii.py", "exec"), g)
        return 0, buf.getvalue()
    except Exited as e:
        return e.args[0], buf.getvalue()
    finally:
        sys.stdout = old

def stage(csv_bytes, ini_bytes=b"[env]\n"):
    d = pathlib.Path(tempfile.mkdtemp())
    (d / "partitions_wifi16.csv").write_bytes(csv_bytes)
    (d / "platformio.ini").write_bytes(ini_bytes)
    return d

# The exact byte sequence that broke the Windows build: U+26A0 U+FE0F
WARN = "\u26a0\ufe0f".encode()

fails = []

# 1. FIXED: the real, cleaned file must pass.
code, out = run(stage(pathlib.Path("partitions_wifi16.csv").read_bytes(),
                      pathlib.Path("platformio.ini").read_bytes()))
if code != 0: fails.append(f"real files rejected (exit {code}):\n{out}")

# 2. BROKEN: reintroduce the emoji in the CSV -> must fail.
code, out = run(stage(b"# " + WARN + b" spiffs keeps its offset\nnvs, data, nvs, 0x9000, 0x5000,\n"))
if code != 1: fails.append("CSV with the warning emoji was ACCEPTED")
elif "0x8F" not in out: fails.append(f"failure did not name byte 0x8F:\n{out}")

# 3. BROKEN: em dash in the CSV -> must fail.
code, _ = run(stage("# BatteryBuddy \u2014 dual OTA\n".encode()))
if code != 1: fails.append("CSV with an em dash was ACCEPTED")

# 4. BROKEN: non-ASCII in platformio.ini -> must fail.
code, _ = run(stage(b"# ok\n", "; \u26a0\ufe0f note\n[env]\n".encode()))
if code != 1: fails.append("ini with the warning emoji was ACCEPTED")

# 5. The micro sign, which this project uses constantly for microohms.
code, _ = run(stage("# 100 \u00b5Ohm shunt\n".encode()))
if code != 1: fails.append("CSV with a micro sign was ACCEPTED")

# 6. Regression guard on the check itself: plain ASCII must NOT trip it.
code, _ = run(stage(b"# 100 uOhm shunt, pure ascii\nnvs, data, nvs, 0x9000, 0x5000,\n"))
if code != 0: fails.append("pure-ASCII CSV was REJECTED")

print("FAIL:\n" + "\n".join(fails) if fails else "all 6 discrimination cases pass")
sys.exit(1 if fails else 0)
