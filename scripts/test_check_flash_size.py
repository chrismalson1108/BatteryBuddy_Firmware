"""check_flash_size.py: the upload guard refuses a chip smaller than the build.

Run from the repository root (scripts/run_host_tests.sh does).
"""
import io
import pathlib
import subprocess
import sys

SRC = pathlib.Path("scripts/check_flash_size.py").read_text(encoding="ascii")
fails = []


def check(what, ok):
    print(("ok   " if ok else "FAIL ") + what)
    if not ok:
        fails.append(what)


class Exited(Exception):
    pass


class Env:
    """The few PlatformIO env calls the guard makes."""
    def __init__(self, flash_size="16MB", port="COM12"):
        self.board = {"upload.flash_size": flash_size, "build.mcu": "esp32"}
        self.port = port
        self.actions = []

    def BoardConfig(self):
        return self.board

    def AutodetectUploadPort(self):
        pass

    def subst(self, s):
        return {"$UPLOAD_PORT": self.port, "$PYTHONEXE": sys.executable,
                "$PROJECT_DIR": str(pathlib.Path(".").resolve())}.get(s, s)

    def PioPlatform(self):
        class P:
            def get_package_dir(self, _n):
                return "/pkg/tool-esptoolpy"
        return P()

    def VerboseAction(self, fn, _text):
        return fn

    def AddPreAction(self, target, fn):
        self.actions.append((target, fn))

    def Exit(self, code):
        raise Exited(code)


def load(env):
    g = {"Import": lambda _n: None, "env": env, "__name__": "check_flash_size"}
    exec(compile(SRC, "check_flash_size.py", "exec"), g)
    return g


def run_upload(flash_size, esptool_output, port="COM12"):
    """Run the registered pre-upload action with esptool's output faked."""
    env = Env(flash_size, port)
    g = load(env)
    calls = []

    class R:
        stdout = esptool_output

    real = subprocess.run
    subprocess.run = lambda cmd, **kw: (calls.append(cmd), R())[1]
    buf = io.StringIO()
    old = sys.stdout
    sys.stdout = buf
    try:
        env.actions[0][1](None, None, env)
        code = 0
    except Exited as e:
        code = e.args[0]
    finally:
        sys.stdout = old
        subprocess.run = real
    return code, buf.getvalue(), calls, g


ESPTOOL_4MB = "Chip is ESP32-D0WD-V3 (revision v3.1)\nMAC: 1c:8f:57:33:cf:ac\nManufacturer: 20\nDevice: 4016\nDetected flash size: 4MB\nHard resetting via RTS pin...\n"
ESPTOOL_16MB = ESPTOOL_4MB.replace("4016", "4018").replace("4MB", "16MB")
ESPTOOL_BUSY = "A fatal error occurred: Could not open COM12, the port doesn't exist\n"

# ---- the pure parts ----
g = load(Env())
check("parse: 4MB", g["parse_detected_mb"](ESPTOOL_4MB) == 4)
check("parse: 16MB", g["parse_detected_mb"](ESPTOOL_16MB) == 16)
check("parse: no size line -> None", g["parse_detected_mb"](ESPTOOL_BUSY) is None)
check("size: '16MB' -> 16", g["parse_size_mb"]("16MB") == 16)
check("size: '' -> None", g["parse_size_mb"]("") is None)
check("verdict: 4 MB chip, 16 MB build -> refuse", g["verdict"](16, 4)[0] == "refuse")
check("verdict: 16 MB chip, 16 MB build -> ok", g["verdict"](16, 16)[0] == "ok")
check("verdict: 16 MB chip, 4 MB build -> ok (ESP-IDF uses the header's size)", g["verdict"](4, 16)[0] == "ok")
check("verdict: unreadable chip -> unknown, never refuse", g["verdict"](16, None)[0] == "unknown")
check("registers exactly one pre-upload action", [t for t, _ in load(Env()).get("env").actions] == ["upload"])

check("board id: base MAC cf:ac -> the app's 1c8f5733cfae (BT MAC = base + 2)", g["board_id"](ESPTOOL_4MB) == "1c8f5733cfae")
check("board id: the last byte wraps, no carry (ff -> 01)", g["board_id"]("MAC: 00:11:22:33:44:ff") == "001122334401")
check("board id: no MAC line -> None", g["board_id"](ESPTOOL_BUSY) is None)
check("chip line names the board and the flash ID", g["chip_line"](ESPTOOL_4MB) == "Device ID 1c8f5733cfae (as the app shows it), flash ID 4016")

check("version: parsed from Version.h's three constants",
      g["parse_version"]("constexpr uint8_t kMajor = 0;\nconstexpr uint8_t kMinor = 45;\nconstexpr uint8_t kPatch = 3;") == "0.45.3")
check("version: a missing constant -> None", g["parse_version"]("kMajor = 0; kMinor = 45;") is None)
# ---- the action, end to end with esptool faked ----
code, out, calls, _ = run_upload("16MB", ESPTOOL_4MB)
check("a 4 MB chip under a 16 MB build stops the upload (exit 1)", code == 1 and "REFUSED" in out)
check("  and the refusal names the board the way the app does", "Device ID 1c8f5733cfae" in out)
check("  and it asked the chip read-only, with flash_id on the upload port",
      calls and calls[0][-1] == "flash_id" and "--port" in calls[0] and calls[0][calls[0].index("--port") + 1] == "COM12")
code, out, _, _ = run_upload("16MB", ESPTOOL_16MB)
check("a 16 MB chip under a 16 MB build goes ahead", code == 0 and "ok" in out)
check("the upload names the firmware version it is about to write (this tree's src/Version.h)",
      "upload: firmware %s (src/Version.h)" % g["parse_version"](pathlib.Path("src/Version.h").read_text(encoding="utf-8")) in out)
code, out, _, _ = run_upload("16MB", ESPTOOL_BUSY)
check("an unreadable chip only warns; the upload goes ahead", code == 0 and "could not read" in out)
check("  and it shows what esptool said instead of only a guess", "Could not open COM12" in out)
code, out, calls, _ = run_upload("16MB", ESPTOOL_4MB, port="")
check("no port: not checked, esptool not run", code == 0 and not calls)

print("\n%s (%d failures)" % ("FAILED" if fails else "all ok", len(fails)))
sys.exit(1 if fails else 0)
