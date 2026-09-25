#!/usr/bin/env python3
"""Discrimination test for check_decl_order.py.

It must FAIL on the exact ordering mistake that broke the build (g_soc used in
setup() and declared below it) and PASS on the real, fixed sources — otherwise
it is a guard that only ever agrees with whatever is in front of it.
"""
import io, pathlib, runpy, shutil, sys, tempfile
from contextlib import redirect_stdout

ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = ROOT / "scripts" / "check_decl_order.py"


def run(project: pathlib.Path):
    class Env:
        def subst(self, s): return str(project) if s == "$PROJECT_DIR" else s
    class Exited(Exception): pass
    g = {"Import": lambda _n: None, "env": Env(),
         "Exit": lambda c: (_ for _ in ()).throw(Exited(c)), "__name__": "chk"}
    buf = io.StringIO()
    try:
        with redirect_stdout(buf):
            runpy.run_path(str(SRC), run_name="__main__", init_globals=g)
        return 0, buf.getvalue()
    except Exited as e:
        return e.args[0], buf.getvalue()
    except Exception as e:                      # a guard that crashes is not a guard
        return 99, f"{type(e).__name__}: {e}\n{buf.getvalue()}"


def stage(cpp: str) -> pathlib.Path:
    d = pathlib.Path(tempfile.mkdtemp())
    (d / "src").mkdir()
    (d / "src" / "main.cpp").write_text(cpp, encoding="utf-8")
    return d


fails = []

# 1. THE REAL BUG: used in setup(), declared after it.
code, out = run(stage("""
void setup() {
  socstore::applyTo(g_soc, 0);
}
static soc::Tracker g_soc;
"""))
if code != 1: fails.append(f"the g_soc ordering bug was ACCEPTED (exit {code})\n{out}")
elif "g_soc" not in out: fails.append(f"failure did not name g_soc:\n{out}")

# 2. FIXED: declared first.
code, out = run(stage("""
static soc::Tracker g_soc;
void setup() {
  socstore::applyTo(g_soc, 0);
}
"""))
if code != 0: fails.append(f"correct ordering was REJECTED:\n{out}")

# 3. A name only mentioned in a COMMENT above the declaration is not a use.
code, out = run(stage("""
// g_soc carries state across calls, see below.
static soc::Tracker g_soc;
void setup() { (void)g_soc; }
"""))
if code != 0: fails.append(f"a mention in a comment was treated as a use:\n{out}")

# 4. ...nor in a string literal.
code, out = run(stage("""
void boot() { LOG("g_soc not ready"); }
static soc::Tracker g_soc;
void setup() { (void)g_soc; }
"""))
if code != 0: fails.append(f"a mention in a string was treated as a use:\n{out}")

# 5. A substring must not match: g_socket is not g_soc.
code, out = run(stage("""
void setup() { use(g_socket_thing); }
static soc::Tracker g_soc;
static int g_socket_thing = 0;
"""))
if code != 1 or "g_socket_thing" not in out:
    fails.append(f"expected g_socket_thing flagged and g_soc not:\n{out}")
if "'g_soc'" in out:
    fails.append(f"g_soc was flagged by a substring match:\n{out}")

# 6. THE REAL SOURCES MUST PASS. This is the half that stops the guard being
#    satisfied by a codebase it has never actually looked at.
code, out = run(ROOT)
if code != 0: fails.append(f"the real src/ was REJECTED:\n{out}")

print("FAIL:\n" + "\n".join(fails) if fails else "all 6 declaration-order cases pass")
sys.exit(1 if fails else 0)
