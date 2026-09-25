"""Pre-build guard: a file-scope static must be declared before it is used.

WHY THIS EXISTS. main.cpp's setup() restores the persisted estimator state,
which means it uses g_soc — and g_soc was declared fifty lines BELOW setup().
C++ needs the declaration first, so the build failed with:

    src/main.cpp:144:21: error: 'g_soc' was not declared in this scope

That message names setup() and reads like a missing include. The real problem
is ordering, and it is invisible to every check that does not compile: the
braces balance, the identifier is spelled correctly, and it is declared exactly
once in the file.

⚠️ IT IS INVISIBLE ON THIS PROJECT'S DEVELOPMENT MACHINE IN PARTICULAR. There
is no PlatformIO on the Mac the firmware is written on, so the error surfaced
in CI after a merge. The release pipeline caught it, which is the pipeline
doing its job, but a round trip through GitHub to learn about a declaration
order is expensive for something a hundred lines of Python can refuse up front.

Scope: file-scope `static <type> <name>` declarations in src/*.cpp, checked
against uses in the same file. Deliberately narrow — it does not try to parse
C++, only to catch the one ordering mistake that a single-file firmware makes.
"""

import re
from pathlib import Path

Import("env")  # noqa: F821  (injected by PlatformIO)

SRC = Path(env.subst("$PROJECT_DIR")) / "src"  # noqa: F821

# static <maybe-namespaced type with templates/refs> <name> [= ...];
DECL = re.compile(
    r"^static\s+(?:const\s+|constexpr\s+|volatile\s+)*"
    r"[A-Za-z_][\w:]*(?:\s*<[^>]*>)?\s*[*&]?\s+"
    r"([A-Za-z_]\w*)\s*(?:=|;|\[)",
    re.M,
)

problems = []
for path in sorted(SRC.glob("*.cpp")):
    text = path.read_text(encoding="utf-8")

    # Strip comments and strings so a name mentioned in prose is not a "use".
    code = re.sub(r"//[^\n]*", "", text)
    code = re.sub(r"/\*.*?\*/", "", code, flags=re.S)
    code = re.sub(r'"(\\.|[^"\\])*"', '""', code)

    lines = code.split("\n")
    decl_line = {}
    for m in DECL.finditer(code):
        name = m.group(1)
        # First declaration wins; a re-assignment later is not a declaration.
        decl_line.setdefault(name, code[: m.start()].count("\n") + 1)

    for name, dline in decl_line.items():
        pattern = re.compile(rf"\b{re.escape(name)}\b")
        for i, line in enumerate(lines[: dline - 1], start=1):
            if pattern.search(line):
                problems.append(
                    f"  {path.name}:{i} uses '{name}', declared at line {dline}"
                )
                break

if problems:
    print("\ncheck_decl_order.py: A FILE-SCOPE STATIC IS USED BEFORE IT IS DECLARED\n")
    print("\n".join(problems))
    print(
        "\nC++ resolves names in order, so this is a hard compile error. The"
        "\ncompiler will say \"was not declared in this scope\" and point at the"
        "\nUSE, which reads as a missing include rather than as ordering."
        "\n\nMove the declaration above its first use.\n"
    )
    Exit(1)  # noqa: F821
