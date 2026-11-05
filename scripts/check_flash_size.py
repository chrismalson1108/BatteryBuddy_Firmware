"""Upload guard: refuse to flash a build whose flash size is bigger than the chip.

WHY THIS EXISTS. ESP-IDF compares the size the flash chip reports (its JEDEC
ID) with the size written into the bootloader header, and refuses to start
when the chip is SMALLER:

    E (804) spi_flash: Detected size(4096k) smaller than the size in the binary
    image header(16384k). Probe failed.
    assert failed: do_core_init startup.c:328 (flash_ret == ESP_OK)

It then reboots for ever, before setup(): no LED, no Bluetooth, and nothing
says why unless a serial monitor happens to be open. On 2026-11-05 a spare V1
PCB carrying a 4 MB DevKit took 16 MB builds on Luke's laptop, and the dark,
rebooting board was blamed on the ADC clock, the partition table and WiFi in
turn. A larger chip is fine (ESP-IDF uses the header's size), so only
"chip smaller than header" is refused.

HOW. Before the upload, esptool's read-only `flash_id` asks the chip on the
upload port, and this compares "Detected flash size" with
board_upload.flash_size in platformio.ini.

FAIL-OPEN ON A FAILED READ, FAIL-CLOSED ON A SMALL CHIP. If flash_id cannot
run (the port is held by a serial monitor, the board will not enter its
bootloader) the upload that follows needs the same port and fails on its own,
so a failed read only warns. A chip that answers and is too small is refused.
BB_SKIP_FLASH_CHECK=1 in the environment skips the check.

Pure ASCII, like every script PlatformIO runs (see check_ascii.py).
"""

import os
import re
import subprocess
import sys

Import("env")  # noqa: F821 - injected by PlatformIO

_DETECTED = re.compile(r"Detected flash size:\s*(\d+)\s*MB")
_SIZE = re.compile(r"^\s*(\d+)\s*MB\s*$")
_MAC = re.compile(r"MAC:\s*([0-9a-fA-F]{2}(?::[0-9a-fA-F]{2}){5})")
_DEVICE = re.compile(r"Device:\s*([0-9a-fA-F]{4})")


def parse_detected_mb(text):
    """The MB figure from esptool flash_id output, or None if it is absent."""
    m = _DETECTED.search(text or "")
    return int(m.group(1)) if m else None


def board_id(text):
    """The app's Device ID for the chip esptool talked to, or None.

    The app shows the Bluetooth MAC (esp_read_mac ESP_MAC_BT), which ESP-IDF
    derives as the base MAC with 2 added to its last byte (mod 256), and esptool
    prints the base MAC. So the board is named the way the app names it.
    """
    m = _MAC.search(text or "")
    if not m:
        return None
    b = [int(x, 16) for x in m.group(1).split(":")]
    b[5] = (b[5] + 2) & 0xFF
    return "".join("%02x" % x for x in b)


def chip_line(text):
    """'Device ID 1c8f5733cfae, flash ID 4016' from esptool output, as far as it says."""
    parts = []
    bid = board_id(text)
    if bid:
        parts.append("Device ID %s (as the app shows it)" % bid)
    d = _DEVICE.search(text or "")
    if d:
        parts.append("flash ID %s" % d.group(1).lower())
    return ", ".join(parts)


def parse_version(text):
    """'0.45.3' from src/Version.h's kMajor/kMinor/kPatch, or None."""
    parts = []
    for k in ("kMajor", "kMinor", "kPatch"):
        m = re.search(r"\b%s\s*=\s*(\d+)" % k, text or "")
        if not m:
            return None
        parts.append(m.group(1))
    return ".".join(parts)


def parse_size_mb(value):
    """'16MB' -> 16. None for anything else."""
    m = _SIZE.match(str(value or ""))
    return int(m.group(1)) if m else None


def verdict(required_mb, detected_mb):
    """('ok' | 'refuse' | 'unknown', message). Pure, so the host test can pin it."""
    if required_mb is None:
        return "unknown", "flash size check: board_upload.flash_size is not set; not checked."
    if detected_mb is None:
        return "unknown", ("flash size check: could not read the chip, so it is NOT checked; the upload will try "
                           "anyway. A serial monitor holding the port is the usual cause.")
    if detected_mb < required_mb:
        return "refuse", (
            "\n*** REFUSED: this board's flash chip reads %d MB, and this build is for %d MB.\n"
            "*** It would reboot for ever before setup() - no LED, no Bluetooth\n"
            "*** ('Detected size(%dk) smaller than the size in the binary image header(%dk)').\n"
            "*** Plug in a %d MB DevKit, or flash a build made for %d MB.\n"
            % (detected_mb, required_mb, detected_mb * 1024, required_mb * 1024, required_mb, detected_mb))
    return "ok", "flash size check: the chip reads %d MB, the build needs %d MB - ok." % (detected_mb, required_mb)


def _check(source, target, env):
    # Say what is about to be written, before anything else: the board reports
    # the same number on its boot banner and to the app (DeviceInfo).
    try:
        with open(os.path.join(env.subst("$PROJECT_DIR"), "src", "Version.h"), encoding="utf-8") as f:
            ver = parse_version(f.read())
    except OSError:
        ver = None
    print("upload: firmware %s (src/Version.h)" % (ver or "UNKNOWN - src/Version.h unreadable"))
    if os.environ.get("BB_SKIP_FLASH_CHECK") == "1":
        print("flash size check: skipped (BB_SKIP_FLASH_CHECK=1).")
        return
    required = parse_size_mb(env.BoardConfig().get("upload.flash_size", ""))
    env.AutodetectUploadPort()
    port = env.subst("$UPLOAD_PORT")
    if not port:
        print("flash size check: no upload port found; not checked.")
        return
    esptool = os.path.join(env.PioPlatform().get_package_dir("tool-esptoolpy") or "", "esptool.py")
    mcu = env.BoardConfig().get("build.mcu", "esp32")
    cmd = [env.subst("$PYTHONEXE"), esptool, "--chip", mcu, "--port", port, "flash_id"]
    print("flash size check: reading the chip on %s (if it sits at Connecting..., hold BOOT and tap EN) ..." % port)
    try:
        out = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             universal_newlines=True, timeout=90).stdout
    except Exception as exc:  # the port vanished, esptool missing, a timeout
        out = ""
        print("flash size check: esptool did not run (%s)." % exc)
    detected = parse_detected_mb(out)
    status, message = verdict(required, detected)
    if detected is None and out.strip():
        # A failed read only warns, so show what esptool actually said rather than a guess.
        print("flash size check: esptool said:\n    " + "\n    ".join(out.strip().splitlines()[-4:]))
    who = chip_line(out)
    if who:
        print("flash size check: the board on %s is %s." % (port, who))
    print(message)
    sys.stdout.flush()   # before Exit, or SCons's own line lands in the middle of the message
    if status == "refuse":
        env.Exit(1)


env.AddPreAction("upload", env.VerboseAction(_check, "Checking the flash chip size"))  # noqa: F821
