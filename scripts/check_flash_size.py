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

Import("env")  # noqa: F821 - injected by PlatformIO

_DETECTED = re.compile(r"Detected flash size:\s*(\d+)\s*MB")
_SIZE = re.compile(r"^\s*(\d+)\s*MB\s*$")


def parse_detected_mb(text):
    """The MB figure from esptool flash_id output, or None if it is absent."""
    m = _DETECTED.search(text or "")
    return int(m.group(1)) if m else None


def parse_size_mb(value):
    """'16MB' -> 16. None for anything else."""
    m = _SIZE.match(str(value or ""))
    return int(m.group(1)) if m else None


def verdict(required_mb, detected_mb):
    """('ok' | 'refuse' | 'unknown', message). Pure, so the host test can pin it."""
    if required_mb is None:
        return "unknown", "flash size check: board_upload.flash_size is not set; not checked."
    if detected_mb is None:
        return "unknown", ("flash size check: could not read the chip (is a serial monitor holding the port?). "
                           "Not checked; the upload will try anyway.")
    if detected_mb < required_mb:
        return "refuse", (
            "\n*** REFUSED: this board's flash chip reads %d MB, and this build is for %d MB.\n"
            "*** It would reboot for ever before setup() - no LED, no Bluetooth\n"
            "*** ('Detected size(%dk) smaller than the size in the binary image header(%dk)').\n"
            "*** Plug in a %d MB DevKit, or flash a build made for %d MB.\n"
            % (detected_mb, required_mb, detected_mb * 1024, required_mb * 1024, required_mb, detected_mb))
    return "ok", "flash size check: the chip reads %d MB, the build needs %d MB - ok." % (detected_mb, required_mb)


def _check(source, target, env):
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
    print("flash size check: reading the chip on %s ..." % port)
    try:
        out = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             universal_newlines=True, timeout=90).stdout
    except Exception as exc:  # the port vanished, esptool missing, a timeout
        out = ""
        print("flash size check: esptool did not run (%s)." % exc)
    status, message = verdict(required, parse_detected_mb(out))
    print(message)
    if status == "refuse":
        env.Exit(1)


env.AddPreAction("upload", _check)  # noqa: F821
