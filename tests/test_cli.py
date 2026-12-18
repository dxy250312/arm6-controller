#!/usr/bin/env python3
"""Portable CLI behavior checks; never opens a real serial device.

Usage: python3 tests/test_cli.py /path/to/arm6_cli
Uses a fresh private fixture, independent of the user's hardware configuration.
"""
import subprocess
import sys
import tempfile
from pathlib import Path


def main():
    if len(sys.argv) != 2:
        raise SystemExit("Usage: test_cli.py CLI_BINARY")
    executable = str(Path(sys.argv[1]).absolute())
    # Never let a user's later calibration/device edits turn this test into
    # physical motion. This fixture does not read any live configuration file.
    config_source = (
        "device=/__arm6_test_no_serial_device__\nbaud=115200\ntimeout_ms=250\n"
        "duration_ms=300\ncalibrated=0\n" +
        "".join(f"axis{i}={i},-90,90,500,2500,0\n" for i in range(1, 7))
    )
    cases = [
        (["status"], 0, 6),
        (["pose", "0", "10", "-10", "20", "-20", "0", "300"], 0, 6),
        (["move", "2", "45", "50000"], 0, 1),
        (["stop"], 0, 1),
        (["move", "0", "0"], 2, 0),
        (["move", "7", "0"], 2, 0),
        (["move", "1", "nan"], 2, 0),
        (["move", "1", "inf"], 2, 0),
        (["move", "1", "91"], 2, 0),
        (["move", "1", "0", "50001"], 2, 0),
        (["move", "1", "0", "-1"], 2, 0),
        (["pose", "0", "0", "0", "0", "0", "100"], 2, 0),
        (["--hardware", "move", "1", "0"], 2, 0),
        (["--hardware", "--simulate", "status"], 2, 0),
    ]
    with tempfile.TemporaryDirectory(prefix="arm6-cli-test-") as folder:
        config = Path(folder) / "arm6.conf"
        # Even if calibration enforcement regresses, this ordinary file is
        # never a tty; tcgetattr() will reject it before any wire bytes are sent.
        fake_device = Path(folder) / "not-a-serial-device"
        fake_device.write_bytes(b"")
        config_source = config_source.replace("/__arm6_test_no_serial_device__", str(fake_device))
        config.write_text(config_source, encoding="utf-8")
        for arguments, expected_exit, expected_writes in cases:
            result = subprocess.run([executable, "--config", str(config)] + arguments,
                                    capture_output=True, text=True, timeout=5)
            if result.returncode != expected_exit:
                raise AssertionError((arguments, result.returncode, result.stdout, result.stderr))
            if result.stdout.count("SIM TX ") != expected_writes:
                raise AssertionError((arguments, result.stdout))
    print(f"{len(cases)} CLI behavior checks passed (no hardware IO)")


if __name__ == "__main__":
    main()
