#!/usr/bin/env python3
"""Linux PTY integration tests. No physical serial device is accessed.

Run: python3 tests/test_serial.py ./build/arm6_cli
The fake servo checks actual wire bytes and exercises the termios adapter.
"""
import fcntl
import os
import platform
import pty
import re
import select
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

CLI = str(Path(sys.argv[1]).resolve()) if len(sys.argv) > 1 else ""
if len(sys.argv) > 1:
    del sys.argv[1]


def config_text(device, calibrated=0, timeout=160, baud=115200):
    return (f"device={device}\nbaud={baud}\ntimeout_ms={timeout}\n"
            f"duration_ms=300\ncalibrated={calibrated}\n" +
            "".join(f"axis{i}={i},-90,90,500,2500,0\n" for i in range(1, 7)))


def position_reply(frame):
    match = re.fullmatch(rb"#(\d+)PRAD\r\n", frame)
    if not match:
        raise AssertionError(f"unexpected query: {frame!r}")
    return f"#{int(match.group(1)):03d}P1500\r\n".encode("ascii")


class SerialTests(unittest.TestCase):
    def run_fake(self, command, responder=None, *, calibrated=0, timeout=160,
                 baud=115200, hardware=True, locked=False):
        master, slave = pty.openpty()
        frames, errors = [], []
        finished = threading.Event()
        if locked:
            fcntl.flock(slave, fcntl.LOCK_EX | fcntl.LOCK_NB)

        def serve():
            pending = b""
            try:
                while not finished.is_set():
                    ready, _, _ = select.select([master], [], [], 0.02)
                    if not ready:
                        continue
                    pending += os.read(master, 4096)
                    while b"\r\n" in pending:
                        frame, pending = pending.split(b"\r\n", 1)
                        frame += b"\r\n"
                        frames.append(frame)
                        if responder:
                            response = responder(frame)
                            if isinstance(response, bytes):
                                os.write(master, response)
                            elif response:
                                for delay, chunk in response:
                                    if finished.wait(delay):
                                        break
                                    os.write(master, chunk)
            except Exception as error:
                errors.append(error)

        thread = threading.Thread(target=serve, daemon=True)
        thread.start()
        try:
            with tempfile.TemporaryDirectory(prefix="arm6-pty-") as folder:
                config = Path(folder) / "arm6.conf"
                config.write_text(config_text(os.ttyname(slave), calibrated, timeout, baud), encoding="utf-8")
                args = [CLI, "--config", str(config)]
                if hardware:
                    args.append("--hardware")
                started = time.monotonic()
                result = subprocess.run(args + command, capture_output=True, text=True, timeout=4)
                elapsed = time.monotonic() - started
                # Let the fake endpoint consume bytes already written before exit.
                time.sleep(0.04)
        finally:
            finished.set()
            thread.join(timeout=1)
            os.close(master)
            os.close(slave)
        if errors:
            raise errors[0]
        self.assertFalse(thread.is_alive())
        return result, frames, elapsed

    def test_fragmented_position_reply_and_crlf(self):
        def fragmented(frame):
            return [(0.002, bytes([byte])) for byte in position_reply(frame)]
        result, frames, _ = self.run_fake(["status"], fragmented)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(frames, [f"#{i}PRAD\r\n".encode() for i in range(1, 7)])
        self.assertIn("axis=6 id=6 P=1500", result.stdout)

    def test_optional_exclamation_terminator(self):
        result, frames, _ = self.run_fake(["status"], lambda f: position_reply(f)[:-2] + b"!")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(len(frames), 6)

    def test_wrong_id_is_rejected_without_retry(self):
        result, frames, _ = self.run_fake(["status"], lambda _: b"#002P1500\r\n")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(frames, [b"#1PRAD\r\n"])

    def test_malformed_frame_is_rejected(self):
        result, frames, _ = self.run_fake(["status"], lambda _: b"#001P15x0\r\n")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(len(frames), 1)

    def test_oversized_frame_is_rejected(self):
        result, frames, _ = self.run_fake(["status"], lambda _: b"#" + b"1" * 300 + b"\r\n")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(len(frames), 1)

    def test_embedded_nul_is_rejected(self):
        result, frames, _ = self.run_fake(["status"], lambda _: b"#001P1500\x00junk\r\n")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(len(frames), 1)

    def test_timeout_is_bounded_without_retry(self):
        result, frames, elapsed = self.run_fake(["status"], timeout=120)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(frames, [b"#1PRAD\r\n"])
        self.assertGreater(elapsed, 0.08)
        self.assertLess(elapsed, 0.8)

    def test_slow_fragments_do_not_restart_deadline(self):
        def slow(frame):
            return [(0.04, bytes([byte])) for byte in position_reply(frame)]
        result, frames, elapsed = self.run_fake(["status"], slow, timeout=120)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(len(frames), 1)
        self.assertLess(elapsed, 0.4)

    def test_buffered_stale_reply_is_flushed_before_next_query(self):
        result, frames, _ = self.run_fake(["status"], lambda f: position_reply(f) + b"#099P1234\r\n")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(len(frames), 6)

    def test_stop_broadcast_needs_no_ack_or_calibration(self):
        result, frames, _ = self.run_fake(["stop"])
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(frames, [b"#255PDST\r\n"])

    def test_move_only_requested_command_is_sent(self):
        result, frames, _ = self.run_fake(["move", "2", "45", "350"], calibrated=1)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(frames, [b"#2P2000T350\r\n"])

    def test_all_pose_targets_validate_before_first_write(self):
        result, frames, _ = self.run_fake(["pose", "0", "0", "0", "0", "0", "999"], calibrated=1)
        self.assertEqual(result.returncode, 2)
        self.assertEqual(frames, [])

    def test_uncalibrated_motion_is_blocked(self):
        result, frames, _ = self.run_fake(["move", "1", "0"])
        self.assertEqual(result.returncode, 2)
        self.assertIn("calibration", result.stderr)
        self.assertEqual(frames, [])

    def test_simulation_never_writes_serial(self):
        result, frames, _ = self.run_fake(["pose", "0", "10", "-10", "20", "-20", "0"], hardware=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("SIMULATION", result.stdout)
        self.assertEqual(frames, [])

    def test_exclusive_lock_blocks_second_controller(self):
        result, frames, _ = self.run_fake(["status"], position_reply, locked=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(frames, [])

    @unittest.skipUnless(platform.machine().lower() in ("x86_64", "i386", "i686", "aarch64", "armv7l", "armv6l"),
                         "custom baud ioctl ABI is deliberately architecture-specific")
    def test_nonstandard_documented_baud_rates(self):
        for baud in (128000, 256000):
            with self.subTest(baud=baud):
                result, frames, _ = self.run_fake(["status"], position_reply, baud=baud)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(len(frames), 6)


if __name__ == "__main__":
    if sys.platform != "linux" or not CLI:
        raise SystemExit("Usage (Linux): python3 tests/test_serial.py /path/to/arm6_cli")
    unittest.main()
