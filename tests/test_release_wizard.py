"""Wizard flows use fake hardware; Linux PTYs exercise real serial framing."""

from contextlib import nullcontext
import errno
import io
import json
import os
from pathlib import Path, PurePosixPath
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/release"))
import flash
import wizard


INFO = {"T": 606, "ok": True, "product": "Mantis", "firmware": "1.1.0", "startup": 2,
        "active_gripper_profile": "GRIPPER_A_V1"}
OLD = dict(INFO, firmware="1.0.0")
STATUS = {"T": 1051, "on": 31, "v": 1}
PORT = "/dev/serial/by-id/usb-CP2102"


class WizardTests(unittest.TestCase):
    def setUp(self):
        self.backend = Mock(DownloadModeError=flash.DownloadModeError)
        self.backend.load_release.return_value = ({"version": "1.1.0"}, {})
        self.host = Mock()
        self.host.controllers.return_value = ([], [])
        self.host.ports.return_value = [(PORT, "CP2102 USB UART", True)]
        self.host.permission.return_value = None
        self.host.occupants.return_value = []
        self.host.query.side_effect = [OLD, INFO, STATUS]
        self.output = []

    def run_wizard(self, answers):
        inputs = iter(answers)

        def read(prompt):
            self.output.append(prompt)
            try:
                return next(inputs)
            except StopIteration:
                raise AssertionError("Unexpected prompt: " + prompt)

        instance = wizard.Wizard(Path("/release"), self.backend, self.host, read, self.output.append)
        with patch.object(wizard.sys, "platform", "linux"):
            result = instance.run()
        self.assertEqual(list(inputs), [], "Unused test input")
        return instance, result, "\n".join(self.output)

    def test_default_chinese_upgrade_and_acceptance(self):
        instance, result, output = self.run_wizard([""] * 8)
        self.assertEqual(result, 0)
        self.assertTrue(instance.accepted)
        self.assertIn("升级完成，自动验收通过", output)
        self.assertEqual(self.backend.flash.call_args.args[1:5], (PORT, 460800, "update", False))
        self.assertIs(self.backend.flash.call_args.kwargs["reset"], False)
        self.host.hard_reset.assert_called_once_with(PORT)
        self.assertEqual([call.args[1] for call in self.host.query.call_args_list], [{"T": 606}, {"T": 606}, {"T": 105}])
        self.host.service.assert_not_called()

    def test_english_prompts_after_language_selection(self):
        instance, result, output = self.run_wizard(["2"] + [""] * 7)
        self.assertEqual(result, 0)
        self.assertTrue(instance.accepted)
        self.assertIn("Upgrade complete", output)
        start = self.output.index("Checking the local release package…")
        self.assertNotRegex("\n".join(self.output[start:]), r"[\u4e00-\u9fff]")

    def test_invalid_language_and_yes_no_reprompt(self):
        _, result, output = self.run_wizard(["3", "2", "maybe", "n"])
        self.assertEqual(result, 0)
        self.assertIn("Enter y or n", output)
        self.backend.flash.assert_not_called()

    def test_corrupt_package_exits_before_service_or_device_access(self):
        self.backend.load_release.side_effect = ValueError("app.bin 完整性校验失败，请重新下载发布包")
        _, result, output = self.run_wizard(["2"])
        self.assertEqual(result, 1)
        self.assertIn("app.bin integrity check failed", output)
        self.host.controllers.assert_not_called()
        self.host.query.assert_not_called()

    def test_same_version_default_is_cancel(self):
        self.host.query.side_effect = [INFO]
        _, result, output = self.run_wizard(["2", "", "", ""])
        self.assertEqual(result, 0)
        self.assertIn("Reflash anyway? [y/N]", output)
        self.backend.flash.assert_not_called()

    def test_unreadable_firmware_does_not_block_full_install(self):
        self.host.query.side_effect = [None]
        instance, result, output = self.run_wizard(["2", "", "", "2", "y", "s"])
        self.assertEqual(result, 0)
        self.assertTrue(instance.flashed)
        self.assertFalse(instance.accepted)
        self.assertIn("No running firmware information", output)
        self.assertIn("Existing settings and tasks may be lost", output)
        self.assertEqual(self.backend.flash.call_args.args[3], "install")
        self.host.hard_reset.assert_not_called()

    def test_full_install_requires_confirmation_after_showing_data_impact(self):
        self.host.query.side_effect = [None]
        _, result, output = self.run_wizard(["", "", "", "2", ""])
        self.assertEqual(result, 0)
        self.assertIn("完整安装将写入本包的分区表。原配置和任务可能丢失。", output)
        self.assertIn("确认开始刷写？ [y/N]", output)
        self.backend.flash.assert_not_called()

    def test_only_stopped_services_are_restored(self):
        units = ["tnca-mantis.target", "mantis-hardwared.service"]
        self.host.controllers.side_effect = [(units, []), ([], [])]
        _, result, output = self.run_wizard(["2"] + [""] * 9)
        self.assertEqual(result, 0)
        self.assertEqual([call.args for call in self.host.service.call_args_list],
                         [("stop", units[0]), ("stop", units[1]), ("start", units[1]), ("start", units[0])])
        self.assertIn("Control services restored", output)

    def test_declining_service_stop_aborts(self):
        self.host.controllers.return_value = (["tnca-mantis.target"], [])
        _, _, _ = self.run_wizard(["", "", "", "n"])
        self.host.service.assert_not_called()
        self.backend.flash.assert_not_called()

    def test_declining_restore_keeps_service_stopped(self):
        self.host.controllers.side_effect = [(["tnca-mantis.target"], []), ([], [])]
        instance, _, output = self.run_wizard(["2"] + [""] * 8 + ["n"])
        self.assertEqual(instance.stopped, ["tnca-mantis.target"])
        self.host.service.assert_called_once_with("stop", "tnca-mantis.target")
        self.assertIn("sudo systemctl start tnca-mantis.target", output)

    def test_partial_service_stop_failure_reports_already_stopped_units(self):
        self.host.controllers.return_value = (["tnca-mantis.target", "mantis-hardwared.service"], [])
        self.host.service.side_effect = [None, subprocess.CalledProcessError(1, ["sudo", "systemctl"])]
        instance, result, output = self.run_wizard(["2", "", "", ""])
        self.assertEqual(result, 1)
        self.assertEqual(instance.stopped, ["tnca-mantis.target"])
        self.assertIn("sudo systemctl start tnca-mantis.target", output)

    def test_unmanaged_controller_is_never_killed(self):
        self.host.controllers.return_value = ([], [(123, "mantis-hardwared")])
        _, _, output = self.run_wizard(["2", "", "", "q"])
        self.assertIn("PID 123", output)
        self.host.service.assert_not_called()

    def test_permission_failure_prevents_query_and_flash(self):
        self.host.permission.return_value = ("dialout", "0o660")
        _, result, output = self.run_wizard(["2", "", ""])
        self.assertEqual(result, 1)
        self.assertEqual(output.count('sudo usermod -aG dialout "$USER"'), 1)
        self.assertIn("log out and back in", output)
        self.host.controllers.assert_not_called()
        self.host.service.assert_not_called()
        self.host.query.assert_not_called()

    def test_compact_port_display_preserves_stable_io_path(self):
        with patch.object(Path, "resolve", return_value=PurePosixPath("/dev/ttyUSB0")):
            _, result, output = self.run_wizard(["2"] + [""] * 7)
        self.assertEqual(result, 0)
        self.assertIn("CP210x USB (default)\n    /dev/ttyUSB0", output)
        self.assertNotIn(PORT, output)
        self.assertEqual(self.backend.flash.call_args.args[1], PORT)

    def test_permission_help_is_not_misleading_for_other_groups(self):
        self.host.permission.return_value = ("root", "0o600")
        _, result, output = self.run_wizard(["2", "", ""])
        self.assertEqual(result, 1)
        self.assertIn("device group: root", output)
        self.assertNotIn("usermod", output)
        self.host.service.assert_not_called()

    def test_no_ports_rescan_and_multiple_port_selection(self):
        self.host.ports.side_effect = [[], [(PORT, "CP2102", True), ("/dev/ttyUSB1", "UART", False)]]
        _, result, output = self.run_wizard(["2", "", "", "2", "", "", "", "", ""])
        self.assertEqual(result, 0)
        self.assertIn("No serial devices found", output)
        self.assertEqual(self.backend.flash.call_args.args[1], "/dev/ttyUSB1")

    def test_unknown_port_occupant_waits_for_manual_close(self):
        self.host.occupants.side_effect = [[(42, "serial-monitor")], [], [], [], []]
        _, result, output = self.run_wizard(["2", "", "", "", "", "", "", "", ""])
        self.assertEqual(result, 0)
        self.assertIn("serial-monitor (PID 42)", output)
        self.host.service.assert_not_called()

    def test_download_connection_failure_offers_manual_retry_and_manual_reset(self):
        self.backend.flash.side_effect = [flash.DownloadModeError(2, ["esptool"], output="Failed to connect"), None]
        _, result, output = self.run_wizard(["2", "", "", "", "", "", "s"])
        self.assertEqual(result, 0)
        self.assertIn("Hold BOOT", output)
        self.assertIn("press RESET or power-cycle", output)
        self.assertEqual([call.args[4] for call in self.backend.flash.call_args_list], [False, True])
        self.host.hard_reset.assert_not_called()

    def test_verification_failure_is_not_retried_as_boot_failure(self):
        self.backend.flash.side_effect = subprocess.CalledProcessError(2, ["verify_flash"], output="MD5 mismatch")
        instance, result, output = self.run_wizard(["2", "", "", "", ""])
        self.assertEqual(result, 1)
        self.assertFalse(instance.flashed)
        self.assertNotIn("Hold BOOT", output)
        self.backend.flash.assert_called_once()

    def test_acceptance_failure_is_not_reported_as_success(self):
        self.host.query.side_effect = [OLD, dict(INFO, startup=3), dict(STATUS, on=15)]
        instance, _, output = self.run_wizard(["2"] + [""] * 7)
        self.assertFalse(instance.accepted)
        self.assertIn("Check the 12 V servo supply", output)
        self.assertNotIn("Acceptance passed", output)

    def test_gripper_change_checks_ack_and_allows_auto_reset_reverify(self):
        updated = dict(INFO, active_gripper_profile="LEGACY_GRIPPER_V1")
        self.host.query.side_effect = [
            OLD, INFO, STATUS,
            {"T": 607, "ok": True, "stored_gripper_profile": "LEGACY_GRIPPER_V1", "restart_required": True},
            updated, STATUS,
        ]
        instance, result, output = self.run_wizard(["2", "", "", "", "", "", "", "n", "2", "", "", ""])
        self.assertEqual(result, 0)
        self.assertTrue(instance.accepted)
        self.assertFalse(instance.pending_restart)
        self.assertEqual(self.host.hard_reset.call_count, 2)
        self.assertIn("Upgrade complete", output)

    def test_gripper_change_skip_restart_keeps_pending_restart(self):
        self.host.query.side_effect = [OLD, INFO, STATUS, {"T": 607, "ok": True, "stored_gripper_profile": "LEGACY_GRIPPER_V1", "restart_required": True}]
        instance, _, output = self.run_wizard(["2", "", "", "", "", "", "", "n", "2", "", "s"])
        self.assertTrue(instance.pending_restart)
        self.assertFalse(instance.accepted)
        self.host.query.assert_called_with(PORT, {"T": 607, "gripper_profile": "LEGACY_GRIPPER_V1"})
        self.assertIn("still requires a restart", output)

    def test_gripper_failure_never_claims_saved(self):
        self.host.query.side_effect = [OLD, INFO, STATUS, {"T": 607, "ok": False, "code": "E_BUSY"}]
        instance, _, output = self.run_wizard(["2", "", "", "", "", "", "", "n", "2", ""])
        self.assertFalse(instance.accepted)
        self.assertIn("E_BUSY", output)
        self.assertNotIn("Gripper profile saved", output)

    def test_cancel_after_stopping_service_reports_manual_restore(self):
        self.host.controllers.side_effect = [(["tnca-mantis.target"], []), ([], [])]
        _, _, output = self.run_wizard(["2", "", "", "", "", "n"])
        self.assertIn("These services remain stopped", output)
        self.backend.flash.assert_not_called()


class SerialQueryTests(unittest.TestCase):
    """Deterministic reads and timing on all platforms. The PTY test also uses real Linux ioctls."""
    def setUp(self):
        backend = Mock()
        backend.locked_device.side_effect = lambda port: nullcontext()
        self.host = wizard.Host(Path("/release"), backend)
        self.now = 0.0
        self.os = SimpleNamespace(O_RDWR=1, O_NOCTTY=2, O_NONBLOCK=4, O_CLOEXEC=8,
                                  open=Mock(return_value=42), close=Mock(), read=Mock(return_value=b""),
                                  write=Mock(side_effect=lambda fd, data: len(data)))
        self.fcntl = SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=Mock(), ioctl=Mock())
        flags = ("IGNBRK BRKINT PARMRK ISTRIP INLCR IGNCR ICRNL IXON OPOST CSIZE PARENB CSTOPB "
                 "HUPCL CS8 CLOCAL CREAD ECHO ECHONL ICANON ISIG IEXTEN B115200 TIOCM_DTR TIOCM_RTS")
        self.tty = SimpleNamespace(**{key: 1 << i for i, key in enumerate(flags.split())},
                                   TIOCMBIC=10, TIOCEXCL=11, TIOCNXCL=12, TCSANOW=0, TCIFLUSH=0,
                                   VMIN=0, VTIME=1, error=type("TerminalError", (Exception,), {}),
                                   tcgetattr=Mock(return_value=[0, 0, 0, 0, 0, 0, [0, 0]]),
                                   tcsetattr=Mock(), tcflush=Mock())
        self.select = Mock(side_effect=lambda r, w, x, t: (r, w, []))
        modules = patch.multiple(wizard, os=self.os, fcntl=self.fcntl, termios=self.tty,
                                 time=SimpleNamespace(monotonic=lambda: self.now),
                                 select=SimpleNamespace(select=self.select))
        modules.start()
        self.addCleanup(modules.stop)

    def query(self, timeout=0.2):
        return self.host.query(PORT, {"T": 606}, timeout=timeout)

    def requests(self):
        return [c.args[1] for c in self.fcntl.ioctl.call_args_list]

    def test_partial_io_noise_oversized_line_and_multiple_replies(self):
        sent = bytearray()

        def write(fd, data):
            if self.os.write.call_count == 1:
                raise BlockingIOError()
            sent.extend(data[:3])
            return len(data[:3])

        self.os.write.side_effect = write
        bad = json.dumps(OLD).encode()
        good = json.dumps(INFO).encode()
        self.os.read.side_effect = [BlockingIOError(), b"x" * 4096, b"x" * 4096, b"x",
                                    bad + b'\n{"T":1051,"on":31}\n' + good[:5],
                                    good[5:] + b"\r\n" + bad + b"\n"]
        self.assertEqual(self.query(), INFO)
        self.assertEqual(sent, b'{"T": 606}\n')
        self.assertEqual(self.requests(), [10, 11, 12])
        self.os.close.assert_called_once_with(42)

    def test_busy_flock_does_not_clear_exclusivity(self):
        self.fcntl.flock.side_effect = BlockingIOError()
        with self.assertRaises(BlockingIOError):
            self.query()
        self.fcntl.ioctl.assert_not_called()
        self.os.close.assert_called_once_with(42)

    def test_unsupported_exclusive_and_eof(self):
        self.fcntl.ioctl.side_effect = [OSError(errno.ENOTTY, "no modem"), OSError(errno.EINVAL, "no excl")]
        self.assertIsNone(self.query())
        self.assertEqual(self.requests(), [10, 11])
        self.os.read.assert_called_once()
        self.os.close.assert_called_once_with(42)

    def test_missing_unlock_constant_skips_exclusive(self):
        del self.tty.TIOCNXCL
        self.assertIsNone(self.query())
        self.assertEqual(self.requests(), [10])
        self.os.close.assert_called_once_with(42)

    def test_missing_modem_controls_fails_before_open(self):
        del self.tty.TIOCMBIC
        with self.assertRaises(OSError) as failure:
            self.query()
        self.assertEqual(failure.exception.errno, errno.ENOSYS)
        self.os.open.assert_not_called()

    def test_interrupt_during_unlock_still_closes_fd(self):
        self.fcntl.ioctl.side_effect = [0, 0, KeyboardInterrupt()]
        with self.assertRaises(KeyboardInterrupt):
            self.query()
        self.os.close.assert_called_once_with(42)

    def test_termios_exception_and_flush_exception_release_owned_resources(self):
        self.tty.tcsetattr.side_effect = self.tty.error(errno.EIO, "not a tty")
        with self.assertRaises(OSError):
            self.query()
        self.assertEqual(self.requests(), [])
        self.os.close.assert_called_once_with(42)
        self.os.close.reset_mock()
        self.tty.tcsetattr.side_effect = None
        self.tty.tcflush.side_effect = OSError(errno.EIO, "disconnected")
        with self.assertRaises(OSError):
            self.query()
        self.assertEqual(self.requests(), [10, 11, 12])
        self.os.close.assert_called_once_with(42)

    def test_timeout_budget_covers_writes_and_reads_together(self):
        def select(r, w, x, delay):
            self.now += delay
            return [], w, []

        self.select.side_effect = select
        self.assertIsNone(self.query(0))
        self.os.open.assert_not_called()
        self.assertIsNone(self.query(0.15))
        self.assertAlmostEqual(self.now, 0.15)
        self.os.write.assert_called_once()
        self.os.read.assert_not_called()
        self.os.close.assert_called_once_with(42)

    def test_write_stall_and_late_writability_cannot_send_command(self):
        def select(r, w, x, delay):
            self.now += delay
            return [], w if self.now >= 0.2 else [], []

        self.select.side_effect = select
        self.assertIsNone(self.query())
        self.assertAlmostEqual(self.now, 0.2)
        self.os.write.assert_not_called()
        self.os.close.assert_called_once_with(42)


class HostTests(unittest.TestCase):
    def test_discovery_prefers_by_id_deduplicates_and_marks_cp210x(self):
        host = wizard.Host(Path("/release"), flash)
        ports = {"/dev/serial/by-id/*": ["/dev/serial/by-id/CP2102"], "/dev/ttyUSB*": ["/dev/ttyUSB0", "/dev/ttyUSB1"], "/dev/ttyACM*": []}
        listing = Mock()
        listing.comports.return_value = []
        fake_tools = Mock(list_ports=listing)
        with patch.object(host, "serial_module"), patch.dict(sys.modules, {"serial.tools": fake_tools}), \
             patch.object(wizard.glob, "glob", side_effect=lambda pattern: ports[pattern]), \
             patch.object(Path, "exists", return_value=True), \
             patch.object(Path, "resolve", autospec=True, side_effect=lambda p: Path("/dev/ttyUSB0") if "by-id" in str(p) else p):
            result = host.ports()
        self.assertEqual(len(result), 2)
        self.assertEqual(result[0][0], "/dev/serial/by-id/CP2102")
        self.assertTrue(result[0][2])

    def test_active_system_service_is_detected(self):
        host = wizard.Host(Path("/release"), flash)
        with patch.object(wizard.shutil, "which", return_value="/bin/systemctl"), \
             patch.object(wizard.subprocess, "run", side_effect=[Mock(returncode=0), Mock(returncode=3)]), \
             patch.object(Path, "glob", return_value=[]):
            self.assertEqual(host.controllers(), (["tnca-mantis.target"], []))

    @unittest.skipUnless(sys.platform.startswith("linux"), "Requires Linux termios/ioctl")
    def test_query_clears_dtr_rts_atomically_disables_hupcl_and_filters_noise(self):
        import struct
        import termios

        backend = Mock()
        backend.locked_device.return_value = nullcontext()
        host = wizard.Host(Path("/release"), backend)
        ioctls = []
        setattrs = []
        written = []
        response_bytes = b'boot log\n{"T":606}\n{"T":1051,"on":31}\n' + json.dumps(INFO).encode() + b"\n"
        reads = iter([response_bytes, b""])

        def fake_tcgetattr(fd):
            return [termios.ICRNL, termios.OPOST, termios.CS8 | termios.HUPCL, termios.ECHO,
                    termios.B9600, termios.B9600, [0] * 32]

        def fake_tcsetattr(fd, when, attrs):
            setattrs.append((fd, when, attrs[2]))

        def fake_ioctl(fd, req, arg=None):
            ioctls.append((fd, req, arg))
            return 0

        def fake_write(fd, data):
            written.append(data)
            return len(data)

        with patch.object(wizard.os, "open", return_value=77), \
             patch.object(wizard.os, "close") as close_fd, \
             patch.object(wizard.fcntl, "flock"), \
             patch.object(wizard.termios, "tcgetattr", side_effect=fake_tcgetattr), \
             patch.object(wizard.termios, "tcsetattr", side_effect=fake_tcsetattr), \
             patch.object(wizard.termios, "tcflush"), \
             patch.object(wizard.fcntl, "ioctl", side_effect=fake_ioctl), \
             patch.object(wizard.select, "select", side_effect=lambda r, w, x, t: (r, w, [])), \
             patch.object(wizard.os, "write", side_effect=fake_write), \
             patch.object(wizard.os, "read", side_effect=lambda fd, n: next(reads, b"")):
            result = host.query(PORT, {"T": 606})

        self.assertEqual(result, INFO)
        self.assertEqual(written, [b'{"T": 606}\n'])
        self.assertEqual(len(setattrs), 1)
        self.assertEqual(setattrs[0][2] & termios.HUPCL, 0)
        tiocmbic = [arg for _, req, arg in ioctls if req == termios.TIOCMBIC]
        self.assertEqual(tiocmbic, [struct.pack("i", termios.TIOCM_DTR | termios.TIOCM_RTS)])
        self.assertEqual([req for _, req, _ in ioctls],
                         [termios.TIOCMBIC, termios.TIOCEXCL, termios.TIOCNXCL])
        close_fd.assert_called_once_with(77)

    @unittest.skipUnless(sys.platform.startswith("linux"), "Requires Linux termios/ioctl")
    def test_query_timeout_closes_serial_port(self):
        import termios

        backend = Mock()
        backend.locked_device.return_value = nullcontext()
        host = wizard.Host(Path("/release"), backend)
        with patch.object(wizard.os, "open", return_value=88), \
             patch.object(wizard.os, "close") as close_fd, \
             patch.object(wizard.fcntl, "flock"), \
             patch.object(wizard.termios, "tcgetattr", return_value=[0, 0, termios.CS8, 0, 0, 0, [0] * 32]), \
             patch.object(wizard.termios, "tcsetattr"), \
             patch.object(wizard.termios, "tcflush"), \
             patch.object(wizard.fcntl, "ioctl", return_value=0), \
             patch.object(wizard.select, "select", side_effect=lambda r, w, x, t: ([], w, [])), \
             patch.object(wizard.os, "write", side_effect=lambda fd, data: len(data)):
            self.assertIsNone(host.query(PORT, {"T": 606}, timeout=0.005))
        close_fd.assert_called_once_with(88)

    def test_hard_reset_pulses_rts_with_dtr_deasserted(self):
        backend = Mock()
        backend.locked_device.return_value = nullcontext()
        host = wizard.Host(Path("/release"), backend)
        events = []

        class FakeSerial:
            def __init__(self, **kwargs):
                self._dtr = None
                self._rts = None
                self.port = None

            @property
            def dtr(self):
                return self._dtr

            @dtr.setter
            def dtr(self, value):
                self._dtr = value
                events.append(("dtr", value))

            @property
            def rts(self):
                return self._rts

            @rts.setter
            def rts(self, value):
                self._rts = value
                events.append(("rts", value))

            def open(self):
                events.append(("open", self.port))

            def close(self):
                events.append(("close",))

        serial = Mock(Serial=FakeSerial)
        with patch.object(host, "serial_module", return_value=serial), \
             patch.object(wizard.time, "sleep", side_effect=lambda duration: events.append(("sleep", duration))):
            host.hard_reset(PORT)
        self.assertEqual(events, [
            ("dtr", False),
            ("rts", False),
            ("open", PORT),
            ("dtr", False),
            ("rts", True),
            ("sleep", 0.1),
            ("rts", False),
            ("close",),
        ])

    @unittest.skipUnless(sys.platform.startswith("linux"), "Requires Linux PTY")
    def test_real_serial_exchange_over_linux_pty(self):
        import pty
        import select
        import threading

        backend = Mock()
        backend.locked_device.side_effect = lambda port: nullcontext()
        host = wizard.Host(Path("/release"), backend)
        for command, response in [({"T": 606}, INFO), ({"T": 105}, STATUS),
                                  ({"T": 607, "gripper_profile": "LEGACY_GRIPPER_V1"},
                                   {"T": 607, "ok": True, "stored_gripper_profile": "LEGACY_GRIPPER_V1", "restart_required": True})]:
            with self.subTest(command=command):
                master, slave = pty.openpty()
                port, received, errors = os.ttyname(slave), [], []
                first_part_read = threading.Event()
                real_read = os.read

                def read_with_barrier(fd, size):
                    data = real_read(fd, size)
                    if fd != master and b"{" in data:
                        first_part_read.set()
                    return data

                def firmware():
                    try:
                        data = b""
                        while b"\n" not in data:
                            if not select.select([master], [], [], 3)[0]:
                                raise TimeoutError("No request received on PTY")
                            data += real_read(master, 4096)
                        received.append(json.loads(data.split(b"\n")[0]))
                        frame = json.dumps(response).encode() + b"\n"
                        os.write(master, b"boot noise\n" + frame[:12])
                        if not first_part_read.wait(2):
                            raise TimeoutError("Host did not consume partial reply")
                        os.write(master, frame[12:])
                    except Exception as error:
                        errors.append(error)

                worker = threading.Thread(target=firmware, daemon=True)
                try:
                    worker.start()
                    with patch.object(wizard.os, "read", side_effect=read_with_barrier):
                        self.assertEqual(host.query(port, command, timeout=2), response)
                    worker.join(4)
                    self.assertFalse(worker.is_alive())
                    self.assertFalse(errors, errors)
                    self.assertEqual(received, [command])
                    # The original slave is still open. A leaked TIOCEXCL would block re-opening it.
                    os.close(os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK))
                finally:
                    first_part_read.set()
                    os.close(master)
                    os.close(slave)

    def test_no_args_routes_to_wizard_but_check_remains_cli(self):
        with patch.object(sys, "argv", ["flash.py"]), patch.object(wizard, "Wizard") as flow:
            flow.return_value.run.return_value = 0
            self.assertEqual(flash.main(), 0)
            flow.assert_called_once()
        with patch.object(sys, "argv", ["flash.py", "--check"]), patch.object(wizard, "Wizard") as flow, \
             patch.object(flash, "load_release", return_value=({"version": "1.1.0"}, {})), patch("sys.stdout", io.StringIO()):
            self.assertEqual(flash.main(), 0)
            flow.assert_not_called()

    def test_cli_defaults_to_reset_and_supports_no_reset(self):
        with patch.object(sys, "argv", ["flash.py", "--port", "/dev/ttyUSB0"]), \
             patch.object(flash.sys, "platform", "linux"), \
             patch.object(flash, "flash") as run_flash:
            self.assertEqual(flash.main(), 0)
            self.assertIs(run_flash.call_args.kwargs["reset"], True)
        with patch.object(sys, "argv", ["flash.py", "--port", "/dev/ttyUSB0", "--no-reset"]), \
             patch.object(flash.sys, "platform", "linux"), \
             patch.object(flash, "flash") as run_flash:
            self.assertEqual(flash.main(), 0)
            self.assertIs(run_flash.call_args.kwargs["reset"], False)


if __name__ == "__main__":
    unittest.main()
