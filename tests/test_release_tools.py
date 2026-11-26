"""验证发布包完整性和刷写前置检查（使用合成镜像）。"""

import hashlib
import importlib.util
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
spec = importlib.util.spec_from_file_location("package_release", ROOT / "tools/package-release.py")
package = importlib.util.module_from_spec(spec)
spec.loader.exec_module(package)
import flash
import release_deps


def image(body, chip=0, flash_size=2):
    header = bytearray(24)
    header[0:4] = bytes((0xE9, 1, 2, flash_size << 4))
    struct.pack_into("<H", header, 12, chip)
    header[23] = 1
    result = bytes(header) + struct.pack("<II", 0x3F400020, len(body)) + body
    checksum = 0xEF
    for value in body:
        checksum ^= value
    result += b"\0" * ((15 - len(result) % 16) % 16) + bytes((checksum,))
    return result + hashlib.sha256(result).digest()


def partition_table(entries=None):
    records = flash.PARTITIONS if entries is None else entries
    data = b"".join(struct.pack("<HBBII16sI", 0x50AA, kind, subtype, offset, size, name.encode("ascii"), flags)
                    for name, kind, subtype, offset, size, flags in records)
    data += b"\xeb\xeb" + b"\xff" * 14 + hashlib.md5(data).digest()
    return data.ljust(0xC00, b"\xff")


def payloads():
    return {"bootloader.bin": image(b"test bootloader\0"), "partitions.bin": partition_table(),
            "boot_app0.bin": b"\xff" * 0x2000, "app.bin": image(b"Mantis\x001.1.0\0")}


def snapshot(images):
    data = bytearray(b"\xff" * 0x8000)
    data[:len(images["bootloader.bin"])] = images["bootloader.bin"]
    data[0x7000:0x7000 + len(images["partitions.bin"])] = images["partitions.bin"]
    return bytes(data)


def dual_ota_snapshot(images):
    # Arduino 默认双槽 OTA 分区表（16 MB 板卡）。
    entries = [
        ("nvs", 1, 2, 0x9000, 0x5000, 0), ("otadata", 1, 0, 0xE000, 0x2000, 0),
        ("app0", 0, 0x10, 0x10000, 0x140000, 0), ("app1", 0, 0x11, 0x150000, 0x140000, 0),
        ("spiffs", 1, 0x82, 0x290000, 0x160000, 0), ("coredump", 1, 3, 0x3F0000, 0x10000, 0),
    ]
    return snapshot({**images, "partitions.bin": partition_table(entries)})


def runtime_files():
    # Synthetic runtime for archive tests; real upstream dependencies are tested
    # separately with Python -I -S on the target Linux machine.
    return {name: b"# test fixture\n" for name in (
        "runtime/esptool/__init__.py", "runtime/serial/__init__.py", "runtime/intelhex/__init__.py",
        "runtime/esptool/targets/stub_flasher/1/esp32.json")}


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="mantis-release-test-")
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.images = payloads()

    def bundle(self):
        archive = package.make_package(self.images, "1.1.0", "v1.1.0", "a" * 40, self.root / "dist", runtime_files())
        destination = self.root / "unpacked"
        with tarfile.open(archive) as bundle:
            # 只解压本测试刚创建的文件，逐项拒绝路径穿越及链接。
            for member in bundle.getmembers():
                self.assertTrue(member.isfile())
                self.assertNotIn("..", Path(member.name).parts)
                self.assertFalse(Path(member.name).is_absolute())
                path = destination / member.name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(bundle.extractfile(member).read())
            self.assertEqual(bundle.getmember("mantis-firmware-v1.1.0-linux/flash.sh").mode, 0o755)
        return destination / "mantis-firmware-v1.1.0-linux"

    def export(self):
        directory = self.root / "IDE 导出"
        directory.mkdir()
        merged = bytearray(b"\xff" * flash.FLASH_SIZE)
        for name, data in self.images.items():
            offset = flash.IMAGES[name][0]
            merged[offset:offset + len(data)] = data
            if name != "boot_app0.bin":
                suffix = "" if name == "app.bin" else "." + name[:-4]
                (directory / ("mantis-firmware.ino" + suffix + ".bin")).write_bytes(data)
        (directory / "mantis-firmware.ino.merged.bin").write_bytes(merged)
        return directory

    def test_ide_export_and_release_archive(self):
        self.assertEqual(package.collect_images(self.export()), self.images)
        root = self.bundle()
        metadata, images = flash.load_release(root)
        self.assertEqual(images, self.images)
        self.assertEqual(metadata["version"], "1.1.0")
        self.assertEqual({p.name for p in root.iterdir()}, {"firmware", "flash.sh", "flash.py", "wizard.py", "esptool_runner.py", "runtime", "使用说明.md", "USER_GUIDE.md", "LICENSE", "manifest.json"})
        self.assertNotIn("@VERSION@", (root / "使用说明.md").read_text(encoding="utf-8"))
        self.assertNotIn("@VERSION@", (root / "USER_GUIDE.md").read_text(encoding="utf-8"))
        result = subprocess.run([sys.executable, "-I", "-S", "-X", "utf8", str(root / "flash.py"), "--check"], capture_output=True, encoding="utf-8")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("1.1.0", result.stdout)

    def test_explicit_boot_app0(self):
        directory = self.export()
        (directory / "mantis-firmware.ino.merged.bin").unlink()
        source = self.root / "boot_app0.bin"
        source.write_bytes(self.images["boot_app0.bin"])
        self.assertEqual(package.collect_images(directory, source), self.images)

    def test_mixed_or_ambiguous_exports_are_rejected(self):
        directory = self.export()
        app = directory / "mantis-firmware.ino.bin"
        app.write_bytes(image(b"another build\x001.1.0\0"))
        with self.assertRaisesRegex(ValueError, "不一致"):
            package.collect_images(directory)
        (directory / "old.bin").write_bytes(self.images["app.bin"])
        with self.assertRaisesRegex(ValueError, "一个应用"):
            package.collect_images(directory)

    def test_wrong_target_version_and_corrupt_image(self):
        for bad in (image(b"1.1.0\0", chip=5), image(b"1.1.0\0", flash_size=1),
                    image(b"1.0.0\0"), self.images["app.bin"][:-1] + b"\0"):
            with self.subTest(image=bad[:8]):
                with self.assertRaises(ValueError):
                    flash.validate_payloads(dict(self.images, **{"app.bin": bad}), "1.1.0")

    def test_other_partition_scheme_is_rejected(self):
        entries = list(flash.PARTITIONS)
        entries[2] = ("app0", 0, 0x10, 0x10000, 0x140000, 0)
        with self.assertRaisesRegex(ValueError, "Huge APP"):
            flash.validate_partitions(partition_table(entries))

    def test_archive_overwrite_is_rejected(self):
        self.bundle()
        with self.assertRaises(FileExistsError):
            package.make_package(self.images, "1.1.0", "v1.1.0", "a" * 40, self.root / "dist", runtime_files())

    def test_source_identity_requires_clean_tagged_commit(self):
        with patch.object(package, "git", side_effect=["a" * 40, " M firmware.h"]):
            with self.assertRaisesRegex(ValueError, "干净"):
                package.source_identity()
        with patch.object(package, "git", side_effect=["a" * 40, "", "b" * 40]):
            with self.assertRaisesRegex(ValueError, "当前提交"):
                package.source_identity()
        with patch.object(package, "git", side_effect=["a" * 40, "", "a" * 40]):
            self.assertEqual(package.source_identity(), ("1.1.0", "v1.1.0", "a" * 40))

    def test_windows_template_newlines_become_linux_newlines(self):
        templates = self.root / "templates"
        templates.mkdir()
        for name in ("flash.sh", "flash.py", "wizard.py", "esptool_runner.py", "使用说明.md", "USER_GUIDE.md"):
            content = (package.TEMPLATES / name).read_text(encoding="utf-8").replace("\n", "\r\n")
            (templates / name).write_bytes(content.encode("utf-8"))
        with patch.object(package, "TEMPLATES", templates):
            root = self.bundle()
        self.assertNotIn(b"\r", (root / "flash.sh").read_bytes())

    def test_tampering_fails_before_device_access(self):
        root = self.bundle()
        (root / "firmware/app.bin").write_bytes(b"damaged")
        with patch.object(flash, "run_esptool") as run:
            with self.assertRaisesRegex(ValueError, "完整性"):
                flash.flash(root, "/dev/null", 460800, "update", False)
            run.assert_not_called()

    def test_manifest_cannot_change_flash_addresses(self):
        root = self.bundle()
        manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
        manifest["images"][0]["offset"] = 0x9000
        (root / "manifest.json").write_text(json.dumps(manifest))
        with self.assertRaisesRegex(ValueError, "地址"):
            flash.load_release(root)

    def test_update_requires_matching_bootloader_and_partition_table(self):
        flash.validate_installed(snapshot(self.images), self.images, "update")
        with self.assertRaisesRegex(ValueError, "分区"):
            flash.validate_installed(b"\xff" * 0x8000, self.images, "update")
        old = bytearray(snapshot(self.images))
        old[0] ^= 1
        with self.assertRaisesRegex(ValueError, "引导程序"):
            flash.validate_installed(bytes(old), self.images, "update")
        flash.validate_installed(bytes(old), self.images, "install")

    def test_install_accepts_blank_or_interrupted_partition_table(self):
        flash.validate_installed(b"\xff" * 0x8000, self.images, "install")
        old = bytearray(snapshot(self.images))
        old[0x7000] = 0
        flash.validate_installed(bytes(old), self.images, "install")
        with self.assertRaisesRegex(ValueError, "读取不完整"):
            flash.validate_installed(bytes(old[:-1]), self.images, "install")

    def simulate_flash(self, mode, existing=None, identity="Detected flash size: 4MB\n", calls=None, reset=True):
        root = self.bundle()
        calls = [] if calls is None else calls

        def run(root, port, baud, before, arguments, after="no_reset", capture=False):
            calls.append((before, list(arguments), after))
            if arguments[0] == "flash_id":
                return identity
            if arguments[0] == "read_flash":
                Path(arguments[-1]).write_bytes(snapshot(self.images) if existing is None else existing)

        with patch.object(flash, "check_runtime"), \
             patch.object(flash, "locked_device") as device, \
             patch.object(flash, "run_esptool", side_effect=run):
            device.return_value.__enter__.return_value = Path("/dev/null")
            flash.flash(root, "/dev/null", 460800, mode, False, reset=reset)
        return calls

    def test_update_only_writes_app_and_hard_resets_by_default(self):
        calls = self.simulate_flash("update")
        self.assertEqual([args[0] for _, args, _ in calls], ["flash_id", "read_flash", "write_flash", "verify_flash"])
        self.assertEqual([before for before, _, _ in calls], ["default_reset", "no_reset", "no_reset", "no_reset"])
        self.assertEqual([after for _, _, after in calls], ["no_reset", "no_reset", "no_reset", "hard_reset"])
        self.assertEqual(calls[2][1][7], "0x10000")
        self.assertEqual(len(calls[2][1]), 9)
        self.assertEqual(calls[3][1][1], "0x10000")

    def test_no_reset_leaves_board_in_download_mode(self):
        calls = self.simulate_flash("update", reset=False)
        self.assertEqual([after for _, _, after in calls], ["no_reset", "no_reset", "no_reset", "no_reset"])

    def test_install_writes_four_images_without_erasing_storage(self):
        calls = self.simulate_flash("install", existing=b"\xff" * 0x8000)
        addresses = calls[2][1][7::2]
        self.assertEqual(addresses, ["0x1000", "0x8000", "0xe000", "0x10000"])
        self.assertNotIn("--erase-all", calls[2][1])

    def test_wrong_flash_size_stops_before_read_or_write(self):
        calls = []
        with self.assertRaisesRegex(ValueError, "4MB"):
            self.simulate_flash("update", identity="Detected flash size: 2MB\n", calls=calls)
        self.assertEqual([args[0] for _, args, _ in calls], ["flash_id"])

    def test_capacity_accepts_larger_chips_and_both_size_formats(self):
        for size in ("4MB", "8MB", "16MB", "32 MB", "4 MB"):
            with self.subTest(size=size):
                flash.validate_flash_capacity("Chip is ESP32\r\nDetected flash size: {}\r\nStaying in bootloader.\r\n".format(size))
        for output in ("", "Detected flash size: Unknown", "Detected flash size: 512KB", "Detected flash size: 4MB extra",
                       "Detected flash size: 2MB\nDetected flash size: 16MB"):
            with self.subTest(output=output), self.assertRaisesRegex(ValueError, "无法确认"):
                flash.validate_flash_capacity(output)

    def test_16mb_board_update_keeps_original_write_range(self):
        calls = self.simulate_flash("update", identity="Detected flash size: 16MB\n")
        self.assertEqual([args[0] for _, args, _ in calls], ["flash_id", "read_flash", "write_flash", "verify_flash"])
        self.assertEqual(calls[2][1][7::2], ["0x10000"])
        self.assertEqual(calls[2][1][5:7], ["--flash_size", "keep"])

    def test_16mb_other_partition_layout_install_writes_and_verifies_four_images(self):
        calls = self.simulate_flash("install", existing=dual_ota_snapshot(self.images), identity="Detected flash size: 16MB\n")
        self.assertEqual([args[0] for _, args, _ in calls], ["flash_id", "read_flash", "write_flash", "verify_flash"])
        self.assertEqual(calls[2][1][7::2], ["0x1000", "0x8000", "0xe000", "0x10000"])
        self.assertEqual(calls[3][1][1:], calls[2][1][7:])
        self.assertNotIn("--erase-all", calls[2][1])

    def test_16mb_other_partition_layout_update_stops_before_writing(self):
        calls = []
        with self.assertRaisesRegex(ValueError, "分区"):
            self.simulate_flash("update", existing=dual_ota_snapshot(self.images), identity="Detected flash size: 16MB\n", calls=calls)
        self.assertEqual([args[0] for _, args, _ in calls], ["flash_id", "read_flash"])

    def test_only_initial_connection_failure_is_a_manual_boot_candidate(self):
        root = self.bundle()
        connection = subprocess.CalledProcessError(2, ["flash_id"], output="Failed to connect to ESP32: Wrong boot mode")
        with patch.object(flash, "check_runtime"), patch.object(flash, "locked_device") as device, \
             patch.object(flash, "run_esptool", side_effect=connection):
            device.return_value.__enter__.return_value = Path("/dev/null")
            with self.assertRaises(flash.DownloadModeError):
                flash.flash(root, "/dev/null", 460800, "update", False)

    def test_progress_reports_read_write_and_verify_in_order(self):
        root = self.bundle()
        stages = []

        def run(root, port, baud, before, arguments, after="no_reset", capture=False):
            if arguments[0] == "flash_id":
                return "Detected flash size: 4MB"
            if arguments[0] == "read_flash":
                Path(arguments[-1]).write_bytes(snapshot(self.images))

        with patch.object(flash, "check_runtime"), patch.object(flash, "locked_device") as device, \
             patch.object(flash, "run_esptool", side_effect=run):
            device.return_value.__enter__.return_value = Path("/dev/null")
            flash.flash(root, "/dev/null", 460800, "update", False, progress=stages.append, reset=False)
        self.assertEqual(stages, ["connect", "read", "write", "verify", "done"])

    def test_esptool_command_respects_after_mode(self):
        with patch.object(flash.subprocess, "run") as run:
            flash.run_esptool(self.root, "/dev/ttyUSB0", 115200, "no_reset", ["verify_flash", "0x10000", "app.bin"])
            command = run.call_args.args[0]
            self.assertEqual(command[:4], [sys.executable, "-I", "-S", str(self.root / "esptool_runner.py")])
            self.assertEqual(command[command.index("--after") + 1], "no_reset")
            self.assertNotIn("--force", command)
            flash.run_esptool(self.root, "/dev/ttyUSB0", 115200, "no_reset", ["verify_flash", "0x10000", "app.bin"], after="hard_reset")
            command = run.call_args.args[0]
            self.assertEqual(command[command.index("--after") + 1], "hard_reset")
            self.assertNotIn("--force", command)

    def test_runtime_corruption_stops_before_device_access(self):
        root = self.bundle()
        (root / "runtime/serial/__init__.py").write_bytes(b"damaged")
        with patch.object(flash, "locked_device") as device:
            with self.assertRaisesRegex(ValueError, "完整性"):
                flash.flash(root, "/dev/null", 460800, "update", False)
            device.assert_not_called()

    def test_missing_stub_rejected_by_check(self):
        root = self.bundle()
        (root / "runtime/esptool/targets/stub_flasher/1/esp32.json").unlink()
        with self.assertRaisesRegex(ValueError, "缺失"):
            flash.load_release(root)

    def test_offline_packaging_never_downloads(self):
        with patch.object(release_deps.urllib.request, "urlopen") as network:
            with self.assertRaisesRegex(ValueError, "缓存缺少"):
                release_deps.collect_runtime(self.root / "cache", offline=True)
            network.assert_not_called()

    def test_corrupt_dependency_cache_is_rejected(self):
        cache = self.root / "cache"
        cache.mkdir()
        (cache / "esptool-4.8.1.tar.gz").write_bytes(b"corrupt")
        with patch.object(release_deps.urllib.request, "urlopen") as network:
            with self.assertRaisesRegex(ValueError, "SHA256"):
                release_deps.collect_runtime(cache, offline=True)
            network.assert_not_called()

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux device locking")
    def test_device_lock_prevents_concurrent_flashing(self):
        with patch.object(flash.shutil, "which", return_value=None):
            with flash.locked_device("/dev/null"):
                with self.assertRaisesRegex(ValueError, "已有刷写任务"):
                    with flash.locked_device("/dev/null"):
                        self.fail("second flasher acquired the same lock")

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux device checks")
    def test_regular_file_is_not_a_serial_device(self):
        regular = self.root / "not-a-device"
        regular.write_bytes(b"")
        with self.assertRaisesRegex(ValueError, "字符设备"):
            with flash.locked_device(str(regular)):
                self.fail("regular file accepted as a serial device")

    def test_setup_runs_bundled_modules_in_isolated_mode(self):
        root = self.bundle()
        (root / "runtime/esptool/__init__.py").write_text(
            "__version__ = '4.8.1'\n"
            "def _main():\n"
            "    import sys\n"
            "    assert sys.flags.isolated and sys.flags.no_site\n"
            "    assert sys.argv[1:] == ['version']\n"
            "    assert 'pip' not in sys.modules and 'venv' not in sys.modules\n"
            "    print(__version__)\n", encoding="utf-8")
        (root / "runtime/esptool/loader.py").write_text("class StubFlasher:\n    def __init__(self, chip): pass\n", encoding="utf-8")
        (root / "runtime/serial/__init__.py").write_text("VERSION = '3.5'\n", encoding="utf-8")
        manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
        manifest["runtime"] = [{"file": path.relative_to(root).as_posix(), "size": path.stat().st_size, "sha256": flash.sha256(path.read_bytes())}
                               for path in (root / "runtime").rglob("*") if path.is_file()]
        (root / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
        poison = self.root / "poison"
        poison.mkdir()
        (poison / "esptool.py").write_text("raise RuntimeError('system dependency loaded')", encoding="utf-8")
        result = subprocess.run([sys.executable, "-I", "-S", "-X", "utf8", str(root / "flash.py"), "--setup"],
                                env=dict(os.environ, PYTHONPATH=str(poison)), capture_output=True, encoding="utf-8")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("离线刷写环境就绪", result.stdout)
        self.assertFalse((root / ".venv").exists())


if __name__ == "__main__":
    unittest.main()
