#!/usr/bin/env python3
"""校验 Mantis 发布包，并通过 ESP32 串口下载模式刷写。"""

import argparse
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import stat
import struct
import subprocess
import sys
import tempfile

ESPTOOL_VERSION = "4.8.1"


class DownloadModeError(subprocess.CalledProcessError):
    """The initial ROM connection failed before any flash writes."""

FLASH_SIZE = 0x400000
IMAGES = {
    "bootloader.bin": (0x1000, 0x7000),
    "partitions.bin": (0x8000, 0x1000),
    "boot_app0.bin": (0xE000, 0x2000),
    "app.bin": (0x10000, 0x300000),
}
PARTITIONS = [
    ("nvs", 1, 2, 0x9000, 0x5000, 0),
    ("otadata", 1, 0, 0xE000, 0x2000, 0),
    ("app0", 0, 0x10, 0x10000, 0x300000, 0),
    ("spiffs", 1, 0x82, 0x310000, 0xE0000, 0),
    ("coredump", 1, 3, 0x3F0000, 0x10000, 0),
]


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def validate_image(data, name):
    """校验 ESP32 镜像头、段边界、异或校验及附加摘要。"""
    if len(data) < 24 or data[0] != 0xE9 or not 1 <= data[1] <= 16:
        raise ValueError("{} 不是有效的 ESP32 应用或引导镜像".format(name))
    if struct.unpack_from("<H", data, 12)[0] != 0 or data[3] >> 4 != 2:
        raise ValueError("{} 的目标必须为 ESP32、4MB Flash".format(name))
    position, checksum = 24, 0xEF
    for _ in range(data[1]):
        if position + 8 > len(data):
            raise ValueError("{} 的段头不完整".format(name))
        length = struct.unpack_from("<I", data, position + 4)[0]
        position += 8
        if position + length > len(data):
            raise ValueError("{} 的段内容不完整".format(name))
        for value in data[position:position + length]:
            checksum ^= value
        position += length
    checksum_offset = (position // 16 + 1) * 16 - 1
    end = checksum_offset + 1
    if end > len(data) or data[checksum_offset] != checksum:
        raise ValueError("{} 的镜像校验失败".format(name))
    if data[23] == 1:
        if data[end:end + 32] != hashlib.sha256(data[:end]).digest():
            raise ValueError("{} 的镜像 SHA256 校验失败".format(name))
        end += 32
    elif data[23] != 0:
        raise ValueError("{} 的镜像摘要标记无效".format(name))
    if end != len(data):
        raise ValueError("{} 含有额外数据，请使用单独导出的镜像".format(name))


def validate_partitions(data):
    if len(data) not in (0xC00, 0x1000):
        raise ValueError("分区表长度无效")
    entries = []
    for position in range(0, len(data), 32):
        entry = data[position:position + 32]
        if entry[:2] == b"\xeb\xeb":
            if entry[:16] != b"\xeb\xeb" + b"\xff" * 14:
                raise ValueError("分区摘要头无效")
            if entry[16:] != hashlib.md5(data[:position]).digest():
                raise ValueError("分区表摘要校验失败")
            if data[position + 32:] != b"\xff" * (len(data) - position - 32):
                raise ValueError("分区表尾部无效")
            break
        magic, kind, subtype, offset, size, label, flags = struct.unpack("<HBBII16sI", entry)
        if magic != 0x50AA:
            raise ValueError("分区表条目无效")
        entries.append((label.split(b"\0", 1)[0].decode("ascii"), kind, subtype, offset, size, flags))
    else:
        raise ValueError("分区表缺少摘要")
    if entries != PARTITIONS:
        raise ValueError("请选择 ESP32 Core 3.0.7 的 Huge APP (3MB No OTA/1MB SPIFFS) 分区")


def validate_payloads(payloads, version):
    if not re.fullmatch(r"\d+\.\d+\.\d+", version):
        raise ValueError("固件版本格式无效")
    if set(payloads) != set(IMAGES):
        raise ValueError("发布包必须包含四个指定的固件文件")
    for name, (_, maximum) in IMAGES.items():
        if not 0 < len(payloads[name]) <= maximum:
            raise ValueError("{} 大小超出对应分区".format(name))
    validate_image(payloads["bootloader.bin"], "bootloader.bin")
    validate_image(payloads["app.bin"], "app.bin")
    validate_partitions(payloads["partitions.bin"])
    if len(payloads["boot_app0.bin"]) != 0x2000:
        raise ValueError("boot_app0.bin 必须为 8192 字节")
    if version.encode("ascii") + b"\0" not in payloads["app.bin"]:
        raise ValueError("应用镜像中未找到版本 {}，请重新编译导出".format(version))


def load_release(root):
    manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
    if (manifest.get("schema_version"), manifest.get("product"), manifest.get("chip"), manifest.get("flash_size")) != (1, "Mantis", "esp32", FLASH_SIZE):
        raise ValueError("发布包型号或格式不受支持")
    if manifest.get("esptool_version") != ESPTOOL_VERSION:
        raise ValueError("发布包与刷写工具版本不匹配")
    records = manifest.get("images", [])
    if len(records) != len(IMAGES) or {item["file"] for item in records} != set(IMAGES):
        raise ValueError("固件文件清单无效")
    payloads = {}
    for item in records:
        name = item["file"]
        if item["offset"] != IMAGES[name][0]:
            raise ValueError("{} 的烧录地址无效".format(name))
        path = root / "firmware" / name
        if path.is_symlink() or not path.is_file():
            raise ValueError("{} 必须是发布包中的普通文件".format(name))
        data = path.read_bytes()
        if len(data) != item["size"] or sha256(data) != item["sha256"]:
            raise ValueError("{} 完整性校验失败，请重新下载发布包".format(name))
        payloads[name] = data
    validate_payloads(payloads, manifest["version"])
    validate_runtime(root, manifest)
    return manifest, payloads


def validate_runtime(root, manifest):
    records = manifest.get("runtime", [])
    required = {"runtime/esptool/__init__.py", "runtime/serial/__init__.py", "runtime/intelhex/__init__.py",
                "runtime/esptool/targets/stub_flasher/1/esp32.json"}
    if not required.issubset({item["file"] for item in records}):
        raise ValueError("发布包缺少离线刷写依赖，请重新下载完整发布包")
    for item in records:
        relative = PurePosixPath(item["file"])
        if (relative.is_absolute() or ".." in relative.parts or "\\" in str(relative)
                or relative.parts[0] not in ("runtime", "third-party")):
            raise ValueError("离线依赖文件路径无效")
        path = root / str(relative)
        if any(parent.is_symlink() for parent in (path, *path.parents)) or not path.is_file():
            raise ValueError("离线依赖 {} 缺失或不是普通文件".format(relative))
        data = path.read_bytes()
        if len(data) != item["size"] or sha256(data) != item["sha256"]:
            raise ValueError("离线依赖 {} 完整性校验失败".format(relative))


def esptool_command(root):
    return [sys.executable, "-I", "-S", str(root / "esptool_runner.py")]


def check_runtime(root, capture=False):
    # Verify bundled modules and the ESP32 stub loader.
    subprocess.run(esptool_command(root) + ["version"], check=True,
                   stdout=subprocess.PIPE if capture else None,
                   stderr=subprocess.STDOUT if capture else None, text=True)


def run_esptool(root, port, baud, before, arguments, after="no_reset", capture=False):
    command = esptool_command(root) + ["--chip", "esp32", "--port", port,
               "--baud", str(baud), "--before", before, "--after", after] + arguments
    environment = dict(os.environ, PYTHONUNBUFFERED="1", PYTHONNOUSERSITE="1")
    for name in ("PYTHONPATH", "PYTHONHOME"):
        environment.pop(name, None)
    result = subprocess.run(command, check=True, stdout=subprocess.PIPE if capture else None,
                            stderr=subprocess.STDOUT if capture else None, text=True,
                            env=environment)
    if capture:
        print(result.stdout, end="", flush=True)
    return result.stdout


def validate_installed(before, payloads, mode):
    if len(before) != 0x8000:
        raise ValueError("板上引导程序和分区表读取不完整")
    if mode == "install":
        # 完整安装会写入本包的引导、分区表和 OTA 启动数据。
        return
    if mode != "update":
        raise ValueError("未知刷写模式")
    existing_table = before[0x7000:]
    expected_table = payloads["partitions.bin"].ljust(0x1000, b"\xff")
    if existing_table != expected_table:
        raise ValueError("板上分区与本包不一致，正常升级已停止。如需重新写入本包分区布局，可改用完整安装（原配置和任务可能丢失）。")
    if before[:len(payloads["bootloader.bin"])] != payloads["bootloader.bin"]:
        raise ValueError("板上引导程序与本包不一致；核对设备后可使用 --mode install 更新引导程序")


def validate_flash_capacity(identity):
    # Require physical flash capacity to meet or exceed the 4MB image layout (FLASH_SIZE).
    sizes = re.findall(r"^Detected flash size:[ \t]*(\d+)[ \t]*MB[ \t]*\r?$", identity, re.MULTILINE)
    if len(sizes) != 1:
        raise ValueError("无法确认 Flash 容量，已停止刷写")
    if int(sizes[0]) * 1024 * 1024 < FLASH_SIZE:
        raise ValueError("目标板卡的 Flash 容量不足，至少需要 4MB")


@contextmanager
def locked_device(port):
    import fcntl

    device = Path(port).resolve(strict=True)
    device_stat = device.stat()
    if not stat.S_ISCHR(device_stat.st_mode):
        raise ValueError("串口必须是字符设备")
    if not os.access(device, os.R_OK | os.W_OK):
        raise ValueError("串口读写权限不足，请检查 dialout 用户组并重新登录")
    # 锁定本用户对此设备的升级操作；实际串口占用由 fuser 和设备访问错误共同检查。
    lock_path = Path(tempfile.gettempdir()) / "mantis-flash-{}-{}.lock".format(os.getuid(), device_stat.st_rdev)
    lock_fd = os.open(str(lock_path), os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    with os.fdopen(lock_fd, "w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError("同一设备已有刷写任务")
        if shutil.which("fuser"):
            occupied = subprocess.run(["fuser", "-s", str(device)], check=False)
            if occupied.returncode == 0:
                raise ValueError("串口正在使用，请先停止控制服务和串口监视器")
            if occupied.returncode != 1:
                raise ValueError("无法检查串口占用，请检查 fuser 的运行权限")
        yield device


def flash(root, port, baud, mode, manual_boot, progress=None, reset=True):
    manifest, payloads = load_release(root)
    check_runtime(root, capture=progress is not None)
    with locked_device(port) as device:
        if progress:
            progress("connect")
        else:
            print("准备刷写 Mantis {}，模式 {}。请保持机械臂有支撑、卸下负载，并关闭控制程序。".format(manifest["version"], mode), flush=True)
            if mode == "install":
                print("完整安装将写入本包的分区表。原分区布局不同时，旧配置和任务可能丢失。", flush=True)
        first_reset = "no_reset" if manual_boot else "default_reset"
        try:
            identity = run_esptool(root, str(device), baud, first_reset, ["flash_id"], capture=True)
        except subprocess.CalledProcessError as error:
            output = error.stdout or ""
            if any(reason in output.lower() for reason in ("failed to connect", "wrong boot mode", "no serial data received")):
                raise DownloadModeError(error.returncode, error.cmd, output=output) from error
            raise
        validate_flash_capacity(identity)
        with tempfile.TemporaryDirectory(prefix="mantis-flash-") as directory:
            if progress:
                progress("read")
            snapshot = Path(directory) / "boot-and-partitions.bin"
            run_esptool(root, str(device), baud, "no_reset", ["read_flash", "0x1000", "0x8000", str(snapshot)])
            validate_installed(snapshot.read_bytes(), payloads, mode)
            names = ["app.bin"] if mode == "update" else list(IMAGES)
            pairs = []
            for name in names:
                # 使用已完成校验的副本，避免刷写过程中原发布包文件发生变化。
                image = Path(directory) / name
                image.write_bytes(payloads[name])
                pairs.extend([hex(IMAGES[name][0]), str(image)])
            if progress:
                progress("write")
            run_esptool(root, str(device), baud, "no_reset", ["write_flash", "--flash_mode", "keep", "--flash_freq", "keep", "--flash_size", "keep"] + pairs)
            if progress:
                progress("verify")
            verify_after = "hard_reset" if reset else "no_reset"
            run_esptool(root, str(device), baud, "no_reset", ["verify_flash"] + pairs, after=verify_after)
    if progress:
        progress("done")
    elif reset:
        print("烧录与读回校验完成，已复位启动固件。待机械臂归位后，可用 T606 核对版本 {} 和启动状态。".format(manifest["version"]))
    else:
        print("烧录与读回校验完成，设备保持下载模式。准备好归位空间并复位上电后，可用 T606 核对版本 {} 和启动状态。".format(manifest["version"]))


def main():
    if len(sys.argv) == 1:
        # -I -S deliberately removes the script directory from sys.path.
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from wizard import Wizard
        return Wizard(Path(__file__).resolve().parent, sys.modules[__name__]).run()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="USB 串口，例如 /dev/ttyUSB0 或 /dev/serial/by-id/...")
    parser.add_argument("--baud", type=int, choices=(115200, 230400, 460800, 921600), default=460800, help="刷写波特率，默认 460800")
    parser.add_argument("--mode", choices=("update", "install"), default="update", help="update 仅更新应用；install 执行完整安装，写入引导、分区表、启动数据和应用，原分区布局不同时旧数据可能丢失")
    parser.add_argument("--manual-boot", action="store_true", help="已用 BOOT/RESET 手动进入下载模式")
    parser.add_argument("--no-reset", action="store_true", help="刷写完成后保持下载模式")
    checks = parser.add_mutually_exclusive_group()
    checks.add_argument("--check", action="store_true", help="校验本地发布包完整性")
    checks.add_argument("--setup", action="store_true", help="离线检查内置刷写依赖")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    try:
        if args.check or args.setup:
            manifest, _ = load_release(root)
            if args.setup:
                check_runtime(root)
                print("离线刷写环境就绪。")
            print("发布包校验通过：Mantis {}，ESP32，4MB，Huge APP。".format(manifest["version"]))
            return 0
        if not sys.platform.startswith("linux"):
            raise ValueError("此刷写脚本仅支持在 Linux 上运行")
        if not args.port:
            parser.error("刷写时必须指定 --port")
        flash(root, args.port, args.baud, args.mode, args.manual_boot, reset=not args.no_reset)
        return 0
    except subprocess.CalledProcessError as error:
        if error.stdout:
            print(error.stdout, file=sys.stderr)
        print("刷写未完成：esptool 返回错误。保持设备停止，检查连接后可重试；连接不稳时使用 --baud 115200。", file=sys.stderr)
        return 1
    except (ValueError, OSError, KeyError, TypeError, UnicodeError) as error:
        print("错误：{}".format(error), file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("刷写已中断，请检查设备后重新刷写。", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
