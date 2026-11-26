#!/usr/bin/env python3
"""将 Arduino IDE 导出的固件整理为 Linux 固件发布包。"""

import argparse
import io
import json
from pathlib import Path
import re
import subprocess
import sys
import tarfile

from release_deps import collect_runtime

ROOT = Path(__file__).resolve().parents[1]
TEMPLATES = ROOT / "tools" / "release"
sys.path.insert(0, str(TEMPLATES))
from flash import ESPTOOL_VERSION, FLASH_SIZE, IMAGES, sha256, validate_payloads


def one_file(directory, pattern):
    matches = sorted(directory.glob(pattern))
    if len(matches) != 1:
        raise ValueError("{} 中应恰好存在一个 {}，实际找到 {} 个".format(directory, pattern, len(matches)))
    return matches[0]


def collect_images(directory, boot_app0=None):
    bootloader = one_file(directory, "*.bootloader.bin")
    partitions = one_file(directory, "*.partitions.bin")
    candidates = [path for path in directory.glob("*.bin") if not path.name.endswith((".bootloader.bin", ".partitions.bin", ".merged.bin")) and path.name != "boot_app0.bin"]
    if len(candidates) != 1:
        raise ValueError("导出目录应恰好有一个应用 .bin；请使用单次导出的目录")
    payloads = {"bootloader.bin": bootloader.read_bytes(), "partitions.bin": partitions.read_bytes(), "app.bin": candidates[0].read_bytes()}
    if boot_app0:
        payloads["boot_app0.bin"] = boot_app0.read_bytes()
    else:
        merged = one_file(directory, "*.merged.bin").read_bytes()
        if len(merged) != FLASH_SIZE:
            raise ValueError("合并镜像应为 4MB，请核对 Arduino Core 3.0.7 和 Flash Size 设置")
        for name, data in payloads.items():
            offset = IMAGES[name][0]
            if merged[offset:offset + len(data)] != data:
                raise ValueError("合并镜像与 {} 不一致，请重新导出同一次构建".format(name))
        payloads["boot_app0.bin"] = merged[0xE000:0x10000]
    return payloads


def git(*arguments):
    return subprocess.check_output(["git", "-C", str(ROOT)] + list(arguments), text=True, encoding="utf-8").strip()


def source_identity():
    header = (ROOT / "mantis-firmware" / "firmware.h").read_text(encoding="utf-8")
    match = re.search(r'FirmwareVersion\s*=\s*"(\d+\.\d+\.\d+)"', header)
    if not match:
        raise ValueError("无法读取固件版本")
    version = match.group(1)
    tag = "v" + version
    commit = git("rev-parse", "HEAD")
    if git("status", "--porcelain"):
        raise ValueError("请从已提交且工作区干净的发布 tag 导出和打包固件")
    if git("rev-parse", "refs/tags/{}^{{commit}}".format(tag)) != commit:
        raise ValueError("当前提交必须对应 {}，请先切换到发布 tag".format(tag))
    return version, tag, commit


def make_package(payloads, version, tag, commit, output, runtime):
    validate_payloads(payloads, version)
    manifest = {
        "schema_version": 1,
        "product": "Mantis",
        "version": version,
        "release_tag": tag,
        "source_commit": commit,
        "chip": "esp32",
        "flash_size": FLASH_SIZE,
        "arduino_core": "3.0.7",
        "partition_scheme": "huge_app",
        "esptool_version": ESPTOOL_VERSION,
        "runtime": [{"file": name, "size": len(data), "sha256": sha256(data)} for name, data in sorted(runtime.items())],
        "images": [{"file": name, "offset": IMAGES[name][0], "size": len(data), "sha256": sha256(data)} for name, data in payloads.items()],
    }
    files = {"firmware/" + name: data for name, data in payloads.items()}
    files.update(runtime)
    files["manifest.json"] = (json.dumps(manifest, indent=2, ensure_ascii=False) + "\n").encode("utf-8")
    for name in ("flash.sh", "flash.py", "wizard.py", "esptool_runner.py", "使用说明.md", "USER_GUIDE.md"):
        text = (TEMPLATES / name).read_text(encoding="utf-8").replace("@VERSION@", version)
        files[name] = text.encode("utf-8")
    files["LICENSE"] = (ROOT / "LICENSE").read_bytes()
    folder = "mantis-firmware-v{}-linux".format(version)
    output.mkdir(parents=True, exist_ok=True)
    archive = output / (folder + ".tar.gz")
    # 独占创建正式产物，避免用不同内容覆盖已经生成的发行包。
    with archive.open("xb") as stream:
        with tarfile.open(fileobj=stream, mode="w:gz") as bundle:
            for name, data in sorted(files.items()):
                item = tarfile.TarInfo(folder + "/" + name)
                item.size = len(data)
                item.mode = 0o755 if name == "flash.sh" else 0o644
                bundle.addfile(item, io.BytesIO(data))
    return archive


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, required=True, help="Arduino IDE 导出的 .bin 文件所在目录")
    parser.add_argument("--boot-app0", type=Path, help="可选：Core 3.0.7 的 boot_app0.bin；默认从同次导出的 merged.bin 提取")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "dist", help="发布包输出目录，默认 dist")
    parser.add_argument("--dependency-cache", type=Path, default=ROOT / "dist" / "dependencies", help="刷写依赖源码缓存目录")
    parser.add_argument("--offline", action="store_true", help="制作发布包时只使用已有依赖缓存，不联网")
    args = parser.parse_args()
    try:
        version, tag, commit = source_identity()
        payloads = collect_images(args.build_dir.resolve(), args.boot_app0)
        runtime = collect_runtime(args.dependency_cache.resolve(), args.offline)
        archive = make_package(payloads, version, tag, commit, args.output_dir.resolve(), runtime)
        print("已生成：{}".format(archive))
        print("请先在测试机械臂上验证，再将此 tar.gz 上传到代码托管平台的 Release 页面。")
        return 0
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        print("打包失败：{}".format(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
