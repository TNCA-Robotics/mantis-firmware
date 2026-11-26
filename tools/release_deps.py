"""Collect the pure-Python runtime used by the release flasher.

Bundles the unmodified esptool, pyserial, and intelhex packages required for
flash/read/verify operations alongside their source archives and licenses.
"""

import hashlib
import io
from pathlib import PurePosixPath
import tarfile
import urllib.request


DEPENDENCIES = (
    ("esptool", "4.8.1", "esptool",
     "https://files.pythonhosted.org/packages/5c/6b/3ce9bb7f36bdef3d6ae71646a1d3b7d59826a478f3ed8a783a93a2f8f537/esptool-4.8.1.tar.gz",
     "dc4ef26b659e1a8dcb019147c0ea6d94980b34de99fbe09121c7941c8b254531"),
    ("pyserial", "3.5", "serial",
     "https://files.pythonhosted.org/packages/1e/7d/ae3f0a63f41e4d2f6cb66a5b57197850f919f59e558159a4dd3a818f5082/pyserial-3.5.tar.gz",
     "3c77e014170dfffbd816e6ffc205e9842efb10be9f58ec16d3e8675b4925cddb"),
    ("intelhex", "2.3.0", "intelhex",
     "https://files.pythonhosted.org/packages/66/37/1e7522494557d342a24cb236e2aec5d078fac8ed03ad4b61372586406b01/intelhex-2.3.0.tar.gz",
     "892b7361a719f4945237da8ccf754e9513db32f5628852785aea108dcd250093"),
)


def collect_runtime(cache, offline=False):
    files = {}
    cache.mkdir(parents=True, exist_ok=True)
    for name, version, module, url, digest in DEPENDENCIES:
        filename = "{}-{}.tar.gz".format(name, version)
        cached = cache / filename
        if cached.exists():
            data = cached.read_bytes()
        else:
            if offline:
                raise ValueError("离线依赖缓存缺少 {}；请先在联网环境打包一次".format(filename))
            print("下载刷写依赖：{}".format(filename), flush=True)
            with urllib.request.urlopen(url, timeout=60) as response:
                data = response.read()
        if hashlib.sha256(data).hexdigest() != digest:
            raise ValueError("依赖 {} 的 SHA256 不匹配，请删除该缓存后重新下载".format(filename))
        if not cached.exists():
            cached.write_bytes(data)
        files["third-party/" + filename] = data
        prefix = "{}-{}/".format(name, version)
        with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as archive:
            for member in archive.getmembers():
                if not member.name.startswith(prefix):
                    continue
                relative = PurePosixPath(member.name[len(prefix):])
                if relative.is_absolute() or ".." in relative.parts or "\\" in str(relative):
                    raise ValueError("依赖源码包包含无效路径")
                if not member.isfile():
                    continue
                if relative.parts[0] == module:
                    destination = "runtime/" + str(relative)
                elif relative.name.upper().startswith(("LICENSE", "COPYING")):
                    destination = "third-party/{}/{}".format(name, relative.name)
                else:
                    continue
                files[destination] = archive.extractfile(member).read()
        if "runtime/{}/__init__.py".format(module) not in files:
            raise ValueError("依赖源码包缺少 {} 模块".format(module))
        if not any(path.startswith("third-party/{}/".format(name)) for path in files):
            raise ValueError("依赖源码包缺少 {} 许可证".format(name))
    return files
