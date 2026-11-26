# 固件发布流程

发布版本通过 Git tag 标记，当前版本为 `v1.1.0`。维护人员使用已经配置好的 Arduino IDE 导出二进制，再用 Python 标准库打包。用户下载 `.tar.gz` 发布包，在 Linux 上使用包内脚本离线刷写。

## 1. 获取发布版本

在源码仓库中执行以下命令，并保持该版本的源码与发布工具没有本地修改：

```bash
git fetch origin --tags
git switch --detach v1.1.0
```

后续发布新版本时，更新 `mantis-firmware/firmware.h` 中的 `FirmwareVersion` 及文档示例，提交后创建对应的附注 tag。打包工具检查当前提交与 `v<固件版本>` 标签一致；导出的二进制必须来自该标签对应的代码，并在发布前完成实机验收。

## 2. 在 Arduino IDE 导出二进制

使用 Arduino IDE 2.3.6、ESP32 Arduino Core 3.0.7，以及 README 中列出的库版本。在 IDE 中打开 `mantis-firmware/mantis-firmware.ino`，核对：

| 选项 | 设置 |
| --- | --- |
| Board | ESP32 Dev Module |
| Flash Size | 4MB |
| Partition Scheme | Huge APP (3MB No OTA/1MB SPIFFS) |
| Erase All Flash Before Sketch Upload | Disabled |

这里的 `4MB` 是固件编译与分区布局设置。刷写工具接受物理 Flash 容量至少 4MB 的板卡，包括 8MB、16MB。正常升级要求引导与分区匹配；完整安装会将分区表替换为本包的 4MB 布局。

其余板卡参数沿用已验证的生产配置。如果修改了网页源文件，应先运行 `python html/pack.py` 并将生成的 `web_page.h` 一起提交，再创建版本标签。

选择 **Sketch → Export Compiled Binary（项目 → 导出已编译的二进制文件）**。编译阶段可以在 Windows 上完成，使用 IDE 中已经安装的工具链。记录实际生成 `.bin` 文件的目录，通常位于草图目录的 `build/esp32.esp32.esp32/` 下；以 IDE 的实际输出为准。

导出目录应包含同一次构建的应用、`*.bootloader.bin`、`*.partitions.bin` 和 `*.merged.bin`。若目录中有多个旧应用文件，先换用只包含本次导出产物的目录。

## 3. 制作固件发布包

需要 Python 3.8 或更新版本以及 Git 命令行。Windows 在仓库根目录打开 PowerShell，执行：

```powershell
py -3 tools/package-release.py --build-dir ".\mantis-firmware\build\esp32.esp32.esp32"
```

Linux 下可对同样的导出文件执行：

```bash
python3 tools/package-release.py --build-dir ./mantis-firmware/build/esp32.esp32.esp32
```

`--build-dir` 必须指向直接包含 `.bin` 文件的目录。可使用 `--output-dir <目录>` 指定产物位置，默认生成 `dist/mantis-firmware-v1.1.0-linux.tar.gz`。同名发布包已存在时会停止，避免覆盖已经生成的正式发行包；需要重新打包时请使用新的输出目录。

首次打包需要联网，从固定下载地址获取 esptool 4.8.1、pyserial 3.5、intelhex 2.3.0 的源码包，并核对代码中固定的 SHA256。依赖缓存在 `dist/dependencies/`；维护人员可使用 `--dependency-cache <目录>` 指定其他缓存位置。缓存齐全后加 `--offline` 即可离线打包，例如：

```powershell
py -3 tools/package-release.py --build-dir ".\mantis-firmware\build\esp32.esp32.esp32" --offline --output-dir ".\dist\offline"
```

客户侧离线运行，仅需 ARM64 或 x86_64 Linux 环境下的 Bash 与 Python 3.8+。刷写入口在 Python 隔离模式下加载随包附带的固件刷写模块：直接运行 `./flash.sh` 启动中英文交互向导，完成服务暂停、串口选择、刷写校验、自动复位与验收；带参数运行提供非交互命令行模式（`./flash.sh --setup` 用于本地运行环境自检）。

工具校验应用版本字符串、ESP32 镜像结构与摘要、4MB Flash 参数、Huge APP 分区和各文件之间的一致性。默认从同次构建的合并镜像中提取 `boot_app0.bin`。如果 IDE 没有导出合并镜像，可以显式传入 Core 3.0.7 安装目录中的 `tools/partitions/boot_app0.bin`：

```powershell
py -3 tools/package-release.py --build-dir "<导出目录>" --boot-app0 "<Core 3.0.7 目录>\tools\partitions\boot_app0.bin"
```

发布包包含以下文件：

```text
mantis-firmware-v1.1.0-linux/
├── 使用说明.md
├── USER_GUIDE.md
├── LICENSE
├── manifest.json
├── flash.sh
├── flash.py
├── wizard.py
├── esptool_runner.py
├── runtime/          # 刷写所需的 Python 模块
├── third-party/      # 第三方原始源码包与许可证
└── firmware/
    ├── app.bin
    ├── bootloader.bin
    ├── partitions.bin
    └── boot_app0.bin
```

`manifest.json` 记录版本、源码提交、分区、刷写地址以及固件和依赖文件的 SHA256。应用版本字符串检查用于核对导出产物版本，源码提交记录用于发布追溯。发行包仅包含上述正式产物。

## 4. 实机验收与发布

先在测试机械臂上按包内 `使用说明.md`（英文版 `USER_GUIDE.md`）完成刷写和验收，核对版本、夹爪型号、启动状态和舵机在线状态。正常升级只更新应用，应核对已有配置和任务是否保留；完整安装（`--mode install`）会写入引导、分区表、启动数据和应用，原分区布局不同时旧配置和任务可能丢失。交互向导会在用户确认空间并开启供电后通过串口自动复位启动；非交互命令行默认刷写校验完成后自动复位（`--no-reset` 可保持下载模式）。

在代码托管平台的 Release 页面新建发行版，选择 `v1.1.0`，填写适用设备、更新内容和已完成的验证，上传 `mantis-firmware-v1.1.0-linux.tar.gz`。尚未完成实机验收时可保存草稿或明确标记为预发布。用户下载此附件并按包内说明操作。

当前项目使用 `AGPL-3.0-or-later`，分发时应按适用许可证提供对应源码获取方式及第三方声明。

## 发布工具测试

```bash
python3 -m unittest discover -s tests -p 'test_release*.py'
```

单元测试使用合成镜像验证打包、完整性校验、分区检查、刷写与复位流程；实际编译产物与机械臂启动行为通过实机验收确认。
