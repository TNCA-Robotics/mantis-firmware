# mantis-firmware

![ESP32](https://img.shields.io/badge/ESP32-WROOM--32-E7352C?logo=espressif&logoColor=white) ![Arduino](https://img.shields.io/badge/Arduino-Framework-00878F?logo=arduino&logoColor=white) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white) [![License](https://img.shields.io/badge/License-AGPL--3.0--or--later-blue)](LICENSE)

[English](README_EN.md) | 中文

Mantis 机械臂 ESP32 底层控制固件，负责串行总线舵机驱动、上电安全自检、运动与力矩控制、本地任务存储以及串口 / 板载 HTTP JSON-v1 控制协议。

在 Mantis 系统中，控制链自上而下为 `mantis-web-frontend → mantis-web-backend → mantis-ros2-app → mantis-ros2 → mantis-sdk (hardwared) → mantis-firmware`，相机与媒体资源由 `mantis-vision` 统一管理。本仓库运行在机械臂板载 ESP32-WROOM-32 上，作为最底层硬件执行单元通过 USB 串口与 `mantis-hardwared` 通信，同时也支持独立通过串口或可选的板载 Wi-Fi Web 界面进行调试与单机控制。本仓库面向固件开发者、硬件调试人员以及协议二次开发者。

**安全提示**：**严禁在机器狗运动过程中驱动机械臂。** 机器狗执行起立、趴下、转向、行走或机身姿态调整前，必须先将机械臂收回至安全位置并确认停稳；仅在机器狗静止稳定时方可控制机械臂。

> **固件升级与离线升级包说明**
>
> 安装或升级上位机整机 `.deb` 安装包（`tnca-mantis`，发布于 `mantis-release`）**不会更改机械臂驱动板（ESP32）上的固件**。
>
> 如果机械臂已安装在 **Lite3 机器狗**或 **Ubuntu 上位机**上，可直接从本仓库 GitHub Releases 页面下载对应版本的离线升级包（如 `mantis-firmware-v1.2.0-linux.tar.gz`），解压后按照包内的 **`使用说明.md`**（英文版 **`USER_GUIDE.md`**）通过 USB 串口离线升级驱动板固件，详见 [使用离线发布包刷写（Linux）](#使用离线发布包刷写linux)。
>
> 本仓库源码主要用于：
> 1. **协议与硬件参考**：查阅 [硬件映射与安全机制](#硬件映射与安全机制)、[常用协议与接口速查](#常用协议与接口速查) 及 [docs/PROTOCOL.md](docs/PROTOCOL.md)，开发自定义串口或 HTTP 控制客户端；
> 2. **固件二次开发与定制**：修改控制逻辑、新增夹爪配置、定制板载调试网页或制作新版本离线发布包。

## 目录

- [核心能力](#核心能力) — 总线驱动、上电保护、JSON-v1 协议、本地任务与可选 Web 调试概览
- [硬件映射与安全机制](#硬件映射与安全机制) — 系统框图、外设引脚、5 舵机→4 关节映射、夹爪配置与上电故障锁存
- [仓库结构](#仓库结构) — 固件源码、板载网页、发布工具、测试与文档布局
- [使用离线发布包刷写（Linux）](#使用离线发布包刷写linux) — 适用场景、下载解压与包内使用说明入口
- [从源码编译与烧录（Arduino IDE）](#从源码编译与烧录arduino-ide) — 开发环境、依赖库版本、板卡参数、网页打包与离线包导出
- [快速开始](#快速开始) — 首次上电核对、串口只读验收、上位机接入与可选板载 Web 上手
- [常用协议与接口速查](#常用协议与接口速查) — 高频 JSON-v1 指令表、遥测静默约定、NVS 键与 HTTP 端点
- [验证与测试](#验证与测试) — 串口实机验收、网页脚本单测、发布工具测试与 C++ 主机回归测试
- [二次开发](#二次开发) — 新增夹爪配置、扩展 JSON 指令与定制板载网页
- [常见问题与排错](#常见问题与排错) — 编译校验、上电锁存、双肩偏差、控制源冲突与重置规则
- [相关组件](#相关组件) — Mantis 系统其他仓库说明
- [License](#license) — 版权、开源协议与上游兼容声明

## 核心能力

- **5 舵机 → 4 逻辑关节总线驱动**：在 `Serial1`（`1 Mbps`）上驱动 Feetech SMS/STS 串行总线舵机，以 `20 ms` 周期采样位置/速度/负载/电流反馈，支持双舵机并联肩关节同步约束，以及 `GRIPPER_A_V1`（含 SmartGrip 堵转自适应保持）与 `LEGACY_GRIPPER_V1` 两款夹爪配置。
- **上电安全初始化与故障锁存**：上电即拉低未使用的板载驱动引脚，依次完成 NVS 夹爪配置加载、12V 供电等待与 5 舵机在线过流检查、双肩合力保持与逐轴归位（偏差超标时自动校准从肩）及夹爪归位；启动失败或运行期确认 12V 供电中断时锁存 `Startup::Failed`（`startup: 3`）并尽力保持当前位置。
- **串口 JSON-v1 协议与高频静默控制**：USB 串口采用 `115200 8N1` 行分隔 JSON（单帧上限 `768 B`），覆盖关节弧度/角度运动、带 `250 ms` 超时自动停止保护的点动、急停保持/恢复、力矩与 PID 维护、精简快速状态（`T1051`）及完整诊断（`T104`），并抑制 ESP-IDF 杂散日志。
- **本地任务存储与状态显示**：基于 LittleFS 支持最大 `8192 B` 的原子编辑任务文件（`.mission`）与开机任务（`/boot.mission`）；I²C 驱动 SSD1306 `128×32` OLED 与 INA219 电源监测，支持主循环非阻塞分片刷新。
- **可选板载 Wi-Fi 与 HTTP 控制**：默认情况下 Wi-Fi、Web 与 Web 控制全部关闭，可按需启用 AP/STA 模式并在 `80` 端口提供内嵌调试页及 HTTP JSON 接口，且与串口控制源严格互斥切换（`T409`）。

## 硬件映射与安全机制

### 1. 系统架构与控制权互斥

```text
mantis-hardwared (USB 串口 115200 8N1)     浏览器 / HTTP 客户端 (可选 Wi-Fi 端口 80)
                  │                                           │
                  └───────────────────┬───────────────────────┘
                                      ▼  控制权互斥切换 (T409)
                    ┌──────────────────────────────────────────┐
                    │       ESP32-WROOM-32 (mantis-firmware)   │
                    │  上电自检与故障锁存 · 运动/点动/SmartGrip │
                    │  JSON-v1 指令分发 · LittleFS 任务引擎     │
                    └──────┬──────────────────┬────────────────┘
                           │                  │
        Serial1 (1 Mbps)   ▼                  ▼   I²C (400 kHz, SDA=32/SCL=33)
     Feetech SMS/STS 舵机总线 (ID 11–15)    SSD1306 OLED (0x3C) + INA219 (0x42)
```

- **控制权互斥**：串口与板载 Web 不可同时下发运动指令，归属由 `T409` 切换；读状态类指令（`T606`/`T105`/`T104`）不受控制权限制。
- **主机握手**：接入上位机时，由 `mantis-hardwared` 独占串口并下发 `{"T":608,"complete":true}` 完成初始化握手。

### 2. 板载外设与引脚定义

| 外设 / 子系统 | 总线 / 通道 | 参数 / 地址 / 引脚 | 用途 |
| --- | --- | --- | --- |
| 上位机通信串口 | `UART0`（USB） | `115200 8N1`，单帧 ≤ `768 B` | JSON-v1 指令收发与异步事件输出 |
| 舵机串行总线 | `Serial1` | `1000000 8N1`，RX=`GPIO18`、TX=`GPIO19` | Feetech SMS/STS 舵机同步读写（ID `11–15`） |
| OLED 显示屏 | `I²C`（`400 kHz`） | `0x3C`，SDA=`GPIO32`、SCL=`GPIO33` | SSD1306 `128×32` 启动阶段、网络、任务与电压显示 |
| 电源监测芯片 | `I²C`（`400 kHz`） | `0x42`，SDA=`GPIO32`、SCL=`GPIO33` | INA219 整机电压与电流采样（`0.01 Ω` 分流电阻） |
| 持久化配置 | ESP32 `NVS` | 命名空间 `"mantis"` | 夹爪型号、任务代次、选型标志与网络配置 |
| 任务文件系统 | `LittleFS` | `1MB SPIFFS` 分区（单文件 ≤ `8192 B`） | `.mission` 任务文件与 `/boot.mission` 开机任务 |

### 3. 5 舵机 → 4 逻辑关节映射（`mantis-urdf-v1`）

| 逻辑序号 | 关节名称 | 物理舵机 ID | 弧度范围 | 角度范围 | 物理 raw 范围 | 说明 |
| --- | --- | --- | --- | --- | --- | --- |
| `1` | 底座（base） | `11` | `[-π, π]` | `[-180°, 180°]` | `[0, 4095]` | 零位 `2047`，正方向 raw 减小 |
| `2` | 肩关节（shoulder） | `12`（主）、`13`（从） | `[-π/2, π/2]` | `[-90°, 90°]` | `[1023, 3071]` | 双舵机反向并联，合法目标满足 `raw12 + raw13 == 4094` |
| `3` | 肘关节（elbow） | `14` | `[-π/4, π]` | `[-45°, 180°]` | `[512, 3071]` | 零位 `1024`，正方向 raw 增大 |
| `4` | 夹爪（hand） | `15` | 见下表 | 见下表 | 见下表 | `0` 表示闭合，数值增大表示张开 |

**支持的夹爪型号**：

| 型号标识 | 逻辑弧度范围 | 舵机 `15` raw 范围（全开至闭合） | SmartGrip 堵转自适应保持 | 默认状态 |
| --- | --- | --- | --- | --- |
| `GRIPPER_A_V1` | `[0, 2.15]` | `[1699, 3200]` | 支持（闭合力矩 `400` / 保持力矩 `180`） | NVS 未保存配置时的默认型号 |
| `LEGACY_GRIPPER_V1` | `[0, 1.5]` | `[1070, 2048]` | 无 | 需通过 `T607` 显式切换 |

> 完整坐标换算公式与边界截断细节见 [docs/PROTOCOL.md](docs/PROTOCOL.md#2-坐标舵机与公共限位)。

### 4. 上电安全初始化与故障锁存

上电后固件按顺序执行安全初始化，期间禁止外部运动指令：

1. **硬件安全预置**：立即拉低未使用的板载驱动引脚，初始化串口、总线、I²C 与 LittleFS。
2. **夹爪配置、12V 供电等待与总线检查**：从 NVS 读取夹爪型号；若 5 颗舵机全部离线且电源监测有效读数低于 `6.0 V`，固件会在 `wait 12v` 阶段等待最多 `15 s`（期间接通 12V 自动继续，超时则锁存故障并放行维护指令）；随后检查全部 5 颗舵机在线且无堵转过流（阈值 `2000 mA` 持续 `250 ms`）。
3. **力矩与 PID 校验及分步归位**：归位前先恢复 5 颗舵机启动力矩上限并核对默认 PID（臂部 11–14 号 `P=32, I=0`，夹爪 15 号 `P=16, I=0`，保留原 `D` 值）。双肩残差在 `35 ticks` 内时，双肩保持合力共同维持当前姿态并依次归位肘部、底座、双肩与夹爪；当双肩初始残差超过 `35 ticks` 时，释放 13 号力矩，由 12 号归中微调后自动校准 13 号中位，验证配对后合肩并归位夹爪。肘部与底座归位期间，肩部保持偏移超过 `80 ticks` 会触发故障。
4. **就绪、运行期掉电保护与故障锁存**：全部通过后进入 `Startup::Ready`（`startup: 2`）并发送 `startup_ready` 事件。启动任一环节失败，或运行期确认 12V 供电中断（母线低于 `6.0 V` 且 5 舵机全离线持续 `200 ms`，或 5 舵机连续全离线 `1000 ms`），均会锁存 `Startup::Failed`（`startup: 3`）并尽力保持当前位置，在排除实际故障并重新上电或软重启（`T600`）前拒绝一切运动指令。

## 仓库结构

```text
mantis-firmware/
├── mantis-firmware/            # Arduino ESP32 固件源码（核心入口：mantis-firmware.ino）
│   ├── firmware.h / firmware.cpp            # 运行态结构、常量与主循环调度
│   ├── joint_servo_mapping.h / .cpp         # 5 舵机↔4 关节映射、限位与夹爪配置
│   ├── servo_bus.cpp / motion_control.cpp   # Feetech 总线轮询、同步下发、点动与 SmartGrip
│   ├── startup.cpp / profile_config.cpp     # 上电自检归位、故障锁存与 NVS 持久化
│   ├── commands.cpp / command_validation.h  # JSON-v1 指令校验与分发
│   ├── serial_io.cpp / line_receiver.h      # 串口队列、帧接收与异步事件输出
│   ├── storage_tasks.cpp / data/boot.mission # LittleFS 原子文件操作与任务运行引擎
│   ├── network.cpp / display.cpp / web_page.h # 可选 Wi-Fi/HTTP、OLED/INA219 与内嵌网页字节数组
├── html/                       # 板载调试页源文件（index.html、app.js）与打包脚本（pack.py）
├── tools/
│   ├── package-release.py / release_deps.py # Linux 离线升级包打包与依赖缓存校验脚本
│   ├── release/                             # 随发布包分发的刷写向导与使用说明（flash.sh / wizard.py / 使用说明.md / USER_GUIDE.md）
│   └── test-host.ps1                        # Windows 主机 C++ 回归/性能与网页脚本测试入口
├── tests/
│   ├── host/                                # C++ 主机桩环境、回归测试（regression.cpp）与性能测试
│   ├── web_page_test.cjs                    # 板载网页前端逻辑单测（Node.js）
│   └── test_release_tools.py / test_release_wizard.py # 打包校验与刷写向导单测（unittest）
└── docs/
    ├── PROTOCOL.md / PROTOCOL_EN.md         # 中英文完整 JSON-v1 协议规范
    └── RELEASE.md                           # 发布包导出、打包、实机验收与发布流程
```

## 使用离线发布包刷写（Linux）

本方式适用于**已安装在 Lite3 机器狗或 Ubuntu 上位机上的机械臂**，直接通过 USB 串口完成驱动板固件升级。Linux 主机仅需 **Bash + Python 3.8+**（支持 `x86_64` 与 `ARM64`），刷写依赖已内置于发布包中，**支持全程离线运行**。

1. 从本仓库 GitHub Releases 页面下载对应版本的离线升级包（如 `mantis-firmware-v1.2.0-linux.tar.gz`）至目标主机并解压：

   ```bash
   tar -xzf mantis-firmware-v1.2.0-linux.tar.gz
   cd mantis-firmware-v1.2.0-linux
   ```

2. 解压后的目录内包含中英文操作手册 **`使用说明.md`**（英文版 **`USER_GUIDE.md`**，源码位于 [tools/release/使用说明.md](tools/release/使用说明.md)）。请按照手册中的安全准备与说明运行 `./flash.sh`，跟随交互向导完成服务暂停、刷写校验、自动复位验收与服务恢复。

> 发布包同时支持命令行非交互模式（`--check`、`--setup`、`--port`、`--mode install`、`--no-reset`、`--manual-boot`、`--baud`），详细参数与排错方法均已整理在包内 **`使用说明.md`** 中。

## 从源码编译与烧录（Arduino IDE）

### 1. 环境与依赖

- **目标板卡**：ESP32-WROOM-32，物理 Flash 至少 `4MB`；固件按 `4MB` 布局编译，同样兼容 `8MB`/`16MB` 板卡。
- **开发环境**：Arduino IDE `2.3.6` + ESP32 Arduino Core `3.0.7`（`esp32 by Espressif Systems`）。
- **必需库版本**：

| 库名称 | 推荐版本 | 说明 |
| --- | --- | --- |
| `ArduinoJson` | `6.19.4` | 编译期强制检查主版本必须为 `6`（v7 会直接报错中止） |
| `SCServo` | `1.0.1` | Feetech SMS/STS 串行总线舵机驱动 |
| `INA219_WE` | `1.3.4` | I²C 电源监测芯片驱动 |
| `Adafruit SSD1306` | `2.5.15` | I²C `128×32` OLED 显示驱动 |
| `Adafruit GFX Library` | `1.12.1` | OLED 图形基础库 |
| `Adafruit BusIO` | `1.17.2` | Adafruit 总线抽象库 |

- **可选工具链**：
  - 板载网页打包与发布包制作：Python `3.8+`（`html/pack.py`、`tools/package-release.py`）。
  - 主机回归与性能测试：`g++`（C++17）、Node.js、`ArduinoJson 6.19.4` 源码目录。

### 2. 编译与烧录步骤

1. 在 Arduino IDE 中打开 `mantis-firmware/mantis-firmware.ino`。
2. 核对开发板参数：

| 选项 | 设定值 | 说明 |
| --- | --- | --- |
| **Board** | `ESP32 Dev Module` | 目标开发板 |
| **Flash Size** | `4MB` | 固件编译与分区布局基准 |
| **Partition Scheme** | `Huge APP (3MB No OTA/1MB SPIFFS)` | 为固件与 LittleFS 任务区分配空间 |
| **Erase All Flash Before Sketch Upload** | `Disabled` | 仅擦除写入涉及的扇区。更换分区布局时，旧配置和任务可能丢失 |

3. 选择对应 USB 串口，点击 **Verify** 编译并 **Upload** 烧录。

如修改了 `html/index.html` 或 `html/app.js`，烧录前需重新打包生成 `mantis-firmware/web_page.h`：

```bash
python3 html/pack.py
```

### 3. 导出 Linux 离线升级包

在对应版本标签（如 `v1.2.0`）的干净工作区中，通过 Arduino IDE 执行 **Sketch → Export Compiled Binary（项目 → 导出已编译的二进制文件）**，再在仓库根目录执行打包脚本（`--build-dir` 以 IDE 实际输出目录为准）：

```powershell
# Windows PowerShell
py -3 tools/package-release.py --build-dir ".\mantis-firmware\build\esp32.esp32.esp32"
```

```bash
# Linux
python3 tools/package-release.py --build-dir ./mantis-firmware/build/esp32.esp32.esp32
```

默认输出 `dist/mantis-firmware-v1.2.0-linux.tar.gz`，首次打包会按固定 SHA256 联网缓存 `esptool`/`pyserial`/`intelhex` 至 `dist/dependencies/`，缓存齐全后可加 `--offline` 离线打包。完整导出、校验、实机验收与发版规范见 [docs/RELEASE.md](docs/RELEASE.md)。

## 快速开始

> **首次上电前核对夹爪型号并预留活动空间**
>
> 未保存过型号配置时，固件默认按 `GRIPPER_A_V1` 运行；如机械臂安装的是 `LEGACY_GRIPPER_V1`，请按 [夹爪配置与主机握手](docs/PROTOCOL.md#10-夹爪配置与主机握手) 切换配置。上电会自动逐轴归位，就绪后还可能执行 `/boot.mission` 开机任务，务必先清空机械臂运动范围。

1. **上电并观察启动状态**：确认驱动板供电拨动开关已拨至 **`ON`**，并确保 12V 舵机供电早于或与 USB 控制线同时接通。上电后 OLED 会依次显示启动阶段，就绪后显示版本号 / IP、控制来源、Wi-Fi/Web 开关、任务状态与母线电压，串口同步输出 `{"event":"startup_ready",...}`。
2. **串口只读验收**：以 `115200 8N1`、行尾 `LF` 或 `CRLF` 打开串口，依次发送三条只读指令：

   ```json
   {"T":606}
   {"T":105}
   {"T":104}
   ```

   核对 `T606` 返回 `startup: 2` 且 `active_gripper_profile` 与实际夹爪一致，`T105` 返回 `on: 31`（5 颗舵机全部在线）。
3. **接入上位机**：正常接入 Mantis 系统时，由 `mantis-hardwared`（见 `mantis-sdk`）独占串口并下发主机握手 `{"T":608,"complete":true}` 与控制指令。

### 可选：启用板载 Wi-Fi Web 调试

```text
确认 startup: 2 → 串口启用并保存 AP 与 Web → 连接 Wi-Fi → 打开网页并切换网页控制
```

在设备就绪后通过串口依次发送以下两条指令（等待每条返回 `ok: true`）：

```json
{"T":401,"cmd":1,"save":true}
{"T":408,"cmd":true,"save":true}
```

使用电脑或手机连接默认 Wi-Fi **`Mantis`**（密码 **`12345678`**），浏览器访问 **[http://192.168.4.1/](http://192.168.4.1/)**。确认页面显示设备就绪且 5 颗舵机全部在线后，点击“使用网页控制”即可进行关节与夹爪单机调试。

## 常用协议与接口速查

完整命令表、字段类型规则、异步事件与错误码规范见 **[docs/PROTOCOL.md](docs/PROTOCOL.md)**（英文版见 **[docs/PROTOCOL_EN.md](docs/PROTOCOL_EN.md)**）。

### 高频指令速查

| 指令 | 作用 | 关键说明 |
| --- | --- | --- |
| `T606` | 查询设备信息与能力 | 返回版本、协议标识、启动状态 `startup`、当前夹爪型号与各轴限位 |
| `T105` | 快速状态查询 | 返回精简 `T1051` 帧（`on` 在线掩码、4 轴弧度 `q`、双肩误差 `se`） |
| `T104` | 完整诊断查询 | 返回母线电压/电流、各舵机温压流/故障码、内存与 `max_loop_us` |
| `T101` / `T102` / `T106` | 弧度制关节运动 | 单轴（`T101`）、全轴（`T102`）与夹爪控制（`T106`）；串口成功时静默 |
| `T121` / `T122` | 角度制关节运动 | 单轴（`T121`）与全轴（`T122`）；串口成功时静默 |
| `T123` | 点动控制 | 带 `250 ms` 超时自动停止保护；`cmd: 0` 停止指定轴点动；串口成功时静默 |
| `T0` / `T999` | 急停保持 / 恢复 | `T0` 立即停止并保持当前位置；`T999` 解除停止状态 |
| `T605` | 串口周期遥测开关 | `cmd: 0` 关闭；`cmd: 1` 每 `5000 ms` 推诊断事件；`cmd: 2` 每 `500 ms` 推 `T1051` 快速状态帧 |
| `T607` / `T608` | 夹爪选型 / 主机握手 | `T607` 持久化夹爪型号（实际更换型号时更新任务代次）；`T608` 标记主机初始化完成 |
| `T401` / `T408` / `T409` | Wi-Fi / Web / 控制权 | 分别控制 AP/STA 模式、HTTP 服务开关及串口↔Web 控制源切换 |
| `T604` / `T600` | 配置重置 / 重启 | `T604` 默认仅重置网络；附带 `factory:true,confirm:true` 执行完整出厂重置 |

### 关键通信约定

- **串口高频运动静默**：通过串口发送 `T101`、`T102`、`T106`、`T121`、`T122`、`T123` 成功时不回传响应，仅异常时返回错误 JSON；通过 HTTP 发送时始终返回 JSON 响应。
- **NVS 持久化键（命名空间 `"mantis"`）**：保存 `gripper_profile`、`task_generation`、`select_gripper` 与网络配置结构体。
- **HTTP 端点（开启 Web 后监听 `80` 端口）**：提供 `GET /`（调试页）、`GET /status`（等同 `T104`）、`GET /info`（等同 `T606`）与 `POST /command`。其中 `POST /command` 单帧上限 `768 B`，要求精确 `Content-Type: application/json`，不接受 `Transfer-Encoding: chunked`，携带 `Origin` 头时须严格匹配 `http://<Host>`。

## 验证与测试

### 1. 串口协议只读验收

- `{"T":606}` 返回 `product: "Mantis"`、`firmware: "1.2.0"`、`protocol: "json-v1"`、`mapping: "mantis-urdf-v1"`、`startup: 2` 及关节限位。
- `{"T":105}` 返回 `T: 1051`、`on: 31`（5 颗舵机全部在线）、4 关节当前弧度 `q` 与双肩误差 `se`。
- `{"T":104}` 返回母线电压/电流、各舵机诊断、故障码、内存与 `max_loop_us`。

### 2. 主机侧自动化测试

- **板载网页脚本单测（跨平台）**：

  ```bash
  node tests/web_page_test.cjs
  ```

- **Linux 离线打包与刷写向导单测（跨平台）**：

  ```bash
  python3 -m unittest discover -s tests -p 'test_release*.py'
  ```

- **C++ 固件核心回归与性能测试（Windows PowerShell）**：

  ```powershell
  .\tools\test-host.ps1 -ArduinoLibrariesPath "<PATH_TO_ARDUINO_LIBRARIES>"
  # 可选附加 -Performance 运行性能基准测试
  ```

## 二次开发

- **新增夹爪配置或调整关节映射**：修改 `mantis-firmware/joint_servo_mapping.h` 与 `joint_servo_mapping.cpp`（如 `GripperProfile`、`SmartGrip` 参数与原始/弧度限位），并同步更新 `commands.cpp` 中的能力信息填充逻辑。
- **扩展 JSON 指令**：在 `mantis-firmware/commands.cpp`（`dispatch()`、`taskCommandAllowed()`、`highRateCommand()`）与 `command_validation.h` 中注册校验与分发逻辑，同步更新 [docs/PROTOCOL.md](docs/PROTOCOL.md) / [docs/PROTOCOL_EN.md](docs/PROTOCOL_EN.md) 与 `tests/host/regression.cpp`。
- **定制板载 Web 页面**：编辑 `html/index.html` 与 `html/app.js` 后运行 `python3 html/pack.py` 重新生成 `mantis-firmware/web_page.h`，并使用 `node tests/web_page_test.cjs` 验证前端逻辑。

## 常见问题与排错

- **Arduino 编译报 `ArduinoJson` 版本错误**：固件通过预处理指令强制要求 `ArduinoJson` v6（推荐 `6.19.4`），安装 v7 会直接中止编译。
- **Linux 刷写提示串口权限不足或被占用**：先确认当前用户在 `dialout` 组（`groups`）并已重新登录；如提示串口被占用，优先通过 `./flash.sh` 向导暂停控制服务，未知进程需手动停止后再刷写。
- **上电或运行期进入故障锁存（`startup: 3` / `E_STARTUP_LOCKED`）**：常见原因包括驱动板供电拨动开关处于 `OFF` 或超过 `15 s` 仍未接通 12V（`phase: "wait 12v"`）、运行期 12V 供电中断（`phase: "power lost"`）、某颗舵机离线超过 `2000 ms`、堵转过流（≥ `2000 mA` 持续 `250 ms`）、肩部保持或校准失败，以及 NVS 夹爪配置异常。发送 `{"T":104}` 查看 `phase`、`fault_servo`、`fault`，确认 12V 供电与开关处于 `ON` 并排除硬件问题后，发送 `{"T":600}` 软重启或重新上电即可恢复。
- **肩部偏移超过 `80 ticks` 触发故障**：肘部和底座归位时，肩部需保持稳定，偏离保持位置超过 `80 ticks` 会触发故障；双肩初始残差超过 `35 ticks` 时自动进入单肩微调与从肩中位校准，微调超时或校准读回超差时锁存启动故障。
- **指令返回 `E_CONTROL_SOURCE`**：当前控制权归属与指令来源不匹配（串口与 Web 互斥），可通过 `{"T":409,"cmd":false}` 切回串口控制或 `true` 切至 Web 控制。
- **HTTP `POST /command` 返回 `400` / `403`**：检查请求头 `Content-Type` 是否严格为 `application/json`（不可附带 `; charset=utf-8`）、避免分块传输，并确认 `Origin` 与 `Host` 严格一致。
- **切换夹爪型号或恢复出厂后旧任务失效**：通过 `T607` 更换夹爪型号会更新任务代次，使旧 `.mission` 任务失效；重复选择同一型号不会反复更新代次，是否需要重启以返回的 `restart_required` 为准。普通 `{"T":604}` 仅重置网络配置并重启，保留夹爪型号和任务代次；完整出厂重置 `{"T":604,"factory":true,"confirm":true}` 才会同时重置夹爪配置并使旧任务失效。

## 相关组件

- `mantis-release`：整机 Debian 安装包（`tnca-mantis`）发布、版本说明、整机安装与使用说明及二次开发说明
- `mantis-web-frontend`：基于 Vue 3 + Vite 的浏览器控制前端（实时视频、点选抓取、点动控制）
- `mantis-web-backend`：浏览器接入后端（`mantis-web` HTTP/WebSocket 网关与 `mantis-video-gateway` WebRTC 视频网关）
- `mantis-ros2-app`：产品控制 gRPC 网关（`mantis_control_gateway`）、视觉 ROS 2 适配器与应用启动配置
- `mantis-ros2`：ROS 2 Humble 机械臂模型、`ros2_control` 硬件接口、MoveIt 2 规划与实时 Servo
- `mantis-sdk`：Linux 设备守护进程（`mantis-hardwared`）、C++ 设备客户端、CLI 工具与解析运动学库
- `mantis-vision`：相机采集守护进程（`mantis-visiond`）、深度定位、感知与 H.264 视频编码

## License

Copyright (C) 2026 TNCA

This project is licensed under the GNU Affero General Public License version 3 or, at your option, any later version (`AGPL-3.0-or-later`).

Hardware support and portions of the JSON command protocol design are adapted from and compatible with Waveshare RoArm-M2 (`Copyright (C) 2025 Waveshare`, licensed under `GPL-3.0-or-later`).
