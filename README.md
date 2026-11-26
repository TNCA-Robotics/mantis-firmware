# mantis-firmware

![ESP32](https://img.shields.io/badge/ESP32-WROOM--32-E7352C?style=flat-square&logo=espressif&logoColor=white) ![Arduino](https://img.shields.io/badge/Arduino-Framework-00878F?style=flat-square&logo=arduino&logoColor=white)

[English](README_EN.md) | 中文

Mantis 机械臂 ESP32 底层控制固件，负责串行总线舵机驱动、上电安全自检、运动与力矩控制、本地任务存储以及串口/板载 HTTP JSON-v1 控制协议。

在 Mantis 系统主链路（`mantis-web-frontend → mantis-web-backend → mantis-ros2-app → mantis-ros2 → mantis-sdk (hardwared) → mantis-firmware`，视觉由 `mantis-vision` 统一持有相机与媒体资源）中，本仓库运行在机械臂板载 ESP32-WROOM-32 上，作为最底层硬件执行单元通过 USB 串口与 `mantis-hardwared` 通信，同时也支持独立通过串口或可选的板载 Wi-Fi Web 界面进行调试与单机控制。本仓库面向固件维护人员、硬件调试人员以及协议二次开发者。

## 核心能力

- **5 舵机 → 4 逻辑关节总线驱动**：在 `Serial1`（`1 Mbps`、`8N1`，RX=`GPIO18`、TX=`GPIO19`）上驱动 Feetech SMS/STS 串行总线舵机，映射为底座（ID `11`）、双舵机并联肩关节（ID `12`/`13`，运动目标值满足 `raw[1] + raw[2] == 4094`，实际位置允许存在小幅配对误差）、肘关节（ID `14`）与夹爪（ID `15`，支持 `GRIPPER_A_V1` 含 SmartGrip 堵转自适应保持，以及 `LEGACY_GRIPPER_V1`）。
- **上电安全初始化与故障锁存**：上电即拉低遗留驱动引脚，依次完成 NVS 夹爪配置加载、5 舵机在线与过流检查（`2000 mA` / `250 ms`）、单臂肩部保持、逐轴归位、双肩偏置校验与夹爪归位；任一环节失败则锁存 `Startup::Failed`（`startup: 3`）并保持力矩以防带载坠落。
- **串口 JSON-v1 协议与高频静默控制**：USB 串口运行在 `115200 8N1`，行分隔 JSON（单帧最大 `768 B`），支持弧度/角度关节运动（`T101`/`T102`/`T106`/`T121`/`T122`）、点动（`T123`，`250 ms` 死人开关超时）、急停保持（`T0`）/恢复（`T999`）、力矩与 PID 维护、快速状态（`T105` → `T1051`）及完整诊断（`T104`），并抑制 ESP-IDF 杂散日志。
- **本地任务存储与状态显示**：基于 LittleFS 支持最大 `8192 B` 的原子编辑任务文件（`.mission`）与开机任务（`/boot.mission`）；I²C 驱动 SSD1306 `128×32` OLED（`0x3C`，SDA=`32`、SCL=`33`）与 INA219 电源监测（`0x42`）。
- **可选板载 Wi-Fi 与 HTTP 控制**：出厂默认 Wi-Fi、Web 与 Web 控制全部关闭，可通过串口指令启用 AP/STA 模式并在 `80` 端口提供内嵌调试页及 `GET /status`、`GET /info`、`POST /command` 接口，且与串口控制源互斥仲裁（`T409`）。

## 环境与依赖

### 固件编译与烧录

- **目标板卡**：ESP32-WROOM-32（Arduino 开发板：`ESP32 Dev Module`、`4MB` Flash）。
- **开发环境**：Arduino IDE `2.3.6` + ESP32 Arduino Core `3.0.7`（`esp32 by Espressif Systems`）。
- **必需库版本**：
  - `ArduinoJson` `6.19.4`（编译期强校验主版本必须为 `6`）
  - `SCServo` `1.0.1`
  - `INA219_WE` `1.3.4`
  - `Adafruit SSD1306` `2.5.15`
  - `Adafruit GFX Library` `1.12.1`
  - `Adafruit BusIO` `1.17.2`

### 可选工具链（网页打包与主机测试）

- **板载网页打包**：Python 3（运行 `html/pack.py`）。
- **主机回归与性能测试**：`g++`（C++17）、Node.js、`ArduinoJson 6.19.4` 源码目录（Windows 下可直接运行 `tools/test-host.ps1`）。

## 编译与烧录

1. 在 Arduino IDE 中打开 `mantis-firmware/mantis-firmware.ino`。
2. 配置开发板参数：
   - **Board**：`ESP32 Dev Module`
   - **Flash Size**：`4MB`
   - **Partition Scheme**：`Huge APP (3MB No OTA/1MB SPIFFS)`
   - **Erase All Flash Before Sketch Upload**：`Disabled`（保留 NVS 配置与 LittleFS 任务文件）
3. 选择对应 USB 串口，点击 **Verify** 编译并 **Upload** 烧录。

如修改了 `html/index.html` 或 `html/app.js`，烧录前需先重新打包生成 `mantis-firmware/web_page.h`：

```bash
python3 html/pack.py
```

## 快速开始

**首次上电前核对夹爪型号。** 固件支持 `GRIPPER_A_V1` 和 `LEGACY_GRIPPER_V1`；未保存型号配置时默认使用 `GRIPPER_A_V1`。实际夹爪应与配置一致，型号设置方法见 [协议文档中的夹爪配置](docs/PROTOCOL.md#10-夹爪配置与主机握手)。上电会自动归位，启动完成后还可能执行开机任务，请先留出机械臂活动空间。

1. 按上节完成烧录，接通机械臂 12V 舵机供电与 USB 串口线。OLED 会显示启动阶段，就绪后显示控制来源、网络和任务状态；串口会输出 `{"event":"startup_ready",...}`。

2. 以 `115200 8N1`、行尾 `LF` 或 `CRLF` 打开串口，发送基础信息与状态查询指令（以下均为只读指令）：

   ```json
   {"T":606}
   {"T":105}
   {"T":104}
   ```

   确认 `T606` 返回 `startup: 2`，并核对 `active_gripper_profile` 与实际夹爪型号一致。

3. 正常接入上位机时，由 `mantis-hardwared` 独占串口并下发主机初始化握手（`{"T":608,"complete":true}`）及运动指令。单机调试可按下面的流程开启板载 Web。

### 可选：板载 Web 上手

```text
烧录固件 → 查询 T606，确认 startup: 2 → 开启 AP/Web → 连接 Wi-Fi → 打开网页控制
```

设备就绪后，在串口中依次发送下面两条命令，等待每条返回 `ok: true`。第一条开启并保存 AP 模式，第二条开启并保存 Web 服务：

```json
{"T":401,"cmd":1,"save":true}
{"T":408,"cmd":true,"save":true}
```

使用电脑或手机连接默认 Wi-Fi **`Mantis`**，密码为 **`12345678`**，然后访问 **[http://192.168.4.1/](http://192.168.4.1/)**。在网页确认设备就绪、5 颗舵机在线后，点击“使用网页控制”，即可通过页面进行关节和夹爪控制。

## 验证与测试

- **串口协议只读验收**：
  - `{"T":606}` 返回 `product: "Mantis"`、`firmware: "1.0.0"`、`protocol: "json-v1"`、`mapping: "mantis-urdf-v1"`、`startup: 2`（就绪）及关节限位。
  - `{"T":105}` 返回 `T: 1051`、`on: 31`（5 颗舵机全部在线）、4 关节当前弧度 `q` 与双肩误差 `se`。
  - `{"T":104}` 返回电压/电流、各舵机诊断、故障码、内存与 `max_loop_us`。
- **主机侧自动化测试**：
  - 板载网页脚本逻辑单测（跨平台）：

    ```bash
    node tests/web_page_test.cjs
    ```

  - C++ 回归与性能测试（Windows PowerShell）：

    ```powershell
    .\tools\test-host.ps1 -ArduinoLibrariesPath "<PATH_TO_ARDUINO_LIBRARIES>"
    # 可选附加 -Performance 运行性能测试
    ```

## 常用配置与接口

- **协议规范文档**：完整命令表、错误码与返回字段见 [docs/PROTOCOL.md](docs/PROTOCOL.md)（英文版见 [docs/PROTOCOL_EN.md](docs/PROTOCOL_EN.md)）。
- **串口周期遥测（`T605`）**：`cmd: 0` 关闭，`cmd: 1` 每 `5000 ms` 推送诊断事件，`cmd: 2` 每 `500 ms` 推送 `T105` 快速状态。
- **高频运动静默约定**：串口下发 `T101`、`T102`、`T106`、`T121`、`T122`、`T123` 成功时不回传响应，仅异常时返回错误 JSON。
- **持久化存储（NVS 命名空间 `"mantis"`）**：保存 `gripper_profile`、`task_generation`、`select_gripper` 与网络配置结构体。
- **HTTP 端点（开启 Web 后监听 `80` 端口）**：`GET /`（调试页）、`GET /status`（等同 `T104`）、`GET /info`（等同 `T606`）、`POST /command`（单帧 ≤ `768 B`，要求精确 `Content-Type: application/json`，不接受 `Transfer-Encoding: chunked`，带 `Origin` 头时须严格匹配 `http://<Host>`）。

## 二次开发

- **新增夹爪配置或关节映射**：修改 `mantis-firmware/joint_servo_mapping.h` 与 `joint_servo_mapping.cpp`（如 `GripperProfile`、`SmartGrip` 与原始/弧度限位），并同步更新 `commands.cpp` 中的信息填充逻辑。
- **扩展 JSON 指令**：在 `mantis-firmware/commands.cpp`（`dispatch()`、`taskCommandAllowed()`、`highRateCommand()`）与 `command_validation.h` 中注册校验与分发逻辑，并同步更新协议文档与 `tests/host/regression.cpp`。
- **定制板载 Web 页面**：编辑 `html/index.html` 与 `html/app.js` 后运行 `python3 html/pack.py` 重新生成 `web_page.h`，并使用 `node tests/web_page_test.cjs` 验证前端逻辑。

## 常见问题与排错

- **Arduino 编译报 `ArduinoJson` 版本错误**：固件通过预处理指令强制要求 `ArduinoJson` v6（推荐 `6.19.4`），安装 v7 会直接中止编译。
- **上电停留在故障锁存（`startup: 3` / `E_STARTUP_LOCKED`）**：常见原因包括未接 12V 舵机供电、某颗舵机离线超过 `2000 ms`、堵转过流（≥ `2000 mA` 持续 `250 ms`）、肩部保持或归中失败，以及 NVS 夹爪配置异常。发送 `{"T":104}` 查看 `phase`、`fault_servo`、`fault`，排除硬件问题后重新上电。
- **肩部偏移 `40 ticks` 会怎样？** 肘部和底座归位时，肩部需要保持不动；偏离保持位置超过 `40 ticks` 会触发故障。肩部自身归中后，若稳定期间偏差又扩大超过 `40 ticks`，固件会先进行微调；归中偏差过大或微调超时才会锁定启动。
- **指令返回 `E_CONTROL_SOURCE`**：当前控制权归属与指令来源不匹配（串口与 Web 互斥），可通过 `{"T":409,"cmd":false}` 切回串口控制或 `true` 切至 Web 控制。
- **HTTP `POST /command` 返回 `400` / `403`**：检查请求头 `Content-Type` 是否严格为 `application/json`（不可附带 `; charset=utf-8`）、避免分块传输，并确认 `Origin` 与 `Host` 一致。
- **切换夹爪型号或恢复出厂后旧任务失效**：通过 `T607` 更换夹爪型号会更新任务代次，使旧 `.mission` 任务失效；重复选择同一型号不会反复更新代次，是否需要重启以返回的 `restart_required` 为准。普通 `{"T":604}` 只重置网络配置并重启，保留夹爪型号和任务代次；完整出厂重置 `{"T":604,"factory":true,"confirm":true}` 才会同时重置夹爪配置并使旧任务失效。

## 相关组件

- `mantis-deployment`：Ubuntu 20.04 ARM64 整机打包、systemd 服务编排与现场初始化工具
- `mantis-web-frontend`：基于 Vue 3 + Vite 的浏览器控制前端（实时视频、点选抓取、点动控制）
- `mantis-web-backend`：浏览器接入后端（`mantis-web` HTTP/WebSocket 网关与 `mantis-video-gateway` WebRTC 视频网关）
- `mantis-ros2-app`：产品控制 gRPC 网关（`mantis_control_gateway`）、视觉 ROS 2 适配器与应用启动编排
- `mantis-ros2`：ROS 2 Humble 机械臂模型、`ros2_control` 硬件接口、MoveIt 2 规划与实时 Servo
- `mantis-sdk`：Linux 设备守护进程（`mantis-hardwared`）、C++ 设备客户端、CLI 工具与解析运动学库
- `mantis-vision`：相机采集守护进程（`mantis-visiond`）、深度定位、感知与 H.264 视频编码

## License

Copyright (C) 2026 TNCA

This project is licensed under the GNU Affero General Public License version 3 or, at your option, any later version (`AGPL-3.0-or-later`).
