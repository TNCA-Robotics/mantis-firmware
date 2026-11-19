# Mantis-firmware

Mantis-firmware 是 Mantis 机械臂的嵌入式控制固件。它运行在 Mantis 内置的 ESP32 主控上，统一管理底座、肩关节、肘关节和夹爪，并向用户提供本机网页、USB 串口和 HTTP 三种控制入口。

刷入 Mantis-firmware 后，Mantis 可以接收关节角度命令、持续点动、控制夹爪、保存和运行本地任务，并返回真实关节位置、舵机状态、电源状态、任务进度和故障信息。网页和所有通信入口共用同一套坐标映射、运动限位和控制状态，因此同一条命令在不同入口下具有一致的含义。

## Mantis 硬件配置

Mantis-firmware 按照以下机械臂产品硬件配置工作。定制硬件接入时，应先调整引脚、舵机 ID、关节映射和机械限位，并完成完整的实机验证。

| 项目 | 当前配置 |
| --- | --- |
| 主控 | ESP32-WROOM-32，Arduino IDE 中选择 `ESP32 Dev Module` |
| 舵机总线 | 1 Mbps，ESP32 RX=`18`、TX=`19` |
| 逻辑关节 | 底座、肩、肘、夹爪，共四个逻辑关节 |
| 舵机 ID | `11`=底座，`12/13`=肩关节，`14`=肘关节，`15`=夹爪 |
| 肩关节 | 12、13 号舵机反向联动，目标 raw 值之和固定为 `4094` |
| OLED | I²C 地址 `0x3C`，SDA=`32`、SCL=`33` |
| 电源监测 | INA219，I²C 地址 `0x42` |
| 夹爪配置 | `GRIPPER_A_V1` 或 `LEGACY_GRIPPER_V1` |

## 使用 Arduino IDE 编译和刷写

### 1. 安装开发环境

本项目使用以下可复现构建组合：

| 组件 | 版本 |
| --- | --- |
| Arduino IDE | `2.3.6` |
| ESP32 Arduino Core | `3.0.7` |
| ArduinoJson | `6.19.4` |
| SCSservo / SCServo | `1.0.1` |
| INA219_WE | `1.3.4` |
| Adafruit SSD1306 | `2.5.15` |
| Adafruit GFX Library | `1.12.1` |
| Adafruit BusIO | `1.17.2` |

在 Arduino IDE 的开发板管理器中安装 `esp32 by Espressif Systems 3.0.7`，再通过库管理器或 ZIP 安装上表中的库。ArduinoJson 使用 6.19.4；电脑中存在多个 ArduinoJson 版本时，应在编译日志中确认实际选择路径。

### 2. 打开工程并选择开发板

用 Arduino IDE 打开 [mantis-firmware.ino](mantis-firmware/mantis-firmware.ino)，然后设置：

| Arduino IDE 选项 | 设置 |
| --- | --- |
| Board | `ESP32 Dev Module` |
| Flash Size | `4MB` |
| Partition Scheme | `Huge APP (3MB No OTA/1MB SPIFFS)` |
| Erase All Flash Before Sketch Upload | 保留配置和任务时选择 `Disabled` |
| Port | 连接 Mantis 主控的 ESP32 串口/烧录接口后新增的 COM 端口 |

内置网页已经生成到 `mantis-firmware/web_page.h`，普通固件刷写会把网页与程序一起写入 ESP32。

### 3. 上传并观察启动

确认机械臂周围安全、供电和舵机接线正确后点击 Upload。上传完成后 ESP32 自动重启，OLED 显示当前启动阶段，固件依次检查五个舵机并执行回中。舵机电源恢复后，通过复位重新开始完整启动流程。

打开 Arduino IDE Serial Monitor，选择 `115200` 波特率和带换行的发送方式，然后发送：

```json
{"T":606}
```

设备信息中应显示 `product:"Mantis"` 和 `startup:2`，同时应核对 `active_gripper_profile`、`joint_limits` 和五个舵机的状态。`startup:3` 表示启动保护已经锁定运动，此时发送 `{"T":104}` 可以查看 `phase`、`fault_servo` 和 `fault`，处理对应硬件状态后再复位启动。

## 第一次开启网页控制

Mantis-firmware 的初始网络状态为关闭。设备启动成功后，在串口监视器中依次发送以下两条命令，并等待每条命令返回 `ok:true`：

```json
{"T":401,"cmd":1,"save":true}
{"T":408,"cmd":true,"save":true}
```

第一条命令开启并保存 AP 模式，第二条命令开启并保存 Web 服务。随后使用电脑或手机连接：

| 项目 | 默认值 |
| --- | --- |
| Wi-Fi 名称 | `Mantis` |
| Wi-Fi 密码 | `12345678` |
| 网页地址 | `http://192.168.4.1/` |

打开网页后先查看顶部设备状态，确认显示“就绪”和 5/5 个舵机在线，再点击“使用网页控制”。网页取得控制权后，所有网页运动命令由固件统一接收；点击“交回串口控制”即可把运动入口切换到串口。

网页提供关节角度定位、按住点动、夹爪控制、力矩开关、已有任务运行、设备状态和 JSON 调试。控制状态始终保存在设备端；结束网页操作时，可以先发送停止命令或交回串口控制。

## 通过 JSON 控制

串口协议是一行一个 JSON 对象，以 LF 或 CRLF 结束，波特率为 115200。HTTP 使用 `POST /command` 发送同样的 JSON 对象；`GET /info` 和 `GET /status` 可以直接读取设备信息和完整状态。

常用命令：

| 目的 | 示例 |
| --- | --- |
| 查询设备、能力和限位 | `{"T":606}` |
| 查询完整状态 | `{"T":104}` |
| 查询精简关节反馈 | `{"T":105}` |
| 四关节弧度定位 | `{"T":102,"base":0,"shoulder":0,"elbow":1,"hand":1.2,"spd":600,"acc":20}` |
| 单关节角度定位 | `{"T":121,"joint":1,"angle":30,"spd":60,"acc":10}` |
| 停止任务和点动并保持 | `{"T":0}` |
| 解除普通停止 | `{"T":999}` |
| 释放全部舵机力矩 | `{"T":210,"cmd":0}` |

运动程序应先读取 `T606.joint_limits`，再按照设备返回的范围生成目标。成功的高频串口运动命令采用静默处理，实际位置通过 `T105` 或 `T104` 确认。

所有命令、字段、返回值、任务格式、网络配置和错误码都集中在 [Mantis-firmware JSON 协议](docs/PROTOCOL.md) 中。

## 本地任务和开机任务

任务保存在 ESP32 的 LittleFS 中，断电后继续保留。每个任务由一个说明头和若干关节命令或延时步骤组成；运动步骤提交目标后继续执行下一步，需要停留时应显式加入延时。

内置网页用于列出和运行已有任务；任务创建、姿态录制、步骤编辑和 boot 设置通过 JSON 命令完成，对应协议命令为 `T220` 至 `T243`、`T602` 和 `T603`。

存储编辑采用异步提交。收到 `accepted:true,pending:true` 表示请求已经进入编辑流程，后续通过串口 `storage_done` / `storage_failed` 事件，或者 `T104` 中的存储状态确认最终结果。

## 配置与数据

| 内容 | 保存位置 | 生命周期 |
| --- | --- | --- |
| Wi-Fi、Web 和控制来源开机设置 | ESP32 NVS | 普通重启和同分区固件更新后保留 |
| 夹爪型号和任务代次 | ESP32 NVS | 普通重启和同分区固件更新后保留 |
| 普通文件、任务和 boot 任务 | LittleFS | 普通重启和同分区固件更新后保留 |
| `host_init_pending` | RAM | 每次 ESP32 重启时重新建立 |

协议响应和设备日志会隐藏 Wi-Fi 密码。完整出厂重置会更新任务代次，后续应使用当前夹爪配置重新建立任务。

## 项目目录

| 路径 | 用途 |
| --- | --- |
| `mantis-firmware/` | 可以直接由 Arduino IDE 打开的 Mantis-firmware 源码 |
| `docs/PROTOCOL.md` | 完整且以当前源码为准的 JSON 协议文档 |
| `html/` | 内置网页的可编辑 HTML、JavaScript 和打包脚本 |
| `tests/host/` | 在 Windows 主机上模拟舵机、存储、网络和 NVS 的回归测试 |
| `tests/web_page_test.cjs` | 内置网页逻辑测试 |
| `tools/test-host.ps1` | 编译并运行主机回归测试和网页测试 |

普通使用者使用 `mantis-firmware/` 和协议文档即可完成编译、刷写和设备接入。

## 修改网页和运行测试

修改 `html/index.html` 或 `html/app.js` 后，运行以下命令重新生成嵌入式网页：

```powershell
python .\html\pack.py
```

主机测试使用 `g++`、Node.js 和 ArduinoJson 6.19.4 源码。Arduino 库位于自定义目录时，可以传入路径：

```powershell
.\tools\test-host.ps1 -ArduinoLibrariesPath "D:\Arduino\libraries"
```

自动化测试覆盖协议校验、坐标映射、任务、存储、网络和网页逻辑；目标硬件验证继续覆盖真实机械负载、电气故障、总线时序和制动距离。

## License

Copyright (C) 2026 TNCA

This project is licensed under the GNU Affero General Public License version 3 or, at your option, any later version (`AGPL-3.0-or-later`).
