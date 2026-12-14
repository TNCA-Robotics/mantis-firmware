# mantis-firmware

![ESP32](https://img.shields.io/badge/ESP32-WROOM--32-E7352C?logo=espressif&logoColor=white) ![Arduino](https://img.shields.io/badge/Arduino-Framework-00878F?logo=arduino&logoColor=white) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white) [![License](https://img.shields.io/badge/License-AGPL--3.0--or--later-blue)](LICENSE)

English | [中文](README.md)

ESP32 low-level control firmware for the Mantis robot arm, providing serial bus servo driving, power-on safety self-checks, motion and torque control, local task storage, and the JSON-v1 control protocol over serial and onboard HTTP.

In the Mantis system, the control stack runs top-to-bottom as `mantis-web-frontend → mantis-web-backend → mantis-ros2-app → mantis-ros2 → mantis-sdk (hardwared) → mantis-firmware`, while `mantis-vision` manages cameras and media resources. This firmware runs on the arm's onboard ESP32-WROOM-32 as the lowest-level hardware execution unit. It communicates with `mantis-hardwared` over USB serial and also supports standalone debugging and control through serial or the optional onboard Wi-Fi web interface. This repository is intended for firmware developers, hardware engineers, and protocol integrators.

**Safety Notice**: **Never drive the robotic arm while the quadruped robot is in motion.** Before standing up, lying down, turning, walking, or adjusting body posture, retract the arm to a safe position and confirm it is completely stationary; control the arm only when the quadruped is stationary and stable.

> **Firmware Upgrade Scope and Offline Upgrade Package**
>
> Installing or upgrading the host Debian package (`tnca-mantis`, published in `mantis-release`) **does not modify the firmware on the arm's ESP32 controller board**.
>
> For a Mantis arm already installed on a **Lite3 robot dog** or an **Ubuntu host**, download the matching offline upgrade archive (such as `mantis-firmware-v1.2.0-linux.tar.gz`) from this repository's GitHub Releases page, extract it, and follow the bundled **`USER_GUIDE.md`** (Chinese: **`使用说明.md`**) to upgrade the controller board over USB serial. See [Flashing with the Offline Release Package (Linux)](#flashing-with-the-offline-release-package-linux).
>
> This source repository is primarily used for:
> 1. **Protocol and hardware reference**: Consult [Hardware Mapping and Safety Mechanisms](#hardware-mapping-and-safety-mechanisms), [Protocol and Interface Quick Reference](#protocol-and-interface-quick-reference), and [docs/PROTOCOL_EN.md](docs/PROTOCOL_EN.md) when building custom serial or HTTP clients;
> 2. **Firmware customization and development**: Modify control logic, add gripper profiles, customize the embedded web interface, or build new offline release packages.

## Table of Contents

- [Core Capabilities](#core-capabilities) — Bus servo control, startup protection, JSON-v1 protocol, local tasks, and optional web debugging
- [Hardware Mapping and Safety Mechanisms](#hardware-mapping-and-safety-mechanisms) — Architecture diagram, peripheral pinout, 5-servo to 4-joint mapping, gripper profiles, and latched startup faults
- [Repository Layout](#repository-layout) — Firmware source, embedded web page, release tools, test suites, and documentation
- [Flashing with the Offline Release Package (Linux)](#flashing-with-the-offline-release-package-linux) — Target scenario, archive extraction, and bundled user guide entry
- [Building and Uploading from Source (Arduino IDE)](#building-and-uploading-from-source-arduino-ide) — Environment, library versions, board settings, web page packing, and Linux release export
- [Quick Start](#quick-start) — First power-up checks, read-only serial verification, host integration, and optional onboard web setup
- [Protocol and Interface Quick Reference](#protocol-and-interface-quick-reference) — Common JSON-v1 commands, silent high-rate rules, NVS keys, and HTTP endpoints
- [Verification and Tests](#verification-and-tests) — Hardware serial checks, web script unit tests, release tool tests, and C++ host regression tests
- [Development](#development) — Adding gripper profiles, extending JSON commands, and customizing the embedded web page
- [Troubleshooting](#troubleshooting) — Build checks, latched startup faults, shoulder drift, control-source conflicts, and reset rules
- [Related Components](#related-components) — Other repositories in the Mantis system
- [License](#license) — Copyright, open-source license, and upstream compatibility notice

## Core Capabilities

- **5 servos mapped to 4 logical joints**: Drives Feetech SMS/STS serial bus servos over `Serial1` (`1 Mbps`), polling position, speed, load, and current every `20 ms`, enforcing dual-servo parallel shoulder synchronization, and supporting both `GRIPPER_A_V1` (with SmartGrip adaptive stall holding) and `LEGACY_GRIPPER_V1`.
- **Safe startup initialization and latched faults**: Drives unused onboard driver pins LOW immediately on power-up, loads the gripper configuration from NVS, waits up to `15 s` for 12 V supply when absent, verifies all 5 servos are online without overcurrent, homes all joints with dual-shoulder cooperative holding (or automatic follower calibration when misaligned), and homes the gripper. Any startup failure or confirmed runtime 12 V power loss latches `Startup::Failed` (`startup: 3`) and attempts to hold the current position.
- **Serial JSON-v1 protocol and silent high-rate control**: USB serial runs at `115200 8N1` with newline-delimited JSON (maximum frame size `768 B`), covering radian/degree joint motion, jogging with `250 ms` auto-stop timeout protection, emergency stop/hold and resume, torque and PID maintenance, compact fast status (`T1051`), and full diagnostics (`T104`), with extraneous ESP-IDF logs suppressed.
- **Local task storage and status display**: LittleFS supports atomic editing of task files (`.mission`) up to `8192 B` and startup tasks (`/boot.mission`). I²C drives an SSD1306 `128×32` OLED and an INA219 power monitor with non-blocking chunked display refreshes in the main loop.
- **Optional onboard Wi-Fi and HTTP control**: Wi-Fi, the HTTP web service, and web control are all disabled by default. AP/STA modes can be enabled on demand to serve the embedded debug page and HTTP JSON API on port `80`, with strict mutual exclusion against serial motion control via `T409`.

## Hardware Mapping and Safety Mechanisms

### 1. System Architecture and Control Mutual Exclusion

```text
mantis-hardwared (USB Serial 115200 8N1)   Browser / HTTP Client (Optional Wi-Fi Port 80)
                  │                                           │
                  └───────────────────┬───────────────────────┘
                                      ▼  Control Source Switching (T409)
                    ┌──────────────────────────────────────────┐
                    │       ESP32-WROOM-32 (mantis-firmware)   │
                    │  Startup Checks & Latch · Motion/Jog/Grip │
                    │  JSON-v1 Dispatch · LittleFS Task Engine  │
                    └──────┬──────────────────┬────────────────┘
                           │                  │
        Serial1 (1 Mbps)   ▼                  ▼   I²C (400 kHz, SDA=32/SCL=33)
     Feetech SMS/STS Servo Bus (IDs 11–15)  SSD1306 OLED (0x3C) + INA219 (0x42)
```

- **Mutually exclusive control ownership**: Serial and onboard web interfaces cannot issue motion commands simultaneously; active ownership is selected via `T409`. Read-only status queries (`T606`, `T105`, `T104`) remain accessible regardless of control ownership.
- **Host handshake**: During normal host operation, `mantis-hardwared` opens the serial port exclusively and sends `{"T":608,"complete":true}` to complete host initialization.

### 2. Onboard Peripherals and Pinout

| Peripheral / Subsystem | Bus / Channel | Parameters / Address / Pins | Purpose |
| --- | --- | --- | --- |
| Host serial link | `UART0` (USB) | `115200 8N1`, max frame ≤ `768 B` | JSON-v1 command exchange and asynchronous event output |
| Servo serial bus | `Serial1` | `1000000 8N1`, RX=`GPIO18`, TX=`GPIO19` | Synchronized read/write for Feetech SMS/STS servos (IDs `11–15`) |
| OLED display | `I²C` (`400 kHz`) | `0x3C`, SDA=`GPIO32`, SCL=`GPIO33` | SSD1306 `128×32` display for startup phase, network, task, and bus voltage |
| Power monitor | `I²C` (`400 kHz`) | `0x42`, SDA=`GPIO32`, SCL=`GPIO33` | INA219 system voltage and current sensing (`0.01 Ω` shunt resistor) |
| Persistent config | ESP32 `NVS` | Namespace `"mantis"` | Gripper profile, task generation, selection flag, and network configuration |
| Task filesystem | `LittleFS` | `1MB SPIFFS` partition (≤ `8192 B` per file) | `.mission` task files and `/boot.mission` startup task |

### 3. 5-Servo to 4-Logical-Joint Mapping (`mantis-urdf-v1`)

| Logical Index | Joint Name | Servo ID(s) | Radian Range | Degree Range | Raw Tick Range | Notes |
| --- | --- | --- | --- | --- | --- | --- |
| `1` | Base (`base`) | `11` | `[-π, π]` | `[-180°, 180°]` | `[0, 4095]` | Zero at `2047`; positive angle decreases raw ticks |
| `2` | Shoulder (`shoulder`) | `12` (leader), `13` (follower) | `[-π/2, π/2]` | `[-90°, 90°]` | `[1023, 3071]` | Opposed dual servos; valid targets satisfy `raw12 + raw13 == 4094` |
| `3` | Elbow (`elbow`) | `14` | `[-π/4, π]` | `[-45°, 180°]` | `[512, 3071]` | Zero at `1024`; positive angle increases raw ticks |
| `4` | Gripper (`hand`) | `15` | See below | See below | See below | `0` is closed; increasing values open the gripper |

**Supported Gripper Profiles**:

| Profile Identifier | Logical Radian Range | Servo `15` Raw Range (Open to Closed) | SmartGrip Adaptive Stall Holding | Default Behavior |
| --- | --- | --- | --- | --- |
| `GRIPPER_A_V1` | `[0, 2.15]` | `[1699, 3200]` | Supported (close torque `400` / hold torque `180`) | Default when no profile is stored in NVS |
| `LEGACY_GRIPPER_V1` | `[0, 1.5]` | `[1070, 2048]` | None | Selected explicitly via `T607` |

> See [docs/PROTOCOL_EN.md](docs/PROTOCOL_EN.md#2-coordinates-servos-and-common-limits) for exact conversion formulas and endpoint clamping details.

### 4. Safe Startup Initialization and Latched Faults

On power-up, the firmware runs a guarded startup sequence during which external motion commands are rejected:

1. **Hardware safe defaults**: Unused onboard driver pins are driven LOW immediately, followed by serial, servo bus, I²C, and LittleFS initialization.
2. **Profile load, 12 V supply wait, and bus check**: Loads the gripper profile from NVS. If all 5 servos are offline while power telemetry reads below `6.0 V`, the firmware waits in `wait 12v` for up to `15 s` (resuming automatically once 12 V arrives, or latching a fault after timeout so maintenance remains accessible). It then verifies that all 5 servos are online without stall overcurrent (threshold `2000 mA` for `250 ms`).
3. **Torque/PID verification and sequential homing**: Restores startup torque limits on all 5 servos and verifies default PID settings (`P=32, I=0` for arm servos 11–14; `P=16, I=0` for gripper 15; existing `D` preserved) before moving. When shoulder residual is within `35 ticks`, both shoulders remain enabled to hold the current pose cooperatively and sequentially home the elbow, base, shoulders, and gripper. When residual exceeds `35 ticks`, servo 13 is released while servo 12 centers, trims, and recalibrates servo 13 before re-engaging both shoulders and homing the gripper. Shoulder hold drift exceeding `80 ticks` during elbow or base homing triggers a fault.
4. **Ready, runtime power-loss latch, and fault locking**: Success transitions to `Startup::Ready` (`startup: 2`) and emits `startup_ready`. Any startup failure, or confirmed runtime 12 V loss (bus voltage below `6.0 V` with all 5 servos offline for `200 ms`, or all 5 servos continuously offline for `1000 ms`), latches `Startup::Failed` (`startup: 3`) and attempts to hold the current position, rejecting all motion commands until the issue is resolved and the controller is soft-rebooted (`T600`) or power-cycled.

## Repository Layout

```text
mantis-firmware/
├── mantis-firmware/            # Arduino ESP32 firmware sources (entry: mantis-firmware.ino)
│   ├── firmware.h / firmware.cpp            # Runtime state, constants, and main loop scheduling
│   ├── joint_servo_mapping.h / .cpp         # 5-servo ↔ 4-joint mapping, limits, and gripper profiles
│   ├── servo_bus.cpp / motion_control.cpp   # Feetech bus polling, sync writes, jogging, and SmartGrip
│   ├── startup.cpp / profile_config.cpp     # Startup homing, fault latching, and NVS persistence
│   ├── commands.cpp / command_validation.h  # JSON-v1 command validation and dispatch
│   ├── serial_io.cpp / line_receiver.h      # Serial queues, line framing, and async events
│   ├── storage_tasks.cpp / data/boot.mission # Atomic LittleFS operations and task runner
│   ├── network.cpp / display.cpp / web_page.h # Optional Wi-Fi/HTTP, OLED/INA219, and embedded page bytes
├── html/                       # Embedded debug page sources (index.html, app.js) and packer (pack.py)
├── tools/
│   ├── package-release.py / release_deps.py # Linux offline archive packager and dependency verifier
│   ├── release/                             # Bundled flashing wizard and user guides (flash.sh / wizard.py / USER_GUIDE.md / 使用说明.md)
│   └── test-host.ps1                        # Windows host C++ regression/performance and web test runner
├── tests/
│   ├── host/                                # C++ host stubs, regression suite (regression.cpp), and perf test
│   ├── web_page_test.cjs                    # Embedded web page logic tests (Node.js)
│   └── test_release_tools.py / test_release_wizard.py # Packaging and wizard unit tests (unittest)
└── docs/
    ├── PROTOCOL.md / PROTOCOL_EN.md         # Bilingual JSON-v1 protocol specification
    └── RELEASE.md                           # Export, packaging, hardware acceptance, and release guide (Chinese)
```

## Flashing with the Offline Release Package (Linux)

This workflow is intended for a Mantis arm **already installed on a Lite3 robot dog or an Ubuntu host**, upgrading the controller board directly over USB serial. The Linux host only needs **Bash + Python 3.8+** (`x86_64` or `ARM64`); all flashing dependencies are bundled for **fully offline execution**.

1. Download the matching offline upgrade archive (such as `mantis-firmware-v1.2.0-linux.tar.gz`) from this repository's GitHub Releases page to the host and extract it:

   ```bash
   tar -xzf mantis-firmware-v1.2.0-linux.tar.gz
   cd mantis-firmware-v1.2.0-linux
   ```

2. The extracted directory includes bilingual guides: **`USER_GUIDE.md`** and **`使用说明.md`** (source at [tools/release/USER_GUIDE.md](tools/release/USER_GUIDE.md)). Follow the preparation and flashing instructions in that guide to run `./flash.sh` for guided service pausing, flashing and readback verification, automatic reset and acceptance checks, and service restoration.

> Non-interactive CLI options (`--check`, `--setup`, `--port`, `--mode install`, `--no-reset`, `--manual-boot`, `--baud`) and troubleshooting steps are also documented inside the bundled **`USER_GUIDE.md`**.

## Building and Uploading from Source (Arduino IDE)

### 1. Environment and Dependencies

- **Target board**: ESP32-WROOM-32 with at least `4MB` physical flash; compiled for a `4MB` layout and compatible with `8MB`/`16MB` boards.
- **Development environment**: Arduino IDE `2.3.6` + ESP32 Arduino Core `3.0.7` (`esp32 by Espressif Systems`).
- **Required libraries**:

| Library | Recommended Version | Notes |
| --- | --- | --- |
| `ArduinoJson` | `6.19.4` | Major version `6` is enforced at compile time (v7 aborts compilation) |
| `SCServo` | `1.0.1` | Feetech SMS/STS serial bus servo driver |
| `INA219_WE` | `1.3.4` | I²C power monitor driver |
| `Adafruit SSD1306` | `2.5.15` | I²C `128×32` OLED display driver |
| `Adafruit GFX Library` | `1.12.1` | Base graphics library for OLED rendering |
| `Adafruit BusIO` | `1.17.2` | Adafruit bus abstraction layer |

- **Optional toolchains**:
  - Embedded web page packing and release packaging: Python `3.8+` (`html/pack.py`, `tools/package-release.py`).
  - Host regression and performance tests: `g++` (C++17), Node.js, and the `ArduinoJson 6.19.4` source directory.

### 2. Build and Upload Steps

1. Open `mantis-firmware/mantis-firmware.ino` in Arduino IDE.
2. Verify the board settings:

| Setting | Value | Notes |
| --- | --- | --- |
| **Board** | `ESP32 Dev Module` | Target controller board |
| **Flash Size** | `4MB` | Firmware build and partition layout baseline |
| **Partition Scheme** | `Huge APP (3MB No OTA/1MB SPIFFS)` | Allocates space for firmware and LittleFS task storage |
| **Erase All Flash Before Sketch Upload** | `Disabled` | Erases only sectors being written. Changing the partition layout can cause loss of existing settings and tasks |

3. Select the USB serial port, click **Verify** to compile, and click **Upload** to flash.

Whenever `html/index.html` or `html/app.js` is modified, regenerate `mantis-firmware/web_page.h` before compiling:

```bash
python3 html/pack.py
```

### 3. Export a Linux Offline Upgrade Package

From a clean checkout of the target release tag (such as `v1.2.0`), run **Sketch → Export Compiled Binary** in Arduino IDE, then package the exported binaries from the repository root (adjust `--build-dir` to the actual IDE export directory):

```powershell
# Windows PowerShell
py -3 tools/package-release.py --build-dir ".\mantis-firmware\build\esp32.esp32.esp32"
```

```bash
# Linux
python3 tools/package-release.py --build-dir ./mantis-firmware/build/esp32.esp32.esp32
```

By default this generates `dist/mantis-firmware-v1.2.0-linux.tar.gz`. The first run downloads and SHA256-verifies `esptool`, `pyserial`, and `intelhex` into `dist/dependencies/`; subsequent builds can pass `--offline`. See [docs/RELEASE.md](docs/RELEASE.md) (in Chinese) for the complete export, validation, hardware acceptance, and release workflow.

## Quick Start

> **Verify the Gripper Model and Clear the Workspace Before First Power-Up**
>
> When no profile has been saved in NVS, the firmware defaults to `GRIPPER_A_V1`. If the arm is equipped with `LEGACY_GRIPPER_V1`, switch the profile as described in [Gripper Configuration and Host Handshake](docs/PROTOCOL_EN.md#10-gripper-configuration-and-host-handshake). The arm homes automatically on power-up and may execute `/boot.mission` afterward, so ensure the full motion envelope is unobstructed.

1. **Power on and observe startup**: Verify the driver board power toggle switch is set to **`ON`**, and connect 12 V servo power no later than the USB control cable. After power-up, the OLED cycles through startup phases and then displays firmware version / IP address, active control source, Wi-Fi/Web status, task state, and bus voltage, while serial emits `{"event":"startup_ready",...}`.
2. **Read-only serial verification**: Open the serial port at `115200 8N1` with `LF` or `CRLF` line endings and send three read-only queries:

   ```json
   {"T":606}
   {"T":105}
   {"T":104}
   ```

   Confirm that `T606` reports `startup: 2` and an `active_gripper_profile` matching the installed gripper, and that `T105` reports `on: 31` (all 5 servos online).
3. **Host integration**: In a standard Mantis setup, `mantis-hardwared` (from `mantis-sdk`) claims the serial port exclusively and sends the host handshake `{"T":608,"complete":true}` followed by motion commands.

### Optional: Enable the Onboard Wi-Fi Web Interface

```text
Confirm startup: 2 → Enable & save AP + Web over serial → Join Wi-Fi → Open web page & claim web control
```

Once the device is ready, send the following two commands over serial, waiting for `ok: true` after each:

```json
{"T":401,"cmd":1,"save":true}
{"T":408,"cmd":true,"save":true}
```

Connect a computer or phone to the default Wi-Fi network **`Mantis`** (password **`12345678`**) and open **[http://192.168.4.1/](http://192.168.4.1/)**. After confirming the device is ready with all 5 servos online, click “使用网页控制” (Use web control) to operate the joints and gripper from the browser.

## Protocol and Interface Quick Reference

See **[docs/PROTOCOL_EN.md](docs/PROTOCOL_EN.md)** for the complete command specification, field validation rules, asynchronous events, and error codes (Chinese version: **[docs/PROTOCOL.md](docs/PROTOCOL.md)**).

### Common JSON-v1 Commands

| Command | Function | Key Notes |
| --- | --- | --- |
| `T606` | Query device info and capabilities | Returns firmware/protocol version, `startup` state, active gripper profile, and joint limits |
| `T105` | Fast status query | Returns compact `T1051` frame (`on` online bitmask, 4 joint angles `q`, shoulder error `se`) |
| `T104` | Full diagnostics query | Returns bus voltage/current, per-servo diagnostics, fault codes, memory stats, and `max_loop_us` |
| `T101` / `T102` / `T106` | Radian joint motion | Single joint (`T101`), all joints (`T102`), and gripper (`T106`); silent on serial success |
| `T121` / `T122` | Degree joint motion | Single joint (`T121`) and all joints (`T122`); silent on serial success |
| `T123` | Jog control | `250 ms` auto-stop timeout protection; `cmd: 0` stops jogging on the specified axis; silent on serial success |
| `T0` / `T999` | Emergency stop / resume | `T0` stops immediately and holds current position; `T999` clears the stopped state |
| `T605` | Periodic serial telemetry | `cmd: 0` off; `cmd: 1` diagnostic event every `5000 ms`; `cmd: 2` `T1051` fast status frame every `500 ms` |
| `T607` / `T608` | Gripper selection / host handshake | `T607` saves gripper profile (and bumps task generation when switching to a different profile); `T608` marks host init complete |
| `T401` / `T408` / `T409` | Wi-Fi / Web / control source | Controls AP/STA mode, HTTP server enable, and serial ↔ web control ownership |
| `T604` / `T600` | Config reset / reboot | `T604` resets network config by default; `factory:true,confirm:true` performs full factory reset |

### Key Communication Conventions

- **Silent high-rate motion on serial**: Successful serial commands `T101`, `T102`, `T106`, `T121`, `T122`, and `T123` emit no ACK frame; errors still return standard JSON error responses. Over HTTP, all commands return JSON responses.
- **Persistent NVS keys (namespace `"mantis"`)**: Stores `gripper_profile`, `task_generation`, `select_gripper`, and the network configuration structure.
- **HTTP endpoints (port `80` when Web is enabled)**: Provides `GET /` (debug page), `GET /status` (equivalent to `T104`), `GET /info` (equivalent to `T606`), and `POST /command`. `POST /command` limits payloads to `768 B`, requires exact `Content-Type: application/json`, rejects `Transfer-Encoding: chunked`, and requires any `Origin` header to match `http://<Host>`.

## Verification and Tests

### 1. Read-Only Serial Protocol Checks

- `{"T":606}` returns `product: "Mantis"`, `firmware: "1.2.0"`, `protocol: "json-v1"`, `mapping: "mantis-urdf-v1"`, `startup: 2`, and joint limits.
- `{"T":105}` returns `T: 1051`, `on: 31` (all 5 servos online), measured joint angles `q`, and shoulder pairing error `se`.
- `{"T":104}` returns bus voltage/current, per-servo diagnostics, fault codes, memory info, and `max_loop_us`.

### 2. Automated Host Tests

- **Embedded web page script tests (cross-platform)**:

  ```bash
  node tests/web_page_test.cjs
  ```

- **Linux offline packaging and flashing wizard tests (cross-platform)**:

  ```bash
  python3 -m unittest discover -s tests -p 'test_release*.py'
  ```

- **C++ firmware core regression and performance tests (Windows PowerShell)**:

  ```powershell
  .\tools\test-host.ps1 -ArduinoLibrariesPath "<PATH_TO_ARDUINO_LIBRARIES>"
  # Optionally append -Performance to run performance benchmarks
  ```

## Development

- **Add gripper profiles or modify joint mappings**: Edit `mantis-firmware/joint_servo_mapping.h` and `joint_servo_mapping.cpp` (`GripperProfile`, `SmartGrip`, and raw/radian limits), and update the capability reporting logic in `commands.cpp`.
- **Extend JSON commands**: Register validation and dispatch logic in `mantis-firmware/commands.cpp` (`dispatch()`, `taskCommandAllowed()`, `highRateCommand()`) and `command_validation.h`, and update [docs/PROTOCOL.md](docs/PROTOCOL.md), [docs/PROTOCOL_EN.md](docs/PROTOCOL_EN.md), and `tests/host/regression.cpp`.
- **Customize the embedded web page**: Edit `html/index.html` and `html/app.js`, run `python3 html/pack.py` to regenerate `mantis-firmware/web_page.h`, and verify frontend logic with `node tests/web_page_test.cjs`.

## Troubleshooting

- **Arduino compilation fails with an `ArduinoJson` version error**: The firmware enforces `ArduinoJson` v6 at compile time (`6.19.4` recommended); installing v7 aborts the build.
- **Linux flashing reports serial permission denied or port busy**: Verify the current user is in the `dialout` group (`groups`) and has re-logged in. If a control service holds the port, let the `./flash.sh` wizard pause it; stop any unknown process manually before flashing.
- **Startup or runtime enters fault lock (`startup: 3` / `E_STARTUP_LOCKED`)**: Common causes include the driver board power switch being `OFF` or 12 V missing for more than `15 s` (`phase: "wait 12v"`), runtime 12 V power loss (`phase: "power lost"`), a servo offline for more than `2000 ms`, stall overcurrent (≥ `2000 mA` for `250 ms`), shoulder hold or calibration failure, or invalid NVS gripper data. Send `{"T":104}` to inspect `phase`, `fault_servo`, and `fault`, verify 12 V power and that the switch is `ON`, resolve the hardware issue, and recover via `{"T":600}` soft reboot or a full power cycle.
- **Shoulder drift exceeding `80 ticks` triggers a fault**: While the elbow and base are homing, the shoulder must remain steady; drifting beyond `80 ticks` triggers a fault immediately. If initial shoulder pair error exceeds `35 ticks`, the firmware runs single-shoulder trimming and follower middle calibration automatically, locking startup only if trimming times out or calibration readback stays out of bounds.
- **Command returns `E_CONTROL_SOURCE`**: The command origin does not own motion control (serial and web control are mutually exclusive). Send `{"T":409,"cmd":false}` to return control to serial or `true` to switch to web control.
- **HTTP `POST /command` returns `400` / `403`**: Ensure `Content-Type` is strictly `application/json` (without `; charset=utf-8`), avoid chunked transfer encoding, and verify that `Origin` matches `Host`.
- **Old tasks become invalid after changing the gripper profile or factory reset**: Changing the gripper profile via `T607` increments the task generation and invalidates old `.mission` files; re-selecting the same profile does not bump the generation, and `restart_required` in the response indicates whether a reboot is needed to apply the selected profile. A plain `{"T":604}` resets only network settings and reboots while keeping the gripper profile and task generation; a full factory reset (`{"T":604,"factory":true,"confirm":true}`) also resets the gripper configuration and invalidates old tasks.

## Related Components

- `mantis-release`: Prebuilt Debian packages (`tnca-mantis`), release notes, installation and user guides, and the Developer Guide
- `mantis-web-frontend`: Vue 3 + Vite browser frontend for live video, click-to-grasp, and jog control
- `mantis-web-backend`: Browser-facing backend, including the `mantis-web` HTTP/WebSocket gateway and `mantis-video-gateway` WebRTC video gateway
- `mantis-ros2-app`: Product control gRPC gateway (`mantis_control_gateway`), vision ROS 2 adapter, and application launch configuration
- `mantis-ros2`: ROS 2 Humble arm model, `ros2_control` hardware interface, MoveIt 2 planning, and real-time Servo
- `mantis-sdk`: Linux device daemon (`mantis-hardwared`), C++ device client, CLI tools, and an analytical kinematics library
- `mantis-vision`: Camera capture daemon (`mantis-visiond`), depth-based localization, perception, and H.264 video encoding

## License

Copyright (C) 2026 TNCA

This project is licensed under the GNU Affero General Public License version 3 or, at your option, any later version (`AGPL-3.0-or-later`).

Hardware support and portions of the JSON command protocol design are adapted from and compatible with Waveshare RoArm-M2 (`Copyright (C) 2025 Waveshare`, licensed under `GPL-3.0-or-later`).
