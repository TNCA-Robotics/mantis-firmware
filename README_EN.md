# mantis-firmware

![ESP32](https://img.shields.io/badge/ESP32-WROOM--32-E7352C?style=flat-square&logo=espressif&logoColor=white) ![Arduino](https://img.shields.io/badge/Arduino-Framework-00878F?style=flat-square&logo=arduino&logoColor=white)

English | [中文](README.md)

ESP32 firmware for the Mantis robot arm, providing serial bus servo control, startup safety checks, motion and torque control, local task storage, and the JSON-v1 protocol over serial and onboard HTTP.

In the Mantis control chain (`mantis-web-frontend → mantis-web-backend → mantis-ros2-app → mantis-ros2 → mantis-sdk (hardwared) → mantis-firmware`, with `mantis-vision` managing cameras and media resources), this firmware runs on the arm's onboard ESP32-WROOM-32 as the lowest-level hardware controller. It communicates with `mantis-hardwared` over USB serial and also supports standalone debugging and control through serial or the optional onboard Wi-Fi web interface. This repository is intended for firmware maintainers, hardware developers, and protocol integrators.

## Core Capabilities

- **5 servos mapped to 4 logical joints**: Drives Feetech SMS/STS serial bus servos through `Serial1` (`1 Mbps`, `8N1`, RX=`GPIO18`, TX=`GPIO19`). The joints are the base (ID `11`), a shoulder driven by two servos (IDs `12`/`13`, whose motion targets satisfy `raw[1] + raw[2] == 4094`, while measured positions may have a small pairing error), elbow (ID `14`), and gripper (ID `15`, supporting `GRIPPER_A_V1` with SmartGrip adaptive holding on stall, and `LEGACY_GRIPPER_V1`).
- **Safe startup and latched faults**: Drives legacy output pins LOW immediately on power-up, then loads the gripper configuration from NVS, checks all 5 servos for connectivity and overcurrent (`2000 mA` / `250 ms`), holds the shoulder with one motor, homes the joints in sequence, checks shoulder alignment, and homes the gripper. A failure at any stage latches `Startup::Failed` (`startup: 3`) and maintains torque to prevent the loaded arm from dropping.
- **Serial JSON-v1 protocol and silent high-rate control**: USB serial uses `115200 8N1` and newline-delimited JSON (maximum frame size: `768 B`). Commands cover joint motion in radians or degrees (`T101`/`T102`/`T106`/`T121`/`T122`), jogging (`T123`, with a `250 ms` dead-man timeout), stop and hold (`T0`)/resume (`T999`), torque and PID maintenance, fast status (`T105` → `T1051`), and full diagnostics (`T104`). Unrelated ESP-IDF logs are suppressed.
- **Local task storage and status display**: LittleFS supports atomic edits to task files (`.mission`) up to `8192 B`, including the startup task (`/boot.mission`). I²C connects an SSD1306 `128×32` OLED (`0x3C`, SDA=`32`, SCL=`33`) and an INA219 power monitor (`0x42`).
- **Optional onboard Wi-Fi and HTTP control**: Wi-Fi, the web service, and web control are all disabled by default. Serial commands can enable AP/STA modes and serve the embedded debug page plus `GET /status`, `GET /info`, and `POST /command` on port `80`. Serial and web motion control are mutually exclusive, with control ownership selected through `T409`.

## Environment and Dependencies

### Firmware Build and Upload

- **Target board**: ESP32-WROOM-32 (Arduino board: `ESP32 Dev Module`, `4MB` flash).
- **Development environment**: Arduino IDE `2.3.6` + ESP32 Arduino Core `3.0.7` (`esp32 by Espressif Systems`).
- **Required library versions**:
  - `ArduinoJson` `6.19.4` (major version `6` is enforced at compile time)
  - `SCServo` `1.0.1`
  - `INA219_WE` `1.3.4`
  - `Adafruit SSD1306` `2.5.15`
  - `Adafruit GFX Library` `1.12.1`
  - `Adafruit BusIO` `1.17.2`

### Optional Tools (Web Packaging and Host Tests)

- **Onboard web page packaging**: Python 3 to run `html/pack.py`.
- **Host regression and performance tests**: `g++` (C++17), Node.js, and the `ArduinoJson 6.19.4` source directory. On Windows, run `tools/test-host.ps1`.

## Build and Upload

1. Open `mantis-firmware/mantis-firmware.ino` in Arduino IDE.
2. Configure the board settings:
   - **Board**: `ESP32 Dev Module`
   - **Flash Size**: `4MB`
   - **Partition Scheme**: `Huge APP (3MB No OTA/1MB SPIFFS)`
   - **Erase All Flash Before Sketch Upload**: `Disabled` to preserve NVS configuration and LittleFS task files
3. Select the USB serial port, click **Verify** to compile, then **Upload** to flash the firmware.

If you edit `html/index.html` or `html/app.js`, regenerate `mantis-firmware/web_page.h` before uploading:

```bash
python3 html/pack.py
```

## Quick Start

**Check the gripper model before the first power-up.** The firmware supports `GRIPPER_A_V1` and `LEGACY_GRIPPER_V1`; when no model configuration has been saved, it defaults to `GRIPPER_A_V1`. The configuration must match the installed gripper. See [Gripper Configuration and Host Handshake](docs/PROTOCOL_EN.md#10-gripper-configuration-and-host-handshake) for model selection. The arm homes automatically on power-up and may run a startup task afterward, so leave enough room for it to move.

1. Upload the firmware as described above, then connect the arm's 12 V servo power supply and USB serial cable. The OLED displays startup phases, followed by the control source, network status, and task status when ready. Serial also emits `{"event":"startup_ready",...}`.

2. Open the serial port at `115200 8N1` with `LF` or `CRLF` line endings and send these information and status queries (all are read-only):

   ```json
   {"T":606}
   {"T":105}
   {"T":104}
   ```

   Confirm that `T606` returns `startup: 2` and that `active_gripper_profile` matches the installed gripper.

3. In normal host integration, `mantis-hardwared` has exclusive access to the serial port and sends the host initialization handshake (`{"T":608,"complete":true}`) and motion commands. For standalone debugging, enable the onboard web interface as described below.

### Optional: Get Started with the Onboard Web Interface

```text
Flash firmware → Query T606 and confirm startup: 2 → Enable AP/Web → Connect to Wi-Fi → Open web control
```

Once the device is ready, send the following two commands over serial, waiting for `ok: true` after each. The first enables and saves AP mode; the second enables and saves the web service:

```json
{"T":401,"cmd":1,"save":true}
{"T":408,"cmd":true,"save":true}
```

Connect your computer or phone to the default Wi-Fi network **`Mantis`** using password **`12345678`**, then open **[http://192.168.4.1/](http://192.168.4.1/)**. Confirm that the device is ready and all 5 servos are online, then click “使用网页控制” (Use web control) to control the joints and gripper from the page.

## Verification and Tests

- **Read-only serial protocol checks**:
  - `{"T":606}` returns `product: "Mantis"`, `firmware: "1.0.0"`, `protocol: "json-v1"`, `mapping: "mantis-urdf-v1"`, `startup: 2` (ready), and joint limits.
  - `{"T":105}` returns `T: 1051`, `on: 31` (all 5 servos online), the 4 measured joint angles in radians as `q`, and the shoulder pairing error as `se`.
  - `{"T":104}` returns voltage/current, per-servo diagnostics, fault codes, memory information, and `max_loop_us`.
- **Automated host tests**:
  - Onboard web page script tests (cross-platform):

    ```bash
    node tests/web_page_test.cjs
    ```

  - C++ regression and performance tests (Windows PowerShell):

    ```powershell
    .\tools\test-host.ps1 -ArduinoLibrariesPath "<PATH_TO_ARDUINO_LIBRARIES>"
    # Optionally add -Performance to run performance tests
    ```

## Common Configuration and Interfaces

- **Protocol specification**: See [docs/PROTOCOL_EN.md](docs/PROTOCOL_EN.md) for the complete command reference, error codes, and response fields (Chinese version: [docs/PROTOCOL.md](docs/PROTOCOL.md)).
- **Periodic serial telemetry (`T605`)**: `cmd: 0` disables telemetry; `cmd: 1` emits a diagnostic event every `5000 ms`; `cmd: 2` emits `T105` fast status every `500 ms`.
- **Silent high-rate motion commands**: Successful serial commands `T101`, `T102`, `T106`, `T121`, `T122`, and `T123` produce no response. Errors return JSON error responses.
- **Persistent storage (NVS namespace `"mantis"`)**: Stores `gripper_profile`, `task_generation`, `select_gripper`, and the network configuration structure.
- **HTTP endpoints (port `80` when the web service is enabled)**: `GET /` (debug page), `GET /status` (equivalent to `T104`), `GET /info` (equivalent to `T606`), and `POST /command` (frame size ≤ `768 B`; requires exactly `Content-Type: application/json`; rejects `Transfer-Encoding: chunked`; if an `Origin` header is present, it must exactly match `http://<Host>`).

## Development

- **Add gripper profiles or change joint mappings**: Edit `mantis-firmware/joint_servo_mapping.h` and `joint_servo_mapping.cpp` (including `GripperProfile`, `SmartGrip`, and raw/radian limits), and update the corresponding information fields in `commands.cpp`.
- **Extend JSON commands**: Add validation and dispatch logic in `mantis-firmware/commands.cpp` (`dispatch()`, `taskCommandAllowed()`, and `highRateCommand()`) and `command_validation.h`. Update the protocol documentation and `tests/host/regression.cpp` accordingly.
- **Customize the onboard web page**: Edit `html/index.html` and `html/app.js`, run `python3 html/pack.py` to regenerate `web_page.h`, and check the frontend logic with `node tests/web_page_test.cjs`.

## Troubleshooting

- **Arduino build fails with an `ArduinoJson` version error**: The firmware requires ArduinoJson v6 through a compile-time check (`6.19.4` is recommended). Installing v7 causes compilation to stop.
- **Startup remains fault-locked (`startup: 3` / `E_STARTUP_LOCKED`)**: Common causes include a missing 12 V servo supply, a servo remaining offline for more than `2000 ms`, stall overcurrent (≥ `2000 mA` for `250 ms`), a shoulder holding or homing failure, or an invalid NVS gripper configuration. Send `{"T":104}` to inspect `phase`, `fault_servo`, and `fault`, resolve the hardware issue, and power-cycle the device.
- **What happens if the shoulder drifts by `40 ticks`?** While the elbow and base are homing, the shoulder must hold still; drifting more than `40 ticks` from its held position triggers a fault. After the shoulder itself homes, if its error grows by more than `40 ticks` during settling, the firmware first attempts a trim adjustment. An excessive homing error or a trim timeout locks startup.
- **A command returns `E_CONTROL_SOURCE`**: The command source does not own control (serial and web control are mutually exclusive). Use `{"T":409,"cmd":false}` to return control to serial, or `true` to select web control.
- **HTTP `POST /command` returns `400` / `403`**: Check that `Content-Type` is exactly `application/json` without `; charset=utf-8`, avoid chunked transfer encoding, and ensure that `Origin` matches `Host`.
- **Old tasks become invalid after changing the gripper model or performing a factory reset**: Changing the gripper model through `T607` updates the task generation and invalidates old `.mission` tasks. Selecting the same model again does not repeatedly update the generation; check the returned `restart_required` field to determine whether a restart is needed. A plain `{"T":604}` resets only the network configuration and restarts the device, preserving the gripper model and task generation. A full factory reset, `{"T":604,"factory":true,"confirm":true}`, also resets the gripper configuration and invalidates old tasks.

## Related Components

- `mantis-deployment`: Ubuntu 20.04 ARM64 system packaging, systemd service orchestration, and field initialization tools
- `mantis-web-frontend`: Vue 3 + Vite browser frontend for live video, click-to-grasp, and jog control
- `mantis-web-backend`: Browser-facing backend, including the `mantis-web` HTTP/WebSocket gateway and `mantis-video-gateway` WebRTC video gateway
- `mantis-ros2-app`: Product control gRPC gateway (`mantis_control_gateway`), vision ROS 2 adapters, and application launch orchestration
- `mantis-ros2`: ROS 2 Humble arm model, `ros2_control` hardware interface, MoveIt 2 planning, and real-time Servo
- `mantis-sdk`: Linux device daemon (`mantis-hardwared`), C++ device client, CLI tools, and an analytical kinematics library
- `mantis-vision`: Camera capture daemon (`mantis-visiond`), depth-based localization, perception, and H.264 video encoding

## License

Copyright (C) 2026 TNCA

This project is licensed under the GNU Affero General Public License version 3 or, at your option, any later version (`AGPL-3.0-or-later`).
