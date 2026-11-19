# Mantis-firmware

Mantis-firmware is the embedded control firmware for the Mantis robot arm. It runs on the ESP32 controller built into Mantis, manages the base, shoulder, elbow, and gripper as one system, and provides three control interfaces: an onboard web page, USB serial, and HTTP.

With Mantis-firmware installed, Mantis can accept joint-angle commands, jog continuously, operate the gripper, save and run local tasks, and report measured joint positions, servo status, power status, task progress, and faults. The web page and all communication interfaces share the same coordinate mapping, motion limits, and control state, so a command has the same meaning regardless of how it is sent.

## Mantis Hardware Configuration

Mantis-firmware operates with the following robot-arm hardware configuration. A custom hardware integration should first update the pins, servo IDs, joint mapping, and mechanical limits, followed by complete validation on the target hardware.

| Item | Current configuration |
| --- | --- |
| Controller | ESP32-WROOM-32; select `ESP32 Dev Module` in Arduino IDE |
| Servo bus | 1 Mbps; ESP32 RX=`18`, TX=`19` |
| Logical joints | Base, shoulder, elbow, and gripper; four logical joints in total |
| Servo IDs | `11`=base, `12/13`=shoulder, `14`=elbow, `15`=gripper |
| Shoulder | Servos 12 and 13 move in opposite directions; their target raw values always sum to `4094` |
| OLED | I²C address `0x3C`; SDA=`32`, SCL=`33` |
| Power monitor | INA219 at I²C address `0x42` |
| Gripper profiles | `GRIPPER_A_V1` or `LEGACY_GRIPPER_V1` |

## Build and Upload with Arduino IDE

### 1. Install the Development Environment

This project uses the following reproducible build configuration:

| Component | Version |
| --- | --- |
| Arduino IDE | `2.3.6` |
| ESP32 Arduino Core | `3.0.7` |
| ArduinoJson | `6.19.4` |
| SCSservo / SCServo | `1.0.1` |
| INA219_WE | `1.3.4` |
| Adafruit SSD1306 | `2.5.15` |
| Adafruit GFX Library | `1.12.1` |
| Adafruit BusIO | `1.17.2` |

Install `esp32 by Espressif Systems 3.0.7` from the Arduino IDE Boards Manager, then install the libraries listed above through Library Manager or from ZIP packages. Use ArduinoJson 6.19.4; when multiple ArduinoJson versions are installed, confirm the selected library path in the build log.

### 2. Open the Project and Select the Board

Open [mantis-firmware.ino](mantis-firmware/mantis-firmware.ino) in Arduino IDE, then use these settings:

| Arduino IDE option | Setting |
| --- | --- |
| Board | `ESP32 Dev Module` |
| Flash Size | `4MB` |
| Partition Scheme | `Huge APP (3MB No OTA/1MB SPIFFS)` |
| Erase All Flash Before Sketch Upload | Select `Disabled` to preserve configuration and tasks |
| Port | The COM port that appears after connecting the ESP32 serial/upload interface on the Mantis controller |

The onboard web page has already been generated into `mantis-firmware/web_page.h`; a normal firmware upload writes both the program and the web page to the ESP32.

### 3. Upload and Observe Startup

Make sure the area around the robot arm is clear and that the power supply and servo wiring are correct, then click Upload. The ESP32 restarts automatically after the upload, the OLED shows the current startup phase, and the firmware checks all five servos before running the homing sequence. After servo power is restored, reset the controller to begin a complete startup sequence again.

Open Arduino IDE Serial Monitor, select `115200` baud and a line-ending option that sends a newline, then send:

```json
{"T":606}
```

The device information should show `product:"Mantis"` and `startup:2`. Also verify `active_gripper_profile`, `joint_limits`, and the state of all five servos. `startup:3` means startup protection has locked motion; send `{"T":104}` to inspect `phase`, `fault_servo`, and `fault`, correct the corresponding hardware condition, and then restart the controller.

## Enable Web Control for the First Time

The initial Mantis-firmware network state is off. After the device starts successfully, send the following two commands from Serial Monitor and wait for `ok:true` after each command:

```json
{"T":401,"cmd":1,"save":true}
{"T":408,"cmd":true,"save":true}
```

The first command enables AP mode and saves it as the boot configuration. The second command enables and saves the web service. Then connect a computer or phone using:

| Item | Default value |
| --- | --- |
| Wi-Fi name | `Mantis` |
| Wi-Fi password | `12345678` |
| Web address | `http://192.168.4.1/` |

Open the web page, check that the device status at the top shows Ready and that all 5/5 servos are online, then click Use Web Control. Once the page owns control, the firmware accepts motion commands from the web interface; click Return Control to Serial to switch the motion interface back to serial.

The web page provides joint-angle positioning, press-and-hold jogging, gripper control, torque control, execution of existing tasks, device status, and JSON debugging. Control state is maintained on the device; when finishing a web-control session, send a stop command or return control to serial.

## Control Through JSON

The serial protocol uses one JSON object per line, terminated by LF or CRLF, at 115200 baud. HTTP sends the same JSON object to `POST /command`; `GET /info` and `GET /status` return device information and detailed status directly.

Common commands:

| Purpose | Example |
| --- | --- |
| Query the device, capabilities, and limits | `{"T":606}` |
| Query detailed status | `{"T":104}` |
| Query compact joint feedback | `{"T":105}` |
| Set a four-joint target in radians | `{"T":102,"base":0,"shoulder":0,"elbow":1,"hand":1.2,"spd":600,"acc":20}` |
| Set one joint target in degrees | `{"T":121,"joint":1,"angle":30,"spd":60,"acc":10}` |
| Stop tasks and jogging, then hold | `{"T":0}` |
| Clear the normal stopped state | `{"T":999}` |
| Release torque on all servos | `{"T":210,"cmd":0}` |

A motion program should first read `T606.joint_limits` and generate targets from the ranges returned by the device. Successful high-rate serial motion commands are quiet; confirm measured positions with `T105` or `T104`.

All commands, fields, responses, task formats, network settings, and error codes are documented in the [Mantis-firmware JSON Protocol](docs/PROTOCOL_EN.md).

## Local Tasks and the Boot Task

Tasks are stored in the ESP32 LittleFS and remain available across power cycles. Each task contains a metadata header followed by joint commands or delay steps. A motion step submits its target and continues to the next step; add an explicit delay when the task must pause.

The onboard web page lists and runs existing tasks. Task creation, pose capture, step editing, and boot-task configuration use the JSON commands `T220` through `T243`, `T602`, and `T603`.

Storage edits are committed asynchronously. `accepted:true,pending:true` means the request has entered the edit process; confirm the final result through the serial `storage_done` / `storage_failed` event or the storage state in `T104`.

## Configuration and Data

| Content | Storage | Lifetime |
| --- | --- | --- |
| Wi-Fi, web, and boot-time control-source settings | ESP32 NVS | Preserved across normal restarts and same-partition firmware updates |
| Gripper profile and task generation | ESP32 NVS | Preserved across normal restarts and same-partition firmware updates |
| Regular files, tasks, and the boot task | LittleFS | Preserved across normal restarts and same-partition firmware updates |
| `host_init_pending` | RAM | Recreated at every ESP32 restart |

Protocol responses and device logs conceal Wi-Fi passwords. A full factory reset advances the task generation; recreate tasks with the active gripper configuration afterward.

## Repository Layout

| Path | Purpose |
| --- | --- |
| `mantis-firmware/` | Mantis-firmware source that opens directly in Arduino IDE |
| `docs/PROTOCOL_EN.md` | Complete English JSON protocol documentation derived from the current source |
| `html/` | Editable HTML, JavaScript, and packaging script for the onboard web page |
| `tests/host/` | Windows-hosted regression tests that simulate servos, storage, networking, and NVS |
| `tests/web_page_test.cjs` | Onboard web-page logic tests |
| `tools/test-host.ps1` | Builds and runs the host regression tests and web-page tests |

Regular users can compile, upload, and integrate the device using `mantis-firmware/` and the protocol documentation.

## Modify the Web Page and Run Tests

After changing `html/index.html` or `html/app.js`, regenerate the embedded web page with:

```powershell
python .\html\pack.py
```

The host tests use `g++`, Node.js, and the ArduinoJson 6.19.4 source. Pass a custom Arduino library directory when needed:

```powershell
.\tools\test-host.ps1 -ArduinoLibrariesPath "D:\Arduino\libraries"
```

Automated tests cover protocol validation, coordinate mapping, tasks, storage, networking, and web-page logic. Target-hardware validation additionally covers real mechanical loads, electrical faults, bus timing, and stopping distance.

## License

Copyright (C) 2026 TNCA

This project is licensed under the GNU Affero General Public License version 3 or, at your option, any later version (`AGPL-3.0-or-later`).
