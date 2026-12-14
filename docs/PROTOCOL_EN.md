# Mantis-firmware JSON Protocol

This document defines the JSON communication protocol between Mantis-firmware and serial or HTTP clients. Commands, fields, limits, and responses follow the current source. Query `T606` for the identifiers and capabilities of a running device.

The command examples assume that the robot arm has completed startup, is not stopped or fault-locked, and is controlled by the command sender. Before the first physical motion, read `T606` and `T104` to verify the gripper profile, startup state, joint limits, and mechanical pose.

## Contents and Command Index

| Section | Commands |
| --- | --- |
| [1. Transport and Data Format](#1-transport-and-data-format) | — |
| [2. Coordinates, Servos, and Common Limits](#2-coordinates-servos-and-common-limits) | — |
| [3. Motion and Stop Commands](#3-motion-and-stop-commands) | `T0`, `T999`, `T100`, `T101`, `T102`, `T106`, `T121`, `T122`, `T123` |
| [4. Status and Device Information](#4-status-and-device-information) | `T104`, `T105`, `T606` |
| [5. Torque, Enable, and PID](#5-torque-enable-and-pid) | `T107`, `T112`, `T210`, `T108`, `T109`, `T503` |
| [6. Regular File Commands](#6-regular-file-commands) | `T200`..`T208`, `T601` |
| [7. Task File Editing](#7-task-file-editing) | `T220`..`T231`, internal `T111` |
| [8. Task Execution and the Boot Task](#8-task-execution-and-the-boot-task) | `T241`, `T242`, `T243`, `T602`, `T603` |
| [9. Network and Web Control](#9-network-and-web-control) | `T401`..`T410` |
| [10. Gripper Configuration and Host Handshake](#10-gripper-configuration-and-host-handshake) | `T607`, `T608` |
| [11. Servo Maintenance Commands](#11-servo-maintenance-commands) | `T501`, `T502`, `T504`, `T506` |
| [12. Diagnostics, Reset, and Restart](#12-diagnostics-reset-and-restart) | `T605`, `T604`, `T600` |
| [13. Startup Protection and Fault Semantics](#13-startup-protection-and-fault-semantics) | — |
| [14. Error Codes](#14-error-codes) | — |

## 1. Transport and Data Format

### 1.1 Serial

- UART0 at `115200 8N1`.
- One command is one complete JSON object terminated by LF (`\n`); CRLF (`\r\n`) is also accepted.
- The maximum frame length is 768 bytes. LF is excluded from this limit; the CR in CRLF is included.
- Maximum JSON nesting depth is 6.
- A frame must contain exactly one JSON object. Arrays, consecutive objects, and non-whitespace data after the object are invalid.
- NUL and invalid control bytes invalidate the frame. After an oversized frame or invalid byte, the firmware discards input through the next LF and then resumes reception.
- At most one complete command is processed per main-loop iteration. A host should keep its transmit queue bounded.

Serial example, one command per line:

```json
{"T":606}
```

### 1.2 HTTP

After Wi-Fi and the web service are enabled, the device exposes these fixed routes on port 80:

| Method and path | Meaning |
| --- | --- |
| `GET /` | Embedded control page |
| `GET /status` | Equivalent to `{"T":104}` |
| `GET /info` | Equivalent to `{"T":606}` |
| `POST /command` | Executes one JSON command from the request body |

Requirements for `POST /command`:

- The HTTP version must be `HTTP/1.1`.
- The request must contain exactly one `Host`, exactly one nonzero `Content-Length`, and `Content-Type: application/json`.
- The request body is limited to 768 bytes. `Transfer-Encoding` and chunked encoding are not supported.
- If `Origin` is present, it must exactly equal `http://` followed by the current `Host` value.
- The total receive-to-send window for one connection is 1500 ms; a timeout closes the connection immediately.
- HTTP responses include `Cache-Control: no-store`, and the connection closes after the response is sent.

Example:

```http
POST /command HTTP/1.1
Host: 192.168.4.1
Content-Type: application/json
Content-Length: 48

{"T":101,"joint":1,"rad":0.5,"spd":600,"acc":20}
```

An HTTP framing error returns:

```json
{"ok":false,"code":"E_HTTP_FRAME"}
```

Common HTTP status codes are `400` for malformed requests, `403` for Host/Origin validation failure, `404` for an unknown route, `413` for an oversized body, and `431` for oversized headers.

After a request passes HTTP validation and reaches JSON command processing, the HTTP status is `200` even when JSON parsing fails or the command result is an error such as `E_RANGE`, `E_BUSY`, or `E_CONTROL_SOURCE`. A client must inspect `ok/code` in the response body. For a successful `T105`, identify the response by the `T1051` format rather than by HTTP status alone.

### 1.3 Field Type Rules

- `T` is a required integer in the range `0..2000`.
- A numeric value must be a finite JSON number. `true`, `false`, and numeric strings are not accepted as numbers.
- Integer fields must have no fractional part. For example, `1.0` is accepted because it parses to an integer value, while `1.5` returns `E_RANGE`.
- Boolean fields must use the JSON values `true` or `false`.
- A missing required field returns `E_MISSING_FIELD`, a type mismatch returns `E_FIELD_TYPE`, and an out-of-range value returns `E_RANGE`.
- Unused extra fields are allowed, but they do not replace required fields.

### 1.4 Standard Responses

Except for the quiet serial commands, `T105`, and receiver-layer errors described below, a synchronous JSON command response has this form:

```json
{"T":606,"ok":true,"code":"OK"}
```

```json
{"T":101,"ok":false,"code":"E_RANGE"}
```

Command-specific response fields share the same object with `T`, `ok`, and `code`. An error response may also contain:

- `source`: the current control source when the result is `E_CONTROL_SOURCE`.
- `servo` and `reason`: the failed servo and lock reason when the result is `E_STARTUP_LOCKED`.

When the serial receiver detects an oversized frame or invalid byte, its response contains only `ok` and `code`, without `T`:

```json
{"ok":false,"code":"E_FRAME_TOO_LONG"}
```

When JSON parsing fails, `T` is missing, or `T` has an invalid type or range, the command layer returns `T:-1`. A client must accept error responses that either omit `T` or contain `T:-1`; it must not require every response to contain a valid command number. See Section 1.2 for HTTP framing errors.

Successful serial `T101`, `T102`, `T106`, `T121`, `T122`, and `T123` commands are quiet to prevent high-rate control from blocking the transmit queue. A failure still produces a standard error response. HTTP always returns a response for these commands.

A successful `T105` returns only the compact `T1051` data frame, without `ok` or `code`.

When serial transmit space is insufficient, a command that requires a response is rejected before execution and the firmware attempts to return `E_BUSY`. If even the error response cannot be queued, it is dropped, so the client must also handle response timeouts. Emergency and safety-control commands (`T0`, `T243`, `T600`, and `T210` with `cmd:0` torque release) and the successful quiet high-rate commands bypass this transmit-capacity admission check and continue to apply their own parameter and state validation; any response they need to send can still be dropped when the queue is full.

### 1.5 Asynchronous Events

Asynchronous events are sent only over serial, one event per line:

```json
{"event":"storage_done","product":"Mantis","code":"OK","detail":220,"ms":15342}
```

Common fields:

| Field | Meaning |
| --- | --- |
| `event` | Event name |
| `product` | Always `Mantis` |
| `code` | Result code |
| `detail` | Command number for storage events, usually the step number for task events, and the snapshot number for diagnostic events |
| `ms` | Milliseconds since MCU startup |

Event names include:

- `startup_ready`, `startup_failed`
- `storage_mount_failed`, `storage_done`, `storage_failed`
- `task_started`, `task_done`, `task_stopped`, `task_failed`
- `network_failed`, `diagnostic`

When startup has failed, an event also contains `phase`, `servo`, and `reason`. HTTP clients do not receive events and should query final state through `GET /status` or `T104`. If a serial event is dropped because transmit space is unavailable, `T1041.dropped_events` increments.

## 2. Coordinates, Servos, and Common Limits

### 2.1 Logical Joints

The protocol exposes four logical joints over a physical bus with five servos:

| Logical number | Name | Physical servo | Radian range | Degree range |
| --- | --- | --- | --- | --- |
| 1 | base | 11 | `-π .. π` | `-180 .. 180` |
| 2 | shoulder | 12, 13 | `-π/2 .. π/2` | `-90 .. 90` |
| 3 | elbow | 14 | `-π/4 .. π` | `-45 .. 180` |
| 4 | hand / gripper | 15 | Determined by the gripper profile | Determined by the gripper profile |

Shoulder servos 12 and 13 move in opposite directions. Every valid target satisfies:

```text
raw12 + raw13 = 4094
```

The shoulder is always one logical axis in the protocol. `T101`, `T102`, `T121`, `T122`, and the bounded raw command `T504` maintain this relationship automatically.

The current `mantis-urdf-v1` mapping is shown below. Let `Δ = 2π/4096`; `q[0..3]` are the base, shoulder, elbow, and gripper angles in radians. `round` corresponds to C++ `lround`: it selects the nearest integer and rounds exact half ticks away from zero.

| Servo | Logical target → raw target | Measured raw → logical feedback |
| --- | --- | --- |
| 11 base | `2047 - round(q[0]/Δ)` | `q[0] = (2047-raw11)×Δ` |
| 12 shoulder leader | `2047 + round(q[1]/Δ)` | `q[1] = (raw12-2047)×Δ` |
| 13 shoulder follower | `2047 - round(q[1]/Δ)` | Does not produce a separate logical joint value; deviation is reported through the shoulder pair error |
| 14 elbow | `1024 + round(q[2]/Δ)` | `q[2] = (raw14-1024)×Δ` |
| 15 Gripper-A | `3200 - round(q[3]×1501/2.15)` | `q[3] = (3200-raw15)×2.15/1501` |
| 15 `LEGACY_GRIPPER_V1` | `2048 - round(q[3]/Δ)` | `q[3] = (2048-raw15)×Δ` |

The base zero is raw 2047, and positive motion decreases raw. The shoulder zero is raw 2047 on both servos; positive motion increases servo 12 raw and decreases servo 13 raw. The elbow zero is raw 1024, and positive motion increases raw. Logical shoulder feedback always uses servo 12 rather than averaging both servos.

Target conversion first checks logical limits, then rounds according to the table and checks physical limits. If a valid positive base endpoint calculates as raw `-1`, the target uses `0`. If a valid positive elbow endpoint calculates as raw `3072`, the target uses `3071`. Measured feedback still uses the formulas above; it does not reverse these endpoint adjustments or clamp measurements to command limits.

When producing a replayable target, if the measured gripper raw value equals the fully open endpoint for the active profile, the firmware sets the gripper target to that profile's logical maximum. For `LEGACY_GRIPPER_V1`, direct measurement conversion at raw `1070` is slightly greater than `1.5`, while the replay target is fixed at `1.5`. `replay_joints` and captured-pose steps use this target conversion and truncate toward zero to eight decimal places before JSON serialization; regular `q/joints` use measured conversion.

### 2.2 Gripper Profiles

| Profile | Logical radian range | Servo 15 raw range | Smart grip |
| --- | --- | --- | --- |
| `GRIPPER_A_V1` | `0 .. 2.15` | `1699 .. 3200` | Yes |
| `LEGACY_GRIPPER_V1` | `0 .. 1.5` | `1070 .. 2048` | No |

For both profiles, `hand=0` is the closed endpoint and increasing values open the gripper. `GRIPPER_A_V1` uses raw `3200` closed and `1699` fully open; `LEGACY_GRIPPER_V1` uses raw `2048` closed and `1070` fully open.

On first use, if NVS contains no saved gripper profile, no re-selection flag is set, and configuration reads successfully, the firmware defaults to `GRIPPER_A_V1`. A host should use `T606.active_gripper_profile` and `joint_limits` instead of hard-coding gripper endpoints.

### 2.3 Physical Raw Limits

| Servo ID | Raw range |
| --- | --- |
| 11 | `0..4095` |
| 12 | `1023..3071` |
| 13 | `1023..3071` |
| 14 | `512..3071` |
| 15 | Determined by the active gripper profile |

### 2.4 Speed and Acceleration

Radian commands use native servo values:

- `spd`: integer `0..4096`
- `acc`: integer `0..254`

The servo firmware defines the meaning of `spd=0`; it does not mean stop. Use `T0` to stop motion, or use `T123` with `cmd=0` to stop one jog axis.

Degree commands convert values with:

```text
raw_speed = round(spd / 360 × 4096)
raw_acc   = round(acc / 360 × 4096)
```

Therefore, degree-command `spd` accepts `0..360` and `acc` accepts `0..22.32421875`. These are conversion inputs, not calibrated `deg/s` or `deg/s²` quantities.

### 2.5 Motion Admission Conditions

Normal motion requires all of the following:

- Startup state is `Ready`, and the target cache has been initialized.
- The device has not been placed in stopped state by `T0` or `T243`.
- The command source owns control: serial motion is blocked while web control is enabled, and web motion is blocked while web control is disabled.
- No task or asynchronous storage write is active.
- Targets, speed, acceleration, and the shoulder pair all satisfy their limits.

Failed conditions return `E_STARTUP_LOCKED`, `E_NOT_READY`, `E_STOPPED`, `E_CONTROL_SOURCE`, `E_BUSY`, or `E_RANGE` as applicable.

## 3. Motion and Stop Commands

### 3.1 `T0`: Stop and Hold the Current Position

Example:

```json
{"T":0}
```

This command stops jogging and tasks, clears the smart-grip process, and sets `stopped` to true. The hold method and return value depend on startup state:

- `startup=2` (`Ready`): the firmware uses feedback from all five online servos whose sample start is no more than 150 ms old, clamps minor endpoint overshoot up to `30 ticks`, and synchronously writes hold targets through the common mapping. If feedback is missing or stale, it attempts to hold each torque-enabled servo individually and returns `E_STALE_STATE`. If feedback is fresh but physically beyond command limits by more than `30 ticks`, it holds the current physical positions individually and returns that hold result (`OK` on success).
- Other startup states: the firmware immediately attempts to hold each torque-enabled servo individually and returns the operation result, which can be `OK`, `E_NOT_READY`, `E_SERVO_COMM`, or `E_RANGE`. Individual holding accepts measured positions anywhere in the native single-turn range `0..4095`, even outside normal motion-command limits, and never enables a servo whose torque is already released.

Once stop processing begins, `stopped` is true regardless of the return value. Use both the response and measured feedback to determine whether hold writes succeeded.

`T0` does not release torque automatically and cannot clear a startup fault. Use `T999` to restore normal motion.

Successful response example:

```json
{"T":0,"ok":true,"code":"OK"}
```

### 3.2 `T999`: Clear the Stopped State

Example:

```json
{"T":999}
```

Startup state must be `Ready`. This command clears only the normal stopped flag; it does not clear a startup failure, a maintenance lock, or an incomplete startup sequence.

### 3.3 `T100`: Move to the Logical Initial Pose

Example:

```json
{"T":100}
```

The firmware synchronously moves all five servos to the logical pose corresponding to physical raw center `2047`, using native speed `600` and acceleration `20`. This is a normal motion command and does not rerun the protected power-on calibration sequence.

### 3.4 `T101`: Single-Joint Radian Target

Example:

```json
{"T":101,"joint":1,"rad":0.5,"spd":600,"acc":20}
```

| Field | Type and range | Meaning |
| --- | --- | --- |
| `joint` | Integer `1..4` | Logical joint number |
| `rad` | Finite number | Target radians; see `T606.joint_limits` |
| `spd` | Integer `0..4096` | Native servo speed |
| `acc` | Integer `0..254` | Native servo acceleration |

The other three logical joints retain their previous targets. A successful command stops all active jogging. Successful serial execution is quiet.

### 3.5 `T102`: Four-Joint Radian Target

Example:

```json
{"T":102,"base":0.0,"shoulder":0.2,"elbow":1.0,"hand":1.2,"spd":600,"acc":20}
```

| Field | Meaning |
| --- | --- |
| `base` | Base target in radians |
| `shoulder` | Shoulder target in radians |
| `elbow` | Elbow target in radians |
| `hand` | Gripper target in radians |
| `spd`, `acc` | Native speed `0..4096` and acceleration `0..254` |

All four targets are required and must be valid together. The firmware converts them into one synchronized five-servo write and generates the shoulder follower target automatically. A successful command stops jogging. Successful serial execution is quiet.

### 3.6 `T106`: Gripper Radian Target

Example:

```json
{"T":106,"cmd":0.6,"spd":600,"acc":20}
```

`cmd` is the logical gripper angle in radians, not an on/off value. Its range depends on the active gripper profile; `spd` and `acc` use native values.

For `GRIPPER_A_V1`, motion toward closed enters smart-grip detection: closing uses a higher torque limit, and stable load detection switches to hold torque. Repeating an almost identical target does not restart detection. Motion toward open restores the normal torque limit. Successful serial execution is quiet.

### 3.7 `T121`: Single-Joint Degree Target

Example:

```json
{"T":121,"joint":3,"angle":90,"spd":60,"acc":10}
```

Fields correspond to `T101`, except the target field is `angle` in degrees and speed and acceleration are converted with the formulas in Section 2.4. A successful command stops jogging. Successful serial execution is quiet.

### 3.8 `T122`: Four-Joint Degree Target

Example:

```json
{"T":122,"b":0,"s":15,"e":90,"h":60,"spd":60,"acc":10}
```

`b`, `s`, `e`, and `h` are the base, shoulder, elbow, and gripper angles in degrees. All fields are required. Speed and acceleration use the degree-command formulas in Section 2.4. A successful command stops jogging. Successful serial execution is quiet.

### 3.9 `T123`: Joint Jog

Start positive base jogging:

```json
{"T":123,"m":0,"axis":1,"cmd":1,"spd":5}
```

Stop base jogging:

```json
{"T":123,"m":0,"axis":1,"cmd":0,"spd":0}
```

| Field | Type and range | Meaning |
| --- | --- | --- |
| `m` | Fixed integer `0` | Reserved mode field |
| `axis` | Integer `1..4` | Logical joint number |
| `cmd` | Integer `0..2` | `0` stop, `1` increase logical angle, `2` decrease logical angle |
| `spd` | Integer `0..100` | Jog increment factor; must be greater than 0 while moving |

External serial or web jogging must be refreshed continuously. If no valid same-direction refresh arrives for 250 ms after the last input, the firmware stops incrementing the target and holds the last target. A 100 ms refresh interval is recommended. Internal task and boot sources are exempt from this communication timeout, although the task whitelist does not permit stored `T123` steps.

`cmd=0` stops only the selected axis and remains allowed after control ownership changes, enabling reliable button release. Successful serial execution is quiet.

## 4. Status and Device Information

### 4.1 `T105`: High-Rate Compact Status

Request:

```json
{"T":105}
```

A successful response is `T1051` without `ok` or `code`:

```json
{"T":1051,"n":1234,"age":5,"v":1,"q":[0.1000,0.2000,0.8000,1.5000],"on":31,"se":2,"g":1}
```

| Field | Meaning |
| --- | --- |
| `n` | Sequence number of the coherent five-servo snapshot; a repeated value means no new snapshot has been produced |
| `age` | Milliseconds from snapshot completion to response construction |
| `v` | `1` when the gripper mapping is valid, a snapshot exists, all five servos are online, and `age<=150`; otherwise `0` |
| `q[4]` | Measured protocol radians for base, shoulder, elbow, and gripper, formatted with four decimal places; all entries are `null` when invalid |
| `on` | Online bitmap; bits 0 through 4 correspond to IDs 11 through 15 |
| `se` | `raw12 + raw13 - 4094`; `null` when the gripper mapping is invalid or either shoulder servo is offline |
| `g` | Gripper state: `0` idle, `1` gripping, `2` holding |

The complete `T1051` frame, including CRLF, is at most 128 bytes and is intended for high-rate control polling. A client should check `n`, `age`, and `v` together rather than treating receipt of a response as proof of fresh feedback.

`v=1` does not mean that measured joints are within motion-command limits or that servos have reached their targets. `q` preserves measured conversion results without clamping to command limits; do not send it back as a motion target solely because `v=1`.

### 4.2 `T104`: Detailed Runtime Status

Request:

```json
{"T":104}
```

A successful command returns `T1041`. This response is intended for low-rate diagnostics and the web status page, not for insertion into a strict 50 Hz single-request control loop.

Main fields:

| Field | Meaning |
| --- | --- |
| `product`, `mapping` | `Mantis`, `mantis-urdf-v1` |
| `active_gripper_profile` | Active gripper profile; `null` during a configuration fault |
| `sample` | Snapshot sequence number |
| `sample_start_ms`, `sample_end_ms`, `age_ms` | Sampling timestamps and age calculated from sample start |
| `valid` | A snapshot exists, all servos are online, the profile is valid, and sample start is no more than 150 ms old |
| `joints[4]` | Measured protocol radians; `null` when invalid |
| `replay_joints[4]` | Measured targets that can be submitted safely to `T102`; absent when round-trip mapping is unavailable |
| `b`, `s`, `e`, `t` | Auxiliary display coordinates; joint commands use the canonical coordinates corresponding to `joints` / `replay_joints` |
| `legacy_feedback` | Always `true`, indicating that the auxiliary display coordinates are present |
| `shoulder_error_ticks` | Raw shoulder-pair error |
| `torque_enabled[4]` | Torque state for the four logical joints; `null` when diagnostics are stale or the two shoulder servos disagree |
| `servos[5]` | Complete raw state for all five servos |
| `startup`, `phase` | Startup enum and current phase text |
| `fault_servo`, `fault` | Failed servo and fault reason |
| `source` | Current motion source: `serial`, `web`, `task`, or `boot` |
| `stopped`, `restarting` | Stopped and restart-pending states |
| `task` | Current task name, phase, step, result code, and boot flag |
| `gripper` | Gripper state, target, measured raw position, load, and torque limit |
| `power_ok`, `voltage_v`, `current_ma`, `power_age_ms` | Power monitoring |
| `heap_free`, `heap_min`, `max_loop_us` | Runtime resources and main-loop diagnostics |
| `dropped_events` | Count of serial events or responses dropped because the queue was full |
| `storage_busy`, `storage_code`, `storage_command` | Most recent asynchronous storage-operation state |
| `network` | Current and boot network values, addresses, and connection state |

Each `servos[]` item contains:

```json
{"id":11,"online":true,"position":2047,"speed":0,"load":0,"current_raw":0,"current_ma":0,"voltage_raw":120,"temperature_c":32,"mode":0,"torque":1,"sample_ms":12000,"diagnostic_ms":11950,"diagnostics_ok":true}
```

Rules for using raw status:

- `online` indicates whether the position-feedback block for that servo was read successfully in this snapshot. On read failure, only the online flag is updated; position, speed, load, current, other values, and the sample timestamp can retain their previous values, while initial values can be zero. Do not treat values from an offline servo as current measurements.
- `position` is the raw position tick. `speed`, `load`, `current_raw`, and `voltage_raw` retain native SCServo values; `temperature_c` is in degrees Celsius. For each servo, `current_ma = current_raw × 6.5`; this is a different measurement source from the top-level INA219 supply current `current_ma`.
- `sample_ms` is the MCU millisecond timestamp of the servo's most recent successful feedback-block read. `diagnostic_ms` is the timestamp of the most recent read where both the mode and torque-enable registers succeeded. Neither value is a host timestamp for response reception.
- `diagnostics_ok` requires a successful last diagnostic read and an age of no more than 2000 ms from `diagnostic_ms`; it does not itself check `online`. It may remain true briefly after position feedback goes offline. `mode/torque` can retain older values after a diagnostic failure, and their initial unknown values are `-1`; use them only with their validity fields.
- `torque_enabled` additionally requires the relevant servos to be online, diagnostics to be valid, and register values to be `0` or `1`. For the shoulder, servos 12 and 13 must also report the same torque state; otherwise the logical value is `null`.

The top-level power fields come from the INA219 and normally update about every 1000 ms. `voltage_v` is in volts, `current_ma` is in milliamps, and `power_age_ms` is the number of milliseconds since the most recent completed power sample; before any sample completes, its reference timestamp is the initial value 0. `power_ok` reflects monitor initialization, the I²C probe, and overflow state. It does not validate a supply-voltage range or prove that 12 V is present. It can be true with no 12 V supply, and values can remain from an older sample after monitor failure; evaluate both measurement values and age.

Startup enum: `0=Pending`, `1=Running`, `2=Ready`, `3=Failed`.

Task phases: `0=Idle`, `1=Loading`, `2=Running`, `3=Delay`, `4` reserved, `5=Done`, `6=Failed`, `7=Stopped`.

### 4.3 `T606`: Device and Protocol Information

Request:

```json
{"T":606}
```

Use this command for connection setup and capability discovery. The response includes:

- `product`, `firmware`, `protocol`, `build`, `mapping`
- `startup`, `host_init_pending`
- `active_gripper_profile`, `stored_gripper_profile`, `restart_required`
- `supported_gripper_profiles[]`, with `name` and `smart_grip` in each item
- `max_frame`, `baud`, `jog_timeout_ms`, `speed_max`, `acc_max`, `speed_zero`
- `source`, `capabilities[]`
- `joint_limits[4][2]`, `raw_limits[5][2]`
- `network`

Response excerpt:

```json
{"product":"Mantis","firmware":"1.2.0","protocol":"json-v1","mapping":"mantis-urdf-v1","startup":2,"host_init_pending":true,"active_gripper_profile":"GRIPPER_A_V1","max_frame":768,"baud":115200,"T":606,"ok":true,"code":"OK"}
```

Clients should use the returned `joint_limits` and `raw_limits` directly. Endpoints are emitted with enough double precision to be submitted back to motion commands unchanged.

`host_init_pending` is true after every ESP32 restart, exists only in RAM, and does not block normal motion. After completing its one-time initialization, the host clears it with `T608`.

## 5. Torque, Enable, and PID

`T107`, `T112`, `T108`, `T109`, and `T503` share a maintenance-window restriction: they return `E_BUSY` while startup is `Pending` or `Running`, a task is active, jogging is active, or an asynchronous storage edit has not finished. See `T210` for its separate admission rules.

### 5.1 `T107`: Set the Gripper Torque Limit

Example:

```json
{"T":107,"tor":300}
```

`tor` is the SRAM torque limit allowed by the active gripper profile; both current profiles accept `50..1000`. Active asynchronous storage, a task, startup, or jogging returns `E_BUSY`. Later smart closing or holding by `GRIPPER_A_V1` can override this value.

### 5.2 `T112`: Set Torque Limits for All Four Logical Joints

Custom limits:

```json
{"T":112,"mode":1,"b":800,"s":700,"e":600,"h":300}
```

Restore all logical-joint maximums:

```json
{"T":112,"mode":0}
```

With `mode=1`, `b`, `s`, `e`, and `h` are all required and each accepts `50..1000`; the shoulder value is written to both servos 12 and 13. With `mode=0`, the four values are omitted and all limits are restored to `1000`.

### 5.3 `T210`: Disable or Enable Servo Torque

Release all servos:

```json
{"T":210,"cmd":0}
```

Enable all servos again:

```json
{"T":210,"cmd":1,"id":254}
```

Operate only gripper servo 15:

```json
{"T":210,"cmd":0,"id":15}
```

| Field | Meaning |
| --- | --- |
| `cmd` | `0` disables torque, `1` enables torque |
| `id` | Optional: `11..15` or broadcast value `254`; default `254` |

Enabling torque requires startup state `Ready` with no active task or asynchronous storage edit. The firmware first takes feedback from all five online servos whose sample start is no more than 150 ms old (clamping minor endpoint overshoot up to `30 ticks`), applies the common mapping and target-limit validation, synchronously writes hold targets to all five servos, and only then enables torque for the specified `id`. Even when enabling one servo, the command requires valid group feedback and updates the targets of other servos, which can alter motion already in progress.

Missing or stale group feedback, an invalid mapping, or a measured pose that cannot be converted to a valid target returns `E_STALE_STATE` and leaves torque disabled. Startup failure returns `E_STARTUP_LOCKED`, and incomplete startup returns `E_NOT_READY`; disabling torque remains allowed.

Disabling torque during startup sets stopped state and cancels startup. Support the robot arm securely before releasing all torque for hand-guided teaching.

### 5.4 `T108`: Set PID by Logical Joint

Example:

```json
{"T":108,"joint":2,"p":16,"i":0,"d":32}
```

`joint` is `1..4`; `p` and `i` are required, while `d` is optional. Each value accepts `0..254`. Omitting `d` preserves the current D value. The shoulder command writes both servos 12 and 13.

PID values reside in servo EEPROM. The firmware reads and compares existing values first and skips writes when values already match.

### 5.5 `T109`: Restore Base PID on All Servos

Restore only P/I and preserve each servo's current D:

```json
{"T":109}
```

Specify I and D together:

```json
{"T":109,"i":0,"d":32}
```

This command restores firmware default proportional gains: `P=32` for arm servos 11–14 and `P=16` for gripper servo 15. `I` defaults to `0`, and omitted `D` remains unchanged. If supplied, `i` and `d` each accept `0..254`.

### 5.6 `T503`: Set PID by Physical ID

Example:

```json
{"T":503,"id":13,"p":16,"i":0,"d":32}
```

`id` is `11..15`, `p` is required, `i` is optional and defaults to `0`, and `d` is optional and preserves its current value when omitted. All three values accept `0..254`. This command operates one physical servo directly and does not automatically update the other shoulder servo.

## 6. Regular File Commands

Regular files in LittleFS follow these limits:

- A file name is 1..40 bytes and contains only ASCII letters, digits, `_`, `-`, and `.`.
- A file name cannot begin with `.` or contain `..` or a path separator.
- One file is limited to 8192 bytes.
- Paged reads return at most 512 bytes per page, and directory listings return at most 16 entries per page.
- Line numbers start at 1, and one line is limited to 768 bytes.

Regular-file and task-file interfaces share the maintenance-window restriction: every command except `T601` returns `E_BUSY` while startup is incomplete, a task is active, jogging is active, or an asynchronous storage edit has not finished. This includes the read-only commands `T200`, `T202`, `T207`, `T221`, and `T602`. `T601` bypasses this maintenance-window restriction but still requires a mounted file system and remains subject to restart-pending state and serial transmit-capacity checks.

`T201`, `T204`, `T205`, `T206`, and `T208` are asynchronous writes. Their successful synchronous response means only that the operation was accepted:

```json
{"T":204,"accepted":true,"pending":true,"ok":true,"code":"OK"}
```

Wait for the serial `storage_done` / `storage_failed` event, or poll `T1041.storage_busy`, `storage_code`, and `storage_command`, before submitting another edit. Writes use a temporary file followed by rename commit; the original file remains unchanged if reading, writing, or committing fails.

### 6.1 `T200`: List Files

First page:

```json
{"T":200}
```

Continue from a directory index:

```json
{"T":200,"offset":16}
```

`offset` is optional, defaults to 0, and accepts `0..4096`. Response example:

```json
{"files":[{"name":"demo.txt","bytes":128},{"name":"pick.mission","bytes":512}],"next":2,"eof":true,"T":200,"ok":true,"code":"OK"}
```

Internal files whose names begin with `.` are omitted. When `eof=false`, use `next` as the next `offset`.

### 6.2 `T201`: Create a Regular File

Example:

```json
{"T":201,"name":"notes.txt","content":"first line"}
```

An existing file returns `E_EXISTS`. `content` is limited to 768 bytes, and creation appends an LF. The create command permits embedded newlines in the string, while the outer JSON frame still has the 768-byte limit.

### 6.3 `T202`: Read a Regular File by Page

Example:

```json
{"T":202,"name":"notes.txt","offset":0}
```

`offset` is optional and accepts `0..8192`. Response example:

```json
{"name":"notes.txt","content":"first line\n","offset":0,"next":11,"eof":true,"T":202,"ok":true,"code":"OK"}
```

Each page returns at most 512 bytes. When `eof=false`, continue with `next`; an `offset` beyond the file length returns `E_RANGE`.

### 6.4 `T203`: Delete a Regular File

Example:

```json
{"T":203,"name":"notes.txt"}
```

Deletion completes synchronously. A missing file returns `E_NOT_FOUND`. To delete a task through the regular-file interface, include the `.mission` extension:

```json
{"T":203,"name":"demo.mission"}
```

### 6.5 `T204`: Append One Line

Example:

```json
{"T":204,"name":"notes.txt","content":"second line"}
```

`content` cannot contain CR or LF; the firmware appends LF automatically. If a nonempty file does not end in LF, one is inserted first. A missing file returns `E_NOT_FOUND`.

### 6.6 `T205`: Insert Before a Line

Example:

```json
{"T":205,"name":"notes.txt","lineNum":2,"content":"inserted line"}
```

`lineNum` accepts `1..512`. Content cannot contain CR or LF. Inserting at line 1 places content at the beginning of the file, and insertion immediately after the current last line is also allowed. A line number beyond the insertion range produces asynchronous result `E_RANGE`.

### 6.7 `T206`: Replace a Line

Example:

```json
{"T":206,"name":"notes.txt","lineNum":2,"content":"replacement"}
```

`lineNum` accepts `1..512`, the target line must exist, and content cannot contain CR or LF. A missing target line produces asynchronous result `E_RANGE`.

### 6.8 `T207`: Read a Line

Example:

```json
{"T":207,"name":"notes.txt","lineNum":2}
```

This command returns synchronously:

```json
{"content":"second line","lineNum":2,"T":207,"ok":true,"code":"OK"}
```

A missing target line returns `E_RANGE`; a line longer than 768 bytes returns `E_CAPACITY`.

### 6.9 `T208`: Delete a Line

Example:

```json
{"T":208,"name":"notes.txt","lineNum":2}
```

`lineNum` accepts `1..512`, and the target line must exist. Deletion is asynchronous.

### 6.10 `T601`: Query LittleFS Capacity

Request:

```json
{"T":601}
```

Response example:

```json
{"total":1441792,"free":1400000,"T":601,"ok":true,"code":"OK"}
```

`total` and `free` are measured in bytes. This read-only query remains available during an asynchronous edit.

## 7. Task File Editing

A task is stored as a `/<name>.mission` text file. The first line is firmware-generated metadata, and each following line is one JSON step. A task name is 1..24 bytes and follows the same character rules as a regular file name; task commands omit the `.mission` extension.

The task header contains:

```json
{"name":"demo","intro":"Mantis demo","schema_version":1,"gripper_profile":"GRIPPER_A_V1","generation":0}
```

A task executes only when its `schema_version`, gripper profile, and task generation match the current device. Changing the gripper profile or performing a full factory reset advances the task generation and isolates tasks from previous generations from the current configuration. Previous-generation tasks can still be exported with read commands; execution returns `E_TASK_SCHEMA`, while editing or starting returns `E_REBOOT_REQUIRED`.

Task execution supports at most 256 steps. Append operations do not count existing steps, so a successful edit does not guarantee that the total remains within this limit; the complete file is still limited to 8192 bytes. Execution stops with `E_CAPACITY` when it encounters step 257, after earlier steps may already have executed, and no rollback occurs. A client should enforce the total step count while creating or editing a task. Allowed step commands are:

```text
T100, T101, T102, T106, T111, T121, T122
```

The JSON object and `T` whitelist are checked when a step is saved; normal command validation checks all parameters again during execution. A motion step only submits its target and does not wait for the robot arm to arrive. Insert an explicit `T111` delay when the task must pause.

Like regular file writes, `T220`, `T222` through `T231`, and `T603` are asynchronous and require confirmation of final storage state.

### 7.1 `T220`: Create a Task

Example:

```json
{"T":220,"name":"demo","intro":"Pick and place demo"}
```

`intro` is required and limited to 256 bytes. The firmware creates a `.mission` file containing only the task header; an existing task with the same name returns `E_EXISTS`.

### 7.2 `T221`: Read a Task by Page

Example:

```json
{"T":221,"name":"demo","offset":0}
```

`offset` is optional and accepts `0..8192`. The response structure matches `T202`; the `name` field contains the actual file name `demo.mission`. Reads are independent of the gripper profile and task generation stored in the header.

### 7.3 `T222`: Append a Raw JSON Step

Example:

```json
{"T":222,"name":"demo","step":"{\"T\":102,\"base\":0,\"shoulder\":0.2,\"elbow\":1,\"hand\":1.2,\"spd\":600,\"acc\":20}"}
```

`step` is a string containing one complete JSON object and is limited to 768 bytes. Because the outer JSON also needs field names and escaping, the practical step length is smaller. A step command outside the whitelist returns `E_TASK_COMMAND`.

### 7.4 `T223`: Append the Current Measured Pose

Example:

```json
{"T":223,"name":"demo","spd":600,"acc":20}
```

`spd` accepts `0..4096`; `acc` is optional, accepts `0..254`, and defaults to 10. The firmware requires complete feedback from all five servos no more than 150 ms old (clamping minor endpoint overshoot up to `30 ticks`), converts the current pose into a round-trip-safe `T102` radian step, and appends it. Missing, stale, or far-out-of-range feedback returns `E_STALE_STATE`. The saved result is always a four-joint radian target.

### 7.5 `T224`: Append a Delay Step

Example:

```json
{"T":224,"name":"demo","delay":1000}
```

`delay` is in milliseconds and accepts `0..86400000`. The firmware appends the internal step `{"T":111,"cmd":1000}`.

### 7.6 `T225`: Insert a Raw JSON Step

Example:

```json
{"T":225,"name":"demo","stepNum":2,"step":"{\"T\":100}"}
```

`stepNum` accepts `1..256` and identifies a task step without counting the header line. The new step is inserted before the existing `stepNum`.

### 7.7 `T226`: Insert the Current Measured Pose

Example:

```json
{"T":226,"name":"demo","stepNum":2,"spd":600,"acc":20}
```

Inserts a `T102` generated from current fresh feedback before the specified step. `acc` is optional and defaults to 10; other rules match `T223`.

### 7.8 `T227`: Insert a Delay Step

Example:

```json
{"T":227,"name":"demo","stepNum":2,"delay":500}
```

Inserts a delay before the specified step. `delay` accepts `0..86400000` ms.

### 7.9 `T228`: Replace with a Raw JSON Step

Example:

```json
{"T":228,"name":"demo","stepNum":2,"step":"{\"T\":106,\"cmd\":0.6,\"spd\":600,\"acc\":20}"}
```

Replaces an existing step with a whitelisted JSON step. If the target step does not exist, the asynchronous result is `E_RANGE`.

### 7.10 `T229`: Replace with the Current Measured Pose

Example:

```json
{"T":229,"name":"demo","stepNum":2,"spd":600}
```

Replaces an existing step with a `T102` generated from current fresh feedback. Omitted `acc` defaults to 10.

### 7.11 `T230`: Replace with a Delay Step

Example:

```json
{"T":230,"name":"demo","stepNum":2,"delay":1500}
```

Replaces an existing step with a `T111` delay of the specified number of milliseconds.

### 7.12 `T231`: Delete a Task Step

Example:

```json
{"T":231,"name":"demo","stepNum":2}
```

Deletes the specified step without changing the task header. If the target step does not exist, the asynchronous result is `E_RANGE`.

### 7.13 `T111`: Internal Task Delay

Example step inside a task file:

```json
{"T":111,"cmd":1000}
```

`cmd` is a duration in milliseconds and accepts `0..86400000`. This command is allowed only from an executing regular task or boot task; sending it directly over serial or HTTP returns `E_TASK_COMMAND`.

## 8. Task Execution and the Boot Task

After a task starts, the firmware sends `task_started` over serial and reports the final result through `task_done`, `task_stopped`, or `task_failed`. The same state is available in `T1041.task`:

```json
{"name":"demo","phase":2,"step":3,"code":"OK","boot":false}
```

`task_done` means all steps have been submitted; it does not mean that the final motion target has physically been reached.

### 8.1 `T241`: Execute One Step Only

Example:

```json
{"T":241,"name":"demo","stepNum":2}
```

`stepNum` accepts `1..256` and excludes the task header. The firmware still validates the header first, then skips other steps and executes only the selected one. If the step does not exist, the task fails asynchronously with `E_RANGE`.

### 8.2 `T242`: Run a Complete Task

Run twice:

```json
{"T":242,"name":"demo","times":2}
```

Repeat indefinitely:

```json
{"T":242,"name":"demo","times":-1}
```

`times` accepts `1..10000` or `-1`; `0` is invalid. While a task is running, external normal motion and storage edits return `E_BUSY`.

### 8.3 `T243`: Stop Task and Motion

Example:

```json
{"T":243}
```

This command stops the task and jogging, then applies the same hold logic as `T0` and enters stopped state. The task-stop event is reported over serial first. If fresh measured feedback is unavailable, the synchronous response can still be `E_STALE_STATE`. Use `T999` to restore motion.

### 8.4 `T602`: Read the Boot Task

Example:

```json
{"T":602,"offset":0}
```

Reads the fixed file `/boot.mission` with the same paging rules as `T202`. No `name` is required. The boot task executes once automatically after the device completes protected startup and network initialization.

### 8.5 `T603`: Reset the Boot Task

Example:

```json
{"T":603}
```

Asynchronously resets `/boot.mission` to an empty task containing only the current gripper profile, task generation, and metadata header. It completes normally without motion at the next startup.

## 9. Network and Web Control

Network modes:

| Value | Mode |
| --- | --- |
| `0` | Wi-Fi off |
| `1` | AP |
| `2` | STA |
| `3` | AP+STA |

Factory defaults keep the radio, web service, and web control off. The default AP SSID is `Mantis` with password `12345678`. An SSID is 1..32 bytes. A password is either empty for an open network or 8..63 bytes. Protocol responses never echo passwords.

For `T401`, `T402`, `T403`, `T408`, and `T409`, `save:true` stores the entire resulting network configuration as the next boot configuration, including mode, AP/STA parameters, web-service state, and web-control state. This also saves other network settings that were changed only at runtime and had not yet been persisted. Omitting `save`, or setting it to false, changes only the current runtime configuration. `T404` explicitly saves the entire configuration, while `T406` always saves the factory network defaults.

The firmware does not wait for STA association or IP acquisition; query status to determine connection success. Wi-Fi mode changes, AP configuration, and NVS saves are still invoked inside command processing, so the complete configuration operation is not guaranteed to be fully nonblocking and should not be placed in a high-rate control loop.

### 9.1 `T401`: Set Wi-Fi Mode

Example:

```json
{"T":401,"cmd":1,"save":true}
```

`cmd` accepts `0..3`. Changing modes closes the active HTTP client, stops the web service and jogging, and then applies the new radio mode. If the resulting configuration enables the web service, it starts again afterward. A nonempty STA SSID must be configured before entering STA or AP+STA mode.

Except for network queries and `T409`, network configuration commands are serial-only and require the device to be outside startup, task execution, jogging, and storage-edit windows.

### 9.2 `T402`: Set AP Parameters

Example:

```json
{"T":402,"ssid":"Mantis-Lab","password":"12345678","save":true}
```

Sets the current AP SSID and password, then reapplies the current Wi-Fi mode. Use an empty password for an open AP:

```json
{"T":402,"ssid":"Mantis-Open","password":""}
```

### 9.3 `T403`: Set STA Parameters

Example:

```json
{"T":403,"ssid":"Lab-WiFi","password":"abcdefgh","save":true}
```

Sets the router credentials and then reapplies the current mode. Success means connection has started; it does not mean an IP address has already been acquired.

### 9.4 `T404`: Save the Current Network Configuration

Example:

```json
{"T":404}
```

Saves the current mode, AP/STA parameters, web-service switch, and web-control switch to NVS as one configuration. An identical saved value is not written again.

### 9.5 `T405`: Query Network Status

Example:

```json
{"T":405}
```

Returns a `network` object:

```json
{"network":{"mode":1,"boot_mode":1,"web":true,"web_enabled":true,"web_boot":true,"control":false,"control_boot":false,"sta_connected":false,"ap_ssid":"Mantis","sta_ssid":"","ap_ip":"192.168.4.1","sta_ip":"0.0.0.0"},"T":405,"ok":true,"code":"OK"}
```

Field meanings:

| Field | Meaning |
| --- | --- |
| `mode`, `boot_mode` | Current applied mode and NVS boot mode |
| `web` | Whether the web service is currently listening |
| `web_enabled`, `web_boot` | Web switches in the current and boot configurations |
| `control`, `control_boot` | Effective current and configured boot web-motion-control switches |
| `sta_connected` | Whether STA is connected |
| `ap_ssid`, `sta_ssid` | Current SSIDs; passwords are omitted |
| `ap_ip`, `sta_ip` | Current addresses; `0.0.0.0` when unavailable |

This command is available over serial and HTTP.

### 9.6 `T406`: Restore Factory Network Defaults

Example:

```json
{"T":406}
```

Restores, saves, and immediately applies the network defaults: Wi-Fi, the web service, and web control are off, and the AP SSID/password return to `Mantis` / `12345678`. This command does not restart the device or change the gripper profile or task generation.

### 9.7 `T407`: Reload the Saved Network Configuration

Example:

```json
{"T":407}
```

Discards unsaved runtime network changes, reloads the NVS configuration, and applies it.

### 9.8 `T408`: Enable or Disable the Web Service

Enable and save:

```json
{"T":408,"cmd":true,"save":true}
```

Disable:

```json
{"T":408,"cmd":false}
```

`cmd` must be a JSON boolean. Enabling starts the HTTP service only when the current Wi-Fi mode is nonzero. Disabling the web service also clears web control in both the runtime and current configuration, stops jogging, and disconnects the HTTP client.

### 9.9 `T409`: Switch Web Motion Ownership

Give control to the web interface:

```json
{"T":409,"cmd":true,"save":true}
```

Return control from the web interface to serial:

```json
{"T":409,"cmd":false}
```

Enabling requires a running web service, startup state `Ready`, and no active task. Switching stops existing jogging. With web control enabled, normal serial motion and task start return `E_CONTROL_SOURCE`; with web control disabled, normal web motion returns the same error.

This is one of the network configuration commands available over HTTP, allowing the web page to return control explicitly. `save:true` still requires an idle maintenance window.

### 9.10 `T410`: Query Network Status (Alias)

Example:

```json
{"T":410}
```

Behavior and response fields are identical to `T405`. The command is available over serial and HTTP.

## 10. Gripper Configuration and Host Handshake

### 10.1 `T607`: Select and Save a Gripper Profile

Select Gripper-A:

```json
{"T":607,"gripper_profile":"GRIPPER_A_V1"}
```

Select `LEGACY_GRIPPER_V1`:

```json
{"T":607,"gripper_profile":"LEGACY_GRIPPER_V1"}
```

This command is serial-only and requires an idle maintenance window. A successful response includes:

```json
{"stored_gripper_profile":"LEGACY_GRIPPER_V1","restart_required":true,"T":607,"ok":true,"code":"OK"}
```

The saved value takes effect at the next startup; the active mapping does not change immediately. Task-generation advancement first compares the requested profile with `stored_gripper_profile`; if no valid profile is saved, it compares with `active_gripper_profile`. When they differ, the firmware advances the task generation before saving the profile. The response field `restart_required` is calculated separately from whether the requested profile differs from the current active mapping.

For example, when A is active, saving B and then saving A again before restarting advances the task generation twice. The second command can return `restart_required:false`, while the task generation remains at the value after the second advancement. Re-saving the same stored profile does not advance the generation again.

### 10.2 `T608`: Confirm Host Initialization Complete

Example:

```json
{"T":608,"complete":true}
```

This command is serial-only, firmware startup state must be `Ready`, and `complete` must be true. A successful response is:

```json
{"host_init_pending":false,"T":608,"ok":true,"code":"OK"}
```

It clears only a one-time RAM flag, produces no servo motion, writes no NVS data, and can be retried idempotently. If the host restarts while the ESP32 remains running, `T606.host_init_pending` stays false and the host startup pose should not run again.

`T608` does not wait for boot or another task to finish and does not inspect stopped state, control source, or physical arrival. The host chooses when to acknowledge; success means only that the flag was cleared.

Recommended host connection flow:

1. Send `T606`, verify the active gripper profile, and wait for `startup=2`. Handle the startup fault first if it is `startup=3`.
2. Query `T104` and confirm that boot has ended and no other task is active. The firmware enters Ready before network initialization and boot-task start, so `startup=2` does not mean boot is complete. `task.phase=1/2/3` means a task is still active; boot `phase=6/7` means failure or stop and should be handled before proceeding. External motion is rejected while a task is active.
3. Before entering host control, confirm `stopped=false`, `restarting=false`, `storage_busy=false`, and control source `serial`. When control must be returned or normal stopped state cleared, process the corresponding command and query again. A false `host_init_pending` does not replace these state checks.
4. If `host_init_pending=false`, enter normal control without repeating the host startup pose. If it is true, execute one host startup pose or explicitly skip it according to host configuration. When executing it, continue only after the host confirms arrival from valid, fresh feedback.
5. After initialization completes or is explicitly skipped, send `T608`. If the response is lost, query `T606` again to determine whether the acknowledgment took effect.

## 11. Servo Maintenance Commands

Maintenance commands can write servo EEPROM or change the mechanical reference. Support the robot arm, verify IDs and pose, and prepare a power-cycle recovery path before using them. `T501`, `T502`, and `T504` are serial-only.

`T501` and `T502` share a maintenance-window restriction: they return `E_BUSY` while startup is `Pending` or `Running`, a task is active, jogging is active, or an asynchronous storage edit has not finished.

### 11.1 `T501`: Change a Physical Servo ID

Change bus servo ID 1 to ID 15:

```json
{"T":501,"raw":1,"new":15}
```

`raw` is the current ID and `new` is the new ID. Both accept `1..253` and must differ. The firmware first verifies that the current ID responds and the new ID is unused, releases torque on online servos and the target servo, verifies torque release, then writes EEPROM and verifies communication through the new ID.

As soon as torque release begins, the firmware locks startup state (`fault="maintenance"`), requiring a restart before further use even if torque verification or the ID write subsequently fails. A successful response contains `reboot_required:true`. An occupied new ID returns `E_EXISTS`.

### 11.2 `T502`: Set the Current Position as Servo Center

Example:

```json
{"T":502,"id":13}
```

`id` accepts `11..15`. The firmware first verifies that the target servo responds, releases torque on online servos and the target servo, verifies torque release, and invokes servo center calibration. As soon as torque release begins, the firmware locks startup state (`fault="maintenance"`), requiring a restart before further use even if a subsequent step fails. A successful response contains `reboot_required:true`.

### 11.3 `T504`: Bounded Raw Position Command

Example:

```json
{"T":504,"factory":true,"id":13,"raw":2200,"spd":600,"acc":20}
```

| Field | Rule |
| --- | --- |
| `factory` | Must be exactly `true` as explicit confirmation of the maintenance command |
| `id` | `11..15` |
| `raw` | Input accepts `0..4095`, then must also satisfy the mapped limit for that servo |
| `spd`, `acc` | Native values `0..4096`, `0..254` |

The command still passes through normal motion admission, group target mapping, and hard limits; it is not an unrestricted bus write. A target for ID 12 or 13 automatically generates the oppositely paired target for the other shoulder servo. A successful command stops jogging.

### 11.4 `T506`: Inspect Any Bus ID

Example:

```json
{"T":506,"id":13}
```

`id` accepts `1..253` and can locate a servo that is not yet part of the standard 11..15 configuration. Online response example:

```json
{"servo":{"id":13,"online":true,"alarm":0,"position":2047,"speed":0,"load":0,"current_raw":0,"voltage_raw":120,"temperature_c":32,"mode":0,"torque":1,"p":32,"i":0,"d":32},"T":506,"ok":true,"code":"OK"}
```

`alarm` is the servo hardware status alarm bitmask captured from the feedback read (`0` when clear). When offline, `servo.online=false` and the command result is `E_SERVO_COMM`. Startup, a task, jogging, or a storage edit returns `E_BUSY`.

## 12. Diagnostics, Reset, and Restart

### 12.1 `T605`: Set the Structured Diagnostic Level

Disable additional telemetry:

```json
{"T":605,"cmd":0}
```

Emit a diagnostic event every 5 seconds:

```json
{"T":605,"cmd":1}
```

Emit an additional `T1051` every 500 ms:

```json
{"T":605,"cmd":2}
```

The level is not persistent. A level-1 event has this form:

```json
{"event":"diagnostic","product":"Mantis","code":"OK","detail":1234,"ms":20000}
```

Additional telemetry is serial-only and is generated only when sufficient transmit space is available. SDK/ESP-IDF text logs are disabled by the firmware, while ESP32 ROM power-on logs are outside the application protocol. A reconnecting host should synchronize to valid JSON lines.

### 12.2 `T604`: Reset Persistent Configuration and Restart

Reset only network configuration while preserving the gripper profile and tasks:

```json
{"T":604}
```

Preview the impact of a full factory reset:

```json
{"T":604,"factory":true}
```

The preview response does not execute the reset:

```json
{"impact":"reset_network_and_gripper_invalidate_tasks","confirmation_required":true,"T":604,"ok":true,"code":"OK"}
```

Confirm the full factory reset:

```json
{"T":604,"factory":true,"confirm":true}
```

This command is serial-only. The default reset deletes the network NVS configuration and restarts while preserving the gripper profile and task generation. A full reset also clears the saved gripper profile and advances the task generation, isolating previous-generation tasks from the current configuration.

During a full reset, if the active mapping is not `GRIPPER_A_V1`—including an invalid mapping—or the saved profile is `LEGACY_GRIPPER_V1`, the firmware sets a persistent profile-reselection flag; an existing flag remains set. The next startup stays in configuration fault until `T607` successfully selects a profile and the device restarts again. This decision uses only the current active mapping, saved profile, and reselection flag. When the active mapping and saved profile are both `GRIPPER_A_V1` and no reselection flag exists, the device starts with that profile.

A successful executing response contains `restarting:true`. Wi-Fi turns off immediately, and the device restarts after the response drains.

### 12.3 `T600`: Stop and Restart

Example:

```json
{"T":600}
```

The firmware first runs stop/hold logic, then returns:

```json
{"restarting":true,"T":600,"ok":true,"code":"OK"}
```

Restart is scheduled about 500 ms later to allow the response to drain. If the transmit queue remains occupied, the firmware waits at most about another 1000 ms. Feedback errors during the stop phase do not prevent restart.

Once restart is pending, only `T0`, `T104`, `T105`, `T606`, and `T600` are allowed; other commands return `E_BUSY`.

## 13. Startup Protection and Fault Semantics

After power-on, the firmware reads the gripper configuration, waits for 12 V supply when absent (up to `15 s` in `wait 12v` while all five servos are offline and valid bus voltage telemetry is below `6.0 V`), checks communication and overcurrent across all five servos, restores startup torque limits and verifies default PID gains (`P=32, I=0` for arm servos 11–14; `P=16, I=0` for gripper servo 15), establishes protected shoulder holding, homes the elbow, base, shoulder, and gripper (running single-shoulder trimming and follower center calibration when initial shoulder pairing residual exceeds `35 ticks`), and initializes feedback. Serial queries and stop commands remain serviced during startup.

If runtime 12 V power loss is confirmed (valid bus voltage below `6.0 V` with all five servos offline for `200 ms`, or all five servos continuously offline for `1000 ms`), the firmware also latches a fault (`phase="power lost"`).

A startup failure or runtime power-loss latch:

- Enters `startup=3`, sets stopped state, and stops jogging and tasks.
- Makes a best-effort attempt to hold the measured positions of torque-enabled servos without automatically releasing torque.
- Sends a `startup_failed` event.
- Rejects subsequent normal motion and torque enable with `E_STARTUP_LOCKED`.

`fault` / `reason` text:

| Text | Meaning |
| --- | --- |
| `none` | No fault |
| `jam/overcurrent` | Stall or sustained overcurrent |
| `communication` | Servo communication failure, 12 V supply wait timeout (`wait 12v`), failure to restore normal gripper torque limit after the `boot` task (`boot gripper torque`), or runtime 12 V power loss (`power lost`) |
| `move timeout` | Protected homing did not arrive within its deadline |
| `shoulder hold` | Shoulder hold error exceeded its limit |
| `canceled` | Startup was canceled by stop or torque release |
| `raw range` | Startup measurement or target was outside the allowed range |
| `maintenance` | Locked after ID, center, or related maintenance |
| `gripper configuration` | Invalid gripper NVS configuration or profile reselection required |

When communication is disconnected, the hold write itself might not reach the servo, so the protocol cannot guarantee that mechanical motion has physically stopped. Use an independent hardware emergency stop and power-disconnect path wherever people or equipment can be at risk.

## 14. Error Codes

| Code | Meaning and common causes |
| --- | --- |
| `OK` | Command succeeded or an asynchronous operation was accepted |
| `E_JSON` | Invalid JSON syntax, input is not one object, an invalid control byte is present, or data follows the object |
| `E_FRAME_TOO_LONG` | Frame exceeds 768 bytes |
| `E_MISSING_FIELD` | Required field is missing |
| `E_FIELD_TYPE` | Field has the wrong JSON type |
| `E_RANGE` | Numeric value, name, line number, joint target, or configuration combination is out of range |
| `E_UNSUPPORTED` | `T` command is not implemented |
| `E_CONTROL_SOURCE` | Current serial/web motion ownership does not match the command source |
| `E_STARTUP_LOCKED` | Startup protection or a maintenance operation has locked motion |
| `E_NOT_READY` | Startup is incomplete, the web service is not ready, or target cache is unavailable |
| `E_STOPPED` | `T0` or `T243` has set stopped state; use `T999` to resume |
| `E_BUSY` | Conflict with task, jogging, storage, maintenance window, pending restart, or serial transmit capacity |
| `E_SERVO_COMM` | Servo read, write, or acknowledgment failed |
| `E_STALE_STATE` | Measured feedback required for hold, torque enable, or pose capture is missing or stale |
| `E_STORAGE` | LittleFS or NVS read/write failed |
| `E_NOT_FOUND` | File, task, or target object does not exist |
| `E_EXISTS` | Create target or new servo ID already exists |
| `E_CAPACITY` | File, line, response, or fixed capacity was exceeded |
| `E_TASK_COMMAND` | Command source is not permitted or the task step is outside the whitelist |
| `E_TIMEOUT` | Reserved timeout code; regular tasks use explicit `T111` steps for waiting |
| `E_REBOOT_REQUIRED` | Gripper-profile change is pending restart, or task edit/start requires a valid current mechanical configuration |
| `E_TASK_SCHEMA` | Task-header version, gripper profile, or task generation does not match the current device |
| `E_INTERNAL` | Internal failure such as applying a network mode |
| `E_HTTP_FRAME` | HTTP-layer framing or same-origin validation error, separate from JSON command dispatch errors |

Synchronized position writes use one five-servo broadcast packet with no per-servo acknowledgment. A successful motion command means the target passed validation and was handed to the servo library for transmission; it does not mean the servos have reached the target. Confirm measured position through `T105` or `T104`.
