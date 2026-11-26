# Mantis v@VERSION@ Offline Firmware Upgrade Guide

English | [中文](使用说明.md)

This guide covers offline USB-serial firmware upgrades for a Mantis robot arm already installed on a **Lite3 robot dog** or an **Ubuntu host**.

## 1. Scope and Requirements

- **Target hardware**: Mantis arm controller board (ESP32-WROOM-32, flash ≥ 4 MB; compiled for the 4 MB / Huge APP partition layout and compatible with 8 MB / 16 MB boards).
- **Host environment**: Linux (`x86_64` or `ARM64`) with Bash and Python 3.8 or later.
- **Fully offline**: All required Python flashing dependencies are bundled in this archive for offline use.

## 2. Preparation Before Flashing

Complete the following checks before starting:

1. **Safety and clearance**: Remove any end-effector payload and clear space for all joints and the gripper to home automatically.
2. **Power and cabling**: Turn off the arm controller board power (disconnect 12 V servo power) while **keeping the USB data cable connected to the host**.
3. **Serial port permission (first time for the current account)**: If the account lacks access to `/dev/ttyUSB*`, add it to the `dialout` group, then **log out and back in** for the group change to take effect:

   ```bash
   sudo usermod -aG dialout "$USER"
   ```

## 3. Standard Upgrade Workflow (Interactive Wizard, Recommended)

### Step 1: Extract and Launch the Wizard

```bash
tar -xzf mantis-firmware-v@VERSION@-linux.tar.gz
cd mantis-firmware-v@VERSION@-linux
./flash.sh
```

### Step 2: Follow the On-Screen Prompts to Flash

The wizard supports both Chinese and English. Pressing Enter accepts the displayed default at each prompt:

1. **Archive verification**: Automatically verifies SHA-256 checksums for firmware images and bundled dependencies.
2. **Safety confirmation and port selection**: Confirms power-off and clearance, selects the arm's USB serial port, and checks permissions.
3. **Pause occupying services**: If `tnca-mantis.target` or `mantis-hardwared.service` is active on the host, the wizard offers to pause it (`sudo` password may be requested) and can restore it afterward.
4. **Review version and choose flashing mode**:

   | Mode | When to Use | What Is Written | Settings & Task Storage |
   | --- | --- | --- | --- |
   | **Normal update (default, recommended)** | Routine firmware upgrade | Application only (`app.bin`) | Preserves NVS gripper/network config and LittleFS tasks |
   | **Full installation** | Initial installation, changing the partition layout, or bootloader repair | Bootloader, the package's Huge APP partition table, boot data and application | Changing the partition layout can cause loss of existing settings and tasks |

5. **Flash and readback verification**: Wait until flashing and verification complete.

### Step 3: Start Firmware and Run Automatic Acceptance

1. Confirm the workspace around the arm is clear and turn on 12 V controller board power.
2. Press Enter in the terminal to reset the board over serial and start the firmware; wait for the arm to finish automatic homing.
3. Press Enter again to run read-only acceptance checks: firmware version `@VERSION@`, startup status (`startup: 2`), all 5 servos online (`on: 31`), and active gripper profile.
4. If the active gripper profile does not match the installed hardware, follow the wizard prompt to save the correct model, reset over serial, and re-verify.
5. Choose whether to restart the previously paused control services and review the final summary.

> **Note**: Consider the arm ready only after the wizard reports that acceptance checks passed. If checks were skipped or failed, inspect 12 V power and cabling before operating the arm.

## 4. Common Issues

- **Automatic download mode entry fails**: Enter download mode manually in three steps:
  1. Press and hold the `BOOT` button on the controller board;
  2. Briefly press and release the `RESET` button;
  3. Release the `BOOT` button, then continue in the terminal.
- **Serial port held by an unknown process**: Close the holding process and retry.
- **Reflashing the same version defaults to No**: Enter `y` explicitly at the confirmation prompt if reflashing the identical version is intended.
- **Old tasks invalidated after changing gripper model**: Switching the gripper profile increments the task generation, invalidates old `.mission` files, and requires a restart as prompted.
- **Partition mismatch during normal update**: To write this release's partition layout, restart the wizard and select full installation; back up any existing data first.
- **Power lost during full installation**: Restore stable power and repeat the full installation. Wait for readback verification to pass before starting the board as prompted.

## 5. Advanced: Non-Interactive CLI Usage (Automation)

Passing arguments to `./flash.sh` runs in non-interactive mode for scripting. Stop any controller service holding the serial port beforehand. By default, flashing and readback verification finish with a hardware reset via RTS to boot the firmware (pass `--no-reset` to stay in download mode). Replace `/dev/ttyUSB0` with the actual port:

```bash
./flash.sh --check                              # Verify archive files and SHA-256 manifest
./flash.sh --setup                              # Offline runtime self-check
./flash.sh --port /dev/ttyUSB0                  # Normal update (default)
./flash.sh --port /dev/ttyUSB0 --mode install   # Full installation
./flash.sh --port /dev/ttyUSB0 --no-reset       # Stay in download mode after flashing
./flash.sh --port /dev/ttyUSB0 --manual-boot    # Flash after manual BOOT/RESET download mode
./flash.sh --port /dev/ttyUSB0 --baud 115200    # Lower baud rate for noisy serial links
```

**Manual serial acceptance**: Send `{"T":606}` and `{"T":105}` at `115200 8N1` with `LF` line endings. Verify firmware version `@VERSION@`, `startup: 2`, `on: 31`, and a matching `active_gripper_profile`. If startup or servo checks fail, inspect the 12 V supply and wiring before power-cycling.

## 6. Licenses

Project licensing is specified in `LICENSE` (`AGPL-3.0-or-later`). Bundled third-party source archives and licenses are in `third-party/`, and runtime modules are in `runtime/`. Distributors must provide access to the corresponding version of the project source code.
