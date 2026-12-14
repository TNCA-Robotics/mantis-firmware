"""Text-only offline upgrade wizard. Hardware operations are kept in Host."""

import errno
import glob
import json
import os
from pathlib import Path
import re
import select
import shutil
import struct
import subprocess
import sys
import time

try:
    import fcntl
    import termios
except ImportError:
    fcntl = None
    termios = None


PROFILES = ("GRIPPER_A_V1", "LEGACY_GRIPPER_V1")


class Cancelled(Exception):
    pass


class PermissionRequired(Exception):
    pass


def port_label(port):
    """Display the short device node; retain the stable by-id path for I/O."""
    resolved = str(Path(port).resolve())
    return resolved if resolved.startswith("/dev/") and "/by-id/" not in resolved else Path(port).name


class Host:
    def __init__(self, root, backend):
        self.root, self.backend = root, backend

    def serial_module(self):
        runtime = str(self.root / "runtime")
        if runtime not in sys.path:
            sys.path.insert(0, runtime)
        import serial
        return serial

    def controllers(self):
        units, unmanaged = [], []
        if shutil.which("systemctl"):
            for unit in ("tnca-mantis.target", "mantis-hardwared.service"):
                result = subprocess.run(["systemctl", "is-active", "--quiet", unit], timeout=5)
                if result.returncode == 0:
                    units.append(unit)
        for entry in Path("/proc").glob("[0-9]*"):
            try:
                argv0 = (entry / "cmdline").read_bytes().split(b"\0")[0].decode(errors="replace")
                if Path(argv0).name != "mantis-hardwared":
                    continue
                groups = (entry / "cgroup").read_text()
                # Only a system service owning this exact daemon may be stopped.
                matches = re.findall(r"/system.slice/([^/\n]+\.service)(?:/|$)", groups, re.MULTILINE)
                if matches and shutil.which("systemctl"):
                    units.extend(matches)
                else:
                    unmanaged.append((int(entry.name), "mantis-hardwared"))
            except (OSError, UnicodeError):
                continue
        return list(dict.fromkeys(units)), unmanaged

    def service(self, action, unit):
        command = ["systemctl", action, unit]
        if os.geteuid() != 0:
            command.insert(0, "sudo")
        subprocess.run(command, check=True)

    def ports(self):
        self.serial_module()
        from serial.tools import list_ports
        details = {str(Path(p.device).resolve()): p for p in list_ports.comports()}
        paths = sorted(glob.glob("/dev/serial/by-id/*"))
        paths += sorted(set(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")))
        found = {}
        for path in paths:
            device = str(Path(path).resolve())
            if not Path(path).exists() or device in found:
                continue
            info = details.get(device)
            description = getattr(info, "description", "") or Path(path).name
            cp210 = getattr(info, "vid", None) == 0x10C4 or "cp210" in (path + description).lower()
            found[device] = (path, description, cp210)
        return sorted(found.values(), key=lambda p: (not p[2], p[0]))

    def permission(self, port):
        if os.access(port, os.R_OK | os.W_OK):
            return None
        import grp
        info = Path(port).stat()
        return grp.getgrgid(info.st_gid).gr_name, oct(info.st_mode & 0o777)

    def occupants(self, port):
        pids = set()
        if shutil.which("fuser"):
            result = subprocess.run(["fuser", str(Path(port).resolve())], capture_output=True, text=True, timeout=5)
            if result.returncode not in (0, 1):
                raise OSError("fuser could not inspect the serial port")
            pids.update(int(pid) for pid in result.stdout.split() if pid.isdigit())
        else:
            target = Path(port).resolve()
            for entry in Path("/proc").glob("[0-9]*/fd/*"):
                try:
                    if entry.resolve() == target:
                        pids.add(int(entry.parts[2]))
                except OSError:
                    continue
        result = []
        for pid in sorted(pids - {os.getpid()}):
            try:
                name = Path("/proc/{}/comm".format(pid)).read_text().strip()
            except OSError:
                name = "?"
            result.append((pid, name))
        return result

    def query(self, port, command, timeout=2.0):
        # 在单次 TIOCMBIC 中原子清除 DTR|RTS 并关闭 HUPCL，避免 pyserial 分步拉低触发 ESP32 硬件复位。
        if timeout <= 0:
            return None
        if (fcntl is None or termios is None or not hasattr(os, "O_NOCTTY")
                or not all(hasattr(termios, name) for name in ("TIOCMBIC", "TIOCM_DTR", "TIOCM_RTS"))):
            raise OSError(errno.ENOSYS, "Serial query requires Linux fcntl and termios")
        deadline = time.monotonic() + timeout
        with self.backend.locked_device(port):
            exclusive = False
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC)
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                attrs = termios.tcgetattr(fd)
                attrs[0] &= ~(
                    termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
                    | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON
                    | getattr(termios, "IXOFF", 0) | getattr(termios, "IXANY", 0)
                )
                attrs[1] &= ~termios.OPOST
                attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.HUPCL)
                if hasattr(termios, "CRTSCTS"):
                    attrs[2] &= ~termios.CRTSCTS
                attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
                attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
                attrs[4] = termios.B115200
                attrs[5] = termios.B115200
                attrs[6][termios.VMIN] = 0
                attrs[6][termios.VTIME] = 0
                termios.tcsetattr(fd, termios.TCSANOW, attrs)
                bits = struct.pack("i", termios.TIOCM_DTR | termios.TIOCM_RTS)
                try:
                    fcntl.ioctl(fd, termios.TIOCMBIC, bits)
                except OSError as error:
                    if error.errno not in (errno.ENOTTY, errno.EINVAL):
                        raise
                if hasattr(termios, "TIOCEXCL") and hasattr(termios, "TIOCNXCL"):
                    try:
                        fcntl.ioctl(fd, termios.TIOCEXCL)
                        exclusive = True
                    except OSError as error:
                        if error.errno not in (errno.ENOTTY, errno.EINVAL):
                            raise
                termios.tcflush(fd, termios.TCIFLUSH)
                payload = (json.dumps(command) + "\n").encode("ascii")
                sent = 0
                while sent < len(payload):
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        return None
                    if not select.select([], [fd], [], min(0.1, remaining))[1]:
                        continue
                    if time.monotonic() >= deadline:
                        return None
                    try:
                        written = os.write(fd, payload[sent:])
                    except BlockingIOError:
                        continue
                    if written <= 0:
                        return None
                    sent += written
                pending = b""
                discarding = False
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        return None
                    if not select.select([fd], [], [], min(0.1, remaining))[0]:
                        continue
                    if time.monotonic() >= deadline:
                        return None
                    try:
                        chunk = os.read(fd, 4096)
                    except BlockingIOError:
                        continue
                    if not chunk:
                        return None
                    pending += chunk
                    while b"\n" in pending:
                        line, pending = pending.split(b"\n", 1)
                        if discarding or len(line) > 8192:
                            discarding = False
                            continue
                        try:
                            answer = json.loads(line)
                        except (ValueError, UnicodeError):
                            continue
                        expected = 1051 if command["T"] == 105 else command["T"]
                        if not isinstance(answer, dict) or answer.get("T") != expected:
                            continue
                        if command["T"] == 606 and not (answer.get("product") == "Mantis" and "firmware" in answer):
                            continue
                        if command["T"] == 607 and "ok" not in answer:
                            continue
                        if command["T"] == 105 and "on" not in answer:
                            continue
                        return answer
                    if len(pending) > 8192:
                        pending = b""
                        discarding = True
            except getattr(termios, "error", ()) as error:
                # Some Python builds expose terminal configuration errors separately from OSError.
                raise OSError(*error.args) from error
            finally:
                try:
                    if exclusive:
                        fcntl.ioctl(fd, termios.TIOCNXCL)
                except OSError:
                    pass
                finally:
                    os.close(fd)

    def hard_reset(self, port):
        serial = self.serial_module()
        with self.backend.locked_device(port):
            connection = serial.Serial(port=None, baudrate=115200, timeout=0.1, exclusive=True)
            connection.dtr = False
            connection.rts = False
            connection.port = port
            try:
                connection.open()
                # Pulse EN via RTS with GPIO0 high (DTR deasserted) to boot from flash.
                connection.dtr = False
                connection.rts = True
                time.sleep(0.1)
                connection.rts = False
            finally:
                connection.close()


class Wizard:
    def __init__(self, root, backend, host=None, read=input, write=print):
        self.root, self.backend = root, backend
        self.host = host or Host(root, backend)
        self.read, self.write = read, write
        self.lang = "zh"
        self.stopped = []
        self.flashed = False
        self.accepted = False
        self.pending_restart = False

    def text(self, zh, en):
        return zh if self.lang == "zh" else en

    def say(self, zh, en):
        self.write(self.text(zh, en))

    def ask(self, zh, en):
        self.write("")
        answer = self.read(self.text(zh, en) + " ").strip().lower()
        self.write("")
        return answer

    def section(self, zh, en):
        self.say("\n── {} ──".format(zh), "\n── {} ──".format(en))

    def yes(self, zh, en, default=True):
        suffix = " [Y/n]" if default else " [y/N]"
        while True:
            answer = self.ask(zh + suffix, en + suffix)
            if not answer:
                return default
            if answer in ("y", "yes"):
                return True
            if answer in ("n", "no"):
                return False
            self.say("请输入 y 或 n，或直接回车。", "Enter y or n, or press Enter for the default.")

    def choose(self, zh, en, count, default=1):
        while True:
            answer = self.ask(zh, en) or str(default)
            if answer.isdigit() and 1 <= int(answer) <= count:
                return int(answer)
            self.say("请输入列表中的编号。", "Enter a number from the list.")

    def retry(self, zh, en):
        while True:
            answer = self.ask(zh + " [Enter/q]", en + " [Enter/q]")
            if answer == "q":
                raise Cancelled()
            if not answer:
                return
            self.say("按回车继续，或输入 q 退出。", "Press Enter to continue, or q to quit.")

    def stop_services(self):
        units, processes = self.host.controllers()
        if units:
            self.section("暂停机械臂控制", "Pause arm control")
            self.say("升级前需要暂停以下服务：", "Pause these services before upgrading:")
            for unit in units:
                self.write("  " + unit)
            self.say("可能需要输入登录密码。升级结束后可选择恢复。", "You may be asked for your login password. You can restore these services afterward.")
            if not self.yes("现在暂停？", "Pause now?"):
                raise Cancelled()
            for unit in units:
                self.host.service("stop", unit)
                self.stopped.append(unit)
        while True:
            active, processes = self.host.controllers()
            if not active and not processes:
                break
            self.say("控制程序仍在运行，请手动停止：", "Controllers are still running. Stop them manually:")
            for unit in active:
                self.write("  " + unit)
            for pid, name in processes:
                self.write("  {} (PID {})".format(name, pid))
            self.retry("关闭后按回车重新检测", "Press Enter to check again after stopping them")

    def permission_help(self, port):
        details = self.host.permission(port)
        if not details:
            return True
        group, _ = details
        self.section("需要串口权限", "Serial permission required")
        self.say("当前账号无法访问 {}。".format(port_label(port)), "Your account cannot access {}.".format(port_label(port)))
        if group == "dialout":
            self.say("请先执行：", "Run this command first:")
            self.write('\n  sudo usermod -aG dialout "$USER"\n')
            self.say("然后重新登录 SSH 使权限生效，再运行 ./flash.sh。",
                     "Then log out and back in to SSH for the new group permission to take effect, and run ./flash.sh again.")
        else:
            self.say("请联系管理员授予该串口的读写权限（设备所属组：{}）。".format(group),
                     "Ask your administrator for read/write access to this port (device group: {}).".format(group))
        return False

    def select_port(self):
        self.section("连接设备", "Connect the device")
        while True:
            ports = self.host.ports()
            if not ports:
                self.retry("未发现串口。请检查 USB 数据线与 USB 供电，插好后按回车重新扫描", "No serial devices found. Check the USB data cable and USB power, then press Enter to rescan")
                continue
            for number, (port, description, cp210) in enumerate(ports, 1):
                name = "CP210x USB" if cp210 else description
                default = self.text("（默认）", " (default)") if number == 1 else ""
                self.write("[{}] {}{}\n    {}".format(number, name, default, port_label(port)))
            if len(ports) == 1:
                if not self.yes("使用此串口？", "Use this serial port?"):
                    self.retry("更换设备后按回车重新扫描", "Change the device and press Enter to rescan")
                    continue
                selected = 0
            else:
                selected = self.choose("选择串口 [1]：", "Select a serial port [1]:", len(ports)) - 1
            port = ports[selected][0]
            if not self.permission_help(port):
                raise PermissionRequired()
            return port

    def wait_free(self, port):
        while True:
            occupants = self.host.occupants(port)
            if not occupants:
                return
            self.say("串口被以下进程占用：", "The serial port is in use by:")
            for pid, name in occupants:
                self.write("  {} (PID {})".format(name, pid))
            self.retry("请关闭这些进程后按回车重试", "Close these processes, then press Enter to retry")

    def wait_or_skip(self, zh, en):
        while True:
            answer = self.ask(zh, en)
            if answer == "s":
                return False
            if not answer:
                return True
            self.say("按回车继续，或输入 s 跳过。", "Press Enter to continue, or s to skip.")

    def query(self, port, command):
        try:
            return self.host.query(port, command)
        except (OSError, ValueError) as error:
            self.say("串口查询未完成：", "Serial query did not complete:")
            self.write(error_message(error, self.lang))
            return None

    def trigger_reset(self, port):
        self.wait_free(port)
        self.say("正在通过串口复位控制板…", "Resetting the controller board over serial…")
        try:
            self.host.hard_reset(port)
        except (OSError, ValueError) as error:
            self.say("自动复位未完成：", "Automatic reset did not complete:")
            self.write(error_message(error, self.lang))
            self.say("请按 RESET 或重新上电，等待机械臂完成归位。", "Press RESET or power-cycle the board, then wait for the arm to finish homing.")
            return
        self.say("已发送复位信号，等待机械臂完成归位。", "Reset signal sent. Wait for the arm to finish homing.")

    def check_device(self, port, target):
        self.wait_free(port)
        info = self.query(port, {"T": 606}) or {}
        status = self.query(port, {"T": 105}) or {}
        version_ok = info.get("firmware") == target
        ready = info.get("startup") == 2
        online = status.get("on") == 31 and status.get("v", 1) == 1
        for zh, en, passed, value in (
            ("固件版本", "Firmware version", version_ok, info.get("firmware", "?")),
            ("启动就绪", "Startup ready", ready, info.get("startup", "?")),
            ("5 颗舵机全部在线", "All 5 servos online", online, status.get("on", "?")),
        ):
            self.write("{}: {} ({})".format(self.text(zh, en), self.text("通过", "PASS") if passed else self.text("未通过", "FAIL"), value))
        if not ready or not online:
            self.say("启动或舵机检查未通过：请检查 12V 舵机供电及接线后重新上电；仍失败时查看 T104 诊断。",
                     "Startup or servo checks failed. Check the 12 V servo supply and wiring, then power-cycle. If the problem persists, inspect T104 diagnostics.")
        return info, status, version_ok, ready, online

    def progress(self, stage):
        messages = {
            "connect": ("[1/4] 正在连接 ESP32 下载模式…", "[1/4] Connecting to ESP32 download mode…"),
            "read": ("[2/4] 正在读取现有引导程序和分区表…", "[2/4] Reading the installed bootloader and partition table…"),
            "write": ("[3/4] 正在写入固件…", "[3/4] Writing firmware…"),
            "verify": ("[4/4] 正在读回校验…", "[4/4] Verifying flashed data…"),
            "done": ("刷写与读回校验成功。", "Flashing and verification succeeded."),
        }
        self.say(*messages[stage])

    def acceptance(self, port, target, manual=False):
        self.section("启动并检查", "Start and check")
        if manual:
            self.say("1. 确认机械臂周围无障碍。\n2. 打开 12V 主控板供电，按 RESET 或重新上电。\n3. 等待机械臂完成归位。",
                     "1. Clear the area around the arm.\n2. Turn on 12 V controller power, then press RESET or power-cycle.\n3. Wait for the arm to finish homing.")
        else:
            self.say("1. 确认机械臂周围无障碍。\n2. 打开 12V 主控板供电。",
                     "1. Clear the area around the arm.\n2. Turn on 12 V controller power.")
            if not self.wait_or_skip("准备好后按回车自动启动固件，或输入 s 跳过 [Enter/s]：",
                                     "When ready, press Enter to start the firmware, or s to skip [Enter/s]:"):
                self.say("已跳过验收。", "Acceptance checks skipped.")
                return
            self.trigger_reset(port)
        if not self.wait_or_skip("归位完成后按回车开始自动验收，或输入 s 跳过 [Enter/s]：",
                                 "After homing, press Enter for acceptance checks, or s to skip [Enter/s]:"):
            self.say("已跳过验收。", "Acceptance checks skipped.")
            return
        info, _, version_ok, ready, online = self.check_device(port, target)
        profile = info.get("active_gripper_profile")
        self.say("当前夹爪型号：{}".format(profile or "未知"), "Active gripper profile: {}".format(profile or "unknown"))
        self.accepted = version_ok and ready and online and profile in PROFILES and not info.get("restart_required", False)
        if info.get("restart_required"):
            self.pending_restart = True
            self.say("设备报告有配置等待重启生效。", "The device reports a configuration change pending restart.")
        if not info:
            return
        matches = profile in PROFILES and self.yes("当前夹爪型号为 {}，是否与你的机械臂一致？".format(profile),
                                                 "The active gripper profile is {}. Does it match your arm?".format(profile))
        if not matches:
            self.accepted = False
            self.write("[1] GRIPPER_A_V1\n[2] LEGACY_GRIPPER_V1")
            selected = PROFILES[self.choose("选择实际夹爪型号 [1]：", "Select the installed gripper model [1]:", 2) - 1]
            self.say("切换型号会使旧任务失效。", "Changing the gripper model invalidates existing tasks.")
            if not self.yes("保存型号 {}？".format(selected), "Save gripper profile {}?".format(selected)):
                return
            response = self.query(port, {"T": 607, "gripper_profile": selected})
            if not response or response.get("ok") is not True or response.get("stored_gripper_profile") != selected:
                self.say("未确认夹爪型号保存成功，请检查设备响应：", "The gripper setting was not confirmed. Check the device response:")
                self.write(str(response))
                return
            self.pending_restart = response.get("restart_required") is True
            if self.pending_restart:
                if manual:
                    self.say("夹爪型号已保存。请重新上电，归位后核对生效型号再使用机械臂。",
                             "Gripper profile saved. Power-cycle the board, allow homing, and verify the active profile before using the arm.")
                    return
                self.say("夹爪型号已保存，需要重启生效。", "Gripper profile saved; a restart is required for it to take effect.")
                if not self.wait_or_skip("确认周围无障碍后按回车自动复位控制板，或输入 s 跳过 [Enter/s]：",
                                         "Confirm the area is clear and press Enter to reset the board, or s to skip [Enter/s]:"):
                    return
                self.trigger_reset(port)
                if not self.wait_or_skip("归位完成后按回车复验，或输入 s 跳过 [Enter/s]：",
                                         "After homing, press Enter to re-verify, or s to skip [Enter/s]:"):
                    return
                info, _, version_ok, ready, online = self.check_device(port, target)
                profile = info.get("active_gripper_profile")
                self.say("当前夹爪型号：{}".format(profile or "未知"), "Active gripper profile: {}".format(profile or "unknown"))
                self.pending_restart = bool(info.get("restart_required", False)) or profile != selected
                self.accepted = version_ok and ready and online and profile == selected and not self.pending_restart
            else:
                self.accepted = version_ok and ready and online and profile == selected
                self.say("夹爪型号已保存。", "Gripper profile saved.")

    def restore(self):
        if not self.stopped:
            return
        self.section("恢复机械臂控制", "Restore arm control")
        if not self.accepted:
            self.say("验收尚未通过或仍需重启；恢复控制服务可能发送控制指令，请先确认设备可安全使用。", "Acceptance is incomplete or a restart is pending. Restored controllers may send commands; ensure the device is safe to use first.")
        if self.yes("是否现在恢复向导暂停的控制服务？", "Restart the control services paused by this wizard now?"):
            for unit in reversed(self.stopped[:]):
                self.host.service("start", unit)
                self.stopped.remove(unit)
            self.say("控制服务已恢复。", "Control services restored.")

    def run(self):
        code = 0
        try:
            self.write("[1] 中文（默认）  [2] English")
            self.lang = "en" if self.choose("选择语言 / Select language [1]：", "", 2) == 2 else "zh"
            if not sys.platform.startswith("linux"):
                self.say("此向导需要在 Linux 上运行。", "This wizard requires Linux.")
                return 1
            self.say("正在校验本地发布包…", "Checking the local release package…")
            manifest, _ = self.backend.load_release(self.root)
            self.backend.check_runtime(self.root, capture=True)
            target = manifest["version"]
            self.say("校验通过。目标版本：v{}\n适用主板：ESP32，Flash 至少 4MB\n固件分区：4MB / Huge APP".format(target),
                     "Package verified. Target version: v{}\nBoard: ESP32 with at least 4MB flash\nFirmware layout: 4MB / Huge APP".format(target))
            self.section("升级前准备", "Before upgrading")
            self.say("- 卸下负载，关闭主控板电源。\n- 留出关节和夹爪的归位空间。\n- 保持 USB 连接。\n\n注意：启动固件后，机械臂会自动归位。",
                     "- Remove the load and turn off the main control-board power.\n- Clear space for joint and gripper homing.\n- Keep USB connected.\n\nThe arm will home automatically once the firmware starts.")
            if not self.yes("已完成安全准备，继续？", "Safety preparation complete; continue?"):
                raise Cancelled()
            port = self.select_port()
            self.stop_services()
            self.wait_free(port)
            self.section("固件信息", "Firmware information")
            self.say("正在预读当前固件信息…", "Reading the currently running firmware…")
            info = self.query(port, {"T": 606})
            current = info.get("firmware", "?") if info else "?"
            if info:
                self.say("版本：{} → {}\n夹爪：{}".format(current, target, info.get("active_gripper_profile", "未知")),
                         "Version: {} → {}\nGripper: {}".format(current, target, info.get("active_gripper_profile", "unknown")))
                if current == target and not self.yes("当前已是目标版本，仍要重新刷写？", "The target version is already installed. Reflash anyway?", False):
                    raise Cancelled()
            else:
                self.say("未读取到当前固件信息，可以继续刷写。",
                         "No running firmware information received; you can continue flashing.")
            self.section("选择升级方式", "Choose an upgrade mode")
            self.say("[1] 正常升级（默认）\n    仅更新程序，保留配置和任务。\n\n[2] 完整安装\n    写入引导、分区表、启动数据和程序。原分区布局不同时，旧配置和任务可能丢失。",
                     "[1] Normal update (default)\n    Update the application and keep settings and tasks.\n\n[2] Full installation\n    Write the bootloader, partition table, boot data and application. Changing the partition layout can cause loss of existing settings and tasks.")
            mode = "update" if self.choose("选择刷写模式 [1]：", "Select flashing mode [1]:", 2) == 1 else "install"
            self.section("确认升级", "Confirm the upgrade")
            mode_zh = "正常升级" if mode == "update" else "完整安装"
            mode_en = "Normal update" if mode == "update" else "Full installation"
            self.say("串口：{}\n版本：{} → {}\n模式：{}".format(port_label(port), current, target, mode_zh),
                     "Port: {}\nVersion: {} → {}\nMode: {}".format(port_label(port), current, target, mode_en))
            if mode == "install":
                self.say("完整安装将写入本包的分区表。原配置和任务可能丢失。",
                         "Full installation will write this package's partition table. Existing settings and tasks may be lost.")
            else:
                self.say("正常升级将保留配置和任务。", "Normal update preserves settings and tasks.")
            if not self.yes("确认开始刷写？", "Start flashing?", default=(mode == "update")):
                raise Cancelled()
            manual = False
            while True:
                self.wait_free(port)
                try:
                    self.backend.flash(self.root, port, 460800, mode, manual, progress=self.progress, reset=False)
                    break
                except self.backend.DownloadModeError:
                    self.say("未能进入下载模式，请手动操作：\n1. 按住 BOOT。\n2. 短按并释放 RESET。\n3. 松开 BOOT。",
                             "Could not enter download mode. Follow these steps:\n1. Hold BOOT.\n2. Press and release RESET.\n3. Release BOOT.")
                    self.retry("操作完成后按回车，以手动下载模式重试", "Press Enter to retry in manual download mode")
                    manual = True
            self.flashed = True
            self.acceptance(port, target, manual=manual)
            self.restore()
            self.section("升级结果", "Upgrade result")
            if self.accepted:
                self.say("升级完成，自动验收通过，夹爪型号已确认。", "Upgrade complete. Acceptance passed and the gripper model is confirmed.")
            elif self.pending_restart:
                self.say("固件刷写完成；夹爪配置等待再次重启和验收。", "Firmware flashing complete; gripper configuration still requires a restart and acceptance checks.")
            else:
                self.say("固件刷写完成；验收未完成或未通过，请完成检查后使用。", "Firmware flashing complete; acceptance was skipped or did not pass. Complete the checks before use.")
        except PermissionRequired:
            code = 1
        except (Cancelled, EOFError):
            self.say("已取消向导。", "Wizard cancelled.")
        except KeyboardInterrupt:
            self.say("操作已中断，请检查设备状态后再继续。", "Operation interrupted. Check the device state before continuing.")
            code = 130
        except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as error:
            self.say("操作未完成：", "Operation did not complete:")
            self.write(error_message(error, self.lang))
            code = 1
        finally:
            if self.stopped:
                self.say("以下服务仍保持停止，设备安全就绪后可手动恢复：", "These services remain stopped. Restore them manually once the device is safe:")
                for unit in self.stopped:
                    self.write("  sudo systemctl start " + unit)
        return code


def error_message(error, language):
    """Translate flash.py validation errors for the English wizard UI."""
    if language == "zh":
        return str(error)
    message = getattr(error, "stdout", None) or str(error)
    for chinese, english in ERROR_TRANSLATIONS:
        message = message.replace(chinese, english)
    return message


ERROR_TRANSLATIONS = (
    ("离线刷写依赖无法加载，请重新解压完整发布包：", "Cannot load offline dependencies; extract the complete release again: "),
    ("不是有效的 ESP32 应用或引导镜像", "is not a valid ESP32 application or bootloader image"),
    ("的目标必须为 ESP32、4MB Flash", "must target ESP32 with 4MB flash"),
    ("的段头不完整", "has an incomplete segment header"),
    ("的段内容不完整", "has incomplete segment data"),
    ("的镜像校验失败", "failed image checksum verification"),
    ("的镜像 SHA256 校验失败", "failed image SHA256 verification"),
    ("的镜像摘要标记无效", "has an invalid image digest flag"),
    ("含有额外数据，请使用单独导出的镜像", "contains extra data; use a separately exported image"),
    ("分区表长度无效", "Invalid partition table length"),
    ("分区摘要头无效", "Invalid partition digest header"),
    ("分区表摘要校验失败", "Partition table digest verification failed"),
    ("分区表尾部无效", "Invalid partition table padding"),
    ("分区表条目无效", "Invalid partition table entry"),
    ("分区表缺少摘要", "Partition table digest is missing"),
    ("请选择 ESP32 Core 3.0.7 的 Huge APP (3MB No OTA/1MB SPIFFS) 分区", "Use the ESP32 Core 3.0.7 Huge APP (3MB No OTA/1MB SPIFFS) partition scheme"),
    ("固件版本格式无效", "Invalid firmware version format"),
    ("发布包必须包含四个指定的固件文件", "The release must contain the four required firmware files"),
    ("大小超出对应分区", "size exceeds its flash area"),
    ("必须为 8192 字节", "must be 8192 bytes"),
    ("应用镜像中未找到版本", "Application image does not contain version"),
    ("，请重新编译导出", "; rebuild and export the firmware"),
    ("发布包型号或格式不受支持", "Unsupported release product or format"),
    ("发布包与刷写工具版本不匹配", "Release and flasher versions do not match"),
    ("固件文件清单无效", "Invalid firmware manifest"),
    ("的烧录地址无效", "has an invalid flash address"),
    ("必须是发布包中的普通文件", "must be a regular file in the release"),
    ("完整性校验失败，请重新下载发布包", "integrity check failed; download the release again"),
    ("发布包缺少离线刷写依赖，请重新下载完整发布包", "Offline dependencies are missing; download the complete release again"),
    ("离线依赖文件路径无效", "Invalid offline dependency path"),
    ("离线依赖", "Offline dependency"),
    ("缺失或不是普通文件", "is missing or is not a regular file"),
    ("完整性校验失败", "integrity check failed"),
    ("板上引导程序和分区表读取不完整", "Incomplete bootloader and partition table read"),
    ("板上分区与本包不一致，正常升级已停止。如需重新写入本包分区布局，可改用完整安装（原配置和任务可能丢失）。", "The partition layout differs from this release. Normal update stopped. To write this release's partition layout, select full installation (existing settings and tasks may be lost)."),
    ("板上引导程序与本包不一致；核对设备后可使用 --mode install 更新引导程序", "Installed bootloader differs from this release; verify the device and select full installation to update it"),
    ("串口必须是字符设备", "The serial port must be a character device"),
    ("串口读写权限不足，请检查 dialout 用户组并重新登录", "Serial access denied; check dialout membership and log in again"),
    ("同一设备已有刷写任务", "Another flashing session is using this device"),
    ("串口正在使用，请先停止控制服务和串口监视器", "Serial port is busy; stop controllers and serial monitors first"),
    ("无法检查串口占用，请检查 fuser 的运行权限", "Cannot inspect serial port usage; check fuser permissions"),
    ("无法确认 Flash 容量，已停止刷写", "Cannot determine flash capacity; flashing stopped"),
    ("目标板卡的 Flash 容量不足，至少需要 4MB", "The target flash capacity is too small; at least 4MB is required"),
)
