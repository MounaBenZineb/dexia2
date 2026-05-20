#!/usr/bin/env python3
"""Bridge /joint_command (and optionally /joint_states) -> Arduino serial (bras.ino protocol)."""

from __future__ import annotations

import math
import re
import threading
import time
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from control_msgs.msg import JointTrajectoryControllerState

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    serial = None  # type: ignore

from moveit_bridge.dexia_servo_mapping import (
    GRIPPER_CLOSE_DEG,
    GRIPPER_OPEN_DEG,
    JOINT_ORDER,
    JOINT_TO_SERVO,
    joint3_hardware_servo_targets,
    joint_to_deg,
)

SERVO_TO_JOINT = {v: k for k, v in JOINT_TO_SERVO.items()}

LINE_RE = re.compile(r"^\s*(\d+)\s+([\d.]+)\s*$")
JOINT_NAMES = list(JOINT_ORDER)
ARM_JOINTS = [j for j in JOINT_NAMES if j != "joint_7_left"]


class ArduinoBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("arduino_bridge")

        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("baudrate", 9600)
        self.declare_parameter("serial_timeout", 2.0)
        self.declare_parameter("default_speed", 50)
        self.declare_parameter("auto_mode", True)
        self.declare_parameter("dry_run", False)
        self.declare_parameter("command_source", "joint_command")
        self.declare_parameter("joint_command_topic", "/joint_command")
        self.declare_parameter("send_period_sec", 0.25)
        # Ne pas re-lisser ici (déjà fait en téléop) : deadband + pas max à l'envoi série seulement.
        self.declare_parameter("deadband_deg", 3.0)
        self.declare_parameter("max_servo_step_deg", 3.0)
        self.declare_parameter("publish_done_topic", "/dexia_serial_done")
        self.declare_parameter("read_serial", True)
        self.declare_parameter("startup_arm_home_90", True)
        self.declare_parameter("startup_arm_deg", 90.0)
        self.declare_parameter("joint_2_mirror_servo_index", -1)
        self.declare_parameter("joint_2_mirror_invert", False)
        self.declare_parameter("joint_2_mirror_deg_offset", 0.0)
        # joint_3 recede (angle URDF > 0) : servo miroir pour le recul physique
        self.declare_parameter("joint_3_mirror_servo_index", 4)
        self.declare_parameter("joint_3_mirror_invert", False)
        self.declare_parameter("joint_3_mirror_deg_offset", 0.0)
        # Laisse le temps au UART / à l’Arduino de vider le buffer RX entre deux lignes ``servo deg``.
        self.declare_parameter("forward_serial_pause_sec", 0.01)
        self.declare_parameter("gripper_cmd_topic", "/dexia/command/gripper")
        self.declare_parameter("gripper_open_deg", GRIPPER_OPEN_DEG)
        self.declare_parameter("gripper_close_deg", GRIPPER_CLOSE_DEG)

        _dr = self.get_parameter("dry_run").value
        if isinstance(_dr, str):
            self._dry_run = _dr.lower() in ("1", "true", "yes")
        else:
            self._dry_run = bool(_dr)
        self._serial_port_name = str(self.get_parameter("serial_port").value)
        self._baud = int(self.get_parameter("baudrate").value)
        self._serial_timeout = float(self.get_parameter("serial_timeout").value)
        self._default_speed = int(self.get_parameter("default_speed").value)
        self._auto_mode = bool(self.get_parameter("auto_mode").value)
        self._cmd_source = str(self.get_parameter("command_source").value).lower().strip()
        self._jc_topic = str(self.get_parameter("joint_command_topic").value)
        self._send_period = float(self.get_parameter("send_period_sec").value)
        self._deadband = max(0.0, float(self.get_parameter("deadband_deg").value))
        self._max_servo_step_deg = max(
            0.0, float(self.get_parameter("max_servo_step_deg").value)
        )
        self._done_topic = str(self.get_parameter("publish_done_topic").value)
        _rs = self.get_parameter("read_serial").value
        if isinstance(_rs, str):
            self._read_serial = _rs.lower() in ("1", "true", "yes")
        else:
            self._read_serial = bool(_rs) and not self._dry_run
        self._serial_reader_thread: Optional[threading.Thread] = None
        self._serial_broken = False
        self._last_serial_warn = 0.0
        self._startup_arm_home_90 = bool(self.get_parameter("startup_arm_home_90").value)
        self._startup_arm_deg = float(self.get_parameter("startup_arm_deg").value)
        self._j2_mirror_servo = int(self.get_parameter("joint_2_mirror_servo_index").value)
        self._j2_mirror_invert = bool(self.get_parameter("joint_2_mirror_invert").value)
        self._j2_mirror_off = float(self.get_parameter("joint_2_mirror_deg_offset").value)
        self._j3_mirror_servo = int(self.get_parameter("joint_3_mirror_servo_index").value)
        self._j3_mirror_invert = bool(self.get_parameter("joint_3_mirror_invert").value)
        self._j3_mirror_off = float(self.get_parameter("joint_3_mirror_deg_offset").value)
        self._forward_serial_pause = float(self.get_parameter("forward_serial_pause_sec").value)
        self._gripper_topic = str(self.get_parameter("gripper_cmd_topic").value)
        self._gripper_open_deg = float(self.get_parameter("gripper_open_deg").value)
        self._gripper_close_deg = float(self.get_parameter("gripper_close_deg").value)

        self._deg_offsets: Dict[str, float] = {j: 0.0 for j in JOINT_NAMES}
        self._deg_scales: Dict[str, float] = {j: 1.0 for j in JOINT_NAMES}
        for j in JOINT_NAMES:
            p = f"calib_deg_offset_{j}"
            self.declare_parameter(p, 0.0)
            self._deg_offsets[j] = float(self.get_parameter(p).value)
            ps = f"calib_deg_scale_{j}"
            self.declare_parameter(ps, 1.0)
            self._deg_scales[j] = float(self.get_parameter(ps).value)

        self.serial_port: Optional["serial.Serial"] = None
        self._serial_lock = threading.Lock()
        if not self._dry_run and serial is not None:
            self._connect_serial()
        elif self._dry_run:
            self.get_logger().info("dry_run=true: serial disabled.")

        self._target_deg: Dict[str, float] = {j: 90.0 for j in JOINT_NAMES}
        self._target_deg["joint_7_left"] = self._gripper_open_deg
        self._target_rad: Dict[str, float] = {j: 0.0 for j in ARM_JOINTS}
        self._sent_deg: Dict[str, Optional[float]] = {j: None for j in JOINT_NAMES}
        self._sent_j3_mirror_deg: Optional[float] = None
        self._pending_j3_mirror_deg: Optional[float] = None
        self._have_joint_state = False
        self._pending_batch = False
        self._last_info_time = time.time()
        self._tx_count = 0
        self._rx_count = 0

        self._done_pub = self.create_publisher(String, self._done_topic, 10)

        use_js = self._cmd_source in ("joint_states", "both")
        use_jc = self._cmd_source in ("joint_command", "both")

        if use_js:
            self.create_subscription(
                JointState,
                "/joint_states",
                self._on_joint_states,
                qos_profile_sensor_data,
            )
            self.create_subscription(
                JointTrajectoryControllerState,
                "/arm_controller/state",
                self._on_arm_state,
                10,
            )
            self.create_subscription(
                JointTrajectoryControllerState,
                "/gripper_controller/state",
                self._on_gripper_state,
                10,
            )
            self._tx_timer = self.create_timer(self._send_period, self._tx_batch_if_needed)
            self.create_subscription(String, self._gripper_topic, self._on_gripper_command, 10)
        else:
            self._tx_timer = None

        if use_jc:
            self.create_subscription(String, self._jc_topic, self._on_joint_command, 50)
            self.create_subscription(String, self._gripper_topic, self._on_gripper_command, 10)

        if self.serial_port:
            self._send_serial(f"MODE {1 if self._auto_mode else 0}")
            time.sleep(0.1)
            self._send_serial(f"SPD {self._default_speed}")
            time.sleep(0.1)
            self.get_logger().info(
                f"Serial ready {self.serial_port.port} | MODE={'AUTO' if self._auto_mode else 'DIRECT'} "
                f"SPD={self._default_speed} source={self._cmd_source}"
            )
            if self._read_serial:
                self._serial_reader_thread = threading.Thread(
                    target=self._serial_reader_loop, daemon=True, name="arduino_serial_rx"
                )
                self._serial_reader_thread.start()
        else:
            self.get_logger().warn("No serial: commands logged only.")

        if self._startup_arm_home_90:
            # bras.ino MODE 1 requires 7 commands to trigger motion.
            # To initialize only arm joints (without forcing gripper), switch to MODE 0 temporarily.
            self._send_arm_startup_pose_only()

        self.get_logger().info(f"arduino_bridge ready | joint_command={self._jc_topic}")

    def _send_arm_startup_pose_only(self) -> None:
        deg = max(0.0, min(180.0, self._startup_arm_deg))
        self.get_logger().info(
            f"Startup arm home: setting arm joints to {deg:.1f} deg (gripper unchanged)."
        )

        # Temporary direct mode to avoid mandatory 7-command batch behavior.
        self._send_serial("MODE 0")
        time.sleep(0.05)
        self._send_serial(f"SPD {self._default_speed}")
        time.sleep(0.05)
        for name in ARM_JOINTS:
            servo = JOINT_TO_SERVO[name]
            self._send_serial(f"{servo} {deg:.1f}")
            self._target_deg[name] = deg
            self._sent_deg[name] = deg
            time.sleep(0.03)
        # Restore runtime mode.
        self._send_serial(f"MODE {1 if self._auto_mode else 0}")
        time.sleep(0.05)

    def _connect_serial(self) -> None:
        if serial is None:
            self.get_logger().error("pyserial not installed.")
            return
        ports_to_try = [self._serial_port_name]
        available = [p.device for p in serial.tools.list_ports.comports()]
        if self._serial_port_name not in available:
            auto_ports = [
                p.device
                for p in serial.tools.list_ports.comports()
                if "ttyACM" in p.device or "ttyUSB" in p.device or "Arduino" in (p.description or "")
            ]
            if auto_ports:
                ports_to_try = auto_ports
                self.get_logger().warn(f"{self._serial_port_name} missing, trying {auto_ports[0]}")

        for dev in ports_to_try:
            try:
                self.serial_port = serial.Serial(
                    dev,
                    self._baud,
                    timeout=0.05,
                    write_timeout=1.0,
                )
                # Pause USB CDC + vidage RX (évite Errno 5 si l'Arduino reboot).
                time.sleep(2.0)
                with self._serial_lock:
                    self.serial_port.reset_input_buffer()
                    self.serial_port.reset_output_buffer()
                self._serial_broken = False
                self.get_logger().info(
                    f"Série OK : {self.serial_port.port} @ {self._baud} baud "
                    f"(demandé initialement {self._serial_port_name!r})."
                )
                return
            except serial.SerialException as exc:
                self.get_logger().error(f"Cannot open {dev}: {exc}")
        self.get_logger().error(
            "Aucun port série ouvert pour le bras. Vérifier : câble USB, groupe dialout, "
            f"baud={self._baud}, dry_run={self._dry_run}. "
            f"Ports détectés : {available or ['(aucun)']}"
        )

    def _log_serial_issue(self, msg: str, *, is_error: bool = False) -> None:
        now = time.time()
        if now - self._last_serial_warn < 3.0:
            return
        self._last_serial_warn = now
        if is_error:
            self.get_logger().error(msg)
        else:
            self.get_logger().warn(msg)

    def _mark_serial_broken(self, reason: str) -> None:
        if self._serial_broken:
            return
        self._serial_broken = True
        self._log_serial_issue(
            f"Port série perdu ({reason}). Fermez le Moniteur Série Arduino, "
            "vérifiez le câble USB, puis relancez le launch.",
            is_error=True,
        )
        with self._serial_lock:
            if self.serial_port and self.serial_port.is_open:
                try:
                    self.serial_port.close()
                except Exception:
                    pass

    def _serial_reader_loop(self) -> None:
        """Lecture optionnelle (DONE). Toute I/O série passe par _serial_lock."""
        buf = ""
        while rclpy.ok() and not self._serial_broken:
            port = self.serial_port
            if port is None or not port.is_open:
                break
            try:
                with self._serial_lock:
                    waiting = port.in_waiting
                    if waiting <= 0:
                        raw = b""
                    else:
                        raw = port.read(min(waiting, 64))
                if not raw:
                    time.sleep(0.05)
                    continue
                for ch in raw.decode("utf-8", errors="ignore"):
                    if ch in ("\n", "\r"):
                        line = buf.strip()
                        buf = ""
                        if line == "DONE":
                            m = String()
                            m.data = "DONE"
                            self._done_pub.publish(m)
                    else:
                        buf += ch
            except OSError as exc:
                self._mark_serial_broken(str(exc))
                break
            except Exception as exc:  # pragma: no cover
                if serial and isinstance(exc, serial.SerialException):
                    self._mark_serial_broken(str(exc))
                    break
                self._log_serial_issue(f"serial read: {exc}")
                time.sleep(0.2)

    def _send_serial(self, command: str) -> None:
        if self._dry_run:
            self.get_logger().info(f"[dry_run TX] {command}")
            return
        if self._serial_broken:
            return
        if self.serial_port and self.serial_port.is_open:
            with self._serial_lock:
                try:
                    self.serial_port.write((command + "\n").encode("utf-8"))
                    self.serial_port.flush()
                except OSError as exc:
                    self._mark_serial_broken(str(exc))
                except serial.SerialException as exc:
                    self._mark_serial_broken(str(exc))
        else:
            self.get_logger().debug(f"[no-serial] {command}")

    def _gripper_cmd_to_deg(self, raw: str) -> Optional[float]:
        cmd = raw.strip().lower()
        if cmd in {"open", "ouvrir"}:
            return self._gripper_open_deg
        if cmd in {"close", "closed", "fermer"}:
            return self._gripper_close_deg
        return None

    def _on_gripper_command(self, msg: String) -> None:
        deg = self._gripper_cmd_to_deg(msg.data or "")
        if deg is None:
            return
        name = "joint_7_left"
        self._target_deg[name] = deg
        self._sent_deg[name] = deg
        self._have_joint_state = True
        servo = JOINT_TO_SERVO[name]
        self._send_serial(f"{servo} {deg:.1f}")
        self.get_logger().info(f"Gripper → {msg.data.strip()} ({deg:.1f}° servo {servo})")

    def _on_joint_command(self, msg: String) -> None:
        line = msg.data.strip()
        if not line:
            return
        upper = line.upper()
        if upper.startswith("MODE") or upper.startswith("SPD"):
            self._send_serial(line)
            return
        m = LINE_RE.match(line)
        if m:
            servo = int(m.group(1))
            deg = float(m.group(2))
            j = SERVO_TO_JOINT.get(servo)
            if j:
                self._target_deg[j] = deg
            self._send_serial(f"{servo} {deg:.1f}")
            if self._forward_serial_pause > 0.0:
                time.sleep(self._forward_serial_pause)
            return
        self.get_logger().warn(f"Ignoring joint_command line: {line}")

    def _command_deg_for_tx(
        self, raw_deg: float, sent: Optional[float]
    ) -> Optional[float]:
        """Degré à envoyer, ou None si dans la zone morte (évite le tremblement)."""
        raw_deg = max(0.0, min(180.0, float(raw_deg)))
        if sent is None:
            return round(raw_deg, 0)
        if abs(raw_deg - sent) < self._deadband:
            return None
        cmd = raw_deg
        if self._max_servo_step_deg > 0.0:
            delta = raw_deg - sent
            if abs(delta) > self._max_servo_step_deg:
                cmd = sent + math.copysign(self._max_servo_step_deg, delta)
        return round(max(0.0, min(180.0, cmd)), 0)

    def _update_arm_joint_target(self, name: str, pos: float) -> None:
        if name not in JOINT_TO_SERVO:
            return
        rad = float(pos)
        if name in self._target_rad:
            self._target_rad[name] = rad
        if name == "joint_3":
            cmds = joint3_hardware_servo_targets(
                rad,
                mirror_servo_index=self._j3_mirror_servo,
                mirror_invert=self._j3_mirror_invert,
                mirror_deg_offset=self._j3_mirror_off,
                deg_offsets=self._deg_offsets,
                deg_scales=self._deg_scales,
            )
            self._target_deg[name] = cmds[0][1]
            self._pending_j3_mirror_deg = (
                cmds[1][1] if len(cmds) > 1 and self._j3_mirror_servo > 0 else None
            )
        else:
            self._target_deg[name] = joint_to_deg(
                rad, name, deg_offsets=self._deg_offsets, deg_scales=self._deg_scales
            )

    def _on_joint_states(self, msg: JointState) -> None:
        updated = False
        self._pending_j3_mirror_deg: Optional[float] = None
        for name, pos in zip(msg.name, msg.position):
            if name in JOINT_TO_SERVO:
                self._update_arm_joint_target(name, float(pos))
                updated = True
        if updated:
            self._rx_count += 1
            self._have_joint_state = True
            self._pending_batch = True

    def _on_arm_state(self, msg: JointTrajectoryControllerState) -> None:
        updated = False
        self._pending_j3_mirror_deg = None
        for name, pos in zip(msg.joint_names, msg.desired.positions):
            if name in JOINT_TO_SERVO:
                self._update_arm_joint_target(name, float(pos))
                updated = True
        if updated:
            self._rx_count += 1
            self._have_joint_state = True
            self._pending_batch = True

    def _on_gripper_state(self, msg: JointTrajectoryControllerState) -> None:
        updated = False
        for name, pos in zip(msg.joint_names, msg.desired.positions):
            if name in JOINT_TO_SERVO:
                self._update_arm_joint_target(name, float(pos))
                updated = True
        if updated:
            self._rx_count += 1
            self._have_joint_state = True
            self._pending_batch = True

    def _tx_batch_if_needed(self) -> None:
        if self._serial_broken or not JOINT_NAMES or not self._have_joint_state or not self._pending_batch:
            return
        pause = max(0.0, self._forward_serial_pause)
        sent_any = False

        # joint_3 (+ miroir éventuel)
        j3_cmds = joint3_hardware_servo_targets(
            self._target_rad.get("joint_3", 0.0),
            mirror_servo_index=self._j3_mirror_servo,
            mirror_invert=self._j3_mirror_invert,
            mirror_deg_offset=self._j3_mirror_off,
            deg_offsets=self._deg_offsets,
            deg_scales=self._deg_scales,
        )
        for servo_idx, raw in j3_cmds:
            if servo_idx == JOINT_TO_SERVO["joint_3"]:
                cmd = self._command_deg_for_tx(raw, self._sent_deg["joint_3"])
                if cmd is not None:
                    self._send_serial(f"{servo_idx} {cmd:.0f}")
                    if pause > 0.0:
                        time.sleep(pause)
                    self._sent_deg["joint_3"] = cmd
                    sent_any = True
                    self._tx_count += 1
            elif self._j3_mirror_servo > 0 and servo_idx == self._j3_mirror_servo:
                cmd = self._command_deg_for_tx(raw, self._sent_j3_mirror_deg)
                if cmd is not None:
                    self._send_serial(f"{servo_idx} {cmd:.0f}")
                    if pause > 0.0:
                        time.sleep(pause)
                    self._sent_j3_mirror_deg = cmd
                    sent_any = True
                    self._tx_count += 1

        for name in JOINT_NAMES:
            if name == "joint_3":
                continue
            cmd = self._command_deg_for_tx(self._target_deg[name], self._sent_deg[name])
            if cmd is None:
                continue
            servo = JOINT_TO_SERVO[name]
            self._send_serial(f"{servo} {cmd:.0f}")
            if pause > 0.0:
                time.sleep(pause)
            self._sent_deg[name] = cmd
            sent_any = True
            self._tx_count += 1
            if name == "joint_2" and self._j2_mirror_servo > 0:
                raw_m = 180.0 - cmd if self._j2_mirror_invert else cmd
                raw_m = max(0.0, min(180.0, raw_m + self._j2_mirror_off))
                # miroir j2 : pas de sent séparé, envoi direct
                self._send_serial(f"{self._j2_mirror_servo} {raw_m:.0f}")
                if pause > 0.0:
                    time.sleep(pause)

        if not sent_any:
            self._pending_batch = False
            return
        if self._serial_broken:
            return
        now = time.time()
        if self._tx_count <= 28 or (now - self._last_info_time > 2.0):
            self.get_logger().info(
                f"TX batch {len(JOINT_NAMES)} joints -> Arduino "
                f"(mode={'AUTO' if self._auto_mode else 'DIRECT'}, rx={self._rx_count}, tx={self._tx_count})"
            )
            self._last_info_time = now
        self._pending_batch = False

    def destroy_node(self) -> None:
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArduinoBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
