"""ROS 2 bridge, optional MoveIt 2 planning, and motion orchestration."""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Any, Optional

import numpy as np

from dexia_robot_interface.robot.kinematics import (
    JointStateArm,
    end_effector_pose_from_resolved_urdf,
    load_urdf_joint_limits_full,
    rotation_matrix_to_rpy,
    rpy_to_quaternion_xyzw,
    simple_6dof_forward_kinematics,
)
from dexia_robot_interface.robot.dexia_hw_mapping import (
    JOINT_LIMITS,
    JOINT_ORDER,
    JOINT_TO_SERVO,
    joint_to_deg,
)
from dexia_robot_interface.robot.intelligent_joint_command import (
    normalize_motion_preset,
    parse_intelligent_goal_json,
)
from dexia_robot_interface.robot.ros_graph_utils import joint_states_publisher_count
from dexia_robot_interface.robot.serial_comm import SerialArduinoBridge
from dexia_robot_interface.robot.urdf_paths import resolve_default_urdf_path

try:
    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import GripperCommand
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
        qos_profile_sensor_data,
    )
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64, String
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore
    Node = object  # type: ignore
    Duration = None  # type: ignore
    ActionClient = None  # type: ignore
    GripperCommand = None  # type: ignore
    String = None  # type: ignore
    Float64 = None  # type: ignore

try:
    from control_msgs.action import FollowJointTrajectory
except ImportError:  # pragma: no cover
    FollowJointTrajectory = None  # type: ignore

# moveit_msgs / geometry_msgs : chargement **paresseux** (voir _move_group_types) pour
# éviter les segfaults au démarrage si ces .so sont initialisés avant Qt / QApplication.

_mg_types_lock = threading.Lock()
_mg_types: Optional[dict[str, Any]] = None
_mg_types_import_failed = False


def _move_group_types() -> Optional[dict[str, Any]]:
    """Import unique des types MoveGroup (après Qt + rclpy stables)."""

    global _mg_types, _mg_types_import_failed
    with _mg_types_lock:
        if _mg_types_import_failed:
            return None
        if _mg_types is not None:
            return _mg_types
        try:
            from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
            from shape_msgs.msg import SolidPrimitive
            from std_msgs.msg import Header
            from moveit_msgs.action import MoveGroup
            from moveit_msgs.msg import (
                BoundingVolume,
                Constraints,
                JointConstraint,
                MotionPlanRequest,
                MoveItErrorCodes,
                OrientationConstraint,
                PlanningOptions,
                PositionConstraint,
                RobotState,
            )

            _mg_types = {
                "MoveGroup": MoveGroup,
                "Pose": Pose,
                "Point": Point,
                "Quaternion": Quaternion,
                "Vector3": Vector3,
                "Header": Header,
                "SolidPrimitive": SolidPrimitive,
                "BoundingVolume": BoundingVolume,
                "Constraints": Constraints,
                "JointConstraint": JointConstraint,
                "MotionPlanRequest": MotionPlanRequest,
                "MoveItErrorCodes": MoveItErrorCodes,
                "OrientationConstraint": OrientationConstraint,
                "PlanningOptions": PlanningOptions,
                "PositionConstraint": PositionConstraint,
                "RobotState": RobotState,
            }
            return _mg_types
        except ImportError:
            _mg_types_import_failed = True
            return None


class DexiaRobotController:
    """
    Coordinates joint state, optional ROS 2 / MoveIt 2, and Arduino serial.

    When ROS 2 is unavailable, the controller runs in *simulation* mode with
    internal joint state only.
    """

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._joints = JointStateArm()
        self._serial = SerialArduinoBridge()
        self._stop_flag = threading.Event()
        self._estop = False
        self._robot_ok = True
        self._ros_node: Optional[Any] = None
        self._executor: Optional[Any] = None
        self._spin_thread: Optional[threading.Thread] = None
        self._joint_sub = None
        self._bridge_state_sub = None
        self._voice_state_sub = None
        self._intelligent_joint_sub = None
        self._joint_state_pub = None
        self._robot_description_pub = None
        self._traj_pub = None
        self._traj_action_client = None
        self._bridge_joint_cmd_pub = None
        self._bridge_gripper_cmd_pub = None
        self._gripper_action_client = None
        self._gripper_traj_action_client = None
        self._per_joint_cmd_pubs: dict[str, Any] = {}
        self._joint_command_pub = None
        self._joint_command_topic = os.environ.get("DEXIA_JOINT_COMMAND_TOPIC", "/joint_command").strip()
        self._intelligent_joint_topic = os.environ.get(
            "DEXIA_INTELLIGENT_JOINT_TOPIC", "/dexia_intelligent_joint_goal"
        ).strip()
        self._use_joint_command_topic_for_hw = os.environ.get(
            "DEXIA_USE_JOINT_COMMAND_TOPIC_FOR_HW", "1"
        ).strip().lower() in ("1", "true", "yes", "on")
        self._inter_jcmd_sec = float(os.environ.get("DEXIA_JOINT_COMMAND_INTER_LINE_SEC", "0.036"))
        self._gripper_jcmd_inter_sec = float(
            os.environ.get("DEXIA_GRIPPER_JCMD_INTER_SEC", "0.022")
        )
        # Avant chaque rafale MODE 0 + servos : « SPD n » pour ralentir le firmware (désactiver : DEXIA_HW_PUBLISH_SPD=0).
        self._hw_publish_spd = os.environ.get("DEXIA_HW_PUBLISH_SPD", "1").strip().lower() not in (
            "0",
            "false",
            "no",
            "off",
        )
        _hws = os.environ.get("DEXIA_HW_DEFAULT_SPD", "32").strip()
        try:
            self._hw_default_spd = int(max(8, min(100, int(_hws))))
        except ValueError:
            self._hw_default_spd = 32
        self._jcmd_lock = threading.Lock()
        self._use_ros = False

        self._move_group_action = os.environ.get(
            "DEXIA_MOVE_GROUP_ACTION", "/move_action"
        ).strip()
        self._move_group_action_candidates: list[str] = self._move_group_action_name_candidates(
            self._move_group_action
        )
        self._active_move_group_action = self._move_group_action_candidates[0]
        self._moveit_group_name = os.environ.get("DEXIA_MOVEIT_GROUP_NAME", "dexia_arm").strip()
        self._moveit_ee_link = os.environ.get("DEXIA_MOVEIT_EE_LINK", "grasp_frame").strip()
        self._moveit_planning_frame = os.environ.get(
            "DEXIA_MOVEIT_PLANNING_FRAME", "base_link"
        ).strip()
        self._use_moveit_move_group = os.environ.get(
            "DEXIA_USE_MOVEIT_MOVE_GROUP", "1"
        ).strip().lower() in ("1", "true", "yes", "on")
        self._moveit_pos_radius = float(os.environ.get("DEXIA_MOVEIT_POSITION_SPHERE_RADIUS", "0.01"))
        self._moveit_ori_tol = float(os.environ.get("DEXIA_MOVEIT_ORIENTATION_RAD", "0.45"))
        self._moveit_planning_time = float(
            os.environ.get("DEXIA_MOVEIT_ALLOWED_PLANNING_TIME", "15.0")
        )
        self._moveit_planning_attempts = int(os.environ.get("DEXIA_MOVEIT_NUM_PLANNING_ATTEMPTS", "8"))
        self._moveit_vel_scale = float(os.environ.get("DEXIA_MOVEIT_MAX_VEL_SCALE", "0.32"))
        self._moveit_acc_scale = float(os.environ.get("DEXIA_MOVEIT_MAX_ACC_SCALE", "0.32"))
        self._moveit_use_orientation_constraint = os.environ.get(
            "DEXIA_MOVEIT_USE_ORIENTATION_CONSTRAINT", "1"
        ).strip().lower() in ("1", "true", "yes", "on")
        self._moveit_joint_proximity_tol = float(
            os.environ.get("DEXIA_MOVEIT_JOINT_PROXIMITY_TOLERANCE_RAD", "1.1")
        )
        self._move_group_client: Optional[Any] = None
        self._move_group_server_checked = False
        self._move_group_server_ok = False

        self._feedback_version = 0
        self._voice_state = "listening"
        self._voice_state_version = 0
        # Réglage vocal / texte : slow | normal | fast (durée d’interpolation + SPD Arduino).
        # Défaut « slow » : mouvements vocaux moins brusques ; surcharger avec DEXIA_VOICE_DEFAULT_PRESET=normal|fast.
        _vdp = os.environ.get("DEXIA_VOICE_DEFAULT_PRESET", "slow").strip().lower()
        self._voice_motion_preset = (
            _vdp if _vdp in ("slow", "normal", "fast") else "slow"
        )
        self._last_live_cmd_ts = 0.0
        self._last_gripper_live_ts = 0.0
        self._gripper_traj_action_server_ok: Optional[bool] = None

        # Defaults match DeXia real stack (``dexia_trajectory_bridge_node`` + MoveIt dexia_* controllers).
        # Override for demos, e.g. Panda: DEXIA_ARM_TRAJECTORY_ACTION=/arm_controller/follow_joint_trajectory
        self._arm_trajectory_topic = os.environ.get(
            "DEXIA_ARM_TRAJECTORY_TOPIC", "/dexia_arm_controller/joint_trajectory"
        ).strip()
        self._arm_trajectory_action = os.environ.get(
            "DEXIA_ARM_TRAJECTORY_ACTION", "/dexia_arm_controller/follow_joint_trajectory"
        ).strip()
        self._bridge_joint_cmd_topic = os.environ.get(
            "DEXIA_BRIDGE_JOINT_CMD_TOPIC", "/dexia/command/joints"
        )
        self._bridge_state_topic = os.environ.get(
            "DEXIA_BRIDGE_STATE_TOPIC", "/dexia/state/joints"
        )
        self._bridge_gripper_topic = os.environ.get(
            "DEXIA_BRIDGE_GRIPPER_CMD_TOPIC", "/dexia/command/gripper"
        )
        self._gripper_traj_action = os.environ.get(
            "DEXIA_GRIPPER_TRAJECTORY_ACTION", "/dexia_gripper_controller/follow_joint_trajectory"
        ).strip()
        _grip_cmd = os.environ.get("DEXIA_GRIPPER_CMD_ACTION", "").strip()
        _legacy_grip = os.environ.get("DEXIA_GRIPPER_ACTION", "").strip()
        if _grip_cmd:
            self._gripper_cmd_action = _grip_cmd
        elif _legacy_grip and "follow_joint_trajectory" not in _legacy_grip:
            self._gripper_cmd_action = _legacy_grip
        else:
            self._gripper_cmd_action = ""
        self._per_joint_cmd_topic_prefix = os.environ.get(
            "DEXIA_PER_JOINT_CMD_TOPIC_PREFIX", "/dexia/command/joint/"
        ).rstrip("/") + "/"
        self._publish_per_joint_cmd_topics = os.environ.get(
            "DEXIA_PUBLISH_PER_JOINT_CMD_TOPICS", "0"
        ).strip().lower() in ("1", "true", "yes", "on")
        self._live_cmd_period_s = float(os.environ.get("DEXIA_LIVE_CMD_PERIOD", "0.048"))
        self._live_gripper_cmd_period_s = float(os.environ.get("DEXIA_LIVE_GRIPPER_CMD_PERIOD", "0.038"))
        self._gripper_open_pos = float(os.environ.get("DEXIA_GRIPPER_OPEN", "0.0"))
        self._gripper_close_pos = float(os.environ.get("DEXIA_GRIPPER_CLOSE", "0.02"))
        # When >1 publisher on /joint_states, publishing here causes TF jitter; auto-skip after detection.
        self._joint_pub_conflict_check_ts = 0.0
        self._skip_joint_state_publish = False
        self._arm_joint_limits: dict[str, tuple[float, float]] = {}
        # Must match moveit_controllers.yaml / ros2_controllers.yaml joint order (radians).
        self._arm_joint_names: list[str] = self._parse_arm_joint_names()
        self._gripper_joint_name: str = os.environ.get(
            "DEXIA_GRIPPER_JOINT_NAME", "joint_7_left"
        ).strip() or "joint_7_left"
        self._traj_action_server_ok: Optional[bool] = None
        self._traj_action_last_retry_ts = 0.0
        self._arm_traj_fallback_logged = False
        self._arm_traj_recovered_logged = False
        self._logged_ros_arm_interface: bool = False
        self._load_arm_joint_limits_from_urdf()

    @staticmethod
    def _parse_arm_joint_names() -> list[str]:
        raw = os.environ.get("DEXIA_ARM_JOINT_NAMES", "").strip()
        if raw:
            parts = [p.strip() for p in raw.split(",") if p.strip()]
            if len(parts) == 6:
                return parts
            import sys

            print(
                f"[dexia] DEXIA_ARM_JOINT_NAMES must list exactly 6 arm joints (got {len(parts)}); "
                "using default joint_1..joint_6.",
                file=sys.stderr,
            )
        return [f"joint_{i + 1}" for i in range(6)]

    @staticmethod
    def _move_group_action_name_candidates(preferred: str) -> list[str]:
        """Order of action names to try for MoveGroup (namespace differences)."""
        base = (preferred or "/move_action").strip() or "/move_action"
        out: list[str] = []
        for n in (base, "/move_action", "/move_group/move_action"):
            if n and n not in out:
                out.append(n)
        return out

    @property
    def joint_names(self) -> list[str]:
        """Names sent on FollowJointTrajectory / JointTrajectory (same order as slider arm DOF)."""
        return list(self._arm_joint_names)

    def _load_arm_joint_limits_from_urdf(self) -> None:
        path = resolve_default_urdf_path()
        if not path:
            return
        lim = load_urdf_joint_limits_full(path)
        if not lim:
            return
        out: dict[str, tuple[float, float]] = {}
        for name in self._arm_joint_names:
            e = lim.get(name)
            if not e:
                continue
            jtype = str(e.get("type", ""))
            if jtype not in ("revolute", "continuous"):
                continue
            out[name] = (float(e["lower"]), float(e["upper"]))
        if len(out) == len(self._arm_joint_names):
            self._arm_joint_limits = out

    def _clip_arm_to_limits(self, q: np.ndarray) -> np.ndarray:
        if q.shape[0] != 6:
            return q
        out = q.copy()
        for i, name in enumerate(self._arm_joint_names):
            lim = self._arm_joint_limits.get(name)
            if lim is None:
                out[i] = float(np.clip(out[i], -math.pi, math.pi))
            else:
                out[i] = float(np.clip(out[i], lim[0], lim[1]))
        return out

    # --- lifecycle ---

    def init_ros(self, node_name: str = "dexia_robot_controller") -> bool:
        if rclpy is None:
            return False
        try:
            if not rclpy.ok():
                rclpy.init()
            self._ros_node = Node(node_name)
            # Aligné sur REP : ``qos_profile_sensor_data`` (comme joint_state_broadcaster).
            # Si un outil demande RELIABLE sur ``/joint_states``, exportez DEXIA_JOINT_STATES_RELIABLE=1.
            if os.environ.get("DEXIA_JOINT_STATES_RELIABLE", "").strip().lower() in (
                "1",
                "true",
                "yes",
            ):
                joint_qos = QoSProfile(
                    history=HistoryPolicy.KEEP_LAST,
                    depth=10,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.VOLATILE,
                )
            else:
                joint_qos = qos_profile_sensor_data
            subscribe_js = os.environ.get("DEXIA_SUBSCRIBE_JOINT_STATES", "1").strip().lower() not in {
                "0",
                "false",
                "no",
                "off",
            }
            self._joint_sub = None
            if subscribe_js:
                self._joint_sub = self._ros_node.create_subscription(
                    JointState,
                    "/joint_states",
                    self._on_joint_states,
                    joint_qos,
                )
            self._bridge_state_sub = self._ros_node.create_subscription(
                JointState,
                self._bridge_state_topic,
                self._on_joint_states,
                10,
            )
            if String is not None:
                self._voice_state_sub = self._ros_node.create_subscription(
                    String,
                    "/dexia_voice_state",
                    self._on_voice_state,
                    10,
                )
                self._intelligent_joint_sub = self._ros_node.create_subscription(
                    String,
                    self._intelligent_joint_topic,
                    self._on_intelligent_joint_goal_msg,
                    10,
                )
            desc_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._joint_state_pub = self._ros_node.create_publisher(
                JointState,
                "/joint_states",
                joint_qos,
            )
            if String is not None:
                self._robot_description_pub = self._ros_node.create_publisher(
                    String,
                    "/robot_description",
                    desc_qos,
                )
            self._traj_pub = self._ros_node.create_publisher(
                JointTrajectory,
                self._arm_trajectory_topic,
                10,
            )
            self._bridge_joint_cmd_pub = self._ros_node.create_publisher(
                JointState,
                self._bridge_joint_cmd_topic,
                10,
            )

            if String is not None:
                self._bridge_gripper_cmd_pub = self._ros_node.create_publisher(
                    String,
                    self._bridge_gripper_topic,
                    10,
                )
                self._joint_command_pub = self._ros_node.create_publisher(
                    String,
                    self._joint_command_topic,
                    10,
                )

            if ActionClient is not None and GripperCommand is not None and self._gripper_cmd_action:
                self._gripper_action_client = ActionClient(
                    self._ros_node,
                    GripperCommand,
                    self._gripper_cmd_action,
                )

            if (
                ActionClient is not None
                and FollowJointTrajectory is not None
                and self._gripper_traj_action
            ):
                self._gripper_traj_action_client = ActionClient(
                    self._ros_node,
                    FollowJointTrajectory,
                    self._gripper_traj_action,
                )

            if (
                ActionClient is not None
                and FollowJointTrajectory is not None
                and self._arm_trajectory_action
            ):
                self._traj_action_client = ActionClient(
                    self._ros_node,
                    FollowJointTrajectory,
                    self._arm_trajectory_action,
                )

            self._move_group_client = None
            self._move_group_server_checked = False
            self._move_group_server_ok = False
            self._active_move_group_action = self._move_group_action_candidates[0]
            # Client MoveGroup créé à la première planification (import moveit_msgs paresseux).

            self._per_joint_cmd_pubs = {}
            if Float64 is not None and self._publish_per_joint_cmd_topics:
                for jn in list(self._arm_joint_names) + [self._gripper_joint_name]:
                    t = f"{self._per_joint_cmd_topic_prefix}{jn}"
                    self._per_joint_cmd_pubs[jn] = self._ros_node.create_publisher(Float64, t, 10)

            self._executor = rclpy.executors.MultiThreadedExecutor()
            self._executor.add_node(self._ros_node)

            def _spin() -> None:
                while rclpy.ok() and self._ros_node is not None:
                    self._executor.spin_once(timeout_sec=0.05)

            self._spin_thread = threading.Thread(target=_spin, daemon=True)
            self._spin_thread.start()
            self._use_ros = True

            # Ne pas initialiser moveit_py.MoveItPy ici : second contexte MoveIt + même
            # processus rclpy → segfaults fréquents sur Humble. La planification réelle
            # passe par l’action move_group (voir _move_group_plan_and_execute).
            self._log_ros_arm_interface_once()
            return True
        except Exception:
            self._use_ros = False
            return False

    def shutdown_ros(self) -> None:
        # D’abord : plus aucun publish/subscribe (évite RCLError si le timer UI continue un tick).
        with self._lock:
            self._use_ros = False
        if self._ros_node is not None and rclpy is not None:
            try:
                self._ros_node.destroy_node()
            except Exception:
                pass
            self._ros_node = None
        if rclpy is not None:
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass

    # --- joint state ---

    def _on_joint_states(self, msg: JointState) -> None:
        cur = self._joints.as_list()
        if not msg.position:
            return
        if len(msg.name) == len(msg.position) and msg.name:
            name_to_q = {n: float(p) for n, p in zip(msg.name, msg.position)}
            vals6 = [name_to_q.get(jn, cur[i]) for i, jn in enumerate(self._arm_joint_names)]
            g = name_to_q.get(self._gripper_joint_name, cur[6])
        elif len(msg.position) >= 7:
            vals6 = [float(msg.position[i]) for i in range(6)]
            g = float(msg.position[6])
        elif len(msg.position) >= 6:
            vals6 = [float(msg.position[i]) for i in range(6)]
            g = cur[6]
        else:
            return
        vals = vals6 + [g]
        if all(abs(vals[i] - cur[i]) < 1e-5 for i in range(7)):
            return
        with self._lock:
            self._joints = JointStateArm.from_list(vals)
            self._feedback_version += 1

    def _on_voice_state(self, msg: String) -> None:
        raw = str(getattr(msg, "data", "") or "").strip().lower()
        state = "speaking" if raw == "speaking" else "listening"
        with self._lock:
            if state == self._voice_state:
                return
            self._voice_state = state
            self._voice_state_version += 1

    def _on_intelligent_joint_goal_msg(self, msg: String) -> None:
        """Objectifs publiés par l’agent vocal (JSON sur ``DEXIA_INTELLIGENT_JOINT_TOPIC``)."""

        raw = str(getattr(msg, "data", "") or "")
        goal = parse_intelligent_goal_json(raw)
        if goal is None:
            return
        kind = goal.get("kind")
        if kind == "speed_preset":
            pr = str(goal.get("preset", "")).strip().lower()
            self.set_voice_motion_preset(pr)
            return
        if kind == "speed_nudge":
            try:
                dlt = int(goal.get("delta", 0))
            except (TypeError, ValueError):
                return
            if dlt in (-1, 1):
                self.nudge_voice_motion_preset(dlt)
            return
        if kind == "home":
            mp = normalize_motion_preset(goal.get("motion_preset"))
            threading.Thread(
                target=self._run_voice_home_worker,
                args=(mp,),
                daemon=True,
                name="dexia-intelligent-home",
            ).start()
            return
        mp = normalize_motion_preset(goal.get("motion_preset"))

        if kind == "joint_deg":
            threading.Thread(
                target=self._run_voice_joint_goal_worker,
                args=(int(goal["joint"]), float(goal["deg"]), mp),
                daemon=True,
                name="dexia-intelligent-joint",
            ).start()
        elif kind == "gripper_m":
            threading.Thread(
                target=self._run_voice_gripper_worker,
                args=(float(goal["position_m"]), mp),
                daemon=True,
                name="dexia-intelligent-gripper",
            ).start()
        elif kind == "gripper_open":
            om = float(os.environ.get("DEXIA_VOICE_GRIPPER_OPEN_M", "0.0"))
            threading.Thread(
                target=self._run_voice_gripper_worker,
                args=(om, mp),
                daemon=True,
                name="dexia-intelligent-gripper",
            ).start()
        elif kind == "gripper_close":
            cm = float(os.environ.get("DEXIA_VOICE_GRIPPER_CLOSE_M", "0.02"))
            threading.Thread(
                target=self._run_voice_gripper_worker,
                args=(cm, mp),
                daemon=True,
                name="dexia-intelligent-gripper",
            ).start()

    def _run_voice_joint_goal_worker(
        self,
        joint_one_based: int,
        angle_deg: float,
        motion_preset: Optional[str] = None,
    ) -> None:
        try:
            self.apply_voice_joint_deg_goal(
                joint_one_based, angle_deg, motion_preset=motion_preset
            )
        except Exception:
            pass

    def _run_voice_gripper_worker(
        self,
        position_m: float,
        motion_preset: Optional[str] = None,
    ) -> None:
        try:
            self.apply_voice_gripper_position_m(
                position_m, motion_preset=motion_preset
            )
        except Exception:
            pass

    def _run_voice_home_worker(self, motion_preset: Optional[str] = None) -> None:
        try:
            self.apply_voice_home(motion_preset=motion_preset)
        except Exception:
            pass

    def apply_voice_home(self, *, motion_preset: Optional[str] = None) -> bool:
        """Retour position initiale : joints 1..6 à 0°, pince inchangée."""

        if self.is_estop():
            return False
        cur = self.get_current_joint_values()
        if len(cur) < 7:
            return False
        target = [0.0] * 6 + [float(cur[6])]
        self._publish_voice_spd_once_blocking(self.voice_spd_for_preset(motion_preset))
        base = float(os.environ.get("DEXIA_INTELLIGENT_HOME_DURATION_S", "3.8"))
        dur = base * self.voice_duration_multiplier(motion_preset)
        return self.plan_and_execute_joints(
            target,
            duration_s=dur,
            skip_moveit=True,
            blocking_hw=True,
            prepend_hw_spd=False,
        )

    def set_voice_motion_preset(self, preset: str) -> bool:
        """Consigne globale de vitesse pour les prochains mouvements vocaux/intelligents."""

        pl = str(preset).strip().lower()
        if pl not in ("slow", "normal", "fast"):
            return False
        with self._lock:
            self._voice_motion_preset = pl
        return True

    def nudge_voice_motion_preset(self, delta: int) -> str:
        """Un cran sur l’échelle slow → normal → fast (delta ``-1`` = plus lent, ``+1`` = plus vite)."""

        order = ("slow", "normal", "fast")
        try:
            step = int(delta)
        except (TypeError, ValueError):
            return self.get_voice_motion_preset()
        if step not in (-1, 1):
            return self.get_voice_motion_preset()
        with self._lock:
            cur = str(self._voice_motion_preset)
            try:
                i = order.index(cur)
            except ValueError:
                i = 1
            j = max(0, min(len(order) - 1, i + step))
            self._voice_motion_preset = order[j]
            return order[j]

    def get_voice_motion_preset(self) -> str:
        with self._lock:
            return str(self._voice_motion_preset)

    def _resolved_motion_preset(self, override: Optional[str]) -> str:
        if override in ("slow", "normal", "fast"):
            return str(override)
        with self._lock:
            return str(self._voice_motion_preset)

    def voice_duration_multiplier(self, motion_preset: Optional[str] = None) -> float:
        p = self._resolved_motion_preset(motion_preset)
        if p == "slow":
            return float(os.environ.get("DEXIA_VOICE_DUR_MULT_SLOW", "2.5"))
        if p == "fast":
            return float(os.environ.get("DEXIA_VOICE_DUR_MULT_FAST", "0.5"))
        return float(os.environ.get("DEXIA_VOICE_DUR_MULT_NORMAL", "1.42"))

    def voice_spd_for_preset(self, motion_preset: Optional[str] = None) -> int:
        """Valeur SPD 8–100 pour le firmware Arduino (boucle MODE 1 / lissage)."""

        p = self._resolved_motion_preset(motion_preset)
        if p == "slow":
            v = int(os.environ.get("DEXIA_VOICE_SPD_SLOW", "20"))
        elif p == "fast":
            v = int(os.environ.get("DEXIA_VOICE_SPD_FAST", "48"))
        else:
            v = int(os.environ.get("DEXIA_VOICE_SPD_NORMAL", "26"))
        return int(max(8, min(100, v)))

    def _publish_voice_spd_once_blocking(self, spd: int) -> None:
        """Envoie ``SPD n`` sur ``/joint_command`` avant les lignes MODE/servo."""

        if String is None or self._joint_command_pub is None or not self._use_ros:
            return
        if not self._publisher_has_subscribers(self._joint_command_pub):
            return
        spd_i = int(max(8, min(100, spd)))
        self._jcmd_lock.acquire(blocking=True)
        try:
            self._joint_command_pub.publish(String(data=f"SPD {spd_i}"))
            if self._inter_jcmd_sec > 0.0:
                time.sleep(self._inter_jcmd_sec)
        finally:
            self._jcmd_lock.release()

    def apply_voice_joint_deg_goal(
        self,
        joint_one_based: int,
        angle_deg: float,
        *,
        motion_preset: Optional[str] = None,
    ) -> bool:
        """Règle le joint ``joint_one_based`` (1–6) sur ``angle_deg`` (°), puis envoie hardware / simulation."""

        if self.is_estop():
            return False
        if joint_one_based < 1 or joint_one_based > 6:
            return False
        cur = self.get_current_joint_values()
        if len(cur) < 7:
            return False
        idx = joint_one_based - 1
        nxt = list(cur)
        nxt[idx] = math.radians(float(angle_deg))
        q6 = self._clip_arm_to_limits(np.array([float(x) for x in nxt[:6]], dtype=float))
        full_t = q6.tolist() + [float(nxt[6])]
        self._publish_voice_spd_once_blocking(self.voice_spd_for_preset(motion_preset))
        base = float(os.environ.get("DEXIA_INTELLIGENT_JOINT_DURATION_S", "3.7"))
        dur = base * self.voice_duration_multiplier(motion_preset)
        return self.plan_and_execute_joints(
            full_t,
            duration_s=dur,
            skip_moveit=True,
            blocking_hw=True,
            prepend_hw_spd=False,
        )

    def apply_voice_gripper_position_m(
        self,
        position_m: float,
        *,
        motion_preset: Optional[str] = None,
    ) -> bool:
        """Règle la pince (``joint_7_left``) en mètres [0 … 0.02], puis envoie au hardware."""

        if self.is_estop():
            return False
        lo, hi = JOINT_LIMITS["joint_7_left"]
        m = float(np.clip(float(position_m), lo, hi))
        cur = self.get_current_joint_values()
        if len(cur) < 7:
            return False
        nxt = list(cur)
        nxt[6] = m
        q6 = self._clip_arm_to_limits(np.array([float(x) for x in nxt[:6]], dtype=float))
        full_t = q6.tolist() + [m]
        self._publish_voice_spd_once_blocking(self.voice_spd_for_preset(motion_preset))
        base = float(os.environ.get("DEXIA_INTELLIGENT_GRIPPER_DURATION_S", "2.45"))
        dur = base * self.voice_duration_multiplier(motion_preset)
        return self.plan_and_execute_joints(
            full_t,
            duration_s=dur,
            skip_moveit=True,
            blocking_hw=True,
            prepend_hw_spd=False,
        )

    def get_current_joint_values(self) -> list[float]:
        with self._lock:
            return self._joints.as_list()

    def get_feedback_version(self) -> int:
        with self._lock:
            return int(self._feedback_version)

    def get_voice_state(self) -> str:
        with self._lock:
            return str(self._voice_state)

    def get_voice_state_version(self) -> int:
        with self._lock:
            return int(self._voice_state_version)

    def set_joint_values(self, joints: list[float], sync_sliders: bool = True) -> None:
        if len(joints) not in (6, 7):
            raise ValueError("Expected 6 or 7 joint values")
        with self._lock:
            self._joints = JointStateArm.from_list(joints)

    @property
    def ros_active(self) -> bool:
        return bool(self._use_ros)

    # --- motion ---

    def clear_stop(self) -> None:
        self._stop_flag.clear()

    def request_stop(self) -> None:
        self._stop_flag.set()

    def stop(self) -> None:
        """Alias for ``request_stop`` (shutdown hooks)."""
        self.request_stop()

    def is_stop_requested(self) -> bool:
        return self._stop_flag.is_set()

    def set_estop(self, active: bool) -> None:
        with self._lock:
            self._estop = active
            if active:
                self._stop_flag.set()

    def is_estop(self) -> bool:
        with self._lock:
            return self._estop

    def set_robot_ok(self, ok: bool) -> None:
        with self._lock:
            self._robot_ok = ok

    def is_robot_ok(self) -> bool:
        with self._lock:
            return self._robot_ok

    def send_serial_rad(self, joints_rad: list[float]) -> bool:
        if self.is_estop():
            return False
        return self._serial.send_joint_command_rad(joints_rad)

    def _publisher_has_subscribers(self, pub: Any) -> bool:
        if pub is None:
            return False
        try:
            return int(pub.get_subscription_count()) > 0
        except Exception:
            return False

    def _effective_trajectory_duration(self, duration_s: float, *, live: bool) -> float:
        """MoveIt/ros2_control need nonzero time_from_start; planned moves use a higher floor by default."""
        duration_s = float(max(duration_s, 1e-6))
        if live:
            lo = float(os.environ.get("DEXIA_LIVE_TRAJECTORY_MIN_DURATION_S", "0.30"))
        else:
            lo = float(os.environ.get("DEXIA_PLANNED_TRAJECTORY_MIN_DURATION_S", "1.75"))
        return max(lo, duration_s)

    def _log_ros_arm_interface_once(self) -> None:
        if self._logged_ros_arm_interface or self._ros_node is None:
            return
        self._logged_ros_arm_interface = True
        logger = self._ros_node.get_logger()
        hw = (
            f"hardware_cmd={self._joint_command_topic!r} (String lines)"
            if self._use_joint_command_topic_for_hw
            else "hardware_cmd=FollowJointTrajectory actions"
        )
        logger.info(
            "DeXia arm → MoveIt / ros2_control: "
            f"FollowJointTrajectory={self._arm_trajectory_action!r}, "
            f"JointTrajectory={self._arm_trajectory_topic!r}, "
            f"joint_names={self._arm_joint_names} (radians); "
            f"gripper FollowJointTrajectory={self._gripper_traj_action!r} "
            f"joint={self._gripper_joint_name!r}. "
            f"{hw}. Set DEXIA_USE_JOINT_COMMAND_TOPIC_FOR_HW=0 to force actions only."
        )

    def _publish_joint_trajectory(
        self,
        target: list[float],
        duration_s: float,
        *,
        live: bool = False,
        avoid_async: bool = False,
    ) -> bool:
        if not self._use_ros or self._ros_node is None or Duration is None:
            return False
        if len(target) != len(self._arm_joint_names):
            self._ros_node.get_logger().warning(
                f"Trajectory positions ({len(target)}) != joint_names ({len(self._arm_joint_names)})"
            )
            return False

        eff_dur = self._effective_trajectory_duration(duration_s, live=live)
        msg = JointTrajectory()
        msg.joint_names = list(self._arm_joint_names)
        point = JointTrajectoryPoint()
        point.positions = [float(x) for x in target]
        sec = int(eff_dur)
        nanosec = int(round((eff_dur - sec) * 1e9))
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)
        msg.points = [point]

        use_topic_only = os.environ.get("DEXIA_ARM_USE_TRAJECTORY_TOPIC_ONLY", "").strip().lower() in {
            "1",
            "true",
            "yes",
            "on",
        }
        if (
            not avoid_async
            and not use_topic_only
            and self._traj_action_client is not None
            and FollowJointTrajectory is not None
        ):
            # Si le serveur n’était pas là au premier essai, re-tester après un délai (bridge / ros2_control démarre souvent après la GUI).
            if self._traj_action_server_ok is False:
                retry_s = float(os.environ.get("DEXIA_ARM_TRAJECTORY_ACTION_RETRY_S", "10.0"))
                if retry_s > 0 and (time.monotonic() - self._traj_action_last_retry_ts) >= retry_s:
                    self._traj_action_server_ok = None

            if self._traj_action_server_ok is None:
                try:
                    if live:
                        wait_s = float(
                            os.environ.get("DEXIA_ARM_TRAJECTORY_ACTION_WAIT_LIVE_S", "0.05")
                        )
                    else:
                        wait_s = float(os.environ.get("DEXIA_ARM_TRAJECTORY_ACTION_WAIT_S", "5.0"))
                    self._traj_action_server_ok = self._traj_action_client.wait_for_server(
                        timeout_sec=wait_s
                    )
                except Exception:
                    self._traj_action_server_ok = False
                self._traj_action_last_retry_ts = time.monotonic()
                if not self._traj_action_server_ok:
                    if not self._arm_traj_fallback_logged:
                        self._arm_traj_fallback_logged = True
                        self._ros_node.get_logger().info(
                            f"No FollowJointTrajectory server at {self._arm_trajectory_action!r} "
                            f"(waited {wait_s:g}s); publishing on {self._arm_trajectory_topic!r} instead. "
                            "Start dexia_trajectory_bridge_node or ros2_control; "
                            "or set DEXIA_ARM_USE_TRAJECTORY_TOPIC_ONLY=1 to silence action checks."
                        )
                elif self._arm_traj_fallback_logged and not self._arm_traj_recovered_logged:
                    self._arm_traj_recovered_logged = True
                    self._ros_node.get_logger().info(
                        f"FollowJointTrajectory server is now available at {self._arm_trajectory_action!r}."
                    )
            if self._traj_action_server_ok:
                goal = FollowJointTrajectory.Goal()
                goal.trajectory = msg
                try:
                    self._traj_action_client.send_goal_async(goal)
                    return True
                except Exception as exc:
                    self._ros_node.get_logger().warning(f"FollowJointTrajectory goal failed: {exc}")

        if self._traj_pub is not None:
            self._traj_pub.publish(msg)
            return True
        return False

    def _publish_gripper_follow_trajectory(
        self,
        position_m: float,
        duration_s: float,
        *,
        live: bool = False,
    ) -> bool:
        """Send one-point FollowJointTrajectory on the gripper action (DeXia real stack)."""

        if not self._use_ros or self._ros_node is None or Duration is None:
            return False
        if self._gripper_traj_action_client is None or FollowJointTrajectory is None:
            return False

        eff_dur = self._effective_trajectory_duration(duration_s, live=live)
        msg = JointTrajectory()
        msg.joint_names = [self._gripper_joint_name]
        point = JointTrajectoryPoint()
        point.positions = [float(position_m)]
        sec = int(eff_dur)
        nanosec = int(round((eff_dur - sec) * 1e9))
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)
        msg.points = [point]

        if self._gripper_traj_action_server_ok is None:
            try:
                wait_s = float(os.environ.get("DEXIA_GRIPPER_TRAJECTORY_ACTION_WAIT_S", "5.0"))
                self._gripper_traj_action_server_ok = self._gripper_traj_action_client.wait_for_server(
                    timeout_sec=wait_s
                )
            except Exception:
                self._gripper_traj_action_server_ok = False
        if not self._gripper_traj_action_server_ok:
            return False
        try:
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = msg
            self._gripper_traj_action_client.send_goal_async(goal)
            return True
        except Exception as exc:
            self._ros_node.get_logger().warning(f"Gripper FollowJointTrajectory goal failed: {exc}")
            return False

    def _emit_per_joint_cmd_topics(self, joints_seven: list[float]) -> None:
        """Optional Float64 publishers for arduino_bridge per-joint topics (see DEXIA_PUBLISH_PER_JOINT_CMD_TOPICS)."""

        if not self._publish_per_joint_cmd_topics or not self._per_joint_cmd_pubs or Float64 is None:
            return
        if len(joints_seven) < 7:
            return
        for i, jn in enumerate(self._arm_joint_names):
            pub = self._per_joint_cmd_pubs.get(jn)
            if pub is not None:
                m = Float64()
                m.data = float(joints_seven[i])
                pub.publish(m)
        pubg = self._per_joint_cmd_pubs.get(self._gripper_joint_name)
        if pubg is not None:
            mg = Float64()
            mg.data = float(joints_seven[6])
            pubg.publish(mg)

    def _joint_rad_by_name(self, j7: list[float]) -> dict[str, float]:
        out: dict[str, float] = {}
        for i, name in enumerate(self._arm_joint_names):
            out[name] = float(j7[i])
        out[self._gripper_joint_name] = float(j7[6])
        return out

    def _maybe_prepend_hw_default_spd_blocking(self) -> None:
        """Publie une fois ``SPD n`` avant une rafale ``MODE 0`` (ralentit la boucle Arduino)."""

        if not self._hw_publish_spd or String is None or self._joint_command_pub is None:
            return
        if not self._publisher_has_subscribers(self._joint_command_pub):
            return
        self._joint_command_pub.publish(String(data=f"SPD {self._hw_default_spd}"))
        if self._inter_jcmd_sec > 0.0:
            time.sleep(self._inter_jcmd_sec)

    def _build_hw_joint_command_lines(self, j7: list[float]) -> list[str]:
        """MODE 0 + seven ``servo deg`` lines for ``arduino_bridge_node`` (same as trajectory bridge output)."""

        rad_by = self._joint_rad_by_name(j7)
        lines = ["MODE 0"]
        for jn in JOINT_ORDER:
            rad = rad_by.get(jn)
            if rad is None:
                continue
            deg = joint_to_deg(rad, jn)
            servo = JOINT_TO_SERVO[jn]
            lines.append(f"{servo} {deg:.1f}")
        return lines

    def _enqueue_joint_command_strings(
        self,
        j7: list[float],
        *,
        prepend_hw_spd: bool = True,
    ) -> bool:
        """Publish /joint_command asynchronously (avoids blocking Qt; serializes bursts)."""

        if self._joint_command_pub is None or String is None or not self._use_ros:
            return False
        if not self._publisher_has_subscribers(self._joint_command_pub):
            return False
        lines = self._build_hw_joint_command_lines(j7)

        def worker() -> None:
            if not self._jcmd_lock.acquire(blocking=False):
                return
            try:
                if prepend_hw_spd:
                    self._maybe_prepend_hw_default_spd_blocking()
                for line in lines:
                    if self._joint_command_pub is None:
                        break
                    self._joint_command_pub.publish(String(data=line))
                    if self._inter_jcmd_sec > 0.0:
                        time.sleep(self._inter_jcmd_sec)
            finally:
                self._jcmd_lock.release()

        threading.Thread(target=worker, daemon=True).start()
        return True

    def _enqueue_joint_command_strings_blocking(
        self,
        j7: list[float],
        *,
        prepend_hw_spd: bool = True,
    ) -> bool:
        """Même protocole que ``_enqueue_joint_command_strings`` mais dans le thread courant.

        Utilisé pour enchaîner les poses une après l’autre (PLAY trajectoire) sans chevaucher
        deux envois série / ``/joint_command``.
        """

        if self._joint_command_pub is None or String is None or not self._use_ros:
            return False
        if not self._publisher_has_subscribers(self._joint_command_pub):
            return False
        lines = self._build_hw_joint_command_lines(j7)
        self._jcmd_lock.acquire(blocking=True)
        try:
            if prepend_hw_spd:
                self._maybe_prepend_hw_default_spd_blocking()
            for line in lines:
                if self._joint_command_pub is None:
                    break
                self._joint_command_pub.publish(String(data=line))
                if self._inter_jcmd_sec > 0.0:
                    time.sleep(self._inter_jcmd_sec)
        finally:
            self._jcmd_lock.release()
        return True

    def _publish_gripper_rad_as_string(self, position_m: float) -> bool:
        if self._joint_command_pub is None or String is None:
            return False
        if not self._publisher_has_subscribers(self._joint_command_pub):
            return False
        jn = self._gripper_joint_name
        if jn not in JOINT_TO_SERVO:
            return False
        deg = joint_to_deg(float(position_m), jn)
        servo = JOINT_TO_SERVO[jn]

        def worker() -> None:
            if not self._jcmd_lock.acquire(blocking=False):
                return
            try:
                self._maybe_prepend_hw_default_spd_blocking()
                self._joint_command_pub.publish(String(data="MODE 0"))
                if self._gripper_jcmd_inter_sec > 0.0:
                    time.sleep(self._gripper_jcmd_inter_sec)
                self._joint_command_pub.publish(String(data=f"{servo} {deg:.1f}"))
            finally:
                self._jcmd_lock.release()

        threading.Thread(target=worker, daemon=True).start()
        return True

    def _publish_bridge_joint_command(self, joints: list[float]) -> bool:
        if not self._use_ros or self._bridge_joint_cmd_pub is None or self._ros_node is None:
            return False
        if not self._publisher_has_subscribers(self._bridge_joint_cmd_pub):
            return False

        msg = JointState()
        msg.header.stamp = self._ros_node.get_clock().now().to_msg()
        msg.name = list(self._arm_joint_names)
        msg.position = [float(v) for v in joints]
        self._bridge_joint_cmd_pub.publish(msg)
        return True

    def publish_current_joint_state(self, joints: list[float] | None = None) -> bool:
        if not self._use_ros or self._joint_state_pub is None or self._ros_node is None:
            return False
        if rclpy is not None and not rclpy.ok():
            return False
        if os.environ.get("DEXIA_PUBLISH_JOINT_STATES", "1").strip().lower() in {
            "0",
            "false",
            "no",
            "off",
        }:
            return False

        now = time.time()
        if self._joint_pub_conflict_check_ts == 0.0 or now - self._joint_pub_conflict_check_ts >= 2.0:
            self._joint_pub_conflict_check_ts = now
            n = joint_states_publisher_count()
            if n is not None:
                self._skip_joint_state_publish = n > 1
        if self._skip_joint_state_publish:
            return False

        values = self.get_current_joint_values() if joints is None else list(joints)
        if len(values) == 6:
            values = values + [0.0]
        if len(values) != 7:
            return False

        msg = JointState()
        msg.header.stamp = self._ros_node.get_clock().now().to_msg()
        gj = self._gripper_joint_name
        g = float(values[6])
        if gj == "joint_7_left":
            msg.name = list(self._arm_joint_names) + ["joint_7_left", "joint_7_right"]
            msg.position = [float(v) for v in values[:6]] + [g, g]
        else:
            msg.name = list(self._arm_joint_names) + [gj]
            msg.position = [float(v) for v in values[:6]] + [g]
        try:
            self._joint_state_pub.publish(msg)
        except Exception:
            with self._lock:
                self._use_ros = False
            return False
        return True

    def publish_robot_description(self, urdf_text: str) -> bool:
        if (
            not self._use_ros
            or self._robot_description_pub is None
            or self._ros_node is None
            or String is None
        ):
            return False
        text = urdf_text.strip()
        if not text:
            return False

        msg = String()
        msg.data = text
        self._robot_description_pub.publish(msg)
        return True

    def send_live_joint_command(self, joints: list[float], duration_s: float = 0.24) -> bool:
        """Low-latency command used by slider free-motion mode."""

        if self.is_estop():
            return False
        if len(joints) not in (6, 7):
            return False

        self.set_joint_values(joints)
        arm6 = [float(x) for x in joints[:6]]

        now = time.time()
        should_publish = (now - self._last_live_cmd_ts) >= self._live_cmd_period_s
        j7 = list(joints)
        if len(j7) == 6:
            j7 = j7 + [float(self.get_current_joint_values()[6])]
        if should_publish:
            string_hw_sent = False
            if self._use_joint_command_topic_for_hw:
                string_hw_sent = self._enqueue_joint_command_strings(j7)
            sent = bool(string_hw_sent)
            if not sent:
                # Fallback: FollowJointTrajectory (fails if several servers share the same action name).
                bridge_first_env = os.environ.get("DEXIA_LIVE_BRIDGE_FIRST", "").strip().lower()
                # By default in manual mode, avoid blocking checks on action servers.
                bridge_first = (
                    bridge_first_env in ("1", "true", "yes", "on")
                    if bridge_first_env
                    else True
                )
                eff = self._effective_trajectory_duration(max(0.1, duration_s), live=True)
                if bridge_first:
                    sent = self._publish_bridge_joint_command(arm6)
                    if not sent:
                        sent = self._publish_joint_trajectory(arm6, eff, live=True)
                else:
                    sent = self._publish_joint_trajectory(arm6, eff, live=True)
                    if not sent:
                        sent = self._publish_bridge_joint_command(arm6)
            self._last_live_cmd_ts = now

            if not string_hw_sent:
                if len(j7) >= 7 and (now - self._last_gripper_live_ts) >= self._live_gripper_cmd_period_s:
                    g_eff = self._effective_trajectory_duration(max(0.1, duration_s), live=True)
                    self._publish_gripper_follow_trajectory(float(j7[6]), g_eff, live=True)
                    self._last_gripper_live_ts = now

            self._emit_per_joint_cmd_topics(j7)

        if self._serial.is_open:
            self.send_serial_rad(arm6)

        return True

    def _ensure_move_group_action_client(self) -> bool:
        """Crée l’ActionClient MoveGroup au premier besoin (après imports moveit_msgs)."""

        if not self._use_ros or self._ros_node is None or not self._use_moveit_move_group:
            return False
        if ActionClient is None:
            return False
        if _move_group_types() is None:
            return False
        if self._move_group_client is not None:
            return True
        try:
            mg = _move_group_types()
            if mg is None:
                return False
            self._move_group_client = ActionClient(
                self._ros_node,
                mg["MoveGroup"],
                self._active_move_group_action,
            )
            self._move_group_server_checked = False
            self._move_group_server_ok = False
            return True
        except Exception:
            self._move_group_client = None
            return False

    def _move_group_wait_future(self, fut: Any, timeout_sec: float) -> bool:
        """Attend une future action ROS sans bloquer l’exécuteur (spin dans un thread dédié)."""

        t0 = time.time()
        while time.time() - t0 < timeout_sec:
            if self.is_stop_requested() or self.is_estop():
                return False
            if fut.done():
                return True
            time.sleep(0.02)
        return bool(fut.done())

    def _move_group_plan_and_execute(self, req: Any, timeout_sec: float = 180.0) -> bool:
        """Plan + exécution MoveIt via l’action ``move_group/move_action`` (OMPL, collisions)."""

        if not self._use_ros or self._ros_node is None or not self._use_moveit_move_group:
            return False
        if not self._ensure_move_group_action_client():
            return False
        mg = _move_group_types()
        if mg is None or self._move_group_client is None:
            return False

        if not self._move_group_server_checked:
            wait_s = float(os.environ.get("DEXIA_MOVE_GROUP_SERVER_WAIT_S", "8.0"))
            self._move_group_server_ok = False
            for action_name in self._move_group_action_candidates:
                if action_name != self._active_move_group_action or self._move_group_client is None:
                    self._active_move_group_action = action_name
                    self._move_group_client = ActionClient(
                        self._ros_node,
                        mg["MoveGroup"],
                        self._active_move_group_action,
                    )
                try:
                    self._move_group_server_ok = bool(
                        self._move_group_client.wait_for_server(timeout_sec=max(0.5, wait_s))
                    )
                except Exception:
                    self._move_group_server_ok = False
                if self._move_group_server_ok:
                    break
            self._move_group_server_checked = True
            if not self._move_group_server_ok:
                self._ros_node.get_logger().info(
                    "MoveGroup non joignable sur "
                    f"{self._move_group_action_candidates!r} (move_group non lancé ou autre namespace). "
                    "Planification : IK / trajectoire simple. Pour MoveIt : lancer la stack "
                    "(ex. ros2 launch moveit_bridge dexia_moveit_stack.launch.py) ou définir "
                    "DEXIA_MOVE_GROUP_ACTION si l’action diffère (ex. /mon_ns/move_group/move_action)."
                )

        if not self._move_group_server_ok:
            return False

        goal_msg = mg["MoveGroup"].Goal()
        goal_msg.request = req
        goal_msg.planning_options = mg["PlanningOptions"]()
        goal_msg.planning_options.plan_only = False

        try:
            send_future = self._move_group_client.send_goal_async(goal_msg)
        except Exception as exc:
            self._ros_node.get_logger().warning(f"MoveGroup send_goal_async: {exc}")
            return False

        if not self._move_group_wait_future(send_future, timeout_sec):
            self._ros_node.get_logger().warning("MoveGroup: timeout envoi objectif.")
            return False
        try:
            goal_handle = send_future.result()
        except Exception as exc:
            self._ros_node.get_logger().warning(f"MoveGroup goal_handle: {exc}")
            return False
        if goal_handle is None or not goal_handle.accepted:
            self._ros_node.get_logger().warning("MoveGroup: objectif refusé.")
            return False

        res_future = goal_handle.get_result_async()
        if not self._move_group_wait_future(res_future, timeout_sec):
            self._ros_node.get_logger().warning("MoveGroup: timeout exécution.")
            try:
                goal_handle.cancel_goal_async()
            except Exception:
                pass
            return False
        try:
            result_wrap = res_future.result()
            res = result_wrap.result if result_wrap is not None else None
        except Exception as exc:
            self._ros_node.get_logger().warning(f"MoveGroup résultat: {exc}")
            return False
        if res is None:
            return False
        ok = int(res.error_code.val) == int(mg["MoveItErrorCodes"].SUCCESS)
        if not ok:
            msg = f"MoveGroup échec error_code={int(res.error_code.val)}"
            # Les appels joints/pose retombent souvent sur trajectoire simple ; éviter le spam WARN.
            if os.environ.get("DEXIA_MOVEIT_LOG_FAILURES", "").strip().lower() in {
                "1",
                "true",
                "yes",
                "on",
            }:
                self._ros_node.get_logger().warning(msg)
            else:
                self._ros_node.get_logger().debug(msg)
        return bool(ok)

    def _build_move_group_pose_request(self, pose_xyzrpy: list[float]) -> Any:
        """Requête MoveIt : sphère de position + orientation cible sur ``_moveit_ee_link``."""

        T = _move_group_types()
        if T is None:
            raise RuntimeError("moveit_msgs indisponible")

        x, y, z = float(pose_xyzrpy[0]), float(pose_xyzrpy[1]), float(pose_xyzrpy[2])
        rr, rp, ry = float(pose_xyzrpy[3]), float(pose_xyzrpy[4]), float(pose_xyzrpy[5])
        qx, qy, qz, qw = rpy_to_quaternion_xyzw(rr, rp, ry)

        header = T["Header"]()
        header.frame_id = self._moveit_planning_frame

        goal_pose = T["Pose"]()
        goal_pose.position = T["Point"](x=x, y=y, z=z)
        goal_pose.orientation = T["Quaternion"](x=qx, y=qy, z=qz, w=qw)

        sphere = T["SolidPrimitive"]()
        sphere.type = T["SolidPrimitive"].SPHERE
        sphere.dimensions = [float(max(1e-4, self._moveit_pos_radius))]

        region_pose = T["Pose"]()
        region_pose.position = goal_pose.position
        region_pose.orientation = T["Quaternion"](x=0.0, y=0.0, z=0.0, w=1.0)

        bv = T["BoundingVolume"]()
        bv.primitives = [sphere]
        bv.primitive_poses = [region_pose]

        pc = T["PositionConstraint"]()
        pc.header = header
        pc.link_name = self._moveit_ee_link
        pc.target_point_offset = T["Vector3"](x=0.0, y=0.0, z=0.0)
        pc.constraint_region = bv
        pc.weight = 1.0

        c = T["Constraints"]()
        c.position_constraints = [pc]
        if self._moveit_use_orientation_constraint:
            oc = T["OrientationConstraint"]()
            oc.header = header
            oc.link_name = self._moveit_ee_link
            oc.orientation = T["Quaternion"](x=qx, y=qy, z=qz, w=qw)
            ot = float(max(0.05, self._moveit_ori_tol))
            oc.absolute_x_axis_tolerance = ot
            oc.absolute_y_axis_tolerance = ot
            oc.absolute_z_axis_tolerance = ot
            oc.weight = 1.0
            c.orientation_constraints = [oc]
        # Soft anti-spin: keep each joint near current configuration while allowing IK freedom.
        cur = self.get_current_joint_values()
        prox_tol = float(max(0.3, min(2.8, self._moveit_joint_proximity_tol)))
        for i, name in enumerate(self._arm_joint_names):
            jc = T["JointConstraint"]()
            jc.joint_name = name
            jc.position = float(cur[i])
            jc.tolerance_above = prox_tol
            jc.tolerance_below = prox_tol
            jc.weight = 0.15
            c.joint_constraints.append(jc)

        req = T["MotionPlanRequest"]()
        req.group_name = self._moveit_group_name
        req.num_planning_attempts = max(1, self._moveit_planning_attempts)
        req.allowed_planning_time = float(max(0.5, self._moveit_planning_time))
        req.max_velocity_scaling_factor = float(
            max(0.05, min(1.0, self._moveit_vel_scale))
        )
        req.max_acceleration_scaling_factor = float(
            max(0.05, min(1.0, self._moveit_acc_scale))
        )
        req.goal_constraints = [c]
        req.start_state = T["RobotState"]()
        req.start_state.is_diff = True
        return req

    def _build_move_group_joint_request(self, joints6: list[float]) -> Any:
        """Objectif articulaire (6 positions) pour le groupe ``dexia_arm``."""

        T = _move_group_types()
        if T is None:
            raise RuntimeError("moveit_msgs indisponible")

        c = T["Constraints"]()
        tol = float(os.environ.get("DEXIA_MOVEIT_JOINT_TOLERANCE_RAD", "0.06"))
        for i, name in enumerate(self._arm_joint_names):
            jc = T["JointConstraint"]()
            jc.joint_name = name
            jc.position = float(joints6[i])
            jc.tolerance_above = tol
            jc.tolerance_below = tol
            jc.weight = 1.0
            c.joint_constraints.append(jc)

        req = T["MotionPlanRequest"]()
        req.group_name = self._moveit_group_name
        req.num_planning_attempts = max(1, self._moveit_planning_attempts)
        req.allowed_planning_time = float(max(0.5, self._moveit_planning_time))
        req.max_velocity_scaling_factor = float(
            max(0.05, min(1.0, self._moveit_vel_scale))
        )
        req.max_acceleration_scaling_factor = float(
            max(0.05, min(1.0, self._moveit_acc_scale))
        )
        req.goal_constraints = [c]
        req.start_state = T["RobotState"]()
        req.start_state.is_diff = True
        return req

    def plan_and_execute_joints(
        self,
        target: list[float],
        duration_s: float = 3.0,
        *,
        skip_moveit: bool = False,
        blocking_hw: bool = False,
        prepend_hw_spd: bool = True,
    ) -> bool:
        """Plan MoveIt (espace articulaire) si disponible, sinon trajectoire ROS / série.

        ``skip_moveit=True`` : envoi direct consigne articulaire (série / joint_command /
        trajectoire ROS), sans action MoveGroup — utile pour rejouer une trajectoire
        enregistrée sans erreurs MoveIt ni logs d'échec.

        ``blocking_hw=True`` : envoi ``/joint_command`` dans le thread courant (pas de thread
        détaché), pour que la pose suivante ne parte pas avant la fin du flux série de la pose
        courante.

        ``prepend_hw_spd=False`` : ne pas envoyer ``SPD`` matériel par défaut (déjà fait pour la voix).
        """

        if self.is_estop():
            return False
        if len(target) not in (6, 7):
            return False

        if len(target) == 6:
            g0 = self.get_current_joint_values()[6]
            full_t = target + [g0]
        else:
            full_t = list(target)
        q6 = self._clip_arm_to_limits(np.array([float(v) for v in full_t[:6]], dtype=float))
        full_t = q6.tolist() + [float(full_t[6])]

        moveit_ok = False
        if not skip_moveit and self._use_moveit_move_group:
            try:
                if self._ensure_move_group_action_client():
                    req = self._build_move_group_joint_request([float(x) for x in q6.tolist()])
                    moveit_ok = self._move_group_plan_and_execute(req)
            except Exception as exc:
                if self._ros_node is not None:
                    self._ros_node.get_logger().warning(f"MoveGroup joints: {exc}")
                moveit_ok = False

        if moveit_ok:
            self.set_joint_values(full_t)
            return True

        if (
            self._use_joint_command_topic_for_hw
            and self._joint_command_pub is not None
            and self._publisher_has_subscribers(self._joint_command_pub)
        ):
            if blocking_hw:
                self._enqueue_joint_command_strings_blocking(
                    full_t, prepend_hw_spd=prepend_hw_spd
                )
            else:
                self._enqueue_joint_command_strings(
                    full_t, prepend_hw_spd=prepend_hw_spd
                )
        else:
            self._publish_joint_trajectory(
                full_t[:6], duration_s, live=False, avoid_async=blocking_hw
            )
            self._publish_gripper_follow_trajectory(float(full_t[6]), duration_s, live=False)

        if self._serial.is_open:
            self.send_serial_rad(full_t[:6])

        t0 = time.time()
        start = np.array(self.get_current_joint_values())
        end = np.array(full_t)
        while time.time() - t0 < duration_s:
            if self.is_stop_requested() or self.is_estop():
                return False
            alpha = min(1.0, (time.time() - t0) / max(duration_s, 1e-6))
            interp = (1.0 - alpha) * start + alpha * end
            self.set_joint_values(interp.tolist())
            time.sleep(0.02)

        self.set_joint_values(full_t)
        return True

    def plan_and_execute_pose(self, pose_xyzrpy: list[float], duration_s: float = 3.0) -> bool:
        """
        Pose cartésienne [x,y,z,roll,pitch,yaw] en mètres / radians.

        Si MoveIt (action MoveGroup) est joignable : planification OMPL + exécution
        collision-aware sur le groupe ``DEXIA_MOVEIT_GROUP_NAME``.
        Sinon : IK numérique interne (démo / secours).
        """

        if len(pose_xyzrpy) != 6:
            return False

        if self._use_moveit_move_group:
            try:
                if self._ensure_move_group_action_client():
                    req = self._build_move_group_pose_request([float(x) for x in pose_xyzrpy])
                    if self._move_group_plan_and_execute(req):
                        return True
            except Exception as exc:
                if self._ros_node is not None:
                    self._ros_node.get_logger().warning(f"MoveGroup pose: {exc}")

        target_pos = np.array(pose_xyzrpy[:3], dtype=float)
        target_rpy = np.array(pose_xyzrpy[3:], dtype=float)
        q_seed = np.array(self.get_current_joint_values()[:6], dtype=float)

        def ik_fk(q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
            with self._lock:
                g = float(self._joints.gripper_m)
            ee = end_effector_pose_from_resolved_urdf(list(q.tolist()) + [g])
            if ee is not None:
                return ee
            return simple_6dof_forward_kinematics(q.tolist())

        def ik_cost(q: np.ndarray) -> float:
            p, R = ik_fk(q)
            roll, pitch, yaw = rotation_matrix_to_rpy(R)
            e_pos = np.linalg.norm(p - target_pos)
            e_ori = abs(roll - target_rpy[0]) + abs(pitch - target_rpy[1]) + abs(yaw - target_rpy[2])
            e_reg = np.linalg.norm(q - q_seed)
            return float(e_pos + 0.2 * e_ori + 0.03 * e_reg)

        q = q_seed.copy()
        lr = 0.22
        for _ in range(110):
            if self.is_stop_requested():
                return False
            cost0 = ik_cost(q)
            grad = np.zeros(6)
            eps = 1e-3
            for j in range(6):
                dq = q.copy()
                dq[j] += eps
                grad[j] = (ik_cost(dq) - cost0) / eps
            q -= lr * grad
            q = self._clip_arm_to_limits(q)
            if cost0 < 0.01:
                break

        q = self._clip_arm_to_limits(q)
        return self.plan_and_execute_joints(q.tolist(), duration_s=duration_s)

    def _send_gripper_action(self, open_cmd: bool) -> bool:
        if self._gripper_action_client is None or GripperCommand is None:
            return False
        try:
            if not self._gripper_action_client.wait_for_server(timeout_sec=0.2):
                return False
            goal = GripperCommand.Goal()
            goal.command.position = self._gripper_open_pos if open_cmd else self._gripper_close_pos
            goal.command.max_effort = 10.0
            self._gripper_action_client.send_goal_async(goal)
            return True
        except Exception:
            return False

    def execute_gripper(self, state: str) -> bool:
        if self.is_estop():
            return False

        open_cmd = state.lower() == "open"
        pos = self._gripper_open_pos if open_cmd else self._gripper_close_pos
        ros_sent = False
        if self._bridge_gripper_cmd_pub is not None and self._publisher_has_subscribers(self._bridge_gripper_cmd_pub):
            msg = String()
            msg.data = "OPEN" if open_cmd else "CLOSE"
            self._bridge_gripper_cmd_pub.publish(msg)
            ros_sent = True
        if not ros_sent and self._use_joint_command_topic_for_hw:
            ros_sent = self._publish_gripper_rad_as_string(pos)
        if not ros_sent:
            ros_sent = self._publish_gripper_follow_trajectory(pos, 0.4, live=False)
        if not ros_sent:
            ros_sent = self._send_gripper_action(open_cmd)

        line = "GRIPPER:OPEN" if open_cmd else "GRIPPER:CLOSE"
        serial_sent = self._serial.send_line(line)

        # Toujours refléter la commande dans l’état interne (simulation + lecture télémétrie / vue 3D),
        # même si aucun bus matériel n’a accepté la commande (ROS désactivé, pas d’abonnés, etc.).
        cur = self.get_current_joint_values()
        arm6 = list(cur[:6]) if len(cur) >= 6 else [0.0] * 6
        new_j = arm6 + [float(pos)]
        self.set_joint_values(new_j)
        with self._lock:
            self._feedback_version += 1
        try:
            self.publish_current_joint_state(new_j)
        except Exception:
            pass

        return True

    @property
    def serial_bridge(self) -> SerialArduinoBridge:
        return self._serial
