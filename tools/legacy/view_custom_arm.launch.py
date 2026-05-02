"""Visualisation rapide du bras Dexia (URDF mesh) + RViz — lancer depuis la racine du workspace."""
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def _workspace_root() -> Path:
    p = Path(__file__).resolve()
    for anc in p.parents:
        if (anc / "src" / "mon_robot_description").is_dir():
            return anc
    return p.parents[2]


_WS = _workspace_root()


def generate_launch_description():
    urdf_file = _WS / "src" / "mon_robot_description" / "urdf" / "robot.urdf"
    with open(urdf_file, "r", encoding="utf-8") as infp:
        robot_desc = infp.read()

    rviz_cfg = _WS / "config" / "custom.rviz"
    rviz_args = ["-d", str(rviz_cfg)] if rviz_cfg.is_file() else []

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_desc}],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            name="joint_state_publisher_gui",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=rviz_args,
        ),
    ]
    return LaunchDescription(nodes)
