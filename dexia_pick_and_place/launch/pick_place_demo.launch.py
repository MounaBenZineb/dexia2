from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("custom_arm", package_name="moveit_bridge")
        .robot_description(file_path="config/panda.urdf.xacro")
        .robot_description_semantic(file_path="config/custom_arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .trajectory_execution(file_path="config/gripper_moveit_controllers.yaml")
        .to_dict()
    )

    pick_place_demo = Node(
        package="dexia_pick_and_place",
        executable="mtc_tutorial",
        output="screen",
        parameters=[moveit_config],
    )

    return LaunchDescription([pick_place_demo])
