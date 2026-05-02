import os
from pathlib import Path

urdf_path = str(Path(__file__).resolve().parents[2] / "src/moveit_resources/panda_description/urdf/my_custom_arm.urdf")

# Define the groupings of STLs into Links
links_stl_mapping = {
    "base_link": [
        "Fixed_base.stl", "Support_Leg_1.stl", "Support_Leg_2.stl", 
        "Support_Leg_3.stl", "Support_Leg_4.stl", "Support_Leg_5.stl"
    ],
    "link_1": [
        "Rotating_base.stl", "Rotating_base_central_cover.stl", 
        "Rotating_base_adapter_for_servo1.stl", "Rotating_base_adapter_for_servo2.stl"
    ],
    "link_2": [
        "Arm_part_for_servos.stl", "Arm_part_for_shafts.stl"
    ],
    "link_3": [
        "Forearm–Arm_joint_1.stl", "Forearm–Arm_joint_2.stl", 
        "Forearm–Arm_joint_3.stl", "Forearm–Arm_joint_4.stl", "Forearm–Arm_joint_5.stl"
    ],
    "link_4": [
        "Forearm_for_servo.stl", "Forearm_part_for_shaft.stl", 
        "Forearm_rotation_joint_1.stl", "Forearm_rotation_joint_2.stl"
    ],
    "link_5": [
        "Gripper_joint_(servo).stl", "Gripper_joint_(shaft).stl", "Gripper_joint_connector.stl"
    ],
    "link_6": [
        "Rotary_Body_of_the_Gripper.stl", "Gripper_servo_housing_(rotary_part).stl", 
        "Gripper_shaft_support.stl", "Gripper_cover.stl", "Rack_gear_housing.stl", 
        "Servo_mount_for_gripper_rotation.stl"
    ],
    "gripper_left": [
        "Gripper_finger_1.stl", "Rack_gear_1.stl", "Gripper_gear.stl"
    ],
    "gripper_right": [
        "Gripper_finger_2.stl", "Rack_gear_2.stl"
    ]
}

urdf_content = """<?xml version="1.0"?>
<robot name="custom_arm_6dof">

  <material name="white">
    <color rgba="1.0 1.0 1.0 1.0"/>
  </material>

"""

def gen_link(link_name, stl_list):
    content = f'  <link name="{link_name}">\n'
    for stl in stl_list:
        content += f"""    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://moveit_resources_panda_description/meshes/my_arm/{stl}" scale="0.001 0.001 0.001"/>
      </geometry>
      <material name="white"/>
    </visual>
"""
    content += "  </link>\n\n"
    return content

for link_name, stls in links_stl_mapping.items():
    urdf_content += gen_link(link_name, stls)

# JOINT 1: Base Rotation (Yaw - Vertical movement/rotation axis z)
urdf_content += """
  <joint name="joint_1" type="revolute">
    <parent link="base_link"/>
    <child link="link_1"/>
    <origin xyz="0 0 0.10" rpy="0 0 0"/>
    <axis xyz="0 0 1"/> <!-- Tourne horizontalement -->
    <limit lower="-3.14" upper="3.14" effort="10" velocity="1.0"/>
  </joint>

"""

# JOINT 2: Shoulder Pitch (Vertical Up/Down axis y)
urdf_content += """
  <joint name="joint_2" type="revolute">
    <parent link="link_1"/>
    <child link="link_2"/>
    <origin xyz="0 0 0.10" rpy="0 0 0"/>
    <axis xyz="0 1 0"/> <!-- Mouvement vertical -->
    <limit lower="-1.57" upper="1.57" effort="10" velocity="1.0"/>
  </joint>

"""

# JOINT 3: Elbow Pitch (Vertical Up/Down axis y)
urdf_content += """
  <joint name="joint_3" type="revolute">
    <parent link="link_2"/>
    <child link="link_3"/>
    <origin xyz="0 0 0.15" rpy="0 0 0"/>
    <axis xyz="0 1 0"/> <!-- Mouvement vertical -->
    <limit lower="-1.57" upper="1.57" effort="10" velocity="1.0"/>
  </joint>

"""

# JOINT 4: Forearm Roll or Pitch? Assuming Roll matching Panda logic (axis x)
urdf_content += """
  <joint name="joint_4" type="revolute">
    <parent link="link_3"/>
    <child link="link_4"/>
    <origin xyz="0 0 0.15" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="1.0"/>
  </joint>

"""

# JOINT 5: Wrist Pitch (Vertical axis y)
urdf_content += """
  <joint name="joint_5" type="revolute">
    <parent link="link_4"/>
    <child link="link_5"/>
    <origin xyz="0 0 0.10" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.57" upper="1.57" effort="10" velocity="1.0"/>
  </joint>

"""

# JOINT 6: Wrist Roll (Rotation axis z or x)
urdf_content += """
  <joint name="joint_6" type="revolute">
    <parent link="link_5"/>
    <child link="link_6"/>
    <origin xyz="0 0 0.05" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="1.0"/>
  </joint>

"""

# JOINT 7: Gripper (Prismatic)
urdf_content += """
  <joint name="joint_7_left" type="prismatic">
    <parent link="link_6"/>
    <child link="gripper_left"/>
    <origin xyz="0 0 0.05" rpy="0 0 0"/>
    <axis xyz="0 1 0"/> <!-- Translation -->
    <limit lower="0.0" upper="0.05" effort="10" velocity="1.0"/>
  </joint>

  <joint name="joint_7_right" type="prismatic">
    <parent link="link_6"/>
    <child link="gripper_right"/>
    <origin xyz="0 0 0.05" rpy="0 0 0"/>
    <axis xyz="0 -1 0"/> <!-- Translation opposite direction -->
    <limit lower="0.0" upper="0.05" effort="10" velocity="1.0"/>
    <mimic joint="joint_7_left"/>
  </joint>

</robot>
"""

with open(urdf_path, "w") as out:
    out.write(urdf_content)

print("Generated Kinematic URDF with 6 Revolute Joints + 1 Prismatic Gripper")
