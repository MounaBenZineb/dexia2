import os
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]
mesh_dir = str(_ROOT / "src/moveit_resources/panda_description/meshes/my_arm")
files = [f for f in os.listdir(mesh_dir) if f.endswith('.stl')]

urdf_path = str(_ROOT / "src/moveit_resources/panda_description/urdf/my_custom_arm.urdf")

urdf_content = """<?xml version="1.0"?>
<robot name="custom_arm_full">

  <material name="white">
    <color rgba="1.0 1.0 1.0 1.0"/>
  </material>

  <link name="base_link">
"""

# Link 0 is base_link which will just be a dummy
urdf_content += """    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.001 0.001 0.001"/>
      </geometry>
    </visual>
  </link>
"""

# Add every piece as a child of base_link for now (fixed at 0,0,0) to see if they align by global origin
for idx, f in enumerate(sorted(files)):
    link_name = f'link_{idx}'
    # Define link
    urdf_content += f"""
  <link name="{link_name}">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://moveit_resources_panda_description/meshes/my_arm/{f}" scale="0.001 0.001 0.001"/>
      </geometry>
      <material name="white"/>
    </visual>
  </link>
"""
    # Define joint
    urdf_content += f"""
  <joint name="joint_{idx}" type="fixed">
    <parent link="base_link"/>
    <child link="{link_name}"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
"""

urdf_content += "</robot>\n"

with open(urdf_path, "w") as out:
    out.write(urdf_content)

print(f"Generated URDF with {len(files)} pieces in White.")
