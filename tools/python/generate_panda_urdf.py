import os
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]
urdf_path = str(_ROOT / "src/moveit_resources/panda_description/urdf/panda.urdf")
mesh_dir = str(_ROOT / "src/moveit_resources/panda_description/meshes/my_arm")

pivots_mm = [
    ("panda_link0",    0.0,    0.0,   0.0),   
    ("panda_link1",   -0.1,   65.0,   0.0),   
    ("panda_link2",   -0.1,  114.0,  20.0),   
    ("panda_link3",   -0.1,  240.0,  20.0),   
    ("panda_link4",    0.0,  294.7,  20.0),   
    ("panda_link5",   -4.5,  377.0,  15.5),   
    ("panda_link6",    0.0,  453.8,  14.0),   
    ("panda_link8",    0.0,  453.8,  14.0),   # dummy flange
]
O = [(p[1]/1000.0, p[2]/1000.0, p[3]/1000.0) for p in pivots_mm]

links_stl_mapping = {
    "panda_link0": [
        "Fixed_base.stl", "Support_Leg_1.stl", "Support_Leg_2.stl", 
        "Support_Leg_3.stl", "Support_Leg_4.stl", "Support_Leg_5.stl"
    ],
    "panda_link1": [
        "Rotating_base.stl", "Rotating_base_central_cover.stl",
        "Rotating_base_adapter_for_servo1.stl", "Rotating_base_adapter_for_servo2.stl"
    ],
    "panda_link2": [
        "Forearm_for_servo.stl", "Forearm_part_for_shaft.stl",
        "Forearm_rotation_joint_1.stl", "Forearm_rotation_joint_2.stl"
    ],
    "panda_link3": [
        "Forearm_Arm_joint_1.stl", "Forearm_Arm_joint_2.stl",
        "Forearm_Arm_joint_3.stl", "Forearm_Arm_joint_4.stl",
        "Forearm_Arm_joint_5.stl"
    ],
    "panda_link4": [
        "Arm_part_for_servos.stl", "Arm_part_for_shafts.stl"
    ],
    "panda_link5": [
        "Arm_rotation_joint_1.stl", "Arm_rotation_joint_2.stl",
        "Gripper_servo_housing.stl", "Rotary_base_of_the_Gripper.stl"
    ],
    "panda_link6": [
        "Rotary_Body_of_the_Gripper.stl"
    ],
    "panda_leftfinger": ["Gripper_Left_side.stl"],
    "panda_rightfinger": ["Gripper_Right_side.stl"]
}

urdf = '<?xml version="1.0"?>\n<robot name="panda">\n'
urdf += '  <material name="white"><color rgba="1 1 1 1"/></material>\n'

def d(i_from, i_to):
    return (O[i_to][0]-O[i_from][0], O[i_to][1]-O[i_from][1], O[i_to][2]-O[i_from][2])

names = list(links_stl_mapping.keys())
for lname, stls in links_stl_mapping.items():
    urdf += f'  <link name="{lname}">\n'
    if lname in ["panda_leftfinger", "panda_rightfinger"]:
        urdf += '    <collision><geometry><box size="0.01 0.01 0.01"/></geometry></collision>\n'
    # Find the link index to get origin
    i = -1
    for idx, p in enumerate(pivots_mm):
        if p[0] == lname: i = idx
    if i == -1: i = 6 # fallback
        
    px, py, pz = O[i]

    for s in stls:
        path = os.path.join(mesh_dir, s)
        urdf += f'    <visual><origin xyz="{-px:.6f} {-py:.6f} {-pz:.6f}" rpy="0 0 0"/><geometry><mesh filename="file://{path}" scale="0.001 0.001 0.001"/></geometry><material name="white"/></visual>\n'
        urdf += f'    <collision><origin xyz="{-px:.6f} {-py:.6f} {-pz:.6f}" rpy="0 0 0"/><geometry><mesh filename="file://{path}" scale="0.001 0.001 0.001"/></geometry></collision>\n'
    urdf += "  </link>\n"

# Dummy links for panda
urdf += '  <link name="panda_link7"/>\n'
urdf += '  <link name="panda_hand"/>\n'

lim = 'lower="-3.14" upper="3.14" effort="10.0" velocity="1.0"'

# Joints map to Panda's MoveIt SRDF exact names: panda_joint1 to panda_joint7
urdf += f'  <joint name="panda_joint1" type="revolute"><parent link="panda_link0"/><child link="panda_link1"/><origin xyz="{d(0,1)[0]:.6f} {d(0,1)[1]:.6f} {d(0,1)[2]:.6f}" rpy="0 0 0"/><axis xyz="0 1 0"/><limit {lim}/></joint>\n'
urdf += f'  <joint name="panda_joint2" type="revolute"><parent link="panda_link1"/><child link="panda_link2"/><origin xyz="{d(1,2)[0]:.6f} {d(1,2)[1]:.6f} {d(1,2)[2]:.6f}" rpy="0 0 0"/><axis xyz="1 0 0"/><limit {lim}/></joint>\n'
urdf += f'  <joint name="panda_joint3" type="revolute"><parent link="panda_link2"/><child link="panda_link3"/><origin xyz="{d(2,3)[0]:.6f} {d(2,3)[1]:.6f} {d(2,3)[2]:.6f}" rpy="0 0 0"/><axis xyz="1 0 0"/><limit {lim}/></joint>\n'
urdf += f'  <joint name="panda_joint4" type="revolute"><parent link="panda_link3"/><child link="panda_link4"/><origin xyz="{d(3,4)[0]:.6f} {d(3,4)[1]:.6f} {d(3,4)[2]:.6f}" rpy="0 0 0"/><axis xyz="0 0 1"/><limit {lim}/></joint>\n'
urdf += f'  <joint name="panda_joint5" type="revolute"><parent link="panda_link4"/><child link="panda_link5"/><origin xyz="{d(4,5)[0]:.6f} {d(4,5)[1]:.6f} {d(4,5)[2]:.6f}" rpy="0 0 0"/><axis xyz="1 0 0"/><limit {lim}/></joint>\n'
urdf += f'  <joint name="panda_joint6" type="revolute"><parent link="panda_link5"/><child link="panda_link6"/><origin xyz="{d(5,6)[0]:.6f} {d(5,6)[1]:.6f} {d(5,6)[2]:.6f}" rpy="0 0 0"/><axis xyz="0 0 1"/><limit {lim}/></joint>\n'

# Panda has 7 joints. We only physically have 6. We must add a fixed/dummy panda_joint7.
# We'll just define it as revolute with 0 limits, or fixed. If MoveIt requires a revolute, we make it fixed to 0.
urdf += f'  <joint name="panda_joint7" type="revolute"><parent link="panda_link6"/><child link="panda_link7"/><origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="0" upper="0" effort="0" velocity="0"/></joint>\n'
# link8 (flange) is rigidly attached to link7
urdf += f'  <joint name="panda_joint8" type="fixed"><parent link="panda_link7"/><child link="panda_link8"/><origin xyz="0 0 0" rpy="0 0 0"/></joint>\n'
# hand
urdf += f'  <joint name="panda_hand_joint" type="fixed"><parent link="panda_link8"/><child link="panda_hand"/><origin xyz="0 0 0" rpy="0 0 0"/></joint>\n'

# Gripper joints
# The prismatic opening
d_grip_y = (470.0 - 453.8) / 1000.0  # approximate distance from joint 6 to fingers
urdf += f'  <joint name="panda_finger_joint1" type="prismatic"><parent link="panda_hand"/><child link="panda_leftfinger"/><origin xyz="0.012 {d_grip_y:.6f} 0.0" rpy="0 0 0"/><axis xyz="-1 0 0"/><limit lower="0" upper="0.02" effort="10.0" velocity="0.5"/></joint>\n'
urdf += f'  <joint name="panda_finger_joint2" type="prismatic"><parent link="panda_hand"/><child link="panda_rightfinger"/><origin xyz="-0.012 {d_grip_y:.6f} 0.0" rpy="0 0 0"/><axis xyz="1 0 0"/><limit lower="0" upper="0.02" effort="10.0" velocity="0.5"/><mimic joint="panda_finger_joint1"/></joint>\n'

urdf += '</robot>\n'

with open(urdf_path, "w") as f:
    f.write(urdf)

print(f"Generated MoveIt compatible Panda URDF at: {urdf_path}")
