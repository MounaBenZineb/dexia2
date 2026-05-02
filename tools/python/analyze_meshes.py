import struct
import os
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]

def get_stl_center(file_path):
    if not os.path.exists(file_path):
        return None
    
    min_x = min_y = min_z = float('inf')
    max_x = max_y = max_z = float('-inf')
    
    with open(file_path, 'rb') as f:
        f.seek(80) # Skip header
        count = struct.unpack('<I', f.read(4))[0]
        for _ in range(count):
            f.seek(12, 1) # Skip normal
            for _ in range(3): # 3 vertices
                v = struct.unpack('<fff', f.read(12))
                min_x, max_x = min(min_x, v[0]), max(max_x, v[0])
                min_y, max_y = min(min_y, v[1]), max(max_y, v[1])
                min_z, max_z = min(min_z, v[2]), max(max_z, v[2])
            f.seek(2, 1) # Skip attribute byte count
            
    return ((min_x + max_x) / 2.0, (min_y + max_y) / 2.0, (min_z + max_z) / 2.0)

mesh_dir = str(_ROOT / "src/moveit_resources/panda_description/meshes/my_arm/")
files = [
    "Fixed_base.stl",
    "Rotating_base.stl",
    "Forearm_for_servo.stl",
    "Forearm_Arm_joint_1.stl",
    "Arm_part_for_servos.stl",
    "Gripper_servo_housing__rotary_part_.stl",
    "Rotary_Body_of_the_Gripper.stl"
]

print("Mesh Analysis Results (Bounding Box Centers):")
for f in files:
    path = os.path.join(mesh_dir, f)
    center = get_stl_center(path)
    if center:
        print(f"{f}: {center}")
    else:
        print(f"{f}: NOT FOUND")
