import struct, os
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]

def get_stl_bounds(file_path):
    if not os.path.exists(file_path): return None
    min_x = min_y = min_z = float('inf')
    max_x = max_y = max_z = float('-inf')
    with open(file_path, 'rb') as f:
        f.seek(80)
        count = struct.unpack('<I', f.read(4))[0]
        for _ in range(count):
            f.seek(12, 1)
            for _ in range(3):
                v = struct.unpack('<fff', f.read(12))
                min_x, max_x = min(min_x, v[0]), max(max_x, v[0])
                min_y, max_y = min(min_y, v[1]), max(max_y, v[1])
                min_z, max_z = min(min_z, v[2]), max(max_z, v[2])
            f.seek(2, 1)
    return (min_x, max_x, min_y, max_y, min_z, max_z)

mesh_dir = str(_ROOT / "src/moveit_resources/panda_description/meshes/my_arm/")
files = ["Forearm_Arm_joint_1.stl", "Forearm_Arm_joint_2.stl", 
         "Forearm_Arm_joint_3.stl", "Forearm_Arm_joint_4.stl", 
         "Forearm_Arm_joint_5.stl", "Arm_part_for_servos.stl", "Arm_part_for_shafts.stl"]

print("FULL BOUNDING BOX ANALYSIS (mm):")
print(f"{'File':<30} {'X_min':>8} {'X_max':>8} {'Y_min':>8} {'Y_max':>8} {'Z_min':>8} {'Z_max':>8}")
for f in files:
    b = get_stl_bounds(os.path.join(mesh_dir, f))
    if b:
        print(f"{f:<30} {b[0]:8.1f} {b[1]:8.1f} {b[2]:8.1f} {b[3]:8.1f} {b[4]:8.1f} {b[5]:8.1f}")
