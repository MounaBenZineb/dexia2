import re
from pathlib import Path

urdf_file = str(Path(__file__).resolve().parents[2] / "src/moveit_resources/panda_description/urdf/panda.urdf")

with open(urdf_file, 'r') as f:
    text = f.read()

# Replace spaces with underscores ONLY inside the meshes/my_arm/ paths
def replacer(match):
    return match.group(0).replace(' ', '_')

# Regex to match paths starting with package://.../my_arm/ and ending with .stl
new_text = re.sub(r'package://moveit_resources_panda_description/meshes/my_arm/[^"]+\.stl', replacer, text)

with open(urdf_file, 'w') as f:
    f.write(new_text)

print("URDF updated successfully to remove spaces.")
