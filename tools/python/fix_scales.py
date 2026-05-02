import re
from pathlib import Path

urdf_file = str(Path(__file__).resolve().parents[2] / "src/moveit_resources/panda_description/urdf/panda.urdf")

with open(urdf_file, 'r') as f:
    text = f.read()

# Replace double scales with a single scale
new_text = text.replace('scale="0.001 0.001 0.001" scale="0.001 0.001 0.001"', 'scale="0.001 0.001 0.001"')

with open(urdf_file, 'w') as f:
    f.write(new_text)

print("URDF fixed: double scales removed.")
