import re
from pathlib import Path

urdf_file = str(Path(__file__).resolve().parents[2] / "src/moveit_resources/panda_description/urdf/panda.urdf")

with open(urdf_file, 'r') as f:
    text = f.read()

# Replace <mesh filename="... my_arm ... " /> to have scale="0.001 0.001 0.001"
def replacer(match):
    # Only append scale if it doesn't already have one
    if 'scale' not in match.group(0):
        # We find the closing quotation mark on the filename and insert the scale attribute before the closing sequence
        return match.group(0).replace('/>', 'scale="0.001 0.001 0.001" />').replace('" />', '" scale="0.001 0.001 0.001" />')
    return match.group(0)

# We match the entire <mesh filename="... my_arm ... " /> tag
# Since some tags might be formatted differently, let's just match <mesh filename="package://moveit_resources_panda_description/meshes/my_arm/.../>
new_text = re.sub(r'<mesh\s+filename="[^"]*my_arm[^"]*"\s*/>', replacer, text)

# Just to be safe, sometimes there's a space before /> sometimes not.
with open(urdf_file, 'w') as f:
    f.write(new_text)

print("URDF updated successfully to scale down the models by 1000.")
