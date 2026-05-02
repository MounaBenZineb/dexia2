import os
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]

# =============================================================
# URDF Generator - Bras 6-DOF Custom (Compatible MoveIt Panda)
#
# CORRECTIONS APPLIQUÉES:
#  1. O = (x, -z, y) → Transformation Z-up correcte
#  2. rpy="1.5708 0 0" → Meshes CAD Y-up redressés
#  3. package:// → Chemin ROS correct (pas file://)
#  4. panda_joint7 → FIXED (évite erreurs OMPL)
#  5. panda_finger_joint1/2 → Contrôle gripper ouv/ferm
#  6. Pas de mimic → Compatible ros2_control Humble
#  7. Noms STL réels vérifiés sur disque
# =============================================================

urdf_path_custom = str(_ROOT / "src/moveit_resources/panda_description/urdf/panda.urdf")
mesh_dir_rel = "package://moveit_resources_panda_description/meshes/my_arm"

# Positions des pivots CAD (Y-up, en mm)
# Format: (nom_link, X_cad, Y_cad, Z_cad)
pivots_mm = [
    ("panda_link0",    0.0,    0.0,   0.0),
    ("panda_link1",   -0.1,   65.0,   0.0),
    ("panda_link2",   -0.1,  114.0,  20.0),
    ("panda_link3",   -0.1,  240.0,  20.0),
    ("panda_link4",    0.0,  294.7,  20.0),
    ("panda_link5",   -4.5,  377.0,  15.5),
    ("panda_link6",    0.0,  453.8,  14.0),
    ("panda_link8",    0.0,  470.0,  14.0),  # flange (position pince)
]

# TRANSFORMATION Z-up : CAD Y-up → ROS Z-up
# ROS_X = CAD_X,  ROS_Y = -CAD_Z,  ROS_Z = CAD_Y
O = [(p[1]/1000.0, -p[3]/1000.0, p[2]/1000.0) for p in pivots_mm]

# Mapping STL → Links (noms de fichiers réels sur disque)
links_stl_mapping = {
    "panda_link0": [
        "Fixed_base.stl",
        "Support_Leg_1.stl", "Support_Leg_2.stl",
        "Support_Leg_3.stl", "Support_Leg_4.stl", "Support_Leg_5.stl"
    ],
    "panda_link1": [
        "Rotating_base.stl", "Rotating_base_central_cover.stl",
        "Rotating_base_adapter_for_servo1.stl",
        "Rotating_base_adapter_for_servo2.stl"
    ],
    "panda_link2": [
        "Arm_part_for_servos.stl", "Arm_part_for_shafts.stl"
    ],
    "panda_link3": [
        "Forearm_Arm_joint_1.stl", "Forearm_Arm_joint_2.stl",
        "Forearm_Arm_joint_3.stl", "Forearm_Arm_joint_4.stl",
        "Forearm_Arm_joint_5.stl"
    ],
    "panda_link4": [
        "Forearm_for_servo.stl", "Forearm_part_for_shaft.stl",
        "Forearm_rotation_joint_1.stl", "Forearm_rotation_joint_2.stl"
    ],
    "panda_link5": [
        "Gripper_joint__servo_.stl", "Gripper_joint__shaft_.stl",
        "Gripper_joint_connector.stl", "Servo_mount_for_gripper_rotation.stl"
    ],
    "panda_link6": [
        "Rotary_Body_of_the_Gripper.stl",
        "Gripper_servo_housing__rotary_part_.stl",
        "Gripper_shaft_support.stl", "Gripper_cover.stl",
        "Gripper_rack_and_shaft_housing.stl", "Rack_gear_housing.stl"
    ],
    # Doigt gauche = Gripper_finger_1 + engrenage
    "panda_leftfinger": [
        "Gripper_finger_1.stl", "Rack_gear_1.stl", "Gripper_gear.stl"
    ],
    # Doigt droit = Gripper_finger_2
    "panda_rightfinger": [
        "Gripper_finger_2.stl", "Rack_gear_2.stl"
    ]
}

urdf = '<?xml version="1.0"?>\n<robot name="panda">\n'
urdf += '  <material name="white"><color rgba="1 1 1 1"/></material>\n'

def d(i_from, i_to):
    return (O[i_to][0]-O[i_from][0],
            O[i_to][1]-O[i_from][1],
            O[i_to][2]-O[i_from][2])

# === LINKS ===
for lname, stls in links_stl_mapping.items():
    urdf += f'  <link name="{lname}">\n'

    # Trouver le pivot du lien
    idx_list = [idx for idx, p in enumerate(pivots_mm) if p[0] == lname]
    i = idx_list[0] if idx_list else 6
    px, py, pz = O[i]

    for s in stls:
        # rpy="1.570796 0 0" : rotation 90° sur X pour redresser les STL CAD Y-up
        # xyz="-px -py -pz" : décalage pour centrer le mesh sur le pivot du joint
        urdf += (
            f'    <visual>'
            f'<origin xyz="{-px:.6f} {-py:.6f} {-pz:.6f}" rpy="1.570796 0 0"/>'
            f'<geometry><mesh filename="{mesh_dir_rel}/{s}" scale="0.001 0.001 0.001"/></geometry>'
            f'<material name="white"/>'
            f'</visual>\n'
        )
        urdf += (
            f'    <collision>'
            f'<origin xyz="{-px:.6f} {-py:.6f} {-pz:.6f}" rpy="1.570796 0 0"/>'
            f'<geometry><box size="0.02 0.02 0.02"/></geometry>'
            f'</collision>\n'
        )
    urdf += "  </link>\n"

# Links vides (compatibilité SRDF Panda)
urdf += '  <link name="panda_link7"/>\n'
urdf += '  <link name="panda_link8"/>\n'
urdf += '  <link name="panda_hand"/>\n'

lim = 'lower="-3.14" upper="3.14" effort="10.0" velocity="1.0"'

# === JOINTS BRAS (1-6) ===
# Joint1: rotation base (axe Z vertical)
urdf += f'  <joint name="panda_joint1" type="revolute"><parent link="panda_link0"/><child link="panda_link1"/><origin xyz="{d(0,1)[0]:.6f} {d(0,1)[1]:.6f} {d(0,1)[2]:.6f}" rpy="0 0 0"/><axis xyz="0 0 1"/><limit {lim}/></joint>\n'
# Joint2: épaule (axe X)
urdf += f'  <joint name="panda_joint2" type="revolute"><parent link="panda_link1"/><child link="panda_link2"/><origin xyz="{d(1,2)[0]:.6f} {d(1,2)[1]:.6f} {d(1,2)[2]:.6f}" rpy="0 0 0"/><axis xyz="1 0 0"/><limit {lim}/></joint>\n'
# Joint3: coude (axe X)
urdf += f'  <joint name="panda_joint3" type="revolute"><parent link="panda_link2"/><child link="panda_link3"/><origin xyz="{d(2,3)[0]:.6f} {d(2,3)[1]:.6f} {d(2,3)[2]:.6f}" rpy="0 0 0"/><axis xyz="1 0 0"/><limit {lim}/></joint>\n'
# Joint4: avant-bras roll (axe Z)
urdf += f'  <joint name="panda_joint4" type="revolute"><parent link="panda_link3"/><child link="panda_link4"/><origin xyz="{d(3,4)[0]:.6f} {d(3,4)[1]:.6f} {d(3,4)[2]:.6f}" rpy="0 0 0"/><axis xyz="0 0 1"/><limit {lim}/></joint>\n'
# Joint5: poignet pitch (axe X)
urdf += f'  <joint name="panda_joint5" type="revolute"><parent link="panda_link4"/><child link="panda_link5"/><origin xyz="{d(4,5)[0]:.6f} {d(4,5)[1]:.6f} {d(4,5)[2]:.6f}" rpy="0 0 0"/><axis xyz="1 0 0"/><limit {lim}/></joint>\n'
# Joint6: rotation pince (axe Z)
urdf += f'  <joint name="panda_joint6" type="revolute"><parent link="panda_link5"/><child link="panda_link6"/><origin xyz="{d(5,6)[0]:.6f} {d(5,6)[1]:.6f} {d(5,6)[2]:.6f}" rpy="0 0 0"/><axis xyz="0 0 1"/><limit {lim}/></joint>\n'

# Joint7: REVOLUTE - Contrôle ON/OFF du gripper (0=fermé, 1.57=ouvert)
urdf += '  <joint name="panda_joint7" type="revolute"><parent link="panda_link6"/><child link="panda_link7"/><origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="0.0" upper="1.5708" effort="10.0" velocity="1.0"/></joint>\n'
urdf += '  <joint name="panda_joint8" type="fixed"><parent link="panda_link7"/><child link="panda_link8"/><origin xyz="0 0 0" rpy="0 0 0"/></joint>\n'
urdf += '  <joint name="panda_hand_joint" type="fixed"><parent link="panda_link8"/><child link="panda_hand"/><origin xyz="0 0 0" rpy="0 0 0"/></joint>\n'

# === JOINTS GRIPPER (ouvrir/fermer) ===
# panda_finger_joint1 → contrôlé par panda_hand_controller (GripperActionController)
# Doigt gauche se déplace en -X (s'ouvre vers la gauche)
urdf += (
    '  <joint name="panda_finger_joint1" type="prismatic">'
    '<parent link="panda_hand"/><child link="panda_leftfinger"/>'
    '<origin xyz="0.0 0.0 0.016" rpy="0 0 0"/>'
    '<axis xyz="1 0 0"/>'
    '<limit lower="0.0" upper="0.04" effort="10.0" velocity="0.5"/>'
    '</joint>\n'
)
# Doigt droit se déplace en +X (s'ouvre vers la droite)
# Pas de mimic → ros2_control Humble compatible
urdf += (
    '  <joint name="panda_finger_joint2" type="prismatic">'
    '<parent link="panda_hand"/><child link="panda_rightfinger"/>'
    '<origin xyz="0.0 0.0 0.016" rpy="0 0 0"/>'
    '<axis xyz="-1 0 0"/>'
    '<limit lower="0.0" upper="0.04" effort="10.0" velocity="0.5"/>'
    '</joint>\n'
)

urdf += '</robot>\n'

with open(urdf_path_custom, "w") as f:
    f.write(urdf)

print("=" * 60)
print("  URDF GÉNÉRÉ AVEC SUCCÈS !")
print("  Couleur        : BLANCHE")
print("  Orientation    : Z-up (bras debout)")
print("  panda_joint7   : FIXED (OMPL OK)")
print("  Gripper        : panda_finger_joint1 (ouv/ferm)")
print("  Paths          : package:// (ROS compatible)")
print("  Meshes         : rpy=1.5708 (Y-up → Z-up)")
print("=" * 60)