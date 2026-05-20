from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'robot_hri'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bessma',
    maintainer_email='bessma@todo.todo',
    description='Package pour l\'interaction humain-robot (main, scène, statuts ROS)',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'status_monitor = robot_hri.status_monitor:main',
            'hand_vision_node = robot_hri.hand_vision_node:main',
            'hand_controller_node = robot_hri.hand_controller_node:main',
            'hand_teleop_node = robot_hri.hand_teleop_node:main',
            'hand_direct_joint_node = robot_hri.hand_direct_joint_node:main',
            'hand_camera_sim = robot_hri.camera_test_pattern:main',
            'scene_node = robot_hri.scene_node:main',
            'test_cube_scene_node = robot_hri.test_cube_scene_node:main',
            'pick_place_scene_node = robot_hri.pick_place_scene_node:main',
        ],
    },
)
