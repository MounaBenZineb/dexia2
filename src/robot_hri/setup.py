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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bessma',
    maintainer_email='bessma@todo.todo',
    description='Package pour linteraction humain-robot avancée avec Gemini API et synthèse vocale',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'speech_node = robot_hri.speech_node:main',
            'gemini_node = robot_hri.gemini_node:main',
            'status_monitor = robot_hri.status_monitor:main',
            'voice_listener = robot_hri.voice_listener:main',
            'hand_teleop_node = robot_hri.hand_teleop_node:main',
            'hand_follower_node = robot_hri.hand_follower_node:main',
            'scene_node = robot_hri.scene_node:main',
        ],
    },
)
