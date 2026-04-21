from setuptools import setup

package_name = "moveit_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (
            f"share/{package_name}/launch",
            [
                "launch/moveit_bridge.launch.py",
                "launch/dexia_moveit_stack.launch.py",
            ],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="bessma",
    maintainer_email="bessma@local",
    description="Bridge between DeXia interface and MoveIt/ros2_control controllers.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "moveit_bridge_node = moveit_bridge.moveit_bridge_node:main",
        ],
    },
)
