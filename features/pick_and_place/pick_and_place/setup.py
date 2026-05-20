from setuptools import find_packages, setup

package_name = "pick_and_place"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/launch",
            ["launch/vision.launch.py", "launch/vision_live.launch.py"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@todo.todo",
    description="Pick and place avec vision Gemini et bras robotique Arduino",
    license="MIT",
    tests_require=["pytest"],
        entry_points={
        "console_scripts": [
            "vision_node = pick_and_place.vision_node:main",
            "vision_live_node = pick_and_place.vision_live_node:main",
            "voice_pick_place_node = pick_and_place.voice_pick_place_node:main",
        ],
    },
)
