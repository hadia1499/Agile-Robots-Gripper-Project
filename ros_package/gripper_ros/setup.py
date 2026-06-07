from setuptools import setup
from glob import glob
package_name = "gripper_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Your Name",
    maintainer_email="you@example.com",
    description="ROS2 nodes for the adaptive 3-finger gripper.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "sim_node = gripper_ros.sim_node:main",
            "hardware_node = gripper_ros.hardware_node:main",
            "grasp_commander = gripper_ros.grasp_commander:main",
        ],
    },
)
