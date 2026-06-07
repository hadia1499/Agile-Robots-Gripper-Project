"""Launch the hardware bridge node (dry_run defaults to true)."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="gripper_ros", executable="hardware_node", name="gripper_node",
             parameters=[{"serial_port": "/dev/ttyUSB0", "dry_run": True}]),
    ])
