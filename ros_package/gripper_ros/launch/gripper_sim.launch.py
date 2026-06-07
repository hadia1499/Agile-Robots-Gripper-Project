"""Launch the simulation node and a periodic grasp commander."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="gripper_ros", executable="sim_node", name="gripper_sim_node",
             parameters=[{"scene": "mujoco_sim/scenes/scene_cylinder.xml"}]),
        Node(package="gripper_ros", executable="grasp_commander", name="grasp_commander"),
    ])
