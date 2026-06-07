#!/usr/bin/env python3
"""ROS2 hardware bridge — thin wrapper around control/hardware_controller.

Delegates to raspberry_pi_node.GripperController so the grasp logic and safety
layer are shared with the standalone hardware script.
"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..",
                                "control", "hardware_controller"))


def main():
    try:
        import rclpy  # noqa: F401
    except ImportError:
        print("[hardware_node] rclpy not installed; requires a ROS2 environment.")
        return
    # The actual node implementation lives in raspberry_pi_node.main_ros2().
    from raspberry_pi_node import main_ros2
    main_ros2()


if __name__ == "__main__":
    main()
