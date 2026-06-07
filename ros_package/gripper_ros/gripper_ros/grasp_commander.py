#!/usr/bin/env python3
"""Tiny commander: publishes a close command, waits, then opens. Demo helper."""
import time


def main():
    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import Bool
    except ImportError:
        print("[grasp_commander] rclpy not installed; requires a ROS2 environment.")
        return

    class Commander(Node):
        def __init__(self):
            super().__init__("grasp_commander")
            self.pub = self.create_publisher(Bool, "/gripper/command", 10)
            self.create_timer(2.0, self._tick)
            self.state = False

        def _tick(self):
            self.state = not self.state
            self.pub.publish(Bool(data=self.state))
            self.get_logger().info(f"command -> {'CLOSE' if self.state else 'OPEN'}")

    rclpy.init(); n = Commander()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: rclpy.shutdown()


if __name__ == "__main__":
    main()
