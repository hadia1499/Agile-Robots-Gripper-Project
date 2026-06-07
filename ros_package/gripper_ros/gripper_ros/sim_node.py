#!/usr/bin/env python3
"""ROS2 node that runs the MuJoCo grasp simulation and publishes joint state.

Subscribes : /gripper/command (std_msgs/Bool)  -> run a grasp when True
Publishes  : /gripper/joint_states (sensor_msgs/JointState)
             /gripper/object_height (std_msgs/Float32)
Falls back to a plain print if rclpy is unavailable.
"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "control"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "mujoco_sim"))


def main():
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool, Float32
    except ImportError:
        print("[sim_node] rclpy not installed; this node requires a ROS2 environment.")
        return
    os.environ.setdefault("MUJOCO_GL", "osmesa")
    import mujoco
    from sim_controller import JointImpedanceController, GraspStateMachine, FINGER_JOINTS

    class SimNode(Node):
        def __init__(self):
            super().__init__("gripper_sim_node")
            self.declare_parameter("scene", "mujoco_sim/scenes/scene_cylinder.xml")
            self.model = mujoco.MjModel.from_xml_path(self.get_parameter("scene").value)
            self.data = mujoco.MjData(self.model)
            self.imp = JointImpedanceController(self.model)
            self.sm = GraspStateMachine(self.model, self.imp)
            self.t = 0.0
            self.js = self.create_publisher(JointState, "/gripper/joint_states", 10)
            self.zp = self.create_publisher(Float32, "/gripper/object_height", 10)
            self.create_subscription(Bool, "/gripper/command", self._cmd, 10)
            self.create_timer(self.model.opt.timestep, self._step)
            self.get_logger().info("gripper_sim_node ready")

        def _cmd(self, msg):
            if msg.data:
                self.t = 0.0

        def _step(self):
            self.sm.update(self.data, self.t)
            mujoco.mj_step(self.model, self.data)
            self.t += self.model.opt.timestep
            js = JointState()
            js.name = list(FINGER_JOINTS)
            js.position = [float(self.data.qpos[a]) for a in self.imp.qadr]
            self.js.publish(js)

    rclpy.init(); n = SimNode()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: rclpy.shutdown()


if __name__ == "__main__":
    main()
