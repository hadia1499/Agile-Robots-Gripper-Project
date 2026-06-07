# gripper_ros (ROS2 package — optional bonus)

ament_python package wrapping the project's controllers as ROS2 nodes:

- `sim_node` — runs the MuJoCo grasp, publishes `/gripper/joint_states` and
  `/gripper/object_height`, subscribes `/gripper/command`.
- `hardware_node` — bridge to `control/hardware_controller/raspberry_pi_node.py`.
- `grasp_commander` — toggles open/close for a quick demo.

Build (inside a ROS2 workspace, Humble or newer):

```bash
# symlink or copy this package into <ws>/src, then:
colcon build --packages-select gripper_ros
source install/setup.bash
ros2 launch gripper_ros gripper_sim.launch.py
```

The nodes degrade gracefully (print a message) if `rclpy` is not installed, so
the files are inspectable without a ROS2 install. Paths assume the package is
run from the repository root.
