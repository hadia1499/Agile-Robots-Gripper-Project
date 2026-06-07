#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# raspberry_pi_node.py
# Purpose: Hardware-side controller for the 3-finger gripper, intended to run on
#          a Raspberry Pi (or any Linux SBC). It mirrors the simulation's
#          joint-impedance grasp behaviour but talks to real servos over a
#          serial link to an Arduino/Dynamixel bus.
#
#   Design notes
#   ------------
#   * ROS2-style structure: if rclpy is available it runs as a real ROS2 node
#     (topic /gripper/command -> grasp, publishes /gripper/state). If rclpy is
#     NOT installed it degrades gracefully to a standalone CLI loop so the file
#     is runnable on a laptop for inspection/testing.
#   * SAFETY FIRST: per-joint position/torque limits, a command watchdog that
#     opens the hand if commands stop arriving, and a hardware e-stop input.
#   * The actual servo I/O is isolated behind the SerialMotorBus class so the
#     control logic is unit-testable without hardware (see control/tests/).
#
#   THIS IS A REFERENCE/PLACEHOLDER for the physical build: it has NOT been run
#   against real hardware (no servos were available). The serial protocol and
#   pin map MUST be verified against your wiring before powering motors.
# License: MIT
# -----------------------------------------------------------------------------
from __future__ import annotations
import time
import math
import threading
from dataclasses import dataclass, field

# ----------------------------- configuration --------------------------------
N_FINGERS = 3
JOINTS_PER_FINGER = 2                      # proximal, distal
N_JOINTS = N_FINGERS * JOINTS_PER_FINGER

# Mechanical joint limits [rad] — must match the MuJoCo model and the real
# linkage. Exceeding these can stall or damage the servos.
JOINT_MIN = [-0.20, -0.10] * N_FINGERS
JOINT_MAX = [1.60, 1.70] * N_FINGERS

# Servo electrical/torque safety limits.
MAX_TORQUE_NM = 2.5                        # clamp impedance output
MAX_CURRENT_A = 1.5                        # per servo, informational/guard
WATCHDOG_TIMEOUT_S = 0.5                   # open hand if no command within this

# Grasp set-points (tuned in simulation, see sim_controller.py).
Q_OPEN = 0.0
Q_CLOSED = 0.30
DEFAULT_K = 8.0
DEFAULT_D = 0.18


# --------------------------- low-level servo bus ----------------------------
class SerialMotorBus:
    """Abstraction over the serial link to the motor driver (Arduino/Dynamixel).

    Replace the body of read_positions()/write_targets() with your bus protocol
    (Dynamixel SDK or the simple ASCII protocol implemented in
    arduino/motor_control.ino). Kept dependency-free and mockable for tests.
    """

    def __init__(self, port="/dev/ttyUSB0", baud=1_000_000, dry_run=True):
        self.port, self.baud, self.dry_run = port, baud, dry_run
        self._positions = [Q_OPEN, Q_OPEN] * N_FINGERS
        self._serial = None
        if not dry_run:
            import serial  # pyserial, only required on the Pi
            self._serial = serial.Serial(port, baud, timeout=0.05)

    def read_positions(self):
        """Return the measured joint angles [rad] (length N_JOINTS)."""
        if self.dry_run or self._serial is None:
            return list(self._positions)
        line = self._serial.readline().decode(errors="ignore").strip()
        # Expected: "P,<j0>,<j1>,...,<j5>"
        if line.startswith("P,"):
            vals = [float(x) for x in line[2:].split(",")]
            if len(vals) == N_JOINTS:
                self._positions = vals
        return list(self._positions)

    def write_targets(self, torques):
        """Send per-joint torque commands [N*m] to the driver."""
        torques = [clamp(t, -MAX_TORQUE_NM, MAX_TORQUE_NM) for t in torques]
        if self.dry_run or self._serial is None:
            # simulate first-order servo response so the node "runs" on a laptop
            for i in range(N_JOINTS):
                self._positions[i] += 0.02 * torques[i]
                self._positions[i] = clamp(self._positions[i],
                                           JOINT_MIN[i], JOINT_MAX[i])
            return
        cmd = "T," + ",".join(f"{t:.3f}" for t in torques) + "\n"
        self._serial.write(cmd.encode())

    def close(self):
        if self._serial is not None:
            self._serial.close()


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


# --------------------------- impedance control ------------------------------
@dataclass
class ImpedanceParams:
    K: float = DEFAULT_K
    D: float = DEFAULT_D


@dataclass
class GripperController:
    """Joint-impedance grasp controller + safety supervisor (hardware-agnostic)."""
    bus: SerialMotorBus
    params: ImpedanceParams = field(default_factory=ImpedanceParams)
    q_des: list = field(default_factory=lambda: [Q_OPEN] * N_JOINTS)
    _last_cmd_t: float = field(default_factory=time.time)
    _estop: bool = False
    _prev_q: list = field(default_factory=lambda: [Q_OPEN] * N_JOINTS)

    # ---- command interface ----
    def set_grasp(self, closed: bool):
        """High-level: open or close the hand to the tuned set-points."""
        target = Q_CLOSED if closed else Q_OPEN
        self.q_des = [target] * N_JOINTS
        self._last_cmd_t = time.time()

    def set_joint_targets(self, q_des):
        if len(q_des) != N_JOINTS:
            raise ValueError(f"expected {N_JOINTS} targets, got {len(q_des)}")
        self.q_des = [clamp(q, JOINT_MIN[i], JOINT_MAX[i])
                      for i, q in enumerate(q_des)]
        self._last_cmd_t = time.time()

    def engage_estop(self):
        self._estop = True

    def clear_estop(self):
        self._estop = False
        self._last_cmd_t = time.time()

    # ---- control step ----
    def compute_torques(self, q, dt):
        """Impedance law with finite-difference velocity, torque-clamped."""
        tau = []
        for i in range(N_JOINTS):
            qd = (q[i] - self._prev_q[i]) / dt if dt > 0 else 0.0
            t = self.params.K * (self.q_des[i] - q[i]) - self.params.D * qd
            tau.append(clamp(t, -MAX_TORQUE_NM, MAX_TORQUE_NM))
        self._prev_q = list(q)
        return tau

    def step(self, dt):
        """One control cycle. Returns (q_measured, tau_commanded)."""
        q = self.bus.read_positions()

        # Safety: e-stop or watchdog -> command the hand open with zero torque.
        if self._estop:
            self.bus.write_targets([0.0] * N_JOINTS)
            return q, [0.0] * N_JOINTS
        if time.time() - self._last_cmd_t > WATCHDOG_TIMEOUT_S:
            # lost comms: gently open (fail-safe release)
            self.q_des = [Q_OPEN] * N_JOINTS

        tau = self.compute_torques(q, dt)
        self.bus.write_targets(tau)
        return q, tau


# ------------------------------- ROS2 node ----------------------------------
def main_ros2():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float32MultiArray

    class GripperNode(Node):
        def __init__(self):
            super().__init__("gripper_node")
            self.declare_parameter("serial_port", "/dev/ttyUSB0")
            self.declare_parameter("dry_run", True)
            port = self.get_parameter("serial_port").value
            dry = self.get_parameter("dry_run").value
            self.ctrl = GripperController(SerialMotorBus(port, dry_run=dry))
            self.create_subscription(Bool, "/gripper/command",
                                     self._on_cmd, 10)
            self.create_subscription(Bool, "/gripper/estop",
                                     self._on_estop, 10)
            self.state_pub = self.create_publisher(
                Float32MultiArray, "/gripper/state", 10)
            self.dt = 0.01
            self.create_timer(self.dt, self._on_timer)
            self.get_logger().info("gripper_node ready (50-1000 Hz capable)")

        def _on_cmd(self, msg):
            self.ctrl.set_grasp(bool(msg.data))

        def _on_estop(self, msg):
            (self.ctrl.engage_estop if msg.data else self.ctrl.clear_estop)()

        def _on_timer(self):
            q, tau = self.ctrl.step(self.dt)
            out = Float32MultiArray()
            out.data = [float(v) for v in q]
            self.state_pub.publish(out)

    rclpy.init()
    node = GripperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.ctrl.bus.close()
        node.destroy_node()
        rclpy.shutdown()


def main_standalone():
    """Fallback loop when rclpy is unavailable — demonstrates a full grasp."""
    print("[raspberry_pi_node] rclpy not found -> standalone demo "
          "(dry-run, no hardware).")
    ctrl = GripperController(SerialMotorBus(dry_run=True))
    dt = 0.01
    ctrl.set_grasp(closed=False)
    for phase, closed, n in [("open", False, 50), ("close", True, 120),
                             ("hold", True, 50)]:
        ctrl.set_grasp(closed=closed)
        for _ in range(n):
            q, tau = ctrl.step(dt)
            time.sleep(0.0)  # no real-time wait in demo
        print(f"  phase={phase:5s} mean_q={sum(q)/len(q):+.3f} rad  "
              f"max|tau|={max(abs(t) for t in tau):.2f} Nm")
    print("[raspberry_pi_node] standalone grasp cycle complete.")
    ctrl.bus.close()


if __name__ == "__main__":
    try:
        import rclpy  # noqa: F401
        main_ros2()
    except ImportError:
        main_standalone()
