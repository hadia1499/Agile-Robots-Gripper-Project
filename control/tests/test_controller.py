#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# test_controller.py
# Unit tests for the impedance controller, grasp state machine, and the
# hardware controller's safety logic. Run with:  pytest -q  (from this folder
# or the repo root). Tests that need MuJoCo are skipped automatically if the
# model/library is unavailable, so the math tests always run.
# License: MIT
# -----------------------------------------------------------------------------
import os
import sys
import math
import pytest
import numpy as np

HERE = os.path.dirname(__file__)
CONTROL = os.path.abspath(os.path.join(HERE, ".."))
HW = os.path.join(CONTROL, "hardware_controller")
SIM = os.path.abspath(os.path.join(CONTROL, "..", "mujoco_sim"))
sys.path.insert(0, CONTROL)
sys.path.insert(0, HW)


# ----------------------------- impedance law --------------------------------
def test_impedance_law_pulls_toward_target():
    """tau = K(q_des - q) - D*qd should point toward the target and clamp."""
    import mujoco
    from sim_controller import JointImpedanceController
    scene = os.path.join(SIM, "model.xml")
    if not os.path.exists(scene):
        pytest.skip("model.xml not found")
    m = mujoco.MjModel.from_xml_path(scene)
    d = mujoco.MjData(m)
    imp = JointImpedanceController(m, K=5.0, D=0.1, tau_limit=2.5)
    # target above current angle -> positive torque
    imp.set_target(np.full(imp.n, 0.5))
    d.qpos[imp.qadr] = 0.0
    d.qvel[imp.vadr] = 0.0
    tau = imp.compute(d)
    assert np.all(tau > 0)
    # torque is clamped to the limit for a large error
    imp.set_target(np.full(imp.n, 100.0))
    assert np.all(np.abs(imp.compute(d)) <= 2.5 + 1e-9)


def test_impedance_damping_opposes_velocity():
    import mujoco
    from sim_controller import JointImpedanceController
    scene = os.path.join(SIM, "model.xml")
    if not os.path.exists(scene):
        pytest.skip("model.xml not found")
    m = mujoco.MjModel.from_xml_path(scene)
    d = mujoco.MjData(m)
    imp = JointImpedanceController(m, K=0.0, D=0.5)
    imp.set_target(np.zeros(imp.n))
    d.qpos[imp.qadr] = 0.0
    d.qvel[imp.vadr] = 1.0          # moving positive
    tau = imp.compute(d)
    assert np.all(tau < 0)          # damping resists motion


# --------------------------- grasp state machine ----------------------------
def test_state_machine_phase_order():
    import mujoco
    from sim_controller import JointImpedanceController, GraspStateMachine
    scene = os.path.join(SIM, "model.xml")
    if not os.path.exists(scene):
        pytest.skip("model.xml not found")
    m = mujoco.MjModel.from_xml_path(scene)
    imp = JointImpedanceController(m)
    sm = GraspStateMachine(m, imp)
    seq = [sm.phase(t) for t in np.linspace(0, sm.total, 200)]
    # phases appear in the documented order and the last is "hold"
    order = [p for i, p in enumerate(seq) if i == 0 or p != seq[i - 1]]
    assert order == ["approach", "close", "settle", "lift", "hold"]


def test_full_grasp_lifts_object():
    """End-to-end: the cylinder must rise above the success threshold."""
    import mujoco
    from sim_controller import (JointImpedanceController, GraspStateMachine,
                                 FINGER_JOINTS)
    scene = os.path.join(SIM, "scenes", "scene_cylinder.xml")
    if not os.path.exists(scene):
        pytest.skip("scene_cylinder.xml not found")
    os.environ.setdefault("MUJOCO_GL", "osmesa")
    m = mujoco.MjModel.from_xml_path(scene)
    d = mujoco.MjData(m)
    imp = JointImpedanceController(m)
    sm = GraspStateMachine(m, imp)
    for j in FINGER_JOINTS:
        d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]] = sm.q_open
    d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "lift")]] = sm.lift_up
    mujoco.mj_forward(m, d)
    cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cylinder")
    z0 = float(d.xpos[cid, 2])
    for k in range(int(sm.total / m.opt.timestep)):
        sm.update(d, k * m.opt.timestep)
        mujoco.mj_step(m, d)
    assert float(d.xpos[cid, 2]) - z0 > 0.03


# --------------------------- hardware safety --------------------------------
def test_hw_joint_limits_clamped():
    from raspberry_pi_node import GripperController, SerialMotorBus, JOINT_MAX
    ctrl = GripperController(SerialMotorBus(dry_run=True))
    ctrl.set_joint_targets([10.0] * 6)        # absurdly large
    assert all(ctrl.q_des[i] <= JOINT_MAX[i] + 1e-9 for i in range(6))


def test_hw_torque_clamped():
    from raspberry_pi_node import GripperController, SerialMotorBus, MAX_TORQUE_NM
    ctrl = GripperController(SerialMotorBus(dry_run=True))
    ctrl.set_joint_targets([1.6, 1.7] * 3)
    # force a large error from rest
    tau = ctrl.compute_torques([0.0] * 6, dt=0.01)
    assert all(abs(t) <= MAX_TORQUE_NM + 1e-9 for t in tau)


def test_hw_estop_zeroes_output():
    from raspberry_pi_node import GripperController, SerialMotorBus
    ctrl = GripperController(SerialMotorBus(dry_run=True))
    ctrl.set_grasp(closed=True)
    ctrl.engage_estop()
    q, tau = ctrl.step(dt=0.01)
    assert all(t == 0.0 for t in tau)


def test_hw_watchdog_opens_hand():
    import time
    from raspberry_pi_node import GripperController, SerialMotorBus, Q_OPEN
    ctrl = GripperController(SerialMotorBus(dry_run=True))
    ctrl.set_grasp(closed=True)
    ctrl._last_cmd_t = time.time() - 10.0      # pretend comms were lost
    ctrl.step(dt=0.01)
    assert all(abs(q - Q_OPEN) < 1e-9 for q in ctrl.q_des)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-q"]))
