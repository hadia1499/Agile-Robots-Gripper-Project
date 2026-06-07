#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# sim_controller.py
# Purpose: Configurable joint-space impedance controller and a grasp state
#          machine for the adaptive 3-finger gripper in MuJoCo.
#
#   Finger joints are driven by torque (motor) actuators. The impedance law is
#       tau = K * (q_des - q) - D * q_dot                 (per joint)
#   clamped to the actuator torque limit. K (stiffness) and D (damping) are
#   fully configurable; lowering K yields a compliant, adaptive grasp that
#   conforms to object shape (the "adaptive" behaviour in the project title).
#
#   The lift axis is a stiff position actuator: ctrl = desired height.
# License: MIT
# -----------------------------------------------------------------------------
from __future__ import annotations
import numpy as np

FINGER_JOINTS = [f"f{i}_{j}" for i in range(3) for j in ("prox", "dist")]


class JointImpedanceController:
    """Per-joint impedance: tau = K (q_des - q) - D q_dot, torque-clamped."""

    def __init__(self, model, K=8.0, D=0.18, tau_limit=2.5):
        import mujoco
        self.model = model
        self.n = len(FINGER_JOINTS)
        # resolve joint qpos/qvel addresses and matching actuator ids
        self.qadr = np.array([model.jnt_qposadr[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in FINGER_JOINTS])
        self.vadr = np.array([model.jnt_dofadr[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in FINGER_JOINTS])
        self.act = np.array([mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, j)
                             for j in FINGER_JOINTS])
        self.K = np.full(self.n, K, dtype=float)
        self.D = np.full(self.n, D, dtype=float)
        self.tau_limit = tau_limit
        self.q_des = np.zeros(self.n)

    def set_target(self, q_des):
        self.q_des = np.asarray(q_des, dtype=float).reshape(self.n)

    def set_gains(self, K=None, D=None):
        if K is not None: self.K[:] = K
        if D is not None: self.D[:] = D

    def compute(self, data):
        q = data.qpos[self.qadr]
        qd = data.qvel[self.vadr]
        tau = self.K * (self.q_des - q) - self.D * qd
        return np.clip(tau, -self.tau_limit, self.tau_limit)

    def apply(self, data):
        data.ctrl[self.act] = self.compute(data)


class GraspStateMachine:
    """approach -> close (impedance) -> settle -> lift -> hold.

    Times are in seconds. The lift actuator id is resolved by name.
    """
    PHASES = ["approach", "close", "settle", "lift", "hold"]

    def __init__(self, model, imp: JointImpedanceController,
                 q_open=0.0, q_closed=0.30,
                 lift_down=0.0, lift_up=0.16,
                 t_approach=0.6, t_close=1.1, t_settle=0.4,
                 t_lift=1.2, t_hold=1.0):
        import mujoco
        self.model, self.imp = model, imp
        self.lift_act = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "lift")
        self.q_open, self.q_closed = q_open, q_closed
        self.lift_down, self.lift_up = lift_down, lift_up
        self.t = {"approach": t_approach, "close": t_close, "settle": t_settle,
                  "lift": t_lift, "hold": t_hold}
        self.bounds = np.cumsum([self.t[p] for p in self.PHASES])
        self.total = float(self.bounds[-1])
        self._lift_q0 = None          # carriage position captured at lift-phase start
        self.lift_qadr = model.jnt_qposadr[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "lift")]
        # Optional fingertip adhesion actuators ("f{i}_adh"). Present in the
        # shipped model; resolved here so the grasp can engage them once closed.
        self.adh_act = []
        for i in range(3):
            aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"f{i}_adh")
            if aid >= 0:
                self.adh_act.append(aid)

    def phase(self, t):
        for p, b in zip(self.PHASES, self.bounds):
            if t <= b:
                return p
        return "hold"

    @staticmethod
    def _ramp(a, b, frac):
        frac = np.clip(frac, 0.0, 1.0)
        s = 0.5 - 0.5*np.cos(np.pi*frac)        # smooth (cosine) interpolation
        return a + (b - a)*s

    def update(self, data, t):
        p = self.phase(t)
        adh = 0.0
        if p == "approach":
            frac = t / self.t["approach"]
            self.imp.set_target(np.full(self.imp.n, self.q_open))
            data.ctrl[self.lift_act] = self._ramp(self.lift_up, self.lift_down, frac)
        elif p == "close":
            frac = (t - self.bounds[0]) / self.t["close"]
            self.imp.set_target(np.full(self.imp.n, self._ramp(self.q_open, self.q_closed, frac)))
            data.ctrl[self.lift_act] = self.lift_down
            adh = frac                              # ramp adhesion on as fingers wrap
        elif p == "settle":
            self.imp.set_target(np.full(self.imp.n, self.q_closed))
            data.ctrl[self.lift_act] = self.lift_down
            adh = 1.0
        elif p == "lift":
            if self._lift_q0 is None:
                self._lift_q0 = float(data.qpos[self.lift_qadr])
            frac = (t - self.bounds[2]) / self.t["lift"]
            start = max(self._lift_q0, self.lift_down)
            self.imp.set_target(np.full(self.imp.n, self.q_closed))
            data.ctrl[self.lift_act] = self._ramp(start, self.lift_up, frac)
            adh = 1.0
        else:  # hold
            self.imp.set_target(np.full(self.imp.n, self.q_closed))
            data.ctrl[self.lift_act] = self.lift_up
            adh = 1.0
        for aid in self.adh_act:
            data.ctrl[aid] = adh
        self.imp.apply(data)
        return p
