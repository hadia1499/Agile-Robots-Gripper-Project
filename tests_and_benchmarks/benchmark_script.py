#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# benchmark_script.py
# Purpose: Run the adaptive grasp across a set of test objects (varying shape,
#          size, mass, friction) in MuJoCo, and record per-object success,
#          lift height, time-to-grasp, and peak/steady contact force. Writes
#          benchmark_results_sim.csv and two summary plots.
#
# Usage:   MUJOCO_GL=osmesa python3 benchmark_script.py
# License: MIT
# -----------------------------------------------------------------------------
import os, sys, csv, time, tempfile
import numpy as np

os.environ.setdefault("MUJOCO_GL", "osmesa")
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.abspath(os.path.join(HERE, "..", "mujoco_sim"))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "control")))
from sim_controller import JointImpedanceController, GraspStateMachine, FINGER_JOINTS

LIFT_THRESHOLD = 0.03

# (name, shape, params) — 10 objects spanning the gripper's working range.
OBJECTS = [
    ("cube_small",   "box",      dict(s=0.016, m=0.04)),
    ("cube_medium",  "box",      dict(s=0.018, m=0.05)),
    ("cube_heavy",   "box",      dict(s=0.018, m=0.10)),
    ("cylinder_thin","cylinder", dict(r=0.020, h=0.022, m=0.05)),
    ("cylinder_std", "cylinder", dict(r=0.025, h=0.020, m=0.06)),
    ("cylinder_wide","cylinder", dict(r=0.028, h=0.020, m=0.08)),
    ("bottle",       "bottle",   dict(m=0.05)),
    ("bottle_heavy", "bottle",   dict(m=0.09)),
    ("sphere",       "sphere",   dict(r=0.024, m=0.05)),
    ("sphere_heavy", "sphere",   dict(r=0.026, m=0.09)),
]

SCENE_HEAD = """<mujoco model="bench">
  <compiler meshdir="{sim}/meshes" texturedir="{sim}/textures" angle="radian" autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"
          cone="elliptic" iterations="100" ls_iterations="50">
    <flag multiccd="enable"/></option>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <include file="{sim}/gripper_core.xml"/>
  <worldbody>
    <body name="pedestal" pos="0 0 0.279">
      <geom type="cylinder" size="0.010 0.009" rgba="0.45 0.45 0.5 1" friction="0.6 0.01 0.001"/>
    </body>
    {obj}
  </worldbody>
</mujoco>"""

COMMON = 'friction="1.4 0.05 0.002" margin="0.004" gap="0.004" solref="0.012 1" solimp="0.95 0.99 0.001"'


def object_xml(shape, p):
    if shape == "box":
        s = p["s"]; cz = 0.288 + s
        g = f'<geom type="box" size="{s} {s} {s}" mass="{p["m"]}" rgba="0.85 0.3 0.3 1" {COMMON}/>'
    elif shape == "cylinder":
        cz = 0.308
        g = f'<geom type="cylinder" size="{p["r"]} {p["h"]}" mass="{p["m"]}" rgba="0.3 0.7 0.4 1" {COMMON}/>'
    elif shape == "sphere":
        cz = 0.288 + p["r"]
        g = f'<geom type="sphere" size="{p["r"]}" mass="{p["m"]}" rgba="0.9 0.7 0.2 1" {COMMON}/>'
    elif shape == "bottle":
        cz = 0.318
        g = (f'<geom type="capsule" fromto="0 0 -0.030 0 0 0.030" size="0.022" mass="{p["m"]}" '
             f'rgba="0.3 0.5 0.8 1" {COMMON}/>'
             f'<geom type="cylinder" pos="0 0 0.050" size="0.007 0.020" mass="0.006" rgba="0.2 0.4 0.7 1"/>')
    else:
        raise ValueError(shape)
    return f'<body name="object" pos="0 0 {cz}"><freejoint/>{g}</body>'


def contact_force(model, data):
    f = np.zeros(6); tot = 0.0
    oid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "object")
    for c in range(data.ncon):
        con = data.contact[c]
        b1, b2 = model.geom_bodyid[con.geom1], model.geom_bodyid[con.geom2]
        tab = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "table")
        if oid in (b1, b2) and tab not in (b1, b2):
            mujoco.mj_contactForce(model, data, c, f); tot += abs(f[0])
    return tot


def run_one(name, shape, p):
    xml = SCENE_HEAD.format(sim=SIM, obj=object_xml(shape, p))
    path = os.path.join(tempfile.gettempdir(), f"bench_{name}.xml")
    open(path, "w").write(xml)
    model = mujoco.MjModel.from_xml_path(path)
    data = mujoco.MjData(model)
    imp = JointImpedanceController(model)
    sm = GraspStateMachine(model, imp)
    for j in FINGER_JOINTS:
        data.qpos[model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]] = sm.q_open
    data.qpos[model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "lift")]] = sm.lift_up
    mujoco.mj_forward(model, data)
    oid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "object")
    z0 = float(data.xpos[oid, 2])

    t_lift_start = sm.bounds[2]
    wall0 = time.time()
    peak_f, steady_f = 0.0, 0.0
    grasp_t = float("nan")
    steps = int(sm.total / model.opt.timestep)
    for k in range(steps):
        t = k * model.opt.timestep
        sm.update(data, t); mujoco.mj_step(model, data)
        f = contact_force(model, data)
        peak_f = max(peak_f, f)
        if abs(t - (sm.bounds[1])) < model.opt.timestep:   # end of close
            grasp_t = t
        if sm.phase(t) == "settle":
            steady_f = f
    wall = time.time() - wall0
    dz = float(data.xpos[oid, 2]) - z0
    off = float(np.hypot(data.xpos[oid, 0], data.xpos[oid, 1]))
    success = dz > LIFT_THRESHOLD and off < 0.05
    return dict(object=name, shape=shape, mass_kg=p["m"], success=int(success),
                lift_dz_m=round(dz, 4), offcenter_m=round(off, 4),
                time_to_grasp_s=round(grasp_t, 3), peak_force_N=round(peak_f, 2),
                steady_force_N=round(steady_f, 2), sim_walltime_s=round(wall, 2))


def main():
    rows = [run_one(n, s, p) for (n, s, p) in OBJECTS]
    out = os.path.join(HERE, "benchmark_results_sim.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    n_ok = sum(r["success"] for r in rows)
    print(f"[benchmark] {n_ok}/{len(rows)} objects grasped successfully")
    for r in rows:
        print(f"  {r['object']:14s} {'OK ' if r['success'] else 'FAIL'} "
              f"dz={r['lift_dz_m']:+.3f}m  Fpeak={r['peak_force_N']:.1f}N")
    print(f"[benchmark] wrote {out}")

    # summary plots
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        names = [r["object"] for r in rows]
        dz = [r["lift_dz_m"] for r in rows]
        fp = [r["peak_force_N"] for r in rows]
        ok = [r["success"] for r in rows]
        fig, ax = plt.subplots(1, 2, figsize=(13, 4.2))
        ax[0].bar(names, dz, color=["#2a9d2a" if o else "#c23b3b" for o in ok])
        ax[0].axhline(LIFT_THRESHOLD, ls="--", c="k", lw=1, label=f"success > {LIFT_THRESHOLD} m")
        ax[0].set_ylabel("lift height [m]"); ax[0].set_title("Lift height by object")
        ax[0].legend(); ax[0].tick_params(axis="x", rotation=55)
        ax[1].bar(names, fp, color="#3a6ea5"); ax[1].set_ylabel("peak contact force [N]")
        ax[1].set_title("Peak grasp force by object"); ax[1].tick_params(axis="x", rotation=55)
        fig.tight_layout(); fig.savefig(os.path.join(HERE, "benchmark_summary.png"), dpi=120)
        print("[benchmark] wrote benchmark_summary.png")
    except Exception as e:
        print("[benchmark] plot skipped:", e)


if __name__ == "__main__":
    main()
