#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# run_sim.py
# Purpose: Launch a MuJoCo scene, run the adaptive grasp (impedance close +
#          lift), log joint states / contact forces / object height to CSV,
#          and optionally render frames (offscreen) for the demo.
#
# Examples:
#   python run_sim.py --scene model.xml --render --out ../demo_assets/demo_frames
#   python run_sim.py --scene scenes/scene_cylinder.xml --K 1.6 --no-viewer
#
# Headless rendering: set MUJOCO_GL=osmesa (software) or egl (GPU).
# License: MIT
# -----------------------------------------------------------------------------
import os, sys, csv, argparse
import numpy as np

os.environ.setdefault("MUJOCO_GL", "osmesa")
import mujoco

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "control"))
from sim_controller import JointImpedanceController, GraspStateMachine, FINGER_JOINTS

GRASPABLE = ("cube", "cylinder", "bottle")


def find_object(model):
    """Return (body_id, name) of the first free-jointed graspable object."""
    for name in GRASPABLE:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        if bid >= 0:
            return bid, name
    return -1, None


def total_contact_force(model, data):
    """Sum the normal-force magnitude over all fingertip-pad contacts (N)."""
    f = np.zeros(6)
    total = 0.0
    for c in range(data.ncon):
        con = data.contact[c]
        g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, con.geom1) or ""
        g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, con.geom2) or ""
        if "pad" in g1 or "pad" in g2 or "_col" in g1 or "_col" in g2:
            mujoco.mj_contactForce(model, data, c, f)
            total += abs(f[0])
    return total


def init_pose(model, data, sm):
    """Start with fingers at the open angle and the carriage raised, so the
    first phase (approach) descends onto the object from a clean pre-grasp."""
    for j in FINGER_JOINTS:
        adr = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]
        data.qpos[adr] = sm.q_open
    ladr = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "lift")]
    data.qpos[ladr] = sm.lift_up
    mujoco.mj_forward(model, data)


def run(args):
    model = mujoco.MjModel.from_xml_path(args.scene)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    imp = JointImpedanceController(model, K=args.K, D=args.D)
    sm = GraspStateMachine(model, imp, q_closed=args.q_closed,
                           lift_down=args.lift_down)
    init_pose(model, data, sm)

    obj_id, obj_name = find_object(model)
    obj_z0 = data.xpos[obj_id, 2] if obj_id >= 0 else float("nan")

    renderer = None
    frames = []
    if args.render:
        renderer = mujoco.Renderer(model, height=720, width=1280)
        os.makedirs(args.out, exist_ok=True)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.0, 0.0, 0.25]
        cam.distance, cam.azimuth, cam.elevation = 0.75, 135, -18

    os.makedirs(os.path.dirname(args.log) or ".", exist_ok=True)
    logf = open(args.log, "w", newline="")
    writer = csv.writer(logf)
    header = ["t", "phase"] + [f"q_{j}" for j in FINGER_JOINTS] \
             + [f"tau_{j}" for j in FINGER_JOINTS] \
             + ["lift_ctrl", "contact_force_N", "obj_x", "obj_y", "obj_z", "obj_dz"]
    writer.writerow(header)

    steps = int(sm.total / model.opt.timestep)
    frame_every = max(1, int((1.0 / args.fps) / model.opt.timestep))
    for k in range(steps):
        t = k * model.opt.timestep
        phase = sm.update(data, t)
        mujoco.mj_step(model, data)

        if k % args.log_every == 0:
            q = data.qpos[imp.qadr]
            tau = data.ctrl[imp.act]
            cf = total_contact_force(model, data)
            ox, oy, oz = (data.xpos[obj_id] if obj_id >= 0 else (0, 0, 0))
            writer.writerow([f"{t:.4f}", phase, *[f"{v:.5f}" for v in q],
                             *[f"{v:.5f}" for v in tau],
                             f"{data.ctrl[sm.lift_act]:.5f}", f"{cf:.4f}",
                             f"{ox:.5f}", f"{oy:.5f}", f"{oz:.5f}",
                             f"{oz - obj_z0:.5f}"])

        if renderer is not None and k % frame_every == 0:
            renderer.update_scene(data, camera=cam)
            px = renderer.render()
            frames.append(px)

    logf.close()

    obj_zf = data.xpos[obj_id, 2] if obj_id >= 0 else float("nan")
    lifted = (obj_zf - obj_z0) > args.lift_threshold
    print(f"[run_sim] scene={os.path.basename(args.scene)} object={obj_name} "
          f"K={args.K} D={args.D}")
    print(f"[run_sim] object dz = {obj_zf - obj_z0:+.4f} m  "
          f"-> grasp {'SUCCESS' if lifted else 'FAIL'} "
          f"(threshold {args.lift_threshold} m)")
    print(f"[run_sim] log written: {args.log}")

    if renderer is not None and frames:
        import imageio.v2 as imageio
        for i, fr in enumerate(frames):
            imageio.imwrite(os.path.join(args.out, f"frame_{i:04d}.png"), fr)
        print(f"[run_sim] {len(frames)} frames -> {args.out}")
    return lifted, obj_zf - obj_z0


def build_parser():
    p = argparse.ArgumentParser(description="Run the MuJoCo 3-finger grasp demo.")
    p.add_argument("--scene", default="model.xml", help="path to scene XML")
    p.add_argument("--K", type=float, default=8.0, help="impedance stiffness")
    p.add_argument("--D", type=float, default=0.18, help="impedance damping")
    p.add_argument("--q-closed", dest="q_closed", type=float, default=0.30,
                   help="closed finger joint target [rad]")
    p.add_argument("--lift-down", dest="lift_down", type=float, default=0.0,
                   help="approach lift height [m]")
    p.add_argument("--lift-threshold", dest="lift_threshold", type=float,
                   default=0.03, help="min object rise to count as success [m]")
    p.add_argument("--log", default="../tests_and_benchmarks/run_log.csv")
    p.add_argument("--log-every", dest="log_every", type=int, default=10)
    p.add_argument("--render", action="store_true", help="record frames")
    p.add_argument("--fps", type=float, default=30.0)
    p.add_argument("--out", default="../demo_assets/demo_frames")
    p.add_argument("--no-viewer", action="store_true", help="(headless default)")
    return p


if __name__ == "__main__":
    run(build_parser().parse_args())
