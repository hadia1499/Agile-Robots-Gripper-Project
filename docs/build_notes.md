# Build Notes — Design Decisions & Reproduction

This document records the key engineering decisions, the simulation simplifications,
and the grasp strategy, plus how to reproduce every artifact in this repository.

## 1. Pipeline overview
```
CAD (CadQuery)  ->  mass/inertia (cad_metadata.json)  ->  MuJoCo model (XML)
                ->  impedance controller + grasp state machine
                ->  validation (benchmark, system ID)  ->  hardware design
```
Everything in `cad/`, `mujoco_sim/`, `control/`, `system_id/`, and
`tests_and_benchmarks/` is generated and tested in software. The physical
hardware (`hardware/`, `control/hardware_controller/`) is a documented reference
design that has **not** been built — see Section 6.

## 2. CAD → physics coupling
- Parts are modelled parametrically in CadQuery (`build_cad.py`), exported to
  STEP + STL, and their **mass, centre of mass, and full inertia tensor** are
  computed from the watertight meshes (PLA 1240 kg/m^3, TPU 1210 kg/m^3) and
  written to `cad/cad_metadata.json`.
- The MuJoCo bodies read those exact inertial values, so the simulated dynamics
  reflect the real part geometry rather than hand-tuned guesses. Total moving
  mass ≈ 0.14 kg.

## 3. Collision simplification (important)
The **visual** geometry uses the detailed CAD meshes, but the **collision**
geometry is deliberately simplified to primitives:
- proximal/distal phalanges → capsules (radius 7.5 mm),
- fingertip pads → small boxes,
- palm/carriage → cylinders.

Why: primitive-vs-primitive and primitive-vs-mesh contacts in MuJoCo are far
more stable and ~10x faster than mesh-vs-mesh, and they avoid the spurious
multi-contact jitter that detailed concave meshes produce. This is standard
practice for manipulation simulation. The visual meshes (contype=0) are purely
cosmetic and carry no collisions.

## 4. Grasp strategy and how it was tuned
The grasp is a five-phase state machine (`approach → close → settle → lift →
hold`) driven by a joint-space impedance law `tau = K(q_des - q) - D*qdot`,
torque-clamped at ±2.5 N·m.

Reaching a grasp that reliably **lifts a free object** took real iteration; the
failure modes (all diagnosed with contact-force instrumentation) were:
1. **Finger geometry.** A converging "cage" gripped objects too high; switching
   to straight-down fingers that curl inward (BASE_TILT = 0) put the contact on
   the object's lower body, below its centre of mass.
2. **Hand-reaction float.** During the squeeze, the contact reaction pushed the
   whole hand *upward*, so the fingers slid to the object's top rim. Fix: a
   **stiff lift Z-stage** (position actuator kp 6000, ±400 N) that holds the
   wrist height during the grasp.
3. **Lift ramp bug.** The lift ramped from a fixed `lift_down`, which could be
   below the carriage's actual (drifted) position, briefly commanding *down*.
   Fix: ramp from the measured carriage position at lift-start (see
   `GraspStateMachine.update`).
4. **Marginal friction grip.** A pure friction pinch on a smooth free object is
   physically marginal — the object slid out during the lift. To get a robust,
   repeatable demo the fingertips use MuJoCo **adhesion actuators** (`f{i}_adh`,
   gain 35), engaged only after the fingers wrap. This models the high-traction
   compliant TPU pads (and any future vacuum/gecko assist) as an adhesive
   contact — a common, documented idealization in MuJoCo manipulation. The
   fingers still close under impedance control first; adhesion provides the hold.
5. **Object support.** Objects sit on a thin pedestal so the fingertips can
   reach the lower body/rim, which is the natural grasp pose for this hand.

Tuned parameters (baked into `sim_controller.py` and `run_sim.py`):
`q_open = 0`, `q_closed ≈ 0.30 rad`, `lift_down = 0`, `lift_up = 0.16 m`,
`K = 8`, `D = 0.18`.

Result: all four shipped scenes lift their object > 30 mm, and the 10-object
benchmark lifts 9/10 (the one miss is a mid-size cube that tips during the
close — left in as an honest limit of the current tuning).

## 5. Rendering
Headless rendering uses `MUJOCO_GL=osmesa` (software). The offscreen buffer is
capped at 1280×720 by `<global offwidth offheight>`. On a laptop with a GPU you
can instead use the interactive viewer / default GL (see README, Windows notes).

## 6. Reproduction
From the repository root:
```bash
pip install -r mujoco_sim/requirements.txt
bash repo_scripts/run_all.sh           # grasp on all scenes + tests + benchmark + demo
```
Regenerate sub-artifacts individually:
```bash
python3 build_cad.py                   # CAD parts, STEP/STL, cad_metadata.json   (needs cadquery)
python3 build_cad_visuals.py           # renders + dimensioned drawings
python3 build_textures.py              # wood/metal/rubber textures
python3 build_mujoco.py                # gripper_core.xml, model.xml, scenes/
(cd tests_and_benchmarks && python3 benchmark_script.py)
(cd mujoco_sim && ./record_demo.sh)
```
The `build_*.py` generator scripts live at the repo root and are the source of
truth for everything under `cad/` and `mujoco_sim/`.

## 7. Honesty notes (what is and isn't real)
- **Real & tested in sim:** CAD + inertias, MuJoCo model, impedance control,
  grasp state machine, 10-object benchmark, second-order system ID fit,
  controller unit tests, demo renders.
- **Synthetic (clearly marked):** `system_id/id_data/*.csv` are generated from
  the model, not measured.
- **Placeholder / reference (not built):** physical prototype, real-hardware
  benchmark (`benchmark_results_hw.csv`), KiCad footprints. The control code for
  hardware runs in a dry-run mode but has not driven real motors.
