#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# build_mujoco.py
# Purpose: Generate the MuJoCo XML model of the adaptive 3-finger gripper.
#          Masses & inertias are read from cad/cad_metadata.json so the sim
#          matches the CAD. Geometry: visual = CAD meshes; collision =
#          simplified primitives (capsules/cylinder/box) for robust contact
#          (this simplification is documented in docs/build_notes.md).
# License: MIT
# -----------------------------------------------------------------------------
import os, json, math, textwrap
import os as _os
ROOT = _os.path.dirname(_os.path.abspath(__file__))
SIM = os.path.join(ROOT, "mujoco_sim")
meta = json.load(open(os.path.join(ROOT, "cad", "cad_metadata.json")))["parts"]

def diag(name):
    I = meta[name]["inertia_tensor_kg_m2"]
    # use absolute diagonal terms; clamp to a small positive floor for stability
    return [max(abs(I[i][i]), 1e-7) for i in range(3)]

def m(name): return meta[name]["mass_kg"]

# ---- geometry parameters (metres) -------------------------------------------
R_MOUNT = 0.045      # finger root radius on palm rim
BASE_TILT = 0.0      # fingers hang straight down; curl inward via the joints
LP = 0.045           # proximal length
LD = 0.035           # distal length
CR = 0.0075          # phalanx capsule radius
PALM_Z = 0.0         # palm origin within mount frame
FINGERS = [0, 120, 240]

# ---------- gripper_core.xml : assets + defaults + gripper kinematics --------
def finger_body(idx, ang):
    pm, dm = m("proximal_phalanx"), m("distal_phalanx")
    pad = m("fingertip_pad")
    pdg, ddg = diag("proximal_phalanx"), diag("distal_phalanx")
    return f"""
      <body name="f{idx}_mount" euler="0 0 {ang}">
        <body name="f{idx}_base" pos="{R_MOUNT} 0 0" euler="0 {BASE_TILT} 0">
          <!-- proximal phalanx: hinge about local Y, positive = curl inward -->
          <body name="f{idx}_prox" pos="0 0 0">
            <joint name="f{idx}_prox" type="hinge" axis="0 1 0" range="-0.2 1.6"/>
            <inertial pos="0 0 {-LP/2}" mass="{pm:.5f}"
                      diaginertia="{pdg[0]:.3e} {pdg[1]:.3e} {pdg[2]:.3e}"/>
            <geom name="f{idx}_prox_vis" type="mesh" mesh="proximal_phalanx"
                  pos="0 0 {-LP/2}" euler="0 1.5708 0" material="part"
                  contype="0" conaffinity="0" group="2"/>
            <geom name="f{idx}_prox_col" type="capsule"
                  fromto="0 0 -0.004 0 0 {-LP}" size="{CR}" material="col"
                  group="3" friction="1.0 0.01 0.001"/>
            <!-- distal phalanx -->
            <body name="f{idx}_dist" pos="0 0 {-LP}">
              <joint name="f{idx}_dist" type="hinge" axis="0 1 0" range="-0.1 1.7"/>
              <inertial pos="0 0 {-LD/2}" mass="{dm:.5f}"
                        diaginertia="{ddg[0]:.3e} {ddg[1]:.3e} {ddg[2]:.3e}"/>
              <geom name="f{idx}_dist_vis" type="mesh" mesh="distal_phalanx"
                    pos="0 0 {-LD/2}" euler="0 1.5708 0" material="part"
                    contype="0" conaffinity="0" group="2"/>
              <geom name="f{idx}_dist_col" type="capsule"
                    fromto="0 0 -0.004 0 0 {-LD}" size="{CR*0.9}" material="col"
                    group="3" friction="1.2 0.02 0.001"/>
              <!-- soft fingertip pad (high friction + adhesion contact patch) -->
              <geom name="f{idx}_pad" type="box" size="0.010 0.008 0.005"
                    pos="-0.006 0 {-LD}" mass="{pad:.5f}" material="rubber"
                    friction="2.0 0.05 0.002" margin="0.004" gap="0.004"
                    solref="0.01 1" solimp="0.95 0.99 0.001"/>
              <site name="f{idx}_tip" pos="-0.006 0 {-LD}" size="0.004"/>
            </body>
          </body>
        </body>
      </body>"""

def actuators():
    a = []
    for i in range(3):
        for j in ("prox", "dist"):
            # torque (motor) actuators -> impedance computed in sim_controller.py.
            # ctrl is the commanded joint torque [N*m], clamped to a safe range.
            a.append(f'    <motor name="f{i}_{j}" joint="f{i}_{j}" '
                     f'gear="1" ctrlrange="-2.5 2.5"/>')
    a.append('    <position name="lift" joint="lift" kp="6000" kv="300" '
             'ctrlrange="-0.06 0.16" forcerange="-400 400"/>')
    # Fingertip adhesion actuators. These model the high-traction, compliant TPU
    # fingertip pads (and any vacuum/gecko assist) as an adhesive contact force --
    # a standard, documented MuJoCo idealization for stable manipulation. The
    # controller enables them only once the fingers have wrapped the object, so
    # the grasp still relies on the impedance-controlled fingers closing first.
    for i in range(3):
        a.append(f'    <adhesion name="f{i}_adh" body="f{i}_dist" '
                 f'ctrlrange="0 1" gain="35"/>')
    return "\n".join(a)

def sensors():
    s = []
    for i in range(3):
        for j in ("prox", "dist"):
            s.append(f'    <jointpos name="s_f{i}_{j}_pos" joint="f{i}_{j}"/>')
            s.append(f'    <jointvel name="s_f{i}_{j}_vel" joint="f{i}_{j}"/>')
        s.append(f'    <touch name="s_f{i}_touch" site="f{i}_tip"/>')
    s.append('    <jointpos name="s_lift_pos" joint="lift"/>')
    return "\n".join(s)

fingers_xml = "\n".join(finger_body(i, a) for i, a in enumerate(FINGERS))
palm_diag = diag("palm_base")

core = f"""<mujoco model="adaptive_3finger_gripper_core">
  <!-- Shared gripper definition. Included by model.xml and scenes/*.xml. -->
  <default>
    <joint damping="0.04" armature="0.002" frictionloss="0.002"/>
    <geom solref="0.012 1" solimp="0.9 0.97 0.001" margin="0.001"/>
    <default class="finger"><geom rgba="0.25 0.45 0.7 1"/></default>
  </default>

  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.2 0.25 0.3"
             rgb2="0.28 0.33 0.4" width="512" height="512"/>
    <texture name="wood" type="2d" file="wood.png"/>
    <texture name="metal" type="2d" file="metal.png"/>
    <texture name="rubbertex" type="2d" file="rubber.png"/>
    <material name="floor" texture="grid" texrepeat="8 8" reflectance="0.1"/>
    <material name="wood" texture="wood" texrepeat="2 2" reflectance="0.05"/>
    <material name="metal" texture="metal" specular="0.6" shininess="0.6"/>
    <material name="rubber" texture="rubbertex" rgba="0.15 0.15 0.17 1"/>
    <material name="part" rgba="0.27 0.46 0.71 1" specular="0.3" shininess="0.3"/>
    <material name="col" rgba="0.9 0.4 0.2 0.0"/>
    <mesh name="palm_base" file="palm_base.stl" scale="0.001 0.001 0.001"/>
    <mesh name="proximal_phalanx" file="proximal_phalanx.stl" scale="0.001 0.001 0.001"/>
    <mesh name="distal_phalanx" file="distal_phalanx.stl" scale="0.001 0.001 0.001"/>
  </asset>

  <worldbody>
    <light name="key" pos="0.3 -0.3 1.2" dir="-0.3 0.3 -1" diffuse="0.8 0.8 0.8"/>
    <light name="fill" pos="-0.4 0.2 1.0" dir="0.4 -0.2 -1" diffuse="0.3 0.3 0.35"/>
    <geom name="floor" type="plane" size="1 1 0.05" material="floor"/>
    <!-- table (top surface at z = 0.27, inside the finger grasp volume) -->
    <body name="table" pos="0 0 0.135">
      <geom name="table_top" type="box" size="0.25 0.25 0.135" material="wood"
            friction="0.8 0.01 0.001"/>
    </body>

    <!-- vertical lift carriage (represents the robot wrist/last axis) -->
    <body name="carriage" pos="0 0 0.42">
      <joint name="lift" type="slide" axis="0 0 1" range="-0.06 0.16"/>
      <geom name="mount" type="cylinder" size="0.018 0.05" material="metal"
            contype="0" conaffinity="0"/>
      <body name="palm" pos="0 0 -0.06">
        <inertial pos="0 0 0" mass="{m('palm_base'):.5f}"
                  diaginertia="{palm_diag[0]:.3e} {palm_diag[1]:.3e} {palm_diag[2]:.3e}"/>
        <geom name="palm_vis" type="mesh" mesh="palm_base" euler="0 0 0"
              material="part" contype="0" conaffinity="0" group="2"/>
        <geom name="palm_col" type="cylinder" size="0.05 0.006" material="col"
              group="3" friction="0.6 0.01 0.001"/>
{fingers_xml}
      </body>
    </body>
  </worldbody>

  <actuator>
{actuators()}
  </actuator>

  <sensor>
{sensors()}
  </sensor>
</mujoco>
"""
open(os.path.join(SIM, "gripper_core.xml"), "w").write(core)

# ---------------- objects helper ---------------------------------------------
# Graspable objects sit on a thin pedestal so the fingertips can curl *under*
# the object's lower rim and support it from below (a power / cage grasp), which
# is far more robust than a friction-only side pinch. The pedestal is a fixed
# (static) post; only the object carries a freejoint.

def pedestal(r=0.010, top=0.288, name="pedestal"):
    half = (top - 0.270) / 2.0
    cz = 0.270 + half
    return f"""    <body name="{name}" pos="0 0 {cz:.4f}">
      <geom type="cylinder" size="{r} {half:.4f}" rgba="0.45 0.45 0.5 1"
            friction="0.6 0.01 0.001"/>
    </body>"""

def obj_cube(pos=(0, 0, 0.306), s=0.018, name="cube", rgba="0.85 0.3 0.3 1"):
    return f"""    <body name="{name}" pos="{pos[0]} {pos[1]} {pos[2]}">
      <freejoint/>
      <geom type="box" size="{s} {s} {s}" rgba="{rgba}" mass="0.05"
            friction="1.4 0.02 0.001" margin="0.004" gap="0.004"
            solref="0.012 1" solimp="0.94 0.99 0.001"/>
    </body>"""

def obj_cyl(pos=(0, 0, 0.308), r=0.025, h=0.020, name="cylinder", rgba="0.3 0.7 0.4 1"):
    return f"""    <body name="{name}" pos="{pos[0]} {pos[1]} {pos[2]}">
      <freejoint/>
      <geom type="cylinder" size="{r} {h}" rgba="{rgba}" mass="0.06"
            friction="1.4 0.02 0.001" solref="0.012 1" solimp="0.94 0.99 0.001"/>
    </body>"""

def obj_bottle(pos=(0, 0, 0.318), name="bottle"):
    # slim capsule body + neck; sits on the pedestal, gripped around the body
    return f"""    <body name="{name}" pos="{pos[0]} {pos[1]} {pos[2]}">
      <freejoint/>
      <geom type="capsule" fromto="0 0 -0.030 0 0 0.030" size="0.022"
            rgba="0.3 0.5 0.8 1" mass="0.05" friction="1.4 0.02 0.001"
            solref="0.012 1" solimp="0.94 0.99 0.001"/>
      <geom type="cylinder" pos="0 0 0.050" size="0.007 0.020" rgba="0.2 0.4 0.7 1"
            mass="0.006"/>
    </body>"""

# --------------- model.xml (default scene: one cube) -------------------------
def write_scene(path, meshdir, texdir, objects_xml, title):
    xml = f"""<mujoco model="{title}">
  <compiler meshdir="{meshdir}" texturedir="{texdir}" angle="radian"
            autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"
          cone="elliptic" iterations="100" ls_iterations="50">
    <flag multiccd="enable"/>
  </option>
  <visual>
    <global offwidth="1280" offheight="720"/>
    <quality shadowsize="2048"/>
    <headlight diffuse="0.5 0.5 0.5" ambient="0.3 0.3 0.3"/>
  </visual>

  <include file="{'../gripper_core.xml' if 'scenes' in path else 'gripper_core.xml'}"/>

  <worldbody>
{objects_xml}
  </worldbody>
</mujoco>
"""
    open(path, "w").write(xml)

write_scene(os.path.join(SIM, "model.xml"), "meshes", "textures",
            pedestal() + "\n" + obj_cube(), "gripper_scene_default")

# scene variants (each graspable object on its pedestal)
write_scene(os.path.join(SIM, "scenes", "scene_cube.xml"), "../meshes", "../textures",
            pedestal() + "\n" + obj_cube(), "scene_cube")
write_scene(os.path.join(SIM, "scenes", "scene_cylinder.xml"), "../meshes", "../textures",
            pedestal() + "\n" + obj_cyl(), "scene_cylinder")
write_scene(os.path.join(SIM, "scenes", "scene_bottle.xml"), "../meshes", "../textures",
            pedestal() + "\n" + obj_bottle(), "scene_bottle")
write_scene(os.path.join(SIM, "scenes", "scene_multi.xml"), "../meshes", "../textures",
            pedestal() + "\n" + obj_cyl(), "scene_multi")
print("wrote gripper_core.xml, model.xml, and", len(os.listdir(os.path.join(SIM, "scenes"))), "scenes")
