#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# build_cad.py
# Author: (student) for Agile Robots SE application project
# Purpose: Parametrically generate the CAD parts of an adaptive 3-finger
#          anthropomorphic gripper and export real STEP + STL files, plus
#          simplified convex collision meshes for MuJoCo, and a metadata file
#          containing mass / centre-of-mass / inertia tensors.
# License: MIT (see LICENSE)
#
# Units: CadQuery models are authored in millimetres. STL/STEP are exported in
#        mm. The MuJoCo model scales meshes by 0.001 to convert mm -> m.
# -----------------------------------------------------------------------------
import json, os, math
import cadquery as cq
import trimesh
import numpy as np

import os as _os
ROOT = _os.path.dirname(_os.path.abspath(__file__))
PARTS = os.path.join(ROOT, "cad", "parts")
ASM   = os.path.join(ROOT, "cad", "assemblies")
MESH  = os.path.join(ROOT, "mujoco_sim", "meshes")

# Material: printed PLA. Pads are TPU. Densities in kg/m^3.
DENSITY = {"PLA": 1240.0, "TPU": 1210.0}

# ----------------------------- part definitions ------------------------------
def palm_base():
    # Central palm: a chamfered hex plate with a hub and 3 finger mounting pads.
    r = 45.0; th = 12.0
    p = (cq.Workplane("XY").polygon(6, 2*r).extrude(th)
         .edges("|Z").chamfer(3.0)
         .faces(">Z").workplane().hole(18.0))          # central wiring hole
    # three mounting pads at 120 deg
    for a in (90, 210, 330):
        x = (r-6)*math.cos(math.radians(a)); y = (r-6)*math.sin(math.radians(a))
        p = (p.faces(">Z").workplane(centerOption="CenterOfBoundBox")
              .pushPoints([(x, y)]).circle(7).cutThruAll())
    return p

def proximal_phalanx():
    # Proximal finger segment: rounded bar with a hinge boss at each end.
    L, W, H = 45.0, 18.0, 14.0
    p = (cq.Workplane("XY").box(L, W, H).edges("|X").fillet(3.0))
    # hinge holes at both ends along Y
    p = (p.faces(">Z").workplane(centerOption="CenterOfBoundBox")
          .pushPoints([(-L/2+6, 0), (L/2-6, 0)]).hole(3.2))
    return p

def distal_phalanx():
    # Distal segment, tapered toward the tip, one hinge boss.
    L, W, H = 35.0, 16.0, 12.0
    p = (cq.Workplane("XY").box(L, W, H).edges("|X").fillet(2.5)
         .faces(">X").workplane().rect(W*0.6, H*0.6).workplane(offset=4).rect(W*0.4, H*0.4).loft(combine=True))
    p = (p.faces(">Z").workplane(centerOption="CenterOfBoundBox")
          .pushPoints([(-L/2+5, 0)]).hole(3.2))
    return p

def fingertip_pad():
    # Soft TPU contact pad.
    return cq.Workplane("XY").box(18, 14, 5).edges("|Z").fillet(2.0)

def servo_bracket():
    # L-shaped servo mounting bracket.
    b = cq.Workplane("XY").box(40, 20, 3)
    up = (cq.Workplane("XZ").workplane(offset=-10).box(40, 25, 3)
          .translate((0, 8.5, 12.5)))
    return b.union(up)

PART_FUNCS = {
    "palm_base":      (palm_base,      "PLA"),
    "proximal_phalanx": (proximal_phalanx, "PLA"),
    "distal_phalanx": (distal_phalanx, "PLA"),
    "fingertip_pad":  (fingertip_pad,  "TPU"),
    "servo_bracket":  (servo_bracket,  "PLA"),
}

# --------------------------------- export ------------------------------------
def mass_props(stl_path, density):
    m = trimesh.load(stl_path, force="mesh")
    m.apply_scale(0.001)                      # mm -> m
    if not m.is_watertight:
        m.fill_holes()
    m.density = density
    com = m.center_mass.tolist()
    I = m.moment_inertia.tolist()             # 3x3 about COM, kg*m^2
    return {
        "mass_kg": round(float(m.mass), 6),
        "volume_m3": round(float(m.volume), 9),
        "center_of_mass_m": [round(c, 6) for c in com],
        "inertia_tensor_kg_m2": [[round(v, 9) for v in row] for row in I],
        "watertight": bool(m.is_watertight),
    }

def main():
    meta = {"units": "SI (kg, m). CAD authored in mm, scaled 0.001 in MuJoCo.",
            "material_density_kg_m3": DENSITY, "parts": {}}
    solids = {}
    for name, (fn, mat) in PART_FUNCS.items():
        wp = fn()
        solids[name] = wp
        step_p = os.path.join(PARTS, f"{name}.step")
        stl_p  = os.path.join(PARTS, f"{name}.stl")
        cq.exporters.export(wp, step_p)
        cq.exporters.export(wp, stl_p, tolerance=0.05, angularTolerance=0.1)
        # convex collision mesh for MuJoCo
        tm = trimesh.load(stl_p, force="mesh")
        col = tm.convex_hull
        col.export(os.path.join(MESH, f"{name}_col.stl"))
        tm.export(os.path.join(MESH, f"{name}.stl"))      # visual mesh too
        mp = mass_props(stl_p, DENSITY[mat])
        mp["material"] = mat
        meta["parts"][name] = mp
        print(f"  exported {name:18s} mass={mp['mass_kg']*1000:6.1f} g  watertight={mp['watertight']}")

    # ---- assembly: palm + 3 fingers (proximal+distal+pad) at 120 deg --------
    asm = cq.Assembly()
    asm.add(solids["palm_base"], name="palm")
    R = 40.0
    for i, a in enumerate((90, 210, 330)):
        x = R*math.cos(math.radians(a)); y = R*math.sin(math.radians(a))
        loc = cq.Location(cq.Vector(x, y, 18), cq.Vector(0, 0, 1), a)
        asm.add(solids["proximal_phalanx"], name=f"prox_{i}", loc=loc)
        loc2 = cq.Location(cq.Vector(x*1.4, y*1.4, 40), cq.Vector(0, 0, 1), a)
        asm.add(solids["distal_phalanx"], name=f"dist_{i}", loc=loc2)
    asm.save(os.path.join(ASM, "gripper_assembly.step"))
    # combined STL of assembly for quick viewing
    compound = asm.toCompound()
    cq.exporters.export(compound, os.path.join(ASM, "gripper_assembly.stl"),
                        tolerance=0.1, angularTolerance=0.2)
    print("  exported gripper_assembly.step / .stl")

    meta["assembly"] = {"name": "gripper_assembly",
                        "components": ["palm_base", "3x proximal_phalanx",
                                       "3x distal_phalanx", "3x fingertip_pad"],
                        "finger_pitch_deg": 120,
                        "total_mass_kg": round(
                            meta["parts"]["palm_base"]["mass_kg"]
                            + 3*(meta["parts"]["proximal_phalanx"]["mass_kg"]
                                 + meta["parts"]["distal_phalanx"]["mass_kg"]
                                 + meta["parts"]["fingertip_pad"]["mass_kg"]), 4)}
    with open(os.path.join(ROOT, "cad", "cad_metadata.json"), "w") as f:
        json.dump(meta, f, indent=2)
    print("  wrote cad_metadata.json  total assembly mass =",
          meta["assembly"]["total_mass_kg"], "kg")

if __name__ == "__main__":
    main()
