#!/usr/bin/env python3
# build_cad_visuals.py - shaded renders + dimensioned drawing PDFs (MIT)
import os, json, numpy as np, trimesh
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from matplotlib.backends.backend_pdf import PdfPages

import os as _os
ROOT = _os.path.dirname(_os.path.abspath(__file__))
PARTS = os.path.join(ROOT, "cad", "parts")
REND  = os.path.join(ROOT, "cad", "renders")
DRAW  = os.path.join(ROOT, "cad", "drawings")
meta = json.load(open(os.path.join(ROOT, "cad", "cad_metadata.json")))

def shaded(ax, mesh, az=35, el=25, color="#6b8fb5"):
    v, f = mesh.vertices, mesh.faces
    tris = v[f]
    n = mesh.face_normals
    light = np.array([0.3, 0.4, 0.85]); light = light/np.linalg.norm(light)
    sh = np.clip(n @ light, 0.15, 1.0)
    base = np.array([0.42, 0.56, 0.71])
    cols = np.clip(base[None, :]*sh[:, None]*1.2, 0, 1)
    pc = Poly3DCollection(tris, facecolors=cols, edgecolors=(0, 0, 0, 0.06), linewidths=0.2)
    ax.add_collection3d(pc)
    b = mesh.bounds; c = mesh.centroid; r = (b[1]-b[0]).max()*0.6
    ax.set_xlim(c[0]-r, c[0]+r); ax.set_ylim(c[1]-r, c[1]+r); ax.set_zlim(c[2]-r, c[2]+r)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(el, az); ax.axis("off")

def render_part(name):
    m = trimesh.load(os.path.join(PARTS, f"{name}.stl"), force="mesh")
    fig = plt.figure(figsize=(8, 6), dpi=130)
    ax = fig.add_subplot(111, projection="3d")
    shaded(ax, m); ax.set_title(name, fontsize=13)
    fig.savefig(os.path.join(REND, f"{name}_iso.png"), bbox_inches="tight",
                facecolor="white"); plt.close(fig)

def ortho(ax, m, axes, title):
    # 2D projection outline along given axes (e.g. (0,2) = front view XZ)
    v = m.vertices[:, axes]
    for tri in m.faces:
        p = m.vertices[tri][:, axes]
        ax.plot(*np.vstack([p, p[0]]).T, color="#222", lw=0.25, alpha=0.5)
    ax.set_aspect("equal"); ax.set_title(title, fontsize=9); ax.grid(alpha=0.3)
    pad = (v.max(0)-v.min(0)).max()*0.1
    ax.set_xlim(v[:, 0].min()-pad, v[:, 0].max()+pad)
    ax.set_ylim(v[:, 1].min()-pad, v[:, 1].max()+pad)

def drawing(name):
    m = trimesh.load(os.path.join(PARTS, f"{name}.stl"), force="mesh")
    ext = (m.bounds[1]-m.bounds[0])
    mp = meta["parts"][name]
    with PdfPages(os.path.join(DRAW, f"{name}_drawing.pdf")) as pdf:
        fig = plt.figure(figsize=(11.69, 8.27))   # A4 landscape
        fig.suptitle(f"PART DRAWING — {name}   |   Material: {mp['material']}   |   "
                     f"Mass: {mp['mass_kg']*1000:.1f} g", fontsize=12, y=0.97)
        for i, (axn, t) in enumerate([((0, 2), "FRONT (XZ)"), ((1, 2), "SIDE (YZ)"),
                                      ((0, 1), "TOP (XY)")]):
            ax = fig.add_subplot(2, 2, i+1); ortho(ax, m, axn, t)
        ax = fig.add_subplot(2, 2, 4); ax.axis("off")
        rows = [["Bounding X (mm)", f"{ext[0]:.2f}"],
                ["Bounding Y (mm)", f"{ext[1]:.2f}"],
                ["Bounding Z (mm)", f"{ext[2]:.2f}"],
                ["Volume (cm^3)", f"{mp['volume_m3']*1e6:.2f}"],
                ["Mass (g)", f"{mp['mass_kg']*1000:.2f}"],
                ["General tol.", "+/- 0.2 mm (FDM print)"],
                ["Hinge bore tol.", "3.2 H8 (+0.018/0)"],
                ["Surface", "0.2 mm layer, 40% infill"]]
        tbl = ax.table(cellText=rows, colLabels=["Spec", "Value"],
                       loc="center", cellLoc="left")
        tbl.scale(1, 1.6); tbl.set_fontsize(10)
        ax.set_title("DIMENSIONS & TOLERANCES", fontsize=10)
        fig.text(0.5, 0.02, "Adaptive 3-Finger Gripper — drawn in CadQuery, "
                 "third-angle projection (schematic).", ha="center", fontsize=8)
        pdf.savefig(fig); plt.close(fig)

for n in meta["parts"]:
    render_part(n); drawing(n)

# assembly render
am = trimesh.load(os.path.join(ROOT, "cad", "assemblies", "gripper_assembly.stl"),
                  force="mesh")
fig = plt.figure(figsize=(9, 7), dpi=130); ax = fig.add_subplot(111, projection="3d")
shaded(ax, am, az=45, el=22); ax.set_title("gripper_assembly", fontsize=14)
fig.savefig(os.path.join(REND, "assembly_iso.png"), bbox_inches="tight",
            facecolor="white"); plt.close(fig)

# exploded-ish assembly drawing PDF
with PdfPages(os.path.join(DRAW, "assembly_drawing.pdf")) as pdf:
    fig = plt.figure(figsize=(11.69, 8.27)); fig.suptitle(
        "ASSEMBLY DRAWING — Adaptive 3-Finger Gripper", fontsize=13, y=0.96)
    ax = fig.add_subplot(1, 2, 1, projection="3d"); shaded(ax, am, 45, 22)
    ax.set_title("Isometric")
    ax = fig.add_subplot(1, 2, 2); ax.axis("off")
    bom = [["1", "palm_base", "1", "PLA"],
           ["2", "proximal_phalanx", "3", "PLA"],
           ["3", "distal_phalanx", "3", "PLA"],
           ["4", "fingertip_pad", "3", "TPU"],
           ["5", "servo_bracket", "3", "PLA"]]
    t = ax.table(cellText=bom, colLabels=["Item", "Part", "Qty", "Mat"], loc="center")
    t.scale(1, 1.8); t.set_fontsize(11); ax.set_title("BILL OF MATERIALS (mech.)")
    fig.text(0.5, 0.03, f"Total moving mass ~ "
             f"{meta['assembly']['total_mass_kg']*1000:.0f} g.  "
             "Fingers at 120 deg pitch. See cad_metadata.json for inertias.",
             ha="center", fontsize=9)
    pdf.savefig(fig); plt.close(fig)
print("renders + drawings done:", len(os.listdir(REND)), "renders,",
      len(os.listdir(DRAW)), "drawings")
