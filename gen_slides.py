#!/usr/bin/env python3
# Generates presentation/slides.pdf — a landscape slide deck via reportlab.
import os
from reportlab.lib.pagesizes import landscape, A4
from reportlab.lib.units import cm
from reportlab.lib import colors
from reportlab.pdfgen import canvas
from PIL import Image as PImage

ROOT = os.path.dirname(os.path.abspath(__file__))
def P(rel): return os.path.join(ROOT, rel)
W, H = landscape(A4)
NAVY = colors.HexColor("#1f3a5f"); ACCENT = colors.HexColor("#e07a2f")
GREY = colors.HexColor("#5a6472")
c = canvas.Canvas(P("presentation/slides.pdf"), pagesize=landscape(A4))


def bg():
    c.setFillColor(colors.HexColor("#fbfbfc")); c.rect(0, 0, W, H, fill=1, stroke=0)
    c.setFillColor(NAVY); c.rect(0, H-1.0*cm, W, 1.0*cm, fill=1, stroke=0)
    c.setFillColor(ACCENT); c.rect(0, H-1.05*cm, W, 0.05*cm, fill=1, stroke=0)


def header(title, n):
    bg()
    c.setFillColor(colors.white); c.setFont("Helvetica-Bold", 16)
    c.drawString(1.2*cm, H-0.72*cm, title)
    c.setFillColor(GREY); c.setFont("Helvetica", 8)
    c.drawRightString(W-1.0*cm, 0.5*cm, f"Adaptive 3-Finger Gripper  ·  slide {n}")


def bullets(items, x=1.4*cm, y=H-2.2*cm, dy=0.95*cm, size=12):
    c.setFont("Helvetica", size)
    for it in items:
        c.setFillColor(ACCENT); c.circle(x-0.25*cm, y+0.12*cm, 0.07*cm, fill=1, stroke=0)
        c.setFillColor(colors.HexColor("#222")); 
        c.drawString(x, y, it); y -= dy


def fit_img(rel, x, y, maxw, maxh):
    p = P(rel)
    if not os.path.exists(p): return
    iw, ih = PImage.open(p).size
    s = min(maxw/iw, maxh/ih); w, h = iw*s, ih*s
    c.drawImage(p, x, y, width=w, height=h, mask="auto")


# --- slide 1 : title ---
bg()
c.setFillColor(NAVY); c.rect(0, 0, W, H, fill=1, stroke=0)
c.setFillColor(ACCENT); c.rect(0, H*0.42, W, 0.12*cm, fill=1, stroke=0)
c.setFillColor(colors.white); c.setFont("Helvetica-Bold", 30)
c.drawCentredString(W/2, H*0.60, "Adaptive Anthropomorphic 3-Finger Gripper")
c.setFont("Helvetica", 16)
c.drawCentredString(W/2, H*0.60-1.1*cm, "CAD  ->  MuJoCo  ->  Prototype")
c.setFont("Helvetica-Oblique", 12); c.setFillColor(colors.HexColor("#cdd6e0"))
c.drawCentredString(W/2, H*0.30, "Parametric design · physics-faithful simulation · "
                    "impedance grasp control · validation · hardware plan")
c.drawCentredString(W/2, H*0.30-0.8*cm, "Portfolio project — application to Agile Robots SE")
c.showPage()

# --- slide 2 : motivation ---
header("Motivation & Goals", 2)
bullets([
    "Goal: an end-to-end manipulation pipeline, not just a CAD model.",
    "Every simulated inertia is derived from the CAD geometry.",
    "Grasp is a real impedance controller, validated quantitatively.",
    "Adaptive = compliant: stiffness K trades conforming vs firm grasp.",
    "Mirror the stack onto real hardware with proper safety.",
])
fit_img("cad/renders/assembly_iso.png", W-9*cm, 1.4*cm, 8*cm, H-4*cm)
c.showPage()

# --- slide 3 : CAD ---
header("Mechanism & CAD", 3)
bullets([
    "3 fingers @120 deg, 2 joints each + compliant TPU fingertip.",
    "Parametric CadQuery -> STEP + STL.",
    "Mass + full inertia tensor computed per part.",
    "Total moving mass ~0.14 kg (PLA structure, TPU pads).",
], y=H-2.2*cm)
fit_img("cad/renders/palm_base_iso.png", 1.4*cm, 1.4*cm, 7*cm, 6*cm)
fit_img("cad/renders/proximal_phalanx_iso.png", W-9.5*cm, H-9*cm, 8.5*cm, 6.5*cm)
c.showPage()

# --- slide 4 : simulation ---
header("MuJoCo Simulation", 4)
bullets([
    "CAD inertias -> MuJoCo bodies (physically grounded).",
    "Detailed visual meshes; simplified collision primitives.",
    "6 torque actuators + stiff lift stage + fingertip adhesion.",
    "implicitfast integrator, elliptic cone, multi-CCD.",
])
fit_img("demo_assets/screenshots/cylinder_grasped.png", W-12*cm, 1.3*cm, 11*cm, H-4*cm)
c.showPage()

# --- slide 5 : control ---
header("Adaptive Impedance Control", 5)
c.setFont("Helvetica-Bold", 14); c.setFillColor(NAVY)
c.drawString(1.4*cm, H-2.1*cm, "tau = K (q_des - q) - D * q_dot      (clamped +/-2.5 Nm)")
bullets([
    "Five phases: approach -> close -> settle -> lift -> hold.",
    "Low K: soft, shape-conforming grasp.  High K: firm grasp.",
    "Tuned: q_closed~0.30 rad, lift 0->0.16 m, K=8, D=0.18.",
], y=H-3.2*cm)
fit_img("docs/grasp_trace.png", 1.0*cm, 0.8*cm, W-2*cm, H-7.2*cm)
c.showPage()

# --- slide 6 : validation ---
header("Validation — 10-Object Benchmark", 6)
bullets([
    "9 / 10 objects lifted > 30 mm and centred (one cube tips — honest limit).",
    "Spans cubes, cylinders, spheres, a bottle; 40-100 g.",
    "Per-object lift height and peak grasp force logged.",
], y=H-2.1*cm, dy=0.8*cm)
fit_img("tests_and_benchmarks/benchmark_summary.png", 1.0*cm, 0.8*cm, W-2*cm, H-5.5*cm)
c.showPage()

# --- slide 7 : hardware ---
header("Hardware Reference Design", 7)
bullets([
    "Raspberry Pi (impedance control) + Arduino (6 servos).",
    "Pro: Dynamixel current control (~EUR 400).  Budget: hobby servos (~EUR 249).",
    "Safety: soft limits + comms watchdog + hardware e-stop.",
    "Status: reference design — not yet physically built.",
])
fit_img("hardware/wiring_diagram.png", W-13*cm, 1.0*cm, 12*cm, H-4*cm)
c.showPage()

# --- slide 8 : closing ---
bg(); c.setFillColor(NAVY); c.rect(0, 0, W, H, fill=1, stroke=0)
c.setFillColor(colors.white); c.setFont("Helvetica-Bold", 22)
c.drawCentredString(W/2, H*0.66, "What this project shows")
c.setFont("Helvetica", 13); c.setFillColor(colors.HexColor("#dbe3ec"))
for i, line in enumerate([
        "Mechanism, contact physics, and control co-designed — not in isolation.",
        "Honest, instrumented debugging of a hard grasp problem.",
        "Quantitative validation and reproducible artifacts throughout.",
        "A clear, safety-first path from simulation to hardware."]):
    c.drawCentredString(W/2, H*0.50 - i*1.0*cm, line)
c.setFillColor(ACCENT); c.setFont("Helvetica-Bold", 13)
c.drawCentredString(W/2, H*0.16, "Thank you — I'd welcome the chance to discuss it.")
c.showPage()

c.save()
print("wrote presentation/slides.pdf")
