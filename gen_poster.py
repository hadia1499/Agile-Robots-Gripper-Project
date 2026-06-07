#!/usr/bin/env python3
# Generates presentation/poster.pdf — a single-page A2 poster via reportlab.
import os, json, csv
from reportlab.lib.units import mm
from reportlab.lib import colors
from reportlab.pdfgen import canvas
from PIL import Image as PImage

ROOT = os.path.dirname(os.path.abspath(__file__))
def P(rel): return os.path.join(ROOT, rel)

A2 = (420*mm, 594*mm)
W, H = A2
NAVY = colors.HexColor("#1f3a5f"); ACCENT = colors.HexColor("#e07a2f")
INK = colors.HexColor("#222933"); GREY = colors.HexColor("#5a6472")
PANEL = colors.HexColor("#f3f5f7")
c = canvas.Canvas(P("presentation/poster.pdf"), pagesize=A2)

# background
c.setFillColor(colors.white); c.rect(0, 0, W, H, fill=1, stroke=0)

# header band
c.setFillColor(NAVY); c.rect(0, H-70*mm, W, 70*mm, fill=1, stroke=0)
c.setFillColor(ACCENT); c.rect(0, H-72*mm, W, 2*mm, fill=1, stroke=0)
c.setFillColor(colors.white); c.setFont("Helvetica-Bold", 34)
c.drawCentredString(W/2, H-32*mm, "Adaptive Anthropomorphic 3-Finger Gripper")
c.setFont("Helvetica", 20)
c.drawCentredString(W/2, H-46*mm, "CAD  ->  MuJoCo  ->  Prototype")
c.setFont("Helvetica-Oblique", 13); c.setFillColor(colors.HexColor("#cdd6e0"))
c.drawCentredString(W/2, H-58*mm, "Parametric design · physics-faithful simulation · "
                    "impedance grasp control · validation · hardware plan")


def panel(x, y, w, h, title):
    c.setFillColor(PANEL); c.roundRect(x, y, w, h, 4*mm, fill=1, stroke=0)
    c.setFillColor(NAVY); c.roundRect(x, y+h-11*mm, w, 11*mm, 4*mm, fill=1, stroke=0)
    c.setFillColor(PANEL); c.rect(x, y+h-11*mm, w, 4*mm, fill=1, stroke=0)
    c.setFillColor(colors.white); c.setFont("Helvetica-Bold", 14)
    c.drawString(x+6*mm, y+h-8*mm, title)


def text_block(x, y, w, lines, size=11, lead=6.0*mm):
    c.setFont("Helvetica", size); c.setFillColor(INK)
    for ln in lines:
        c.setFillColor(ACCENT); c.circle(x+1.4*mm, y+1.2*mm, 1.0*mm, fill=1, stroke=0)
        c.setFillColor(INK); c.drawString(x+4.5*mm, y, ln); y -= lead


def fit_img(rel, x, y, maxw, maxh):
    p = P(rel)
    if not os.path.exists(p): return
    iw, ih = PImage.open(p).size
    s = min(maxw/iw, maxh/ih); w, h = iw*s, ih*s
    c.drawImage(p, x+(maxw-w)/2, y+(maxh-h)/2, width=w, height=h, mask="auto")


M = 15*mm
colW = (W - 2*M - 10*mm) / 2
top = H - 80*mm

# --- left column ---
# overview
ph = 70*mm; panel(M, top-ph, colW, ph, "1. Overview & Goals")
text_block(M+6*mm, top-22*mm, colW-12*mm, [
    "End-to-end manipulation pipeline, not just a CAD model.",
    "Every simulated inertia derived from the CAD geometry.",
    "Adaptive = compliant impedance grasp (tune stiffness K).",
    "Quantitative validation + a safety-first hardware plan.",
])

# CAD
y2 = top-ph-8*mm; ph2 = 110*mm; panel(M, y2-ph2, colW, ph2, "2. Mechanism & CAD")
text_block(M+6*mm, y2-20*mm, colW-12*mm, [
    "3 fingers @120 deg, 2 joints each + compliant TPU pad.",
    "CadQuery -> STEP/STL; mass + inertia tensor per part.",
    "Total moving mass ~0.14 kg.",
], lead=5.6*mm)
fit_img("cad/renders/assembly_iso.png", M+5*mm, y2-ph2+5*mm, colW-10*mm, 70*mm)

# control
y3 = y2-ph2-8*mm; ph3 = 150*mm; panel(M, y3-ph3, colW, ph3, "3. Adaptive Impedance Control")
c.setFont("Helvetica-Bold", 13); c.setFillColor(NAVY)
c.drawString(M+6*mm, y3-20*mm, "tau = K (q_des - q) - D q_dot   (clamp +/-2.5 Nm)")
text_block(M+6*mm, y3-30*mm, colW-12*mm, [
    "Phases: approach -> close -> settle -> lift -> hold.",
    "Tuned: q_closed~0.30 rad, lift 0->0.16 m, K=8, D=0.18.",
], lead=5.6*mm)
fit_img("docs/grasp_trace.png", M+5*mm, y3-ph3+5*mm, colW-10*mm, 100*mm)

# --- right column ---
xR = M + colW + 10*mm
# simulation + screenshot
ph4 = 130*mm; panel(xR, top-ph4, colW, ph4, "4. MuJoCo Simulation")
text_block(xR+6*mm, top-20*mm, colW-12*mm, [
    "CAD inertias -> MuJoCo bodies (physically grounded).",
    "Visual meshes + simplified collision primitives.",
    "6 torque actuators + stiff lift + fingertip adhesion.",
], lead=5.6*mm)
fit_img("demo_assets/screenshots/cylinder_grasped.png", xR+5*mm, top-ph4+5*mm, colW-10*mm, 88*mm)

# benchmark
y5 = top-ph4-8*mm; ph5 = 120*mm; panel(xR, y5-ph5, colW, ph5, "5. Validation — 10-Object Benchmark")
rows = list(csv.DictReader(open(P("tests_and_benchmarks/benchmark_results_sim.csv"))))
n_ok = sum(int(r["success"]) for r in rows)
text_block(xR+6*mm, y5-20*mm, colW-12*mm, [
    f"{n_ok}/10 objects lifted >30 mm (one cube tips — honest limit).",
    "Cubes, cylinders, spheres, a bottle; 40-100 g.",
], lead=5.6*mm)
fit_img("tests_and_benchmarks/benchmark_summary.png", xR+5*mm, y5-ph5+5*mm, colW-10*mm, 78*mm)

# hardware
y6 = y5-ph5-8*mm; ph6 = 88*mm; panel(xR, y6-ph6, colW, ph6, "6. Hardware Plan & Honesty")
text_block(xR+6*mm, y6-20*mm, colW-12*mm, [
    "Raspberry Pi + Arduino, 6 servos; soft limits + watchdog + e-stop.",
    "Pro Dynamixel ~EUR 400 / budget hobby-servo ~EUR 249.",
    "Sim & control are real and tested; hardware is a reference design.",
    "System-ID data is synthetic (from the model), clearly marked.",
], lead=5.6*mm)

# footer
c.setFillColor(GREY); c.setFont("Helvetica-Oblique", 10)
c.drawCentredString(W/2, 8*mm, "All figures generated from the repository's own tested "
                    "artifacts — see README.md and docs/build_notes.md.  "
                    "Portfolio project for Agile Robots SE.")
c.showPage(); c.save()
print("wrote presentation/poster.pdf")
