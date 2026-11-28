from __future__ import annotations

import csv
import json
from pathlib import Path

import imageio.v3 as iio
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.util import Inches, Pt


ROOT = Path(__file__).resolve().parent
RESULTS = ROOT / "results" / "presentation_results"
ASSETS = ROOT / "docs" / "assets"
OUT = ROOT / "Skelarm_Project_Presentation.pptx"

NAVY = RGBColor(10, 22, 42)
BLUE = RGBColor(37, 99, 235)
CYAN = RGBColor(14, 165, 233)
TEAL = RGBColor(20, 184, 166)
GREEN = RGBColor(34, 197, 94)
ORANGE = RGBColor(249, 115, 22)
RED = RGBColor(239, 68, 68)
WHITE = RGBColor(248, 250, 252)
LIGHT = RGBColor(226, 232, 240)
SLATE = RGBColor(148, 163, 184)
DARK = RGBColor(30, 41, 59)


def add_text(slide, text, left, top, width, height, size=22, color=WHITE, bold=False,
             align=PP_ALIGN.LEFT, font="Aptos", margin=0.06):
    box = slide.shapes.add_textbox(Inches(left), Inches(top), Inches(width), Inches(height))
    tf = box.text_frame
    tf.clear()
    tf.margin_left = tf.margin_right = Inches(margin)
    tf.margin_top = tf.margin_bottom = Inches(margin)
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.text = text
    p.alignment = align
    p.font.name = font
    p.font.size = Pt(size)
    p.font.bold = bold
    p.font.color.rgb = color
    return box


def add_title(slide, title, subtitle=None, number=None):
    add_text(slide, title, 0.55, 0.25, 12.15, 0.55, 28, WHITE, True)
    slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0.55), Inches(0.88), Inches(12.15), Inches(0.035)).fill.solid()
    slide.shapes[-1].fill.fore_color.rgb = CYAN
    slide.shapes[-1].line.fill.background()
    if subtitle:
        add_text(slide, subtitle, 0.55, 0.92, 12.15, 0.38, 11, SLATE)
    if number:
        add_text(slide, f"{number:02d}", 12.55, 0.28, 0.4, 0.36, 10, CYAN, True, PP_ALIGN.RIGHT)


def add_footer(slide):
    add_text(slide, "skelarm | planar and 3D robotics simulation", 0.55, 7.20, 8.5, 0.22, 8, SLATE)


def card(slide, x, y, w, h, title, body, accent=CYAN, body_size=16):
    shape = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    shape.fill.solid()
    shape.fill.fore_color.rgb = DARK
    shape.line.color.rgb = RGBColor(51, 65, 85)
    bar = slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(x), Inches(y), Inches(0.08), Inches(h))
    bar.fill.solid()
    bar.fill.fore_color.rgb = accent
    bar.line.fill.background()
    add_text(slide, title, x + 0.22, y + 0.10, w - 0.38, 0.42, 16, accent, True)
    add_text(slide, body, x + 0.22, y + 0.55, w - 0.38, h - 0.68, body_size, LIGHT)


def picture(slide, path, x, y, w, h, contain=True):
    pic = slide.shapes.add_picture(str(path), Inches(x), Inches(y), Inches(w), Inches(h))
    return pic


def table(slide, rows, cols, x, y, w, h, header=True, font_size=11):
    table = slide.shapes.add_table(rows, cols, Inches(x), Inches(y), Inches(w), Inches(h)).table
    table.first_row = header
    for row in table.rows:
        row.height = Inches(h / rows)
    return table


def set_slide_bg(slide):
    slide.background.fill.solid()
    slide.background.fill.fore_color.rgb = NAVY


def add_metric(slide, x, y, w, value, label, color=CYAN):
    shape = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(1.05))
    shape.fill.solid()
    shape.fill.fore_color.rgb = DARK
    shape.line.color.rgb = RGBColor(51, 65, 85)
    add_text(slide, value, x + 0.10, y + 0.08, w - 0.20, 0.55, 26, color, True, PP_ALIGN.CENTER)
    add_text(slide, label, x + 0.10, y + 0.58, w - 0.20, 0.32, 10, LIGHT, False, PP_ALIGN.CENTER)


def make_poster(video, out):
    try:
        frame = iio.imread(video, index=0)
        iio.imwrite(out, frame)
    except Exception:
        return None
    return out


prs = Presentation()
prs.slide_width = Inches(13.333)
prs.slide_height = Inches(7.5)
blank = prs.slide_layouts[6]

# 1 — Title
slide = prs.slides.add_slide(blank)
set_slide_bg(slide)
shape = slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, 0, 0, Inches(13.333), Inches(7.5))
shape.fill.solid()
shape.fill.fore_color.rgb = NAVY
shape.line.fill.background()
slide.shapes._spTree.remove(shape._element)
add_text(slide, "SKELARM", 0.75, 1.25, 11.8, 0.75, 52, CYAN, True)
add_text(slide, "Planar & Spatial Robot-Arm Dynamics Simulator", 0.78, 2.05, 11.8, 0.72, 28, WHITE, True)
add_text(slide, "Project description, theory, experiments, 2D graphs, 3D demonstration and videos", 0.78, 2.82, 11.3, 0.46, 16, LIGHT)
add_text(slide, "Presentation Results | November 2026", 0.78, 6.62, 5.5, 0.30, 11, SLATE)

# 2 — Executive summary
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Executive Summary", "What was implemented, tested and demonstrated", 2)
add_metric(slide, 0.55, 1.35, 2.35, "N-DOF", "Configurable planar chains")
add_metric(slide, 3.05, 1.35, 2.35, "4 methods", "PD, feedforward, computed torque, MPC")
add_metric(slide, 5.55, 1.35, 2.35, "96 passed", "Focused gravity/control suite")
add_metric(slide, 8.05, 1.35, 2.35, "701 / 10", "Full suite passes / pre-existing failures")
add_metric(slide, 10.55, 1.35, 2.25, "12 logs", "Replayable planar runs")
card(slide, 0.55, 2.75, 3.85, 2.55, "Core idea",
     "Model a configurable skeleton of links, joints and mass properties; use FK/IK for geometry and Newton-Euler/Lagrangian methods for dynamics.",
     CYAN)
card(slide, 4.72, 2.75, 3.85, 2.55, "Control result",
     "Inverse-dynamics feedforward PD and computed torque tracked the gravity-enabled reference with RMSE below 0.001 rad.",
     TEAL)
card(slide, 8.89, 2.75, 3.85, 2.55, "Demonstration",
     "The 3D pick-and-place demo completed grasp and placement geometrically; it is not a contact-physics validation.",
     ORANGE)
add_footer(slide)

# 3 — Project description
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Project Description", "Scope, workflows and limitations", 3)
card(slide, 0.55, 1.35, 3.85, 1.65, "Input",
     "TOML robot and scenario definitions specify link lengths, mass, inertia, center of mass, joint limits and gravity.",
     CYAN, 14)
card(slide, 4.72, 1.35, 3.85, 1.65, "Simulation",
     "Planar FK/IK, differential kinematics, inverse/forward dynamics, fixed-step and adaptive integration.",
     BLUE, 14)
card(slide, 8.89, 1.35, 3.85, 1.65, "Use",
     "Interactive posing, free dynamics, reaching, trajectory tracking, MPC, teaching and replay/export.",
     TEAL, 14)
card(slide, 0.55, 3.35, 3.85, 2.55, "Main capabilities",
     "Arbitrary planar chains\nNumerical IK\nNewton-Euler RNEA\nMass-matrix dynamics\nGravity compensation\nReplayable run logs",
     CYAN, 15)
card(slide, 4.72, 3.35, 3.85, 2.55, "Scenario layer",
     "Single TOML workflow\nReaching and multi-target tasks\nPeriodic curves\nTrajectory tracking\nPD / feedforward / computed torque / MPC",
     BLUE, 15)
card(slide, 8.89, 3.35, 3.85, 2.55, "Important boundary",
     "No collision detection\nNo detailed shape rendering\nNo 3D rigid-body contact simulation\nIllustrative—not calibrated—parameters",
     ORANGE, 15)
add_footer(slide)

# 4 — Architecture
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "System Architecture", "From configuration to visualization and replay", 4)
steps = [
    ("01", "TOML / API", "Robot, controller, task"),
    ("02", "Core model", "Skeleton, kinematics, dynamics"),
    ("03", "Task layer", "References, trajectories, MPC"),
    ("04", "Simulator", "Integrate state and forces"),
    ("05", "Visualization", "PyQt6 / Matplotlib"),
    ("06", "Recording", "NPZ logs, MP4, GIF"),
]
for i, (n, title, body) in enumerate(steps):
    x = 0.55 + i * 2.12
    shape = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(2.15), Inches(1.70), Inches(2.15))
    shape.fill.solid(); shape.fill.fore_color.rgb = DARK; shape.line.color.rgb = RGBColor(51,65,85)
    add_text(slide, n, x + 0.12, 2.28, 1.46, 0.42, 18, CYAN, True, PP_ALIGN.CENTER)
    add_text(slide, title, x + 0.12, 2.78, 1.46, 0.40, 15, WHITE, True, PP_ALIGN.CENTER)
    add_text(slide, body, x + 0.12, 3.28, 1.46, 0.75, 11, LIGHT, False, PP_ALIGN.CENTER)
    if i < len(steps)-1:
        add_text(slide, "›", x + 1.73, 2.78, 0.35, 0.55, 28, SLATE, True, PP_ALIGN.CENTER)
card(slide, 0.55, 5.05, 12.17, 1.30, "Data flow",
     "Scenario → reference trajectory → joint state + inverse dynamics / MPC → forward dynamics integration → plots, GUI, replay log",
     CYAN, 17)
add_footer(slide)

# 5 — Theory
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Theory 1 — Kinematics", "Geometry of position and motion", 5)
card(slide, 0.55, 1.35, 3.85, 4.55, "Forward Kinematics",
     "Given q, compute end-effector position:\n\nx = Σ lᵢ cos(θᵢ)\ny = Σ lᵢ sin(θᵢ)\n\nAbsolute link angles:\nθᵢ = θᵢ₋₁ + qᵢ",
     CYAN, 17)
card(slide, 4.72, 1.35, 3.85, 4.55, "Inverse Kinematics",
     "Given target p, solve for q:\n\np(q) ≈ p*\n\nThe planar 2-link case has an analytic elbow-up / elbow-down solution. Redundant or general chains use numerical Levenberg-Marquardt methods.",
     TEAL, 15)
card(slide, 8.89, 1.35, 3.85, 4.55, "Differential Motion",
     "The Jacobian relates joint and task velocities:\n\nṗ = J(q) q̇\n\nA damped pseudoinverse enables resolved-rate IK while preserving task feedback.",
     BLUE, 17)
add_footer(slide)

# 6 — Kinematics results
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Kinematics Results", "Four reachable IK targets and a sampled workspace", 6)
picture(slide, RESULTS/"01_kinematics"/"plots"/"five_configurations.png", 0.55, 1.35, 5.9, 4.90)
picture(slide, RESULTS/"01_kinematics"/"plots"/"sampled_workspace.png", 6.75, 1.35, 5.95, 4.90)
add_metric(slide, 0.55, 6.42, 2.6, "4 / 4", "IK targets converged", GREEN)
add_metric(slide, 3.35, 6.42, 3.1, "5.285e-7 m", "Largest IK residual", CYAN)
add_metric(slide, 6.65, 6.42, 2.8, "81 × 81", "Workspace grid", BLUE)
add_metric(slide, 9.65, 6.42, 3.05, "6,561", "Sampled poses", TEAL)
add_footer(slide)

# 7 — Dynamics theory
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Theory 2 — Dynamics", "Inverse dynamics and forward dynamics", 7)
card(slide, 0.55, 1.35, 3.85, 4.85, "Inverse Dynamics",
     "Given q, q̇ and q̈, compute actuator torque:\n\nτ = ID(q, q̇, q̈)\n\nA backward Recursive Newton-Euler sweep applies force and moment balance to each link.",
     CYAN, 16)
card(slide, 4.72, 1.35, 3.85, 4.85, "Forward Dynamics",
     "Given torque, find acceleration:\n\nH(q) q̈ + b(q,q̇) + G(q)\n= τ + Jᵀfₑ\n\nSkelarm assembles H and the bias vector and solves for q̈.",
     TEAL, 16)
card(slide, 8.89, 1.35, 3.85, 4.85, "Gravity & Verification",
     "Potential energy:\nU = -Σ m gᵀr_COM\n\nDefault: g = 0\nVertical convention: g = [0, -9.81] m/s²\n\nFD(ID(τ)) round-trip and energy-conservation tests validate consistency.",
     ORANGE, 15)
add_footer(slide)

# 8 — Gravity results
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Gravity-Enabled Dynamics", "Matched 0.5 s passive simulations", 8)
picture(slide, RESULTS/"02_gravity_enabled_dynamics"/"plots"/"q.png", 0.55, 1.35, 5.95, 4.60)
picture(slide, RESULTS/"02_gravity_enabled_dynamics"/"plots"/"mechanical_energy.png", 6.72, 1.35, 6.0, 4.60)
add_metric(slide, 0.55, 6.20, 2.9, "1.3413 rad", "Max gravity-on/off position difference", ORANGE)
add_metric(slide, 3.65, 6.20, 2.9, "1.07e-8 J", "Gravity-on energy variation", GREEN)
add_metric(slide, 6.75, 6.20, 2.9, "[15.8922, 3.1392]", "Holding torque at [0,0] Nm", CYAN)
add_metric(slide, 9.85, 6.20, 2.85, "51", "Samples / 0.01 s step", BLUE)
add_footer(slide)

# 9 — Control theory
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Theory 3 — Control", "Joint PD, model-based control and MPC", 9)
card(slide, 0.55, 1.35, 3.85, 4.70, "PD",
     "τ = Kp(qr−q) + Kd(q̇r−q̇)\n\nSimple and direct. It does not compensate gravity or nonlinear dynamics.",
     BLUE, 16)
card(slide, 4.72, 1.35, 3.85, 4.70, "Inverse Dynamics / Computed Torque",
     "Feedforward:\nτ = τff + feedback\n\nComputed torque:\nτ = H(q)v + b(q,q̇)+G(q)\nv = q̈r + Kd ė + Kp e",
     TEAL, 15)
card(slide, 8.89, 1.35, 3.85, 4.70, "MPC",
     "At each sample, optimize a short horizon using the joint dynamics and actuator limits. The MPC result trades accuracy and compute cost.",
     CYAN, 16)
add_text(slide, "Test reference: q₀ = [0.35, 0.80] rad  →  q* = [0.80, 0.45] rad  |  duration 2.5 s", 0.55, 6.26, 12.15, 0.38, 12, LIGHT, True, PP_ALIGN.CENTER)
add_footer(slide)

# 10 — Controller comparison
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Controller Comparison", "Gravity-enabled, 2.5 s minimum-jerk reach", 10)
picture(slide, RESULTS/"03_controller_comparison"/"plots"/"joint_tracking.png", 0.55, 1.30, 6.05, 4.55)
picture(slide, RESULTS/"03_controller_comparison"/"plots"/"metrics.png", 6.82, 1.30, 5.88, 4.55)

rows = [
    ["Controller", "Joint RMSE", "Peak torque", "Runtime"],
    ["PD", "0.5624 rad", "469.85 Nm", "0.078 s"],
    ["Feedforward PD", "0.001013 rad", "13.78 Nm", "0.098 s"],
    ["Computed torque", "0.000928 rad", "13.77 Nm", "0.136 s"],
    ["MPC", "0.2119 rad", "15.89 Nm", "19.677 s"],
]
t = table(slide, len(rows), 4, 0.55, 6.00, 12.15, 1.00, True, 10)
widths = [3.15, 2.45, 2.45, 2.45]
for r, vals in enumerate(rows):
    for c, val in enumerate(vals):
        cell = t.cell(r,c); cell.text = val
        cell.fill.solid(); cell.fill.fore_color.rgb = DARK if r else RGBColor(30,58,95)
        for p in cell.text_frame.paragraphs:
            p.font.name="Aptos"; p.font.size=Pt(10); p.font.bold=(r==0); p.font.color.rgb=WHITE
            p.alignment=PP_ALIGN.CENTER
        cell.margin_left=cell.margin_right=Inches(0.04)
add_footer(slide)

# 11 — Trajectory tracking
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Trajectory Tracking", "Straight, circular and figure-eight task-space paths", 11)
picture(slide, RESULTS/"04_trajectory_tracking"/"plots"/"straight_line_path.png", 0.55, 1.35, 3.85, 4.55)
picture(slide, RESULTS/"04_trajectory_tracking"/"plots"/"circular_path.png", 4.72, 1.35, 3.85, 4.55)
picture(slide, RESULTS/"04_trajectory_tracking"/"plots"/"figure_eight_path.png", 8.89, 1.35, 3.85, 4.55)
add_text(slide, "Straight: 0.000139 m RMSE", 0.55, 6.10, 3.85, 0.28, 11, GREEN, True, PP_ALIGN.CENTER)
add_text(slide, "Circle: 0.001753 m RMSE", 4.72, 6.10, 3.85, 0.28, 11, CYAN, True, PP_ALIGN.CENTER)
add_text(slide, "Figure eight: 0.002264 m RMSE", 8.89, 6.10, 3.85, 0.28, 11, ORANGE, True, PP_ALIGN.CENTER)
add_text(slide, "Computed-torque tracking | 0.01 s step | 2.5 s duration", 0.55, 6.58, 12.15, 0.30, 10, SLATE, False, PP_ALIGN.CENTER)
add_footer(slide)

# 12 — 3D theory/demo
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Spatial 3D Pick-and-Place", "Three-link arm, four revolute joints and geometric grasp", 12)
picture(slide, RESULTS/"05_pick_and_place_3d"/"data"/"trajectory_3d.png", 0.55, 1.35, 6.05, 4.90)
card(slide, 6.82, 1.35, 5.88, 1.45, "Robot geometry",
     "J1 base ±180° | J2 shoulder 0–180° | J3 elbow 0–180° | J4 wrist ±90°",
     CYAN, 14)
card(slide, 6.82, 3.05, 5.88, 1.45, "Nominal model",
     "Upper arm 1.0 kg | forearm 0.75 kg | gripper 0.20 kg | object 0.10 kg",
     TEAL, 14)
card(slide, 6.82, 4.75, 5.88, 1.45, "Demonstration result",
     "136 frames | 4.05 s | completed, grasped and placed = true",
     ORANGE, 14)
add_footer(slide)

# 13 — 3D stages
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "3D Pick-and-Place — Stages", "Approach, closure, transfer and release", 13)
shots = [
    ("01_initial.png", "Initial"),
    ("03_approach.png", "Approach"),
    ("05_gripper_closure.png", "Closure"),
    ("06_transfer.png", "Transfer"),
    ("07_release.png", "Release"),
]
for i,(fn,label) in enumerate(shots):
    x=0.55+i*2.46
    picture(slide, RESULTS/"05_pick_and_place_3d"/"screenshots"/fn, x, 1.48, 2.22, 3.65)
    add_text(slide,label,x,5.23,2.22,0.35,10,CYAN,True,PP_ALIGN.CENTER)
card(slide, 0.55, 5.82, 12.15, 1.10, "Result and limitation",
     "Final geometric object error ≈ 1.1×10⁻¹⁶ m. Maximum joint tracking error was 1.084 rad. This is a geometric attachment demonstration, not a validated physical contact model.",
     ORANGE, 13)
add_footer(slide)

# 14 — Disturbance
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "MPC Disturbance Response", "+4 N horizontal end-effector force for 1.2–1.5 s", 14)
picture(slide, RESULTS/"06_mpc_disturbance_response"/"plots"/"tracking_response.png", 0.55, 1.35, 6.05, 4.65)
picture(slide, RESULTS/"06_mpc_disturbance_response"/"plots"/"disturbance_input.png", 6.82, 1.35, 5.88, 4.65)
add_metric(slide, 0.55, 6.22, 3.75, "0.08069 rad", "Nominal MPC RMSE", GREEN)
add_metric(slide, 4.50, 6.22, 3.75, "0.1598 rad", "Disturbed MPC RMSE", ORANGE)
add_metric(slide, 8.45, 6.22, 4.25, "271.24 Nm", "Disturbed PD peak torque", RED)
add_footer(slide)

# 15 — Videos
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Videos", "Existing project demonstrations and generated 3D replay", 15)

video1 = ASSETS/"reach.mp4"
poster1 = ROOT/"_poster_reach.png"
make_poster(video1, poster1)
video2 = RESULTS/"05_pick_and_place_3d"/"videos"/"pick_place_demo.mp4"
poster2 = ROOT/"_poster_pick_place.png"
make_poster(video2, poster2)

if poster1.exists():
    picture(slide, poster1, 0.55, 1.35, 5.95, 4.55)
if poster2.exists():
    picture(slide, poster2, 6.82, 1.35, 5.88, 4.55)
try:
    slide.shapes.add_movie(str(video1), Inches(0.55), Inches(1.35), Inches(5.95), Inches(4.55), poster_frame_image=str(poster1))
except Exception:
    pass
try:
    slide.shapes.add_movie(str(video2), Inches(6.82), Inches(1.35), Inches(5.88), Inches(4.55), poster_frame_image=str(poster2))
except Exception:
    pass
add_text(slide, "Controlled planar reach", 0.55, 6.05, 5.95, 0.35, 12, CYAN, True, PP_ALIGN.CENTER)
add_text(slide, "3D pick-and-place demonstration", 6.82, 6.05, 5.88, 0.35, 12, ORANGE, True, PP_ALIGN.CENTER)
add_text(slide, "Videos are embedded in the PowerPoint for playback.", 0.55, 6.55, 12.15, 0.30, 10, SLATE, False, PP_ALIGN.CENTER)
add_footer(slide)

# 16 — Reproducibility
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Reproducibility and Verification", "Replay logs, provenance and test status", 16)
card(slide, 0.55, 1.35, 3.85, 4.65, "Artifacts",
     "14 CSV files\n47 PNG figures\n12 unique planar NPZ logs\n2 MP4 copies\nMachine-readable manifest and summary",
     CYAN, 16)
card(slide, 4.72, 1.35, 3.85, 4.65, "Quality",
     "96 focused gravity/control tests passed\n701 tests passed in the complete suite\n10 known Windows/Qt unrelated failures\nAll CSV, NPZ and MP4 structures checked",
     TEAL, 15)
card(slide, 8.89, 1.35, 3.85, 4.65, "Replay",
     "StateLog.load() restores channel time series and embedded skeleton.\n\nThe run manifest records OS, Python, dependencies, robot assumptions, gravity, timestep and experiment settings.",
     BLUE, 15)
add_footer(slide)

# 17 — Verification of key round trips
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Model Verification", "Key consistency checks", 17)
checks = [
    ("FK / IK", "All four IK targets converged", "Residual ≤ 5.285e-7 m", GREEN),
    ("FD / ID", "ID(FD(τ)) ≈ τ", "Property tests", GREEN),
    ("Energy", "Mechanical energy conserved", "Variation 1.07e-8 J", GREEN),
    ("Gravity", "Enabled run differs from matched zero-gravity run", "Max 1.3413 rad", CYAN),
    ("Replay", "NPZ and video structures readable", "12 logs + 2 MP4", CYAN),
]
for i,(name,check,result,color) in enumerate(checks):
    y=1.45+i*1.02
    shape=slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(0.55), Inches(y), Inches(12.15), Inches(0.82))
    shape.fill.solid(); shape.fill.fore_color.rgb=DARK; shape.line.color.rgb=RGBColor(51,65,85)
    add_text(slide,name,0.75,y+0.12,2.10,0.55,17,color,True)
    add_text(slide,check,3.05,y+0.12,5.85,0.55,14,WHITE)
    add_text(slide,result,9.15,y+0.12,3.15,0.55,13,color,True,PP_ALIGN.RIGHT)
add_footer(slide)

# 18 — Limitations
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Limitations and Future Work", "What the evidence does—and does not—prove", 18)
card(slide, 0.55, 1.35, 3.85, 4.55, "Model assumptions",
     "Illustrative link parameters\nNo calibrated physical measurements\nFinite workspace sampling\nZero gravity by default",
     ORANGE, 15)
card(slide, 4.72, 1.35, 3.85, 4.55, "Controller evidence",
     "MPC is slower than its 20 ms sample step\nTwo model-based trackers outperform PD here\nNo universal “best controller” claim",
     CYAN, 15)
card(slide, 8.89, 1.35, 3.85, 4.55, "3D / hardware",
     "No general contact or collision model\nNo friction or impact dynamics\nNo physical-object validation\nNo 3D return-home segment",
     RED, 15)
add_text(slide, "Recommended next steps: hardware calibration • real-time MPC • contact and collision models • physical disturbance experiments • obstacle-aware planning", 0.55, 6.22, 12.15, 0.50, 13, LIGHT, True, PP_ALIGN.CENTER)
add_footer(slide)

# 19 — Conclusion
slide = prs.slides.add_slide(blank); set_slide_bg(slide)
add_title(slide, "Conclusion", "Key outcomes", 19)
card(slide, 0.55, 1.35, 3.85, 4.40, "Complete simulator",
     "A configurable planar and 3D-visualization toolkit for kinematics, dynamics, control, recording and replay.",
     CYAN, 16)
card(slide, 4.72, 1.35, 3.85, 4.40, "Strong model-based results",
     "Feedforward PD and computed torque provide sub-milliradian joint tracking in the reported gravity-enabled reach.",
     TEAL, 16)
card(slide, 8.89, 1.35, 3.85, 4.40, "Clear limits",
     "Results are simulation evidence. 3D placement is geometric; MPC runtime and disturbance response need more study.",
     ORANGE, 16)
add_text(slide, "Skelarm combines theory, implementation and reproducible simulation artifacts in a coherent workflow.", 0.55, 6.10, 12.15, 0.52, 18, WHITE, True, PP_ALIGN.CENTER)
add_footer(slide)

# Clean temporary posters
for poster in (ROOT/"_poster_reach.png", ROOT/"_poster_pick_place.png"):
    if poster.exists():
        poster.unlink()

prs.save(OUT)
print(OUT)
