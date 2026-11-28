"""Create a 3D-only presentation for the 4-DOF pick-and-place arm."""

from __future__ import annotations

from pathlib import Path

import imageio.v3 as iio
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.util import Inches, Pt


ROOT = Path(__file__).resolve().parent
DATA = ROOT / "results" / "presentation_results" / "05_pick_and_place_3d" / "data"
VIDEO = ROOT / "results" / "presentation_results" / "05_pick_and_place_3d" / "videos" / "pick_place_demo.mp4"
VIDEO_POSTER = DATA / "video_poster.png"
OUT = ROOT / "4_DOF_Robotic_Arm_for_Pick_and_Place.pptx"

NAVY = RGBColor(10, 22, 42)
DARK = RGBColor(30, 41, 59)
CYAN = RGBColor(14, 165, 233)
BLUE = RGBColor(37, 99, 235)
TEAL = RGBColor(20, 184, 166)
ORANGE = RGBColor(249, 115, 22)
GREEN = RGBColor(34, 197, 94)
WHITE = RGBColor(248, 250, 252)
LIGHT = RGBColor(226, 232, 240)
SLATE = RGBColor(148, 163, 184)


def set_background(slide) -> None:
    slide.background.fill.solid()
    slide.background.fill.fore_color.rgb = NAVY


def add_text(
    slide,
    text: str,
    left: float,
    top: float,
    width: float,
    height: float,
    size: int = 20,
    color=WHITE,
    bold: bool = False,
    align=PP_ALIGN.LEFT,
) -> None:
    box = slide.shapes.add_textbox(Inches(left), Inches(top), Inches(width), Inches(height))
    frame = box.text_frame
    frame.clear()
    frame.margin_left = frame.margin_right = Inches(0.06)
    frame.margin_top = frame.margin_bottom = Inches(0.04)
    frame.vertical_anchor = MSO_ANCHOR.MIDDLE
    paragraph = frame.paragraphs[0]
    paragraph.text = text
    paragraph.alignment = align
    paragraph.font.name = "Aptos"
    paragraph.font.size = Pt(size)
    paragraph.font.bold = bold
    paragraph.font.color.rgb = color


def add_title(slide, title: str, subtitle: str, number: int) -> None:
    add_text(slide, title, 0.55, 0.22, 11.7, 0.58, 28, WHITE, True)
    line = slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0.55), Inches(0.88), Inches(12.15), Inches(0.035))
    line.fill.solid()
    line.fill.fore_color.rgb = CYAN
    line.line.fill.background()
    add_text(slide, subtitle, 0.55, 0.93, 11.7, 0.34, 11, SLATE)
    add_text(slide, f"{number:02d}", 12.55, 0.28, 0.40, 0.34, 10, CYAN, True, PP_ALIGN.RIGHT)


def add_card(slide, x: float, y: float, w: float, h: float, title: str, body: str, accent=CYAN) -> None:
    shape = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    shape.fill.solid()
    shape.fill.fore_color.rgb = DARK
    shape.line.color.rgb = RGBColor(51, 65, 85)
    bar = slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(x), Inches(y), Inches(0.08), Inches(h))
    bar.fill.solid()
    bar.fill.fore_color.rgb = accent
    bar.line.fill.background()
    add_text(slide, title, x + 0.22, y + 0.10, w - 0.38, 0.42, 16, accent, True)
    add_text(slide, body, x + 0.22, y + 0.55, w - 0.38, h - 0.68, 14, LIGHT)


def add_metric(slide, x: float, y: float, w: float, value: str, label: str, color=CYAN) -> None:
    shape = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(1.05))
    shape.fill.solid()
    shape.fill.fore_color.rgb = DARK
    shape.line.color.rgb = RGBColor(51, 65, 85)
    add_text(slide, value, x + 0.10, y + 0.08, w - 0.20, 0.55, 24, color, True, PP_ALIGN.CENTER)
    add_text(slide, label, x + 0.10, y + 0.58, w - 0.20, 0.32, 10, LIGHT, False, PP_ALIGN.CENTER)


def add_picture(slide, path: Path, x: float, y: float, w: float, h: float) -> None:
    slide.shapes.add_picture(str(path), Inches(x), Inches(y), Inches(w), Inches(h))


if not VIDEO.exists():
    raise FileNotFoundError(VIDEO)
if not VIDEO_POSTER.exists():
    VIDEO_POSTER.parent.mkdir(parents=True, exist_ok=True)
    iio.imwrite(VIDEO_POSTER, iio.imread(VIDEO, index=0))


prs = Presentation()
prs.slide_width = Inches(13.333)
prs.slide_height = Inches(7.5)
blank = prs.slide_layouts[6]

# 1 - Title
slide = prs.slides.add_slide(blank)
set_background(slide)
add_text(slide, "4 DOF ROBOTIC ARM", 0.75, 1.25, 11.8, 0.72, 44, CYAN, True)
add_text(slide, "FOR PICK AND PLACE", 0.75, 2.05, 11.8, 0.72, 34, WHITE, True)
add_text(slide, "3D kinematics, trajectory planning, gripper simulation and control", 0.78, 2.95, 11.0, 0.46, 16, LIGHT)
add_text(slide, "Project Presentation | November 2026", 0.78, 6.55, 6.5, 0.30, 11, SLATE)

# 2 - Objectives
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Project Objectives", "What the 4-DOF demonstrator accomplishes", 2)
add_card(slide, 0.55, 1.45, 3.85, 2.15, "Reach",
         "Convert XYZ object and destination coordinates into legal joint configurations.", CYAN)
add_card(slide, 4.72, 1.45, 3.85, 2.15, "Move",
         "Interpolate through approach and transfer segments while enforcing joint limits.", BLUE)
add_card(slide, 8.89, 1.45, 3.85, 2.15, "Manipulate",
         "Close the gripper, attach the object, transfer it, and release it geometrically.", TEAL)
add_card(slide, 0.55, 4.05, 3.85, 2.15, "Control",
         "Compare PD, PID, and nominal computed-torque joint control.", ORANGE)
add_card(slide, 4.72, 4.05, 3.85, 2.15, "Visualize",
         "Render the arm, workspace, gripper, object, plots, and live motion.", CYAN)
add_card(slide, 8.89, 4.05, 3.85, 2.15, "Record",
         "Export trajectory CSV, JSON metrics, PNG plots, final scene, and MP4.", GREEN)

# 3 - Mechanical architecture
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Mechanical Architecture", "One yaw joint and three pitch joints", 3)
add_picture(slide, DATA / "final_scene.png", 0.55, 1.35, 7.15, 5.45)
add_card(slide, 8.05, 1.35, 4.65, 1.05, "J1 — Base yaw",
         "−180° to +180°", CYAN)
add_card(slide, 8.05, 2.55, 4.65, 1.05, "J2 — Shoulder pitch",
         "0° to 180°", BLUE)
add_card(slide, 8.05, 3.75, 4.65, 1.05, "J3 — Elbow pitch",
         "0° to 180°", TEAL)
add_card(slide, 8.05, 4.95, 4.65, 1.05, "J4 — Wrist pitch",
         "−90° to +90°", ORANGE)

# 4 - Link geometry
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Arm Geometry", "Fixed mast and two equal moving links", 4)
add_metric(slide, 0.55, 1.45, 2.55, "1.00 m", "Fixed vertical mast", CYAN)
add_metric(slide, 3.30, 1.45, 2.55, "1.00 m", "Upper arm", BLUE)
add_metric(slide, 6.05, 1.45, 2.55, "1.00 m", "Forearm", TEAL)
add_metric(slide, 8.80, 1.45, 2.55, "4", "Revolute joints", ORANGE)
add_card(slide, 0.55, 3.05, 5.85, 2.65, "Position Equation",
         "p_w = p_s + L1[cos θ2 er + sin θ2 ez]\n"
         "+ L2[cos(θ2 + θ3) er + sin(θ2 + θ3) ez]",
         CYAN)
add_card(slide, 6.72, 3.05, 6.00, 2.65, "Gripper Geometry",
         "Mount: 0.06 m\nFinger length: 0.18 m\nMaximum aperture: 0.12 m\nObject radius: 0.04 m",
         ORANGE)

# 5 - Inverse kinematics
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Inverse Kinematics", "XYZ target converted to an in-limit joint configuration", 5)
add_card(slide, 0.55, 1.45, 3.85, 4.55, "1. Target decomposition",
         "Compute horizontal radius h and shoulder-relative height zs.",
         CYAN)
add_card(slide, 4.72, 1.45, 3.85, 4.55, "2. Elbow solution",
         "Use the two-link cosine rule to determine the elbow pitch.",
         BLUE)
add_card(slide, 8.89, 1.45, 3.85, 4.55, "3. Candidate validation",
         "Test joint limits, reconstruct the wrist position, and choose the candidate nearest the previous posture.",
         TEAL)
add_metric(slide, 0.55, 6.28, 3.85, "0–2 m", "Unrestricted radial reach from shoulder", CYAN)
add_metric(slide, 4.72, 6.28, 3.85, "Joint-limited", "Final accepted workspace", BLUE)
add_metric(slide, 8.89, 6.28, 3.85, "XYZ only", "Wrist orientation retained from J4", TEAL)

# 6 - Motion planning
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Pick-and-Place Sequence", "Joint-space approach and transfer", 6)
steps = [
    ("01", "Start", "All-zero joint pose"),
    ("02", "Approach", "Initial pose to object pose"),
    ("03", "Grasp", "Close fingers and attach object"),
    ("04", "Transfer", "Object pose to destination pose"),
    ("05", "Release", "Retain object at target"),
]
for index, (number, title, body) in enumerate(steps):
    x = 0.55 + index * 2.46
    shape = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(2.05), Inches(2.05), Inches(2.35))
    shape.fill.solid()
    shape.fill.fore_color.rgb = DARK
    shape.line.color.rgb = RGBColor(51, 65, 85)
    add_text(slide, number, x + 0.12, 2.18, 1.81, 0.42, 18, CYAN, True, PP_ALIGN.CENTER)
    add_text(slide, title, x + 0.12, 2.78, 1.81, 0.42, 16, WHITE, True, PP_ALIGN.CENTER)
    add_text(slide, body, x + 0.12, 3.32, 1.81, 0.75, 11, LIGHT, False, PP_ALIGN.CENTER)
    if index < len(steps) - 1:
        add_text(slide, "›", x + 2.08, 2.75, 0.35, 0.55, 25, SLATE, True, PP_ALIGN.CENTER)
add_card(slide, 0.55, 5.10, 12.15, 1.25, "Interpolation",
         "qk = (1 − sk)qa + skqb, with sk = k/N. J1 uses shortest angular interpolation.", CYAN)

# 7 - Gripper
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Gripper and Object Interaction", "Geometric spherical-proxy grasp", 7)
add_picture(slide, DATA / "gripper_aperture.png", 0.55, 1.35, 7.15, 5.45)
add_card(slide, 8.05, 1.35, 4.65, 1.45, "Capture Condition",
         "Object proxy lies between the fingers and aperture is sufficiently closed.", CYAN)
add_card(slide, 8.05, 3.05, 4.65, 1.45, "While Grasped",
         "Object follows the wrist and payload mass is added to the computed-torque model.", BLUE)
add_card(slide, 8.05, 4.75, 4.65, 1.45, "At Destination",
         "Object is released and retained at the programmed XYZ coordinate.", TEAL)

# 8 - Controllers
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Joint Controllers", "PD, PID and computed-torque choices", 8)
add_card(slide, 0.55, 1.45, 3.85, 3.45, "PD",
         "Acceleration command:\n"
         "a = Kp(qr − q) − Kd qdot\n\n"
         "Gains: Kp = 36, Kd = 12",
         CYAN)
add_card(slide, 4.72, 1.45, 3.85, 3.45, "PID",
         "Adds an integral term:\n"
         "a = Kp error − Kd velocity + Ki eta\n\n"
         "Integral error is clamped.",
         BLUE)
add_card(slide, 8.89, 1.45, 3.85, 3.45, "Computed Torque",
         "Maps tracking acceleration through a nominal rigid-link model:\n\n"
         "M(q)a + C(q,qdot) + g(q) = tau",
         ORANGE)
add_card(slide, 0.55, 5.25, 12.17, 1.20, "Nominal Dynamics",
         "Upper arm 1.00 kg | Forearm 0.75 kg | Gripper 0.20 kg | Payload 0.10 kg",
         TEAL)

# 9 - Software pipeline
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Software Pipeline", "From XYZ inputs to exported simulation artifacts", 9)
pipeline = [
    ("XYZ inputs", CYAN),
    ("Inverse kinematics", BLUE),
    ("Joint path", TEAL),
    ("Joint controller", ORANGE),
    ("Servo integration", CYAN),
    ("Visualization", BLUE),
    ("Results export", GREEN),
]
for index, (label, color) in enumerate(pipeline):
    x = 0.55 + index * 1.79
    shape = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(2.25), Inches(1.42), Inches(1.35))
    shape.fill.solid()
    shape.fill.fore_color.rgb = DARK
    shape.line.color.rgb = RGBColor(51, 65, 85)
    add_text(slide, label, x + 0.10, 2.42, 1.22, 0.80, 12, color, True, PP_ALIGN.CENTER)
    if index < len(pipeline) - 1:
        add_text(slide, "›", x + 1.44, 2.64, 0.30, 0.45, 24, SLATE, True, PP_ALIGN.CENTER)
add_card(slide, 0.55, 4.35, 12.15, 1.55, "Saved Artifacts",
         "animation.mp4 • trajectory.csv • results.json • four joint/object plots • 3D scene • presentation summary",
         CYAN)

# 10 - Recorded run
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Recorded Pick-and-Place Run", "Saved computed-torque demonstration", 10)
add_metric(slide, 0.55, 1.45, 2.25, "(1.45, 0.20, 0.50)", "Object start [m]", CYAN)
add_metric(slide, 3.05, 1.45, 2.25, "(0.80, 1.10, 0.70)", "Destination [m]", BLUE)
add_metric(slide, 5.55, 1.45, 2.25, "4.05 s", "Simulation duration", TEAL)
add_metric(slide, 8.05, 1.45, 2.25, "136", "Recorded frames", ORANGE)
add_metric(slide, 10.55, 1.45, 2.25, "3.564 rad/s", "Maximum speed", GREEN)
add_picture(slide, DATA / "presentation_summary.png", 0.55, 2.85, 7.15, 3.55)
add_card(slide, 8.05, 2.85, 4.65, 1.55, "Task States",
         "Completed: true\nGrasped: true\nPlaced: true", CYAN)
add_card(slide, 8.05, 4.65, 4.65, 1.55, "Tracking Metric",
         "Maximum joint tracking error: 1.084 rad",
         ORANGE)

# 11 - Video result
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "3D Pick-and-Place Video Result", "Recorded MP4 from the computed-torque demonstration", 11)
poster = slide.shapes.add_picture(str(VIDEO_POSTER), Inches(0.55), Inches(1.35), Inches(8.15), Inches(5.45))
poster.click_action.hyperlink.address = VIDEO.as_uri()
play = slide.shapes.add_shape(MSO_SHAPE.OVAL, Inches(4.00), Inches(3.18), Inches(1.25), Inches(1.25))
play.fill.solid()
play.fill.fore_color.rgb = RGBColor(14, 165, 233)
play.line.color.rgb = WHITE
play.click_action.hyperlink.address = VIDEO.as_uri()
play_text = slide.shapes.add_textbox(Inches(4.00), Inches(3.18), Inches(1.25), Inches(1.25))
play_text.text_frame.clear()
play_text.text_frame.vertical_anchor = MSO_ANCHOR.MIDDLE
paragraph = play_text.text_frame.paragraphs[0]
paragraph.text = "▶"
paragraph.alignment = PP_ALIGN.CENTER
paragraph.font.name = "Aptos"
paragraph.font.size = Pt(34)
paragraph.font.bold = True
paragraph.font.color.rgb = WHITE
play_text.click_action.hyperlink.address = VIDEO.as_uri()
add_card(slide, 9.05, 1.35, 3.65, 1.45, "Saved Video",
         "Full 136-frame 3D pick-and-place animation.", CYAN)
add_card(slide, 9.05, 3.05, 3.65, 1.45, "Open the MP4",
         "Click the poster or play button to open the result.", BLUE)
add_card(slide, 9.05, 4.75, 3.65, 1.45, "Recorded Duration",
         "4.05 seconds of simulated motion.", TEAL)

# 12 - Results
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Visualization Results", "Joint and object motion during the task", 12)
add_picture(slide, DATA / "joint_angles.png", 0.55, 1.35, 5.95, 5.40)
add_picture(slide, DATA / "object_position.png", 6.75, 1.35, 5.95, 5.40)

# 13 - Workspace and limitations
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Workspace and Limitations", "What the demonstration establishes and does not establish", 13)
add_picture(slide, DATA / "trajectory_3d.png", 0.55, 1.35, 7.15, 5.45)
add_card(slide, 8.05, 1.35, 4.65, 1.55, "Demonstrates",
         "Reach checks, joint-limit motion, grasp/transfer flags, visualization and repeatable outputs.",
         GREEN)
add_card(slide, 8.05, 3.15, 4.65, 1.55, "Does Not Model",
         "Contact forces, friction, impacts, floor interaction, self-collision or obstacles.",
         ORANGE)
add_card(slide, 8.05, 4.95, 4.65, 1.55, "Not Physical Validation",
         "Nominal masses and geometric attachment do not prove hardware accuracy or safety.",
         RED if "RED" in globals() else ORANGE)

# 14 - Conclusion
slide = prs.slides.add_slide(blank); set_background(slide)
add_title(slide, "Conclusion", "A reproducible 4-DOF spatial pick-and-place demonstrator", 14)
add_card(slide, 0.55, 1.45, 3.85, 3.85, "Implemented",
         "4-DOF geometry\nAnalytical position IK\nJoint-limit workspace\nJoint-space path planning\nPD, PID and computed torque\n3D visualization",
         CYAN)
add_card(slide, 4.72, 1.45, 3.85, 3.85, "Saved Demonstration",
         "Approach\nGripper closure\nGeometric grasp\nObject transfer\nDestination release\nRecorded simulation artifacts",
         TEAL)
add_card(slide, 8.89, 1.45, 3.85, 3.85, "Next Development",
         "CAD-derived parameters\nActuator limits\nForce/contact modeling\nCollision planning\nSensor feedback\nReturn-home trajectory",
         ORANGE)
add_text(slide, "4 DOF Robotic Arm for Pick and Place", 0.55, 6.28, 12.15, 0.45, 20, WHITE, True, PP_ALIGN.CENTER)

prs.save(OUT)
print(f"Created {OUT}")
