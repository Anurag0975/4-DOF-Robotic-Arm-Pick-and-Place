# Copyright (C) 2025-2026 Hiroshi Atsuta <atsuta@ieee.org>
# SPDX-License-Identifier: GPL-3.0-only

"""Animate a 3D pick-and-place motion for the built-in three-link arm."""

# mypy: disable-error-code=import-untyped

from __future__ import annotations

import argparse
import csv
import json
from datetime import datetime
from pathlib import Path
from typing import TYPE_CHECKING

import imageio.v2 as imageio
import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from PyQt6.QtCore import QTimer
from PyQt6.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget

from skelarm.pick_place_3d import (
    DEFAULT_LINK_LENGTHS,
    GRIPPER_WIDTH,
    JOINT_CONTROLLER_TYPES,
    OBJECT_MASS_KG,
    OBJECT_RADIUS_M,
    JointSpaceController3D,
    PickPlacePath,
    build_joint_controller,
    build_pick_place_path,
    forward_kinematics_3d,
    gripper_contact_3d,
    gripper_geometry_3d,
    joint_servo_step,
    reachable_radius_range,
    sample_reachable_workspace,
)

if TYPE_CHECKING:
    from collections.abc import Mapping, Sequence

_POSITION_SETTLE_TOLERANCE = 0.02
_VELOCITY_SETTLE_TOLERANCE = 0.08
_GRIPPER_CLOSE_SPEED = 0.4
_CLOSED_GRIPPER_APERTURE = 2.0 * OBJECT_RADIUS_M
_LINK_RADII = (0.055, 0.045, 0.035)
_LINK_COLORS = ("#607d8b", "#294b70", "#1f3554")
_CYLINDER_SIDES = 10
_PARALLEL_AXIS_TOLERANCE = 1e-8
_CYLINDER_ALIGNMENT_THRESHOLD = 0.9
_JOINT_LABELS = ("J1 base", "J2 shoulder", "J3 elbow", "J4 wrist")
_HISTORY_FIELDS = (
    "time_seconds",
    "joint_angles_rad",
    "joint_velocities_rad_s",
    "reference_angles_rad",
    "wrist_position_m",
    "object_position_m",
    "gripper_aperture_m",
    "grasped",
    "placed",
)
_VIDEO_FPS = 30
_RGBA_CHANNELS = 4
_FRAME_ARRAY_DIMENSIONS = 3


class RunVideoRecorder:
    """Stream live 3D scene frames into an MP4 file."""

    def __init__(self, path: Path, *, fps: int = _VIDEO_FPS) -> None:
        """Create an MP4 encoder at the requested destination."""
        self._writer = imageio.get_writer(
            path,
            mode="I",
            fps=fps,
            codec="libx264",
            quality=8,
            macro_block_size=1,
        )
        self._closed = False

    def append(self, rgba_frame: np.ndarray) -> None:
        """Append an RGBA canvas image as an RGB video frame."""
        if self._closed:
            error_message = "cannot append frames after the video recorder is closed"
            raise RuntimeError(error_message)
        frame = np.asarray(rgba_frame, dtype=np.uint8)
        if frame.ndim != _FRAME_ARRAY_DIMENSIONS or frame.shape[2] != _RGBA_CHANNELS:
            error_message = "video frames must be RGBA arrays"
            raise ValueError(error_message)
        self._writer.append_data(frame[:, :, :3].copy())

    def close(self) -> None:
        """Flush and close the MP4 encoder."""
        if not self._closed:
            self._writer.close()
            self._closed = True


def create_run_directory(output_root: Path, controller_name: str) -> Path:
    """Create a unique directory for this simulation run."""
    timestamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
    run_directory = output_root / f"pick_place_3d_{timestamp}_{controller_name}"
    run_directory.mkdir(parents=True, exist_ok=False)
    return run_directory


def _history_values(history: Sequence[Mapping[str, object]], field: str) -> np.ndarray:
    """Convert a recorded scalar or vector field into a numeric array."""
    return np.asarray([row[field] for row in history], dtype=np.float64)


def _save_joint_plot(
    output_path: Path,
    times: np.ndarray,
    joint_values: np.ndarray,
    reference_values: np.ndarray | None,
    *,
    ylabel: str,
    title: str,
    scale: float,
) -> None:
    """Save a four-panel joint signal graph."""
    figure = Figure(figsize=(11, 7), constrained_layout=True)
    FigureCanvasAgg(figure)
    axes = figure.subplots(2, 2).ravel()
    for index, axis in enumerate(axes):
        axis.plot(times, joint_values[:, index] * scale, label="Actual", linewidth=1.8)
        if reference_values is not None:
            axis.plot(times, reference_values[:, index] * scale, "--", label="Reference", linewidth=1.2)
        axis.set_title(_JOINT_LABELS[index])
        axis.set_xlabel("Simulation time (s)")
        axis.set_ylabel(ylabel)
        axis.grid(which="major", alpha=0.25)
        if reference_values is not None:
            axis.legend()
    figure.suptitle(title, fontsize=15, fontweight="bold")
    figure.savefig(output_path, dpi=180)


def write_run_artifacts(
    output_directory: Path,
    *,
    history: Sequence[Mapping[str, object]],
    object_position: np.ndarray,
    destination: np.ndarray,
    controller_name: str,
    complete: bool,
    grasped: bool,
    placed: bool,
    scene_figure: Figure | None,
) -> Path:
    """Write run metrics, frame data, and presentation-ready graphs."""
    if not history:
        error_message = "cannot write run artifacts without recorded frames"
        raise ValueError(error_message)
    output_directory.mkdir(parents=True, exist_ok=True)

    times = _history_values(history, "time_seconds")
    joint_angles = _history_values(history, "joint_angles_rad")
    joint_velocities = _history_values(history, "joint_velocities_rad_s")
    references = _history_values(history, "reference_angles_rad")
    wrist_positions = _history_values(history, "wrist_position_m")
    object_positions = _history_values(history, "object_position_m")
    apertures = _history_values(history, "gripper_aperture_m")
    final_object_position = object_positions[-1]
    target_error = float(np.linalg.norm(final_object_position - destination))
    max_joint_speed = float(np.max(np.linalg.norm(joint_velocities, axis=1)))
    max_tracking_error = float(np.max(np.linalg.norm(references - joint_angles, axis=1)))
    summary = {
        "controller": controller_name,
        "completed": complete,
        "success": complete and placed,
        "grasped": grasped,
        "placed": placed,
        "frame_count": len(history),
        "simulation_duration_seconds": float(times[-1]),
        "object_start_position_m": object_position.tolist(),
        "destination_m": destination.tolist(),
        "final_object_position_m": final_object_position.tolist(),
        "final_position_error_m": target_error,
        "maximum_joint_speed_rad_s": max_joint_speed,
        "maximum_joint_tracking_error_rad": max_tracking_error,
        "minimum_gripper_aperture_m": float(np.min(apertures)),
        "joint_angle_limits_degrees": [[-180, 180], [0, 180], [0, 180], [-90, 90]],
        "link_lengths_m": list(DEFAULT_LINK_LENGTHS),
        "nominal_masses_kg": {
            "upper_arm": 1.0,
            "forearm": 0.75,
            "gripper": 0.2,
            "object_payload": OBJECT_MASS_KG,
        },
        "notes": (
            "3D demo uses a nominal rigid-link model for computed torque and a geometric "
            "spherical-proxy grasp rule; it is not a general contact-dynamics simulator."
        ),
    }
    (output_directory / "results.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    csv_path = output_directory / "trajectory.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=_HISTORY_FIELDS)
        writer.writeheader()
        for row in history:
            writer.writerow(
                {
                    key: json.dumps(row[key]) if isinstance(row[key], (list, tuple, np.ndarray)) else row[key]
                    for key in _HISTORY_FIELDS
                }
            )

    _save_joint_plot(
        output_directory / "joint_angles.png",
        times,
        joint_angles,
        references,
        ylabel="Angle (degrees)",
        title="Joint Angles and Tracking References",
        scale=180.0 / np.pi,
    )
    _save_joint_plot(
        output_directory / "joint_velocities.png",
        times,
        joint_velocities,
        None,
        ylabel="Angular velocity (degrees/s)",
        title="Joint Angular Velocities",
        scale=180.0 / np.pi,
    )

    position_figure = Figure(figsize=(10, 7), constrained_layout=True)
    FigureCanvasAgg(position_figure)
    position_axes = position_figure.subplots(3, 1, sharex=True)
    for index, (axis, coordinate) in enumerate(zip(position_axes, ("X", "Y", "Z"), strict=True)):
        axis.plot(times, object_positions[:, index], label="Object", linewidth=1.8)
        axis.plot(times, wrist_positions[:, index], label="J4", linewidth=1.2, alpha=0.8)
        axis.axhline(destination[index], color="purple", linestyle="--", label="Destination")
        axis.set_ylabel(f"{coordinate} (m)")
        axis.grid(which="major", alpha=0.25)
        if index == 0:
            axis.legend(ncol=3)
    position_axes[-1].set_xlabel("Simulation time (s)")
    position_figure.suptitle("Object and Wrist Position vs Time", fontsize=15, fontweight="bold")
    position_figure.savefig(output_directory / "object_position.png", dpi=180)

    gripper_figure = Figure(figsize=(10, 4), constrained_layout=True)
    FigureCanvasAgg(gripper_figure)
    gripper_axis = gripper_figure.add_subplot(111)
    gripper_axis.plot(times, apertures, color="darkred", linewidth=2)
    gripper_axis.axhline(2.0 * OBJECT_RADIUS_M, color="gray", linestyle="--", label="Object proxy diameter")
    gripper_axis.set(xlabel="Simulation time (s)", ylabel="Finger opening (m)")
    gripper_axis.set_title("Gripper Opening and Capture Clearance", fontsize=15, fontweight="bold")
    gripper_axis.grid(which="major", alpha=0.25)
    gripper_axis.legend()
    gripper_figure.savefig(output_directory / "gripper_aperture.png", dpi=180)

    workspace = sample_reachable_workspace(yaw_samples=24, pitch_samples=25)
    figure = Figure(figsize=(10, 8), constrained_layout=True)
    FigureCanvasAgg(figure)
    axes = figure.add_subplot(111, projection="3d")
    axes.scatter(*workspace.T, s=1, color="steelblue", alpha=0.08, label="Reachable workspace")
    axes.plot(*wrist_positions.T, color="darkorange", linewidth=2.5, label="J4 trajectory")
    axes.plot(*object_positions.T, color="seagreen", linewidth=2.0, label="Object trajectory")
    axes.scatter(*object_position, color="orange", s=75, marker="o", label="Object start")
    axes.scatter(*destination, color="purple", s=130, marker="*", label="Destination")
    axes.set(xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)")
    axes.set_title(f"3D Pick-and-Place Trajectory — {controller_name.upper()}", fontweight="bold")
    axes.set_box_aspect((1, 1, 1))
    axes.legend(loc="upper left")
    figure.savefig(output_directory / "trajectory_3d.png", dpi=180)

    summary_figure = Figure(figsize=(11, 7), constrained_layout=True)
    FigureCanvasAgg(summary_figure)
    summary_axis = summary_figure.add_subplot(111)
    summary_axis.axis("off")
    if complete and placed:
        status = "SUCCESS"
    elif complete:
        status = "COMPLETED WITHOUT PLACEMENT"
    else:
        status = "STOPPED BEFORE COMPLETION"
    rows = (
        ("Controller", controller_name.upper()),
        ("Status / placement", f"{status} / {'successful' if placed else 'not placed'}"),
        ("Grasp captured", str(grasped)),
        ("Simulation duration", f"{times[-1]:.2f} s ({len(history)} frames)"),
        ("Final position error", f"{target_error:.4f} m"),
        ("Maximum joint speed", f"{max_joint_speed:.2f} rad/s"),
        ("Maximum tracking error", f"{max_tracking_error:.3f} rad"),
        ("Minimum gripper opening", f"{np.min(apertures):.3f} m"),
        ("Object start XYZ", np.array2string(object_position, precision=3) + " m"),
        ("Destination XYZ", np.array2string(destination, precision=3) + " m"),
    )
    summary_axis.text(0.5, 0.95, "3D PICK-AND-PLACE RUN SUMMARY", ha="center", va="top", fontsize=20, fontweight="bold")
    summary_axis.text(
        0.12,
        0.82,
        "\n".join(f"{label:<28} {value}" for label, value in rows),
        ha="left",
        va="top",
        family="monospace",
        fontsize=13,
        linespacing=1.8,
    )
    summary_axis.text(
        0.12,
        0.08,
        "Nominal visualization model; not calibrated for physical robot deployment.",
        ha="left",
        va="bottom",
        fontsize=10,
        color="dimgray",
    )
    summary_figure.savefig(output_directory / "presentation_summary.png", dpi=180)
    if scene_figure is not None:
        scene_figure.savefig(output_directory / "final_scene.png", dpi=180)
    return output_directory


def _cylinder_faces(start: np.ndarray, end: np.ndarray, radius: float) -> list[np.ndarray]:
    """Create polygon faces for a capped cylinder between two 3D points."""
    axis = end - start
    length = float(np.linalg.norm(axis))
    if length <= _PARALLEL_AXIS_TOLERANCE:
        return []
    unit_axis = axis / length
    helper = (
        np.array([0.0, 0.0, 1.0]) if abs(unit_axis[2]) < _CYLINDER_ALIGNMENT_THRESHOLD else np.array([0.0, 1.0, 0.0])
    )
    basis_x = np.cross(unit_axis, helper)
    basis_x /= np.linalg.norm(basis_x)
    basis_y = np.cross(unit_axis, basis_x)
    theta = np.linspace(0.0, 2.0 * np.pi, _CYLINDER_SIDES, endpoint=False)
    ring = radius * (np.cos(theta)[:, None] * basis_x + np.sin(theta)[:, None] * basis_y)
    start_ring = start + ring
    end_ring = end + ring
    faces = [
        np.array(
            [
                start_ring[index],
                start_ring[(index + 1) % _CYLINDER_SIDES],
                end_ring[(index + 1) % _CYLINDER_SIDES],
                end_ring[index],
            ]
        )
        for index in range(_CYLINDER_SIDES)
    ]
    faces.extend((start_ring, end_ring))
    return faces


class PickPlace3DWindow(QMainWindow):
    """Live Matplotlib view of the planned 3D pick-and-place animation."""

    def __init__(
        self,
        path: PickPlacePath,
        object_position: np.ndarray,
        destination: np.ndarray,
        controller: JointSpaceController3D,
        video_path: Path | None = None,
    ) -> None:
        """Create a 3D animation window for a prevalidated motion path."""
        super().__init__()
        self._path = path
        self._controller = controller
        self._frame = 0
        self._reference_frame = 0
        self._joint_angles = path.joint_angles[0].copy()
        self._joint_velocities = np.zeros(4, dtype=np.float64)
        self._tip_trail = [path.joint_positions[0, -1].copy()]
        self._grasped = False
        self._placed = False
        self._complete = False
        self._gripper_aperture = GRIPPER_WIDTH
        self._object_position = object_position.copy()
        self._history: list[dict[str, object]] = []
        self._video_recorder = RunVideoRecorder(video_path) if video_path is not None else None
        self._simulation_dt = 0.03
        self._radius = sum(DEFAULT_LINK_LENGTHS)

        self.setWindowTitle("Skelarm 3D Pick and Place")
        self.resize(960, 760)
        central = QWidget()
        layout = QVBoxLayout(central)
        self.setCentralWidget(central)

        figure = Figure()
        self._canvas = FigureCanvasQTAgg(figure)
        layout.addWidget(self._canvas)
        figure.subplots_adjust(bottom=0.27)
        self._axes = figure.add_subplot(111, projection="3d")
        self._status = figure.text(0.5, 0.015, "", ha="center", va="bottom", fontsize=9)
        self._axes.set_xlabel("X (m)")
        self._axes.set_ylabel("Y (m)")
        self._axes.set_zlabel("Z (m)")
        self._axes.set_title("3D pick-and-place — robot base at (0, 0, 0)")
        for setter in (self._axes.set_xlim, self._axes.set_ylim, self._axes.set_zlim):
            setter(-self._radius, self._radius)
        self._axes.set_box_aspect((1, 1, 1))
        self._draw_workspace()

        (self._object,) = self._axes.plot(
            [object_position[0]],
            [object_position[1]],
            [object_position[2]],
            marker="o",
            color="orange",
            markersize=9,
            linestyle="",
            label="Object",
        )
        self._axes.scatter(*destination, color="purple", marker="*", s=150, label="Destination")
        (self._arm,) = self._axes.plot([], [], [], color="navy", marker="o", linewidth=6, markersize=8)
        self._link_bodies = [
            Poly3DCollection([], facecolor=color, edgecolor="#172b3a", linewidth=0.4, alpha=0.95)
            for color in _LINK_COLORS
        ]
        for body in self._link_bodies:
            self._axes.add_collection3d(body)
        (self._trail,) = self._axes.plot([], [], [], color="deepskyblue", linewidth=1.5, alpha=0.8)
        (self._base_heading,) = self._axes.plot([], [], [], color="darkorange", linewidth=3)
        (self._gripper_mount,) = self._axes.plot([], [], [], color="darkred", linewidth=5)
        (self._gripper_palm,) = self._axes.plot([], [], [], color="darkred", linewidth=4)
        self._gripper_jaws = [
            self._axes.plot([], [], [], color="darkred", linewidth=5)[0],
            self._axes.plot([], [], [], color="darkred", linewidth=5)[0],
        ]
        self._axes.legend(loc="upper left")
        self._update_frame()
        self._record_frame()

        self._timer = QTimer(self)
        self._timer.setInterval(30)
        self._timer.timeout.connect(self._advance)
        self._timer.start()

    def _draw_workspace(self) -> None:
        """Show sampled points generated by legal joint configurations."""
        points = sample_reachable_workspace(yaw_samples=24, pitch_samples=25)
        self._axes.plot(
            points[:, 0],
            points[:, 1],
            points[:, 2],
            linestyle="",
            marker=".",
            markersize=1,
            color="steelblue",
            alpha=0.055,
            label="joint-limited reachable workspace",
        )

    def _update_frame(self) -> None:
        """Draw the current arm and object positions."""
        joints = forward_kinematics_3d(self._joint_angles)
        self._arm.set_data_3d(joints[:, 0], joints[:, 1], joints[:, 2])
        for index, (body, radius) in enumerate(zip(self._link_bodies, _LINK_RADII, strict=True)):
            body.set_verts(_cylinder_faces(joints[index], joints[index + 1], radius))
        trail = np.asarray(self._tip_trail, dtype=np.float64)
        self._trail.set_data_3d(trail[:, 0], trail[:, 1], trail[:, 2])
        obj = joints[-1] if self._grasped else self._object_position
        self._object.set_data_3d([obj[0]], [obj[1]], [obj[2]])
        angles = self._joint_angles
        yaw = angles[0]
        self._base_heading.set_data_3d(
            [0.0, 0.3 * np.cos(yaw)],
            [0.0, 0.3 * np.sin(yaw)],
            [0.0, 0.0],
        )
        mount, fingers = gripper_geometry_3d(angles, self._gripper_aperture)
        self._gripper_mount.set_data_3d(mount[:, 0], mount[:, 1], mount[:, 2])
        palm = fingers[:, 0, :]
        self._gripper_palm.set_data_3d(palm[:, 0], palm[:, 1], palm[:, 2])
        for finger, jaw in zip(fingers, self._gripper_jaws, strict=True):
            jaw.set_data_3d(finger[:, 0], finger[:, 1], finger[:, 2])

        if self._complete:
            stage = "Pick-and-place complete"
        elif self._reference_frame < self._path.grasp_index:
            stage = "Moving to object"
        elif self._grasped:
            stage = "Object grasped — moving to destination"
        elif self._placed:
            stage = "Object placed"
        else:
            stage = "Controller aligning with object"
        low, high = reachable_radius_range()
        self._status.set_text(
            f"{stage} | Controller: {self._controller.kind.upper()} | "
            "XYZ in meters from the arm base.\n"
            f"Geometric reach from J2: {low:.1f}-{high:.1f} m; blue points show poses valid under joint limits.\n"
            "J1 base [-180, 180] deg | J2 shoulder [0, 180] deg | "
            "J3 elbow [0, 180] deg | J4 wrist [-90, 90] deg."
        )
        self._canvas.draw_idle()

    def _advance(self) -> None:
        """Track the next joint reference using the selected feedback controller."""
        final_reference = len(self._path.joint_positions) - 1
        if (
            self._reference_frame < self._path.grasp_index
            or (self._reference_frame == self._path.grasp_index and self._grasped)
            or self._path.grasp_index < self._reference_frame < final_reference
        ):
            self._reference_frame += 1

        target_angles = self._path.joint_angles[self._reference_frame]
        if self._reference_frame >= self._path.grasp_index and not self._grasped:
            self._gripper_aperture = max(
                _CLOSED_GRIPPER_APERTURE,
                self._gripper_aperture - _GRIPPER_CLOSE_SPEED * self._simulation_dt,
            )
        self._joint_angles, self._joint_velocities = joint_servo_step(
            self._joint_angles,
            self._joint_velocities,
            target_angles,
            self._controller,
            self._simulation_dt,
            payload_mass=OBJECT_MASS_KG if self._grasped else 0.0,
        )
        current_joints = forward_kinematics_3d(self._joint_angles)
        self._tip_trail.append(current_joints[-1].copy())
        self._frame += 1
        reference_error = target_angles - self._joint_angles
        reference_error[0] = (reference_error[0] + np.pi) % (2.0 * np.pi) - np.pi
        settled = (
            np.linalg.norm(reference_error) < _POSITION_SETTLE_TOLERANCE
            and np.linalg.norm(self._joint_velocities) < _VELOCITY_SETTLE_TOLERANCE
        )
        if self._reference_frame == self._path.grasp_index and settled:
            self._grasped = gripper_contact_3d(
                self._object_position,
                self._joint_angles,
                aperture=self._gripper_aperture,
            )
        if self._grasped:
            self._object_position = current_joints[-1].copy()
        if self._reference_frame == final_reference and settled:
            if self._grasped:
                self._object_position = self._path.joint_positions[-1, -1].copy()
                self._grasped = False
                self._placed = True
                self._gripper_aperture = GRIPPER_WIDTH
            self._complete = True
        self._update_frame()
        self._record_frame()
        self._record_video_frame()
        if self._complete:
            self._timer.stop()

    def _record_frame(self) -> None:
        """Store time-series measurements for the current animation state."""
        angles = self._joint_angles.copy()
        velocities = self._joint_velocities.copy()
        reference = self._path.joint_angles[self._reference_frame].copy()
        self._history.append(
            {
                "time_seconds": self._frame * self._simulation_dt,
                "joint_angles_rad": angles.tolist(),
                "joint_velocities_rad_s": velocities.tolist(),
                "reference_angles_rad": reference.tolist(),
                "wrist_position_m": forward_kinematics_3d(angles)[-1].tolist(),
                "object_position_m": self._object_position.tolist(),
                "gripper_aperture_m": self._gripper_aperture,
                "grasped": self._grasped,
                "placed": self._placed,
            }
        )

    def _record_video_frame(self) -> None:
        """Render and append the current live scene when video export is enabled."""
        if self._video_recorder is not None:
            self._canvas.draw()
            self._video_recorder.append(np.asarray(self._canvas.buffer_rgba()))

    def finish_video(self) -> None:
        """Flush the video file when the application exits."""
        if self._video_recorder is not None:
            self._video_recorder.close()

    def record_initial_video_frame(self) -> None:
        """Capture a correctly sized initial frame after the window is shown."""
        self._record_video_frame()

    @property
    def run_history(self) -> tuple[Mapping[str, object], ...]:
        """Recorded per-frame state for run reporting."""
        return tuple(self._history)

    @property
    def completed(self) -> bool:
        """Whether the animation reached and placed at the destination."""
        return self._complete

    @property
    def was_grasped(self) -> bool:
        """Whether the object was captured during this run."""
        return any(bool(row["grasped"]) for row in self._history)

    @property
    def placed(self) -> bool:
        """Whether the object was released at the destination."""
        return self._placed

    @property
    def scene_figure(self) -> Figure:
        """Matplotlib figure used for the live 3D scene."""
        return self._canvas.figure


def build_parser() -> argparse.ArgumentParser:
    """Build the command-line parser."""
    parser = argparse.ArgumentParser(
        description=(
            "Animate a 3D pick-and-place motion. Coordinates are XYZ meters relative "
            "to the robot base; each must be inside the arm's reachable workspace."
        )
    )
    parser.add_argument("--object", required=True, nargs=3, type=float, metavar=("X", "Y", "Z"), help="object position")
    parser.add_argument(
        "--target", required=True, nargs=3, type=float, metavar=("X", "Y", "Z"), help="final object position"
    )
    parser.add_argument(
        "--controller",
        choices=JOINT_CONTROLLER_TYPES,
        default="pd",
        help="joint-space tracking controller used by the live animation (default: pd)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("output"),
        help="directory for per-run graphs and results (default: ./output)",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    """Validate coordinates and launch the live 3D animation."""
    parser = build_parser()
    args = parser.parse_args(argv)
    object_position = np.asarray(args.object, dtype=np.float64)
    destination = np.asarray(args.target, dtype=np.float64)
    try:
        path = build_pick_place_path(object_position, destination)
        controller = build_joint_controller(args.controller)
    except ValueError as error:
        parser.error(str(error))

    low, high = reachable_radius_range()
    print(f"Geometric reach from J2: {low:.1f} to {high:.1f} m; the joint limits clip this volume")
    print("Joint limits: J1 [-180, 180] deg; J2/J3 [0, 180] deg; J4 [-90, 90] deg")
    print(f"Object: {object_position.tolist()} m; destination: {destination.tolist()} m")
    print(f"Joint-space tracking controller: {controller.kind.upper()}")
    print("Initial pose: fixed mast vertical; two arm links horizontal along +X.")

    app = QApplication.instance() or QApplication([])
    run_directory = create_run_directory(args.output_dir, controller.kind)
    window = PickPlace3DWindow(
        path,
        object_position,
        destination,
        controller,
        video_path=run_directory / "animation.mp4",
    )
    print(f"Saving this run's graphs and results under: {run_directory}")
    window.show()
    window.raise_()
    window.activateWindow()
    app.processEvents()
    window.record_initial_video_frame()
    try:
        exit_code = app.exec()
    finally:
        window.finish_video()
    write_run_artifacts(
        run_directory,
        history=window.run_history,
        object_position=object_position,
        destination=destination,
        controller_name=controller.kind,
        complete=window.completed,
        grasped=window.was_grasped,
        placed=window.placed,
        scene_figure=window.scene_figure,
    )
    print(f"Run artifacts and video saved to: {run_directory}")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
