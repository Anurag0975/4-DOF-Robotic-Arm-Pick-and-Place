# Copyright (C) 2025-2026 Hiroshi Atsuta <atsuta@ieee.org>
# SPDX-License-Identifier: GPL-3.0-only

"""Tests for 3D joint-space controllers used by the pick-and-place GUI."""

from __future__ import annotations

import json
from typing import Protocol, cast

import imageio.v2 as imageio
import numpy as np
from numpy.typing import NDArray

from skelarm.pick_place_3d import (
    JOINT_ANGLE_LIMITS_DEGREES,
    build_joint_controller,
    joint_servo_step,
)
from tools.pick_place_3d import RunVideoRecorder, _cylinder_faces, build_parser, write_run_artifacts

_POSITION_TOLERANCE = 0.02
_VELOCITY_TOLERANCE = 0.08
_CYLINDER_FACE_COUNT = 12
_ARTIFACT_TEST_FRAME_COUNT = 2
_VIDEO_TEST_FRAME_COUNT = 3
_MIN_MP4_FILE_SIZE = 1000


class _VideoReader(Protocol):
    def get_data(self, index: int) -> NDArray[np.uint8]: ...

    def close(self) -> None: ...


def test_arm_link_mesh_is_a_finite_capped_cylinder() -> None:
    """3D rendering builds finite side faces and end caps for each arm link."""
    faces = _cylinder_faces(np.zeros(3), np.array([0.0, 0.0, 1.0]), 0.05)

    assert len(faces) == _CYLINDER_FACE_COUNT
    assert all(face.shape in {(4, 3), (10, 3)} and np.all(np.isfinite(face)) for face in faces)


def test_cli_accepts_a_selected_controller() -> None:
    """The launch command selects which joint controller drives the animation."""
    args = build_parser().parse_args(["--object", "1", "0", "2", "--target", "0", "1", "2", "--controller", "pid"])

    assert args.controller == "pid"


def test_cli_accepts_computed_torque_controller() -> None:
    """The launch command exposes the computed-torque tracking controller."""
    args = build_parser().parse_args(
        ["--object", "1", "0", "2", "--target", "0", "1", "2", "--controller", "computed-torque"]
    )

    assert args.controller == "computed-torque"


def test_cli_defaults_to_pd_controller() -> None:
    """The joint-space PD controller is the default when no flag is provided."""
    args = build_parser().parse_args(["--object", "1", "0", "2", "--target", "0", "1", "2"])

    assert args.controller == "pd"


def test_cli_accepts_output_directory() -> None:
    """Runs can choose where presentation artifacts are saved."""
    args = build_parser().parse_args(
        ["--object", "1", "0", "2", "--target", "0", "1", "2", "--output-dir", "presentation"]
    )

    assert args.output_dir.name == "presentation"


def test_run_artifacts_include_summary_csv_and_presentation_graphs(tmp_path) -> None:  # noqa: ANN001
    """Each run exports its numeric results and presentation-ready graphs."""
    history = [
        {
            "time_seconds": 0.0,
            "joint_angles_rad": [0.0, 0.0, 0.0, 0.0],
            "joint_velocities_rad_s": [0.0, 0.0, 0.0, 0.0],
            "reference_angles_rad": [0.0, 0.0, 0.0, 0.0],
            "wrist_position_m": [2.0, 0.0, 1.0],
            "object_position_m": [1.0, 0.0, 2.0],
            "gripper_aperture_m": 0.12,
            "grasped": False,
            "placed": False,
        },
        {
            "time_seconds": 0.03,
            "joint_angles_rad": [0.1, 0.2, 0.3, 0.0],
            "joint_velocities_rad_s": [0.1, 0.2, 0.3, 0.0],
            "reference_angles_rad": [0.1, 0.2, 0.3, 0.0],
            "wrist_position_m": [1.0, 0.0, 2.0],
            "object_position_m": [1.0, 0.0, 2.0],
            "gripper_aperture_m": 0.08,
            "grasped": True,
            "placed": False,
        },
    ]

    output = write_run_artifacts(
        tmp_path,
        history=history,
        object_position=np.array([1.0, 0.0, 2.0]),
        destination=np.array([0.0, 1.0, 2.0]),
        controller_name="pd",
        complete=False,
        grasped=True,
        placed=False,
        scene_figure=None,
    )

    assert (output / "results.json").is_file()
    assert (output / "trajectory.csv").is_file()
    assert (output / "joint_angles.png").is_file()
    assert (output / "joint_velocities.png").is_file()
    assert (output / "object_position.png").is_file()
    assert (output / "gripper_aperture.png").is_file()
    assert (output / "trajectory_3d.png").is_file()
    assert (output / "presentation_summary.png").is_file()
    results = json.loads((output / "results.json").read_text(encoding="utf-8"))
    assert results["completed"] is False
    assert results["success"] is False
    assert results["grasped"] is True
    assert results["frame_count"] == _ARTIFACT_TEST_FRAME_COUNT


def test_video_recorder_writes_a_playable_mp4(tmp_path) -> None:  # noqa: ANN001
    """Each recorded scene frame is encoded into a readable MP4."""
    video_path = tmp_path / "animation.mp4"
    recorder = RunVideoRecorder(video_path, fps=10)
    for frame_index in range(_VIDEO_TEST_FRAME_COUNT):
        frame = np.full((48, 64, 4), frame_index * 60, dtype=np.uint8)
        recorder.append(frame)
    recorder.close()

    assert video_path.is_file()
    assert video_path.stat().st_size > _MIN_MP4_FILE_SIZE
    reader = cast("_VideoReader", imageio.get_reader(video_path))
    try:
        assert reader.get_data(_VIDEO_TEST_FRAME_COUNT - 1).shape == (48, 64, 3)
    finally:
        reader.close()


def test_pd_controller_moves_joints_toward_reference() -> None:
    """The selected PD controller should move the simulated joints toward target."""
    controller = build_joint_controller("pd")
    current = np.zeros(4)
    target = np.deg2rad([30.0, 40.0, 50.0, 10.0])

    next_angles, next_velocity = joint_servo_step(current, np.zeros(4), target, controller, 0.03)

    assert np.linalg.norm(next_angles) > 0.0
    assert np.linalg.norm(next_angles - target) < np.linalg.norm(current - target)
    assert np.linalg.norm(next_velocity) > 0.0


def test_pid_controller_is_constructed_and_applies_integral_action() -> None:
    """The PID option contributes accumulated error to joint acceleration."""
    controller = build_joint_controller("pid")
    current = np.zeros(4)
    target = np.deg2rad([20.0, 30.0, 40.0, 10.0])
    velocities = np.zeros(4)

    _, first_velocity = joint_servo_step(current, velocities, target, controller, 0.03)
    _, second_velocity = joint_servo_step(current, first_velocity, target, controller, 0.03)

    assert np.all(second_velocity > first_velocity)
    assert controller.kind == "pid"


def test_computed_torque_controller_tracks_joint_reference() -> None:
    """Computed-torque feedback drives the joints to a fixed legal reference."""
    controller = build_joint_controller("computed-torque")
    current = np.zeros(4)
    target = np.deg2rad([30.0, 40.0, 50.0, 10.0])
    velocity = np.zeros(4)

    for _ in range(250):
        current, velocity = joint_servo_step(current, velocity, target, controller, 0.03)

    assert controller.kind == "computed-torque"
    assert np.linalg.norm(current - target) < _POSITION_TOLERANCE
    assert np.linalg.norm(velocity) < _VELOCITY_TOLERANCE


def test_computed_torque_compensates_gravity_at_a_stationary_pose() -> None:
    """Gravity compensation holds a non-horizontal arm at its reference pose."""
    controller = build_joint_controller("computed-torque")
    current = np.deg2rad([20.0, 45.0, 30.0, 0.0])

    next_angles, next_velocity = joint_servo_step(current, np.zeros(4), current, controller, 0.03)

    assert np.allclose(next_angles, current)
    assert np.allclose(next_velocity, 0.0)


def test_servo_enforces_each_requested_joint_limit() -> None:
    """Controller output cannot move any revolute joint beyond its limits."""
    controller = build_joint_controller("pd")
    limits = np.deg2rad(np.asarray(JOINT_ANGLE_LIMITS_DEGREES))
    current = limits[:, 1].copy()
    target = limits[:, 1].copy()
    initial_velocity = np.array([0.0, 1.0, 1.0, 1.0])

    angles, velocity = joint_servo_step(current, initial_velocity, target, controller, 0.03)

    assert np.all(angles <= limits[:, 1])
    assert np.all(angles >= limits[:, 0])
    assert np.all(velocity[1:] <= 0.0)
