# Copyright (C) 2025-2026 Hiroshi Atsuta <atsuta@ieee.org>
# SPDX-License-Identifier: GPL-3.0-only

"""Tests for the requested 3-link 3D arm geometry and revolute-joint limits."""

from __future__ import annotations

import numpy as np
import pytest

from skelarm.pick_place_3d import (
    DEFAULT_LINK_LENGTHS,
    GRIPPER_FINGER_LENGTH,
    GRIPPER_MASS_KG,
    GRIPPER_MOUNT_LENGTH,
    GRIPPER_WIDTH,
    JOINT_ANGLE_LIMITS_DEGREES,
    JOINT_NAMES,
    OBJECT_MASS_KG,
    _computed_torque_dynamics,
    _mass_matrix_3d,
    build_pick_place_path,
    forward_kinematics_3d,
    gripper_contact_3d,
    gripper_direction_3d,
    gripper_geometry_3d,
    inverse_kinematics_3d,
    is_reachable_3d,
    reachable_radius_range,
)


def test_zero_pose_has_a_fixed_vertical_mast_and_two_horizontal_links() -> None:
    """Zero angles put J2 one meter above the base and extend the arm along +X."""
    assert DEFAULT_LINK_LENGTHS == (1.0, 1.0, 1.0)
    np.testing.assert_allclose(
        forward_kinematics_3d(np.zeros(4)),
        [[0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [2.0, 0.0, 1.0]],
    )


def test_joint_names_and_ranges_match_requested_revolute_joints() -> None:
    """The base, shoulder, elbow, and wrist use their specified angular limits."""
    assert JOINT_NAMES == ("base_rotation", "shoulder_rotation", "elbow_rotation", "wrist_rotation")
    assert JOINT_ANGLE_LIMITS_DEGREES == (
        (-180.0, 180.0),
        (0.0, 180.0),
        (0.0, 180.0),
        (-90.0, 90.0),
    )


def test_base_rotation_keeps_mast_vertical_and_rotates_the_arm_about_z() -> None:
    """J1 yaw rotates the arm plane while the fixed mast stays on the Z axis."""
    initial = forward_kinematics_3d([0.0, 0.0, 0.0, 0.0])
    turned = forward_kinematics_3d([np.pi / 2.0, 0.0, 0.0, 0.0])

    np.testing.assert_allclose(initial[1], turned[1])
    np.testing.assert_allclose(turned[2:], [[0.0, 1.0, 1.0], [0.0, 2.0, 1.0]], atol=1e-12)


def test_wrist_rotation_changes_gripper_direction_but_not_arm_link_positions() -> None:
    """J4 rotates the tool about its revolute axis without moving J4."""
    configuration = np.deg2rad([0.0, 30.0, 45.0, 0.0])
    rotated = configuration.copy()
    rotated[3] = np.deg2rad(45.0)

    np.testing.assert_allclose(forward_kinematics_3d(configuration), forward_kinematics_3d(rotated))
    np.testing.assert_allclose(
        gripper_direction_3d(configuration),
        [np.cos(np.deg2rad(75.0)), 0.0, np.sin(np.deg2rad(75.0))],
    )
    np.testing.assert_allclose(
        gripper_direction_3d(rotated),
        [np.cos(np.deg2rad(120.0)), 0.0, np.sin(np.deg2rad(120.0))],
    )


def test_gripper_mount_starts_at_j4_and_fingers_attach_to_the_palm() -> None:
    """The rendered tool mount begins at J4, with both fingers connected."""
    angles = np.deg2rad([35.0, 40.0, 55.0, -20.0])

    mount, fingers = gripper_geometry_3d(angles)

    np.testing.assert_allclose(mount[0], forward_kinematics_3d(angles)[-1])
    np.testing.assert_allclose(mount[1], fingers[:, 0, :].mean(axis=0))
    np.testing.assert_allclose(
        np.linalg.norm(fingers[:, 1, :] - fingers[:, 0, :], axis=1),
        GRIPPER_FINGER_LENGTH,
    )


def test_gripper_contact_requires_closed_fingers_and_object_between_jaws() -> None:
    """A closed gripper captures a nearby centered object, not a distant one."""
    angles = np.zeros(4)
    object_position = forward_kinematics_3d(angles)[-1]

    assert gripper_contact_3d(object_position, angles, aperture=GRIPPER_WIDTH * 0.5)
    assert not gripper_contact_3d(object_position, angles, aperture=GRIPPER_WIDTH)
    displaced_object = object_position + np.array([0.0, 0.5, 0.0])
    assert not gripper_contact_3d(displaced_object, angles, aperture=0.02)


def test_computed_torque_model_includes_gripper_mass_at_its_com() -> None:
    """The modeled gripper mass contributes wrist gravity torque at its COM."""
    angles = np.deg2rad([0.0, 30.0, 40.0, 0.0])
    offset = GRIPPER_MOUNT_LENGTH + 0.5 * GRIPPER_FINGER_LENGTH

    _, _, gravity = _computed_torque_dynamics(angles, np.zeros(4))

    expected_wrist_gravity = GRIPPER_MASS_KG * 9.81 * offset * np.cos(angles[1] + angles[2])
    assert gravity[3] == pytest.approx(expected_wrist_gravity, rel=1e-8)


def test_computed_torque_model_includes_grasped_object_payload() -> None:
    """A grasped object's mass contributes to arm inertia and gravity torque."""
    angles = np.deg2rad([10.0, 40.0, 55.0, 0.0])

    unloaded_mass = _mass_matrix_3d(angles)
    loaded_mass = _mass_matrix_3d(angles, OBJECT_MASS_KG)
    _, _, unloaded_gravity = _computed_torque_dynamics(angles, np.zeros(4))
    _, _, loaded_gravity = _computed_torque_dynamics(angles, np.zeros(4), OBJECT_MASS_KG)

    assert np.trace(loaded_mass) > np.trace(unloaded_mass)
    assert np.linalg.norm(loaded_gravity - unloaded_gravity) > 0.0


@pytest.mark.parametrize(
    "point",
    [[1.0, 0.0, 2.0], [0.0, 1.0, 2.0], [0.0, 0.0, 1.0], [2.0, 0.0, 1.0]],
)
def test_inverse_kinematics_obeys_joint_limits_and_reaches_target(point: list[float]) -> None:
    """IK returns in-limit joint angles that reproduce supported XYZ targets."""
    angles = inverse_kinematics_3d(point)
    limits = np.deg2rad(np.asarray(JOINT_ANGLE_LIMITS_DEGREES))

    assert angles.shape == (4,)
    assert np.all(angles >= limits[:, 0] - 1e-12)
    assert np.all(angles <= limits[:, 1] + 1e-12)
    np.testing.assert_allclose(forward_kinematics_3d(angles)[-1], point, atol=1e-10)


def test_reach_is_relative_to_shoulder_and_respects_joint_limits() -> None:
    """Reach is bounded by the two moving links and excluded joint poses."""
    assert reachable_radius_range() == (0.0, 2.0)
    assert is_reachable_3d([2.0, 0.0, 1.0])
    assert not is_reachable_3d([2.01, 0.0, 1.0])
    assert not is_reachable_3d([0.0, 0.0, -1.0])


def test_pick_place_path_uses_four_joints_and_starts_with_vertical_mast() -> None:
    """The animation starts from the new geometry and reaches both input poses."""
    path = build_pick_place_path(
        [1.0, 0.0, 2.0],
        [0.0, 1.0, 2.0],
        frames_per_leg=4,
    )

    assert path.joint_positions.shape == (9, 4, 3)
    assert path.joint_angles.shape == (9, 4)
    np.testing.assert_allclose(
        path.joint_positions[0],
        [[0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [2.0, 0.0, 1.0]],
    )
    np.testing.assert_allclose(path.joint_positions[path.grasp_index, -1], [1.0, 0.0, 2.0], atol=1e-10)
    np.testing.assert_allclose(path.joint_positions[-1, -1], [0.0, 1.0, 2.0], atol=1e-10)


def test_inverse_kinematics_rejects_points_outside_joint_limits() -> None:
    """A geometrically near target that requires negative shoulder pitch is rejected."""
    with pytest.raises(ValueError, match="joint limits"):
        inverse_kinematics_3d([0.0, 0.0, -1.0])


def test_inverse_kinematics_round_trips_configurations_across_all_joint_ranges() -> None:
    """Every sampled legal joint configuration remains position-reachable."""
    rng = np.random.default_rng(42)
    limits = np.deg2rad(np.asarray(JOINT_ANGLE_LIMITS_DEGREES))

    for _ in range(128):
        source_angles = rng.uniform(limits[:, 0], limits[:, 1])
        target = forward_kinematics_3d(source_angles)[-1]
        solved_angles = inverse_kinematics_3d(target)

        assert np.all(solved_angles >= limits[:, 0] - 1e-12)
        assert np.all(solved_angles <= limits[:, 1] + 1e-12)
        np.testing.assert_allclose(forward_kinematics_3d(solved_angles)[-1], target, atol=1e-10)
