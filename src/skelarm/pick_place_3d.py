# Copyright (C) 2025-2026 Hiroshi Atsuta <atsuta@ieee.org>
# SPDX-License-Identifier: GPL-3.0-only

"""Three-dimensional kinematics and path planning for the pick-and-place demo."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from collections.abc import Sequence

    from numpy.typing import NDArray

DEFAULT_LINK_LENGTHS = (1.0, 1.0, 1.0)
GRIPPER_MOUNT_LENGTH = 0.06
GRIPPER_FINGER_LENGTH = 0.18
GRIPPER_WIDTH = 0.12
GRIPPER_MASS_KG = 0.2
OBJECT_RADIUS_M = 0.04
OBJECT_MASS_KG = 0.1
JOINT_NAMES = ("base_rotation", "shoulder_rotation", "elbow_rotation", "wrist_rotation")
JOINT_ANGLE_LIMITS_DEGREES = ((-180.0, 180.0), (0.0, 180.0), (0.0, 180.0), (-90.0, 90.0))
_JOINT_LIMITS_RADIANS = np.deg2rad(np.asarray(JOINT_ANGLE_LIMITS_DEGREES, dtype=np.float64))
_REACH_TOLERANCE = 1e-10
_TWO_PI = 2.0 * np.pi
_MIN_WORKSPACE_SAMPLES = 2
JOINT_CONTROLLER_TYPES = ("pd", "pid", "computed-torque")
_GRAVITY = 9.81
_UPPER_ARM_MASS = 1.0
_FOREARM_MASS = 0.75
_TOOL_MASS = GRIPPER_MASS_KG
_BASE_INERTIA = 0.08
_SHOULDER_INERTIA = 0.03
_ELBOW_INERTIA = 0.02
_WRIST_INERTIA = 0.025
_MASS_DERIVATIVE_STEP = 1e-5


@dataclass(frozen=True)
class PickPlacePath:
    """A sampled pick-and-place animation in the robot base coordinate frame.

    Parameters
    ----------
    joint_positions : NDArray[np.float64]
        Base, shoulder, elbow, and wrist XYZ coordinates for each frame.
    object_positions : NDArray[np.float64]
        Object XYZ coordinates for each frame.
    joint_angles : NDArray[np.float64]
        Base, shoulder, elbow, and wrist angles in radians for each frame.
    grasp_index : int
        Frame at which the arm reaches the object and begins carrying it.
    """

    joint_positions: NDArray[np.float64]
    object_positions: NDArray[np.float64]
    joint_angles: NDArray[np.float64]
    grasp_index: int


@dataclass
class JointSpaceController3D:
    """Joint-space feedback controller for the 3D pick-and-place demo.

    PD and PID compute desired joint accelerations for a unit-inertia
    visualization servo. Computed torque maps the same tracking law through a
    nominal rigid-link dynamics model with gravity compensation.

    Parameters
    ----------
    kind : str
        One of ``"pd"``, ``"pid"``, or ``"computed-torque"``.
    kp : float
        Joint position gain.
    kd : float
        Joint velocity damping gain.
    ki : float
        Joint integral gain; ignored for ``"pd"``.
    """

    kind: str
    kp: float
    kd: float
    ki: float
    _integral_error: NDArray[np.float64] = field(default_factory=lambda: np.zeros(4, dtype=np.float64))

    def command(self, error: NDArray[np.float64], velocity: NDArray[np.float64], dt: float) -> NDArray[np.float64]:
        """Compute a bounded acceleration command from joint tracking error."""
        if self.kind == "pid":
            self._integral_error = np.clip(self._integral_error + error * dt, -1.0, 1.0)
        else:
            self._integral_error.fill(0.0)
        return np.clip(self.kp * error - self.kd * velocity + self.ki * self._integral_error, -60.0, 60.0)


def build_joint_controller(kind: str) -> JointSpaceController3D:
    """Create one of the supported joint-space controllers.

    Parameters
    ----------
    kind : str
        Controller name: ``"pd"`` or ``"pid"``.

    Returns
    -------
    JointSpaceController3D
        Configured controller used by the live animation.

    Raises
    ------
    ValueError
        If the requested controller is not supported.
    """
    if kind == "pd":
        return JointSpaceController3D(kind="pd", kp=36.0, kd=12.0, ki=0.0)
    if kind == "pid":
        return JointSpaceController3D(kind="pid", kp=36.0, kd=12.0, ki=2.0)
    if kind == "computed-torque":
        return JointSpaceController3D(kind="computed-torque", kp=36.0, kd=12.0, ki=0.0)
    error_message = f"unknown joint controller {kind!r}; choose from {', '.join(JOINT_CONTROLLER_TYPES)}"
    raise ValueError(error_message)


def joint_servo_step(
    joint_angles: Sequence[float] | NDArray[np.float64],
    joint_velocities: Sequence[float] | NDArray[np.float64],
    target_angles: Sequence[float] | NDArray[np.float64],
    controller: JointSpaceController3D,
    dt: float,
    *,
    payload_mass: float = 0.0,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Apply one controller update and integrate a unit-inertia joint servo.

    J1 takes the shortest angular error across its +/-180-degree wrap boundary.
    All joint positions are kept inside their configured revolute limits.

    Parameters
    ----------
    joint_angles : Sequence[float] | NDArray[np.float64]
        Current four-joint configuration in radians.
    joint_velocities : Sequence[float] | NDArray[np.float64]
        Current joint velocities in radians per second.
    target_angles : Sequence[float] | NDArray[np.float64]
        Desired four-joint configuration in radians.
    controller : JointSpaceController3D
        PD or PID controller.
    dt : float
        Integration interval in seconds.

    Returns
    -------
    tuple[NDArray[np.float64], NDArray[np.float64]]
        Updated joint angles and velocities.
    """
    current = np.asarray(joint_angles, dtype=np.float64)
    velocities = np.asarray(joint_velocities, dtype=np.float64)
    target = np.asarray(target_angles, dtype=np.float64)
    if current.shape != (4,) or velocities.shape != (4,) or target.shape != (4,):
        error_message = "joint angles, velocities, and targets must each contain four values"
        raise ValueError(error_message)
    if not np.all(np.isfinite(current)) or not np.all(np.isfinite(velocities)) or not np.all(np.isfinite(target)):
        error_message = "joint states and targets must be finite"
        raise ValueError(error_message)
    if not np.isfinite(dt) or dt <= 0.0:
        error_message = "dt must be a positive finite number"
        raise ValueError(error_message)
    if not np.isfinite(payload_mass) or payload_mass < 0.0:
        error_message = "payload_mass must be a non-negative finite number"
        raise ValueError(error_message)
    if np.any(current < _JOINT_LIMITS_RADIANS[:, 0] - _REACH_TOLERANCE) or np.any(
        current > _JOINT_LIMITS_RADIANS[:, 1] + _REACH_TOLERANCE
    ):
        error_message = "joint_angles must respect the configured revolute joint limits"
        raise ValueError(error_message)
    if np.any(target < _JOINT_LIMITS_RADIANS[:, 0] - _REACH_TOLERANCE) or np.any(
        target > _JOINT_LIMITS_RADIANS[:, 1] + _REACH_TOLERANCE
    ):
        error_message = "target_angles must respect the configured revolute joint limits"
        raise ValueError(error_message)

    error = target - current
    error[0] = _angle_distance(float(current[0]), float(target[0]))
    desired_acceleration = controller.command(error, velocities, dt)
    if controller.kind == "computed-torque":
        mass_matrix, coriolis, gravity = _computed_torque_dynamics(current, velocities, payload_mass)
        torque = mass_matrix @ desired_acceleration + coriolis + gravity
        acceleration = np.linalg.solve(mass_matrix, torque - coriolis - gravity)
    else:
        acceleration = desired_acceleration
    next_velocity = velocities + acceleration * dt
    next_angles = current + next_velocity * dt
    next_angles[0] = _normalized_base_yaw(float(next_angles[0]))
    next_angles[1:] = np.clip(
        next_angles[1:],
        _JOINT_LIMITS_RADIANS[1:, 0],
        _JOINT_LIMITS_RADIANS[1:, 1],
    )
    at_lower_limit = next_angles[1:] <= _JOINT_LIMITS_RADIANS[1:, 0]
    at_upper_limit = next_angles[1:] >= _JOINT_LIMITS_RADIANS[1:, 1]
    next_velocity[1:][at_lower_limit & (next_velocity[1:] < 0.0)] = 0.0
    next_velocity[1:][at_upper_limit & (next_velocity[1:] > 0.0)] = 0.0
    return next_angles, next_velocity


def _point_jacobians_3d(
    angles: NDArray[np.float64],
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]]:
    """Return Jacobians for the upper-arm COM, forearm COM, and gripper COM."""
    yaw, shoulder, elbow, wrist = angles
    _, upper_length, forearm_length = DEFAULT_LINK_LENGTHS
    radial = np.array([np.cos(yaw), np.sin(yaw), 0.0], dtype=np.float64)
    tangential = np.array([-np.sin(yaw), np.cos(yaw), 0.0], dtype=np.float64)
    vertical = np.array([0.0, 0.0, 1.0], dtype=np.float64)

    upper_distance = 0.5 * upper_length
    upper_jacobian = np.zeros((3, 4), dtype=np.float64)
    upper_jacobian[:, 0] = upper_distance * np.cos(shoulder) * tangential
    upper_jacobian[:, 1] = upper_distance * (-np.sin(shoulder) * radial + np.cos(shoulder) * vertical)

    forearm_distance = 0.5 * forearm_length
    forearm_pitch = shoulder + elbow
    forearm_radius = upper_length * np.cos(shoulder) + forearm_distance * np.cos(forearm_pitch)
    forearm_jacobian = np.zeros((3, 4), dtype=np.float64)
    forearm_jacobian[:, 0] = forearm_radius * tangential
    forearm_jacobian[:, 1] = (-upper_length * np.sin(shoulder) - forearm_distance * np.sin(forearm_pitch)) * radial + (
        upper_length * np.cos(shoulder) + forearm_distance * np.cos(forearm_pitch)
    ) * vertical
    forearm_jacobian[:, 2] = forearm_distance * (-np.sin(forearm_pitch) * radial + np.cos(forearm_pitch) * vertical)

    gripper_offset = GRIPPER_MOUNT_LENGTH + 0.5 * GRIPPER_FINGER_LENGTH
    gripper_pitch = forearm_pitch + wrist
    gripper_radius = (
        upper_length * np.cos(shoulder)
        + forearm_length * np.cos(forearm_pitch)
        + gripper_offset * np.cos(gripper_pitch)
    )
    gripper_jacobian = np.zeros((3, 4), dtype=np.float64)
    gripper_jacobian[:, 0] = gripper_radius * tangential
    gripper_jacobian[:, 1] = (
        -upper_length * np.sin(shoulder)
        - forearm_length * np.sin(forearm_pitch)
        - gripper_offset * np.sin(gripper_pitch)
    ) * radial + (
        upper_length * np.cos(shoulder)
        + forearm_length * np.cos(forearm_pitch)
        + gripper_offset * np.cos(gripper_pitch)
    ) * vertical
    gripper_jacobian[:, 2] = (
        -forearm_length * np.sin(forearm_pitch) - gripper_offset * np.sin(gripper_pitch)
    ) * radial + (forearm_length * np.cos(forearm_pitch) + gripper_offset * np.cos(gripper_pitch)) * vertical
    gripper_jacobian[:, 3] = gripper_offset * (-np.sin(gripper_pitch) * radial + np.cos(gripper_pitch) * vertical)
    return upper_jacobian, forearm_jacobian, gripper_jacobian


def _mass_matrix_3d(angles: NDArray[np.float64], payload_mass: float = 0.0) -> NDArray[np.float64]:
    """Build the nominal four-joint inertia matrix from link Jacobians."""
    upper_jacobian, forearm_jacobian, gripper_jacobian = _point_jacobians_3d(angles)
    matrix = np.diag([_BASE_INERTIA, _SHOULDER_INERTIA, _ELBOW_INERTIA, _WRIST_INERTIA]).astype(np.float64)
    matrix += _UPPER_ARM_MASS * upper_jacobian.T @ upper_jacobian
    matrix += _FOREARM_MASS * forearm_jacobian.T @ forearm_jacobian
    matrix += _TOOL_MASS * gripper_jacobian.T @ gripper_jacobian
    matrix += payload_mass * gripper_jacobian.T @ gripper_jacobian

    yaw = float(angles[0])
    yaw_axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    pitch_axis = np.array([np.sin(yaw), -np.cos(yaw), 0.0], dtype=np.float64)
    upper_inertia = _UPPER_ARM_MASS * DEFAULT_LINK_LENGTHS[1] ** 2 / 12.0
    forearm_inertia = _FOREARM_MASS * DEFAULT_LINK_LENGTHS[2] ** 2 / 12.0
    upper_angular_jacobian = np.column_stack((yaw_axis, pitch_axis, np.zeros(3), np.zeros(3)))
    forearm_angular_jacobian = np.column_stack((yaw_axis, pitch_axis, pitch_axis, np.zeros(3)))
    matrix += upper_inertia * upper_angular_jacobian.T @ upper_angular_jacobian
    matrix += forearm_inertia * forearm_angular_jacobian.T @ forearm_angular_jacobian
    return matrix


def _computed_torque_dynamics(
    angles: NDArray[np.float64],
    velocities: NDArray[np.float64],
    payload_mass: float = 0.0,
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]]:
    """Compute nominal inertia, Coriolis/centrifugal, and gravity terms."""
    mass_matrix = _mass_matrix_3d(angles, payload_mass)
    derivatives = np.empty((4, 4, 4), dtype=np.float64)
    for coordinate in range(4):
        offset = np.zeros(4, dtype=np.float64)
        offset[coordinate] = _MASS_DERIVATIVE_STEP
        derivatives[coordinate] = (
            _mass_matrix_3d(angles + offset, payload_mass) - _mass_matrix_3d(angles - offset, payload_mass)
        ) / (2.0 * _MASS_DERIVATIVE_STEP)

    coriolis = np.zeros(4, dtype=np.float64)
    for first in range(4):
        for second in range(4):
            for third in range(4):
                christoffel = 0.5 * (
                    derivatives[third, first, second]
                    + derivatives[second, first, third]
                    - derivatives[first, second, third]
                )
                coriolis[first] += christoffel * velocities[second] * velocities[third]

    upper_jacobian, forearm_jacobian, gripper_jacobian = _point_jacobians_3d(angles)
    gravity = _GRAVITY * (
        _UPPER_ARM_MASS * upper_jacobian[2]
        + _FOREARM_MASS * forearm_jacobian[2]
        + (_TOOL_MASS + payload_mass) * gripper_jacobian[2]
    )
    return mass_matrix, coriolis, gravity


def _point3(point: Sequence[float] | NDArray[np.float64], name: str) -> NDArray[np.float64]:
    result = np.asarray(point, dtype=np.float64)
    if result.shape != (3,) or not np.all(np.isfinite(result)):
        error_message = f"{name} must contain exactly three finite coordinates (x, y, z) in meters"
        raise ValueError(error_message)
    return result


def _lengths3(link_lengths: Sequence[float]) -> tuple[float, float, float]:
    values = np.asarray(link_lengths, dtype=np.float64)
    if values.shape != (3,) or not np.all(np.isfinite(values)) or np.any(values <= 0):
        error_message = "link_lengths must contain exactly three positive finite lengths"
        raise ValueError(error_message)
    return float(values[0]), float(values[1]), float(values[2])


def _normalized_base_yaw(yaw: float) -> float:
    """Wrap the base angle to its closed [-π, π] revolute range."""
    normalized = (yaw + np.pi) % _TWO_PI - np.pi
    return float(np.pi if np.isclose(normalized, -np.pi) and yaw > 0 else normalized)


def _angle_distance(first: float, second: float) -> float:
    """Return the shortest signed angular delta between two yaw values."""
    return float((second - first + np.pi) % _TWO_PI - np.pi)


def reachable_radius_range(link_lengths: Sequence[float] = DEFAULT_LINK_LENGTHS) -> tuple[float, float]:
    """Return the geometric reach interval measured from the shoulder joint.

    This is the unrestricted two-moving-link bound. Joint limits further clip
    the reachable volume; use :func:`is_reachable_3d` for exact target checks.

    Parameters
    ----------
    link_lengths : Sequence[float], optional
        Vertical mast, shoulder-to-elbow, and elbow-to-wrist lengths in meters.

    Returns
    -------
    tuple[float, float]
        Geometric minimum and maximum distance from the shoulder in meters.
    """
    mast, upper_arm, forearm = _lengths3(link_lengths)
    del mast
    maximum = upper_arm + forearm
    minimum = max(0.0, 2.0 * max(upper_arm, forearm) - maximum)
    return minimum, maximum


def forward_kinematics_3d(
    joint_angles: Sequence[float] | NDArray[np.float64],
    link_lengths: Sequence[float] = DEFAULT_LINK_LENGTHS,
) -> NDArray[np.float64]:
    """Compute base, shoulder, elbow, and wrist coordinates for the arm.

    The angle vector is ``(base_rotation, shoulder_rotation, elbow_rotation,
    wrist_rotation)`` in radians. J1 yaws the entire arm around Z. The fixed
    J1-J2 mast stays parallel to Z. J2 and J3 are relative pitches in the
    vertical arm plane; J4 changes gripper orientation without moving the wrist.
    The all-zero pose has a vertical mast and both movable links horizontal
    along positive X.

    Parameters
    ----------
    joint_angles : Sequence[float] | NDArray[np.float64]
        Four revolute-joint angles in radians.
    link_lengths : Sequence[float], optional
        Vertical mast, upper-arm, and forearm lengths in meters.

    Returns
    -------
    NDArray[np.float64]
        Four XYZ positions: base/J1, shoulder/J2, elbow/J3, and wrist/J4.
    """
    angles = np.asarray(joint_angles, dtype=np.float64)
    if angles.shape != (4,) or not np.all(np.isfinite(angles)):
        error_message = "joint_angles must contain four finite angles in radians"
        raise ValueError(error_message)
    mast, upper_arm, forearm = _lengths3(link_lengths)
    yaw, shoulder, elbow, wrist = angles
    if np.any(angles < _JOINT_LIMITS_RADIANS[:, 0] - _REACH_TOLERANCE) or np.any(
        angles > _JOINT_LIMITS_RADIANS[:, 1] + _REACH_TOLERANCE
    ):
        error_message = "joint_angles must respect the configured revolute joint limits"
        raise ValueError(error_message)

    radial = np.array([np.cos(yaw), np.sin(yaw), 0.0], dtype=np.float64)
    vertical = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    base = np.zeros(3, dtype=np.float64)
    shoulder_joint = mast * vertical
    elbow_joint = shoulder_joint + upper_arm * (np.cos(shoulder) * radial + np.sin(shoulder) * vertical)
    wrist_pitch = shoulder + elbow
    wrist_joint = elbow_joint + forearm * (np.cos(wrist_pitch) * radial + np.sin(wrist_pitch) * vertical)
    del wrist
    return np.vstack((base, shoulder_joint, elbow_joint, wrist_joint))


def gripper_direction_3d(
    joint_angles: Sequence[float] | NDArray[np.float64],
) -> NDArray[np.float64]:
    """Return the unit vector of the wrist-mounted gripper in world coordinates.

    Parameters
    ----------
    joint_angles : Sequence[float] | NDArray[np.float64]
        Four revolute-joint angles in radians.

    Returns
    -------
    NDArray[np.float64]
        The gripper direction as an XYZ unit vector.
    """
    angles = np.asarray(joint_angles, dtype=np.float64)
    if angles.shape != (4,) or not np.all(np.isfinite(angles)):
        error_message = "joint_angles must contain four finite angles in radians"
        raise ValueError(error_message)
    if np.any(angles < _JOINT_LIMITS_RADIANS[:, 0] - _REACH_TOLERANCE) or np.any(
        angles > _JOINT_LIMITS_RADIANS[:, 1] + _REACH_TOLERANCE
    ):
        error_message = "joint_angles must respect the configured revolute joint limits"
        raise ValueError(error_message)
    yaw, shoulder, elbow, wrist = angles
    absolute_pitch = shoulder + elbow + wrist
    radial_direction = np.array([np.cos(yaw), np.sin(yaw), 0.0], dtype=np.float64)
    return np.cos(absolute_pitch) * radial_direction + np.sin(absolute_pitch) * np.array(
        [0.0, 0.0, 1.0], dtype=np.float64
    )


def gripper_geometry_3d(
    joint_angles: Sequence[float] | NDArray[np.float64],
    aperture: float = GRIPPER_WIDTH,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Return a wrist mount, palm, and two finger segments attached at J4.

    Parameters
    ----------
    joint_angles : Sequence[float] | NDArray[np.float64]
        Four revolute-joint angles in radians.
    aperture : float, optional
        Gap between the two fingers in meters, from zero to ``GRIPPER_WIDTH``.

    Returns
    -------
    tuple[NDArray[np.float64], NDArray[np.float64]]
        The mount segment has shape ``(2, 3)`` and starts at J4. The two
        finger segments have shape ``(2, 2, 3)`` and start at the palm.
    """
    if not np.isfinite(aperture) or aperture < 0.0 or aperture > GRIPPER_WIDTH:
        error_message = f"aperture must be between 0 and {GRIPPER_WIDTH:.3f} m"
        raise ValueError(error_message)
    angles = np.asarray(joint_angles, dtype=np.float64)
    joints = forward_kinematics_3d(angles)
    direction = gripper_direction_3d(angles)
    yaw = float(angles[0])
    side = np.array([-np.sin(yaw), np.cos(yaw), 0.0], dtype=np.float64)
    j4 = joints[-1]
    palm_center = j4 + GRIPPER_MOUNT_LENGTH * direction
    jaw_roots = np.stack([palm_center + sign * 0.5 * aperture * side for sign in (-1.0, 1.0)])
    jaw_tips = jaw_roots - GRIPPER_FINGER_LENGTH * direction
    mount = np.vstack((j4, palm_center))
    fingers = np.stack((jaw_roots, jaw_tips), axis=1)
    return mount, fingers


def gripper_contact_3d(
    object_position: Sequence[float] | NDArray[np.float64],
    joint_angles: Sequence[float] | NDArray[np.float64],
    *,
    aperture: float,
    object_radius: float = OBJECT_RADIUS_M,
) -> bool:
    """Test whether a closed gripper encloses the spherical object proxy.

    This is a geometric grasp/contact test, not a general collision solver.

    Parameters
    ----------
    object_position : Sequence[float] | NDArray[np.float64]
        Object center in base-frame meters.
    joint_angles : Sequence[float] | NDArray[np.float64]
        Four revolute-joint angles in radians.
    aperture : float
        Current gap between fingers in meters.
    object_radius : float, optional
        Radius of the spherical collision proxy in meters.

    Returns
    -------
    bool
        Whether the object is within the finger span and between closed jaws.
    """
    xyz = _point3(object_position, "object_position")
    if not np.isfinite(object_radius) or object_radius <= 0.0:
        error_message = "object_radius must be a positive finite number"
        raise ValueError(error_message)
    if not np.isfinite(aperture) or aperture < 0.0 or aperture > GRIPPER_WIDTH:
        error_message = f"aperture must be between 0 and {GRIPPER_WIDTH:.3f} m"
        raise ValueError(error_message)
    if aperture > 2.0 * object_radius:
        return False

    angles = np.asarray(joint_angles, dtype=np.float64)
    joints = forward_kinematics_3d(angles)
    direction = gripper_direction_3d(angles)
    side = np.array([-np.sin(angles[0]), np.cos(angles[0]), 0.0], dtype=np.float64)
    normal = np.cross(direction, side)
    displacement = xyz - joints[-1]
    axial = float(displacement @ direction)
    lateral = float(displacement @ side)
    depth = float(displacement @ normal)
    min_axial = GRIPPER_MOUNT_LENGTH - GRIPPER_FINGER_LENGTH - object_radius
    max_axial = GRIPPER_MOUNT_LENGTH + object_radius
    return (
        min_axial <= axial <= max_axial
        and abs(lateral) <= aperture / 2.0 + object_radius
        and abs(depth) <= object_radius
    )


def _inverse_kinematics_candidate(
    xyz: NDArray[np.float64],
    link_lengths: tuple[float, float, float],
    previous_angles: NDArray[np.float64],
) -> NDArray[np.float64]:
    mast, upper_arm, forearm = link_lengths
    yaw_previous, shoulder_previous, _, wrist_previous = previous_angles
    shoulder_origin = np.array([0.0, 0.0, mast], dtype=np.float64)
    shoulder_relative_target = xyz - shoulder_origin
    horizontal_radius = float(np.hypot(xyz[0], xyz[1]))
    radius = float(np.linalg.norm(shoulder_relative_target))
    minimum, maximum = reachable_radius_range(link_lengths)
    if radius < minimum - _REACH_TOLERANCE or radius > maximum + _REACH_TOLERANCE:
        error_message = (
            f"target {xyz.tolist()} is outside the geometric workspace "
            f"(distance from shoulder must be between {minimum:.3f} m and {maximum:.3f} m)"
        )
        raise ValueError(error_message)

    elbow_cosine = (radius**2 - upper_arm**2 - forearm**2) / (2.0 * upper_arm * forearm)
    elbow = float(np.arccos(np.clip(elbow_cosine, -1.0, 1.0)))
    offset = float(np.arctan2(forearm * np.sin(elbow), upper_arm + forearm * np.cos(elbow)))
    yaw_candidates = [
        (_normalized_base_yaw(float(np.arctan2(xyz[1], xyz[0]))), horizontal_radius),
        (_normalized_base_yaw(float(np.arctan2(xyz[1], xyz[0]) + np.pi)), -horizontal_radius),
    ]
    if horizontal_radius <= _REACH_TOLERANCE:
        yaw_candidates = [(yaw_previous, 0.0)]

    candidates: list[NDArray[np.float64]] = []
    for yaw, signed_horizontal_radius in yaw_candidates:
        bearing = float(np.arctan2(shoulder_relative_target[2], signed_horizontal_radius))
        wrist = float(np.clip(wrist_previous, *_JOINT_LIMITS_RADIANS[3]))
        for shoulder_turns in (0, 1):
            shoulder = bearing - offset + shoulder_turns * _TWO_PI
            candidate = np.array([yaw, shoulder, elbow, wrist], dtype=np.float64)
            if np.all(candidate >= _JOINT_LIMITS_RADIANS[:, 0] - _REACH_TOLERANCE) and np.all(
                candidate <= _JOINT_LIMITS_RADIANS[:, 1] + _REACH_TOLERANCE
            ):
                candidates.append(candidate)

    if not candidates and radius <= _REACH_TOLERANCE:
        candidate = np.array(
            [yaw_previous, shoulder_previous, np.pi, float(np.clip(wrist_previous, *_JOINT_LIMITS_RADIANS[3]))],
            dtype=np.float64,
        )
        if np.all(candidate >= _JOINT_LIMITS_RADIANS[:, 0] - _REACH_TOLERANCE) and np.all(
            candidate <= _JOINT_LIMITS_RADIANS[:, 1] + _REACH_TOLERANCE
        ):
            candidates.append(candidate)
    if not candidates:
        error_message = (
            f"target {xyz.tolist()} is inside the geometric workspace but cannot be reached "
            "within the configured joint limits"
        )
        raise ValueError(error_message)

    return min(
        candidates,
        key=lambda candidate: (
            _angle_distance(float(yaw_previous), float(candidate[0])) ** 2
            + (float(candidate[1]) - float(shoulder_previous)) ** 2
            + (float(candidate[2]) - float(previous_angles[2])) ** 2
            + (float(candidate[3]) - float(wrist_previous)) ** 2
        ),
    )


def inverse_kinematics_3d(
    point: Sequence[float] | NDArray[np.float64],
    link_lengths: Sequence[float] = DEFAULT_LINK_LENGTHS,
    *,
    previous_yaw: float = 0.0,
    previous_angles: Sequence[float] | NDArray[np.float64] | None = None,
) -> NDArray[np.float64]:
    """Solve the four limited revolute joints for an XYZ wrist target.

    Parameters
    ----------
    point : Sequence[float] | NDArray[np.float64]
        Target wrist XYZ coordinates in meters from the base.
    link_lengths : Sequence[float], optional
        Vertical mast, upper-arm, and forearm lengths in meters.
    previous_yaw : float, optional
        Base angle to preserve on the yaw axis if the target is directly above
        or below the mast and ``previous_angles`` is omitted.
    previous_angles : Sequence[float] | NDArray[np.float64] | None, optional
        Previous four-joint configuration in radians, used to retain a nearby
        solution. J4 is chosen as the previous in-limit orientation (zero by
        default), because XYZ position alone does not specify gripper orientation.

    Returns
    -------
    NDArray[np.float64]
        Angles in radians within J1 [-180°, 180°], J2/J3 [0°, 180°], and
        J4 [-90°, 90°].

    Raises
    ------
    ValueError
        If the target lies outside the workspace allowed by the joint limits.
    """
    xyz = _point3(point, "point")
    lengths = _lengths3(link_lengths)
    if previous_angles is None:
        previous = np.array([previous_yaw, 0.0, 0.0, 0.0], dtype=np.float64)
    else:
        previous = np.asarray(previous_angles, dtype=np.float64)
        if previous.shape != (4,) or not np.all(np.isfinite(previous)):
            error_message = "previous_angles must contain four finite angles in radians"
            raise ValueError(error_message)
        if np.any(previous < _JOINT_LIMITS_RADIANS[:, 0] - _REACH_TOLERANCE) or np.any(
            previous > _JOINT_LIMITS_RADIANS[:, 1] + _REACH_TOLERANCE
        ):
            error_message = "previous_angles must respect the configured revolute joint limits"
            raise ValueError(error_message)
    result = _inverse_kinematics_candidate(xyz, lengths, previous)
    reconstructed = forward_kinematics_3d(result, lengths)[-1]
    if not np.allclose(reconstructed, xyz, atol=1e-8):
        error_message = f"inverse kinematics could not reproduce target {xyz.tolist()}"
        raise ValueError(error_message)
    return result


def is_reachable_3d(
    point: Sequence[float] | NDArray[np.float64],
    link_lengths: Sequence[float] = DEFAULT_LINK_LENGTHS,
) -> bool:
    """Return whether an XYZ point is reachable within all four joint limits.

    Parameters
    ----------
    point : Sequence[float] | NDArray[np.float64]
        XYZ coordinates in meters, measured from the robot base.
    link_lengths : Sequence[float], optional
        Vertical mast, upper-arm, and forearm lengths in meters.

    Returns
    -------
    bool
        Whether inverse kinematics finds a valid in-limit joint configuration.
    """
    xyz = _point3(point, "point")
    try:
        inverse_kinematics_3d(xyz, link_lengths)
    except ValueError:
        return False
    return True


def sample_reachable_workspace(
    link_lengths: Sequence[float] = DEFAULT_LINK_LENGTHS,
    *,
    yaw_samples: int = 24,
    pitch_samples: int = 31,
) -> NDArray[np.float64]:
    """Sample the XYZ workspace generated by in-limit joint configurations.

    Parameters
    ----------
    link_lengths : Sequence[float], optional
        Vertical mast, upper-arm, and forearm lengths in meters.
    yaw_samples : int, optional
        Number of base-yaw samples across its range.
    pitch_samples : int, optional
        Number of shoulder and elbow samples across their ranges.

    Returns
    -------
    NDArray[np.float64]
        Reachable wrist points with shape ``(samples, 3)``.

    Raises
    ------
    ValueError
        If either sample count is less than two.
    """
    lengths = _lengths3(link_lengths)
    if yaw_samples < _MIN_WORKSPACE_SAMPLES or pitch_samples < _MIN_WORKSPACE_SAMPLES:
        error_message = "workspace sample counts must each be at least two"
        raise ValueError(error_message)
    yaw_values = np.linspace(-np.pi, np.pi, yaw_samples, endpoint=False)
    pitch_values = np.linspace(0.0, np.pi, pitch_samples)
    result = np.empty((yaw_samples * pitch_samples * pitch_samples, 3), dtype=np.float64)
    index = 0
    for yaw in yaw_values:
        for shoulder in pitch_values:
            for elbow in pitch_values:
                result[index] = forward_kinematics_3d([yaw, shoulder, elbow, 0.0], lengths)[-1]
                index += 1
    return result


def build_pick_place_path(
    object_position: Sequence[float] | NDArray[np.float64],
    destination: Sequence[float] | NDArray[np.float64],
    *,
    link_lengths: Sequence[float] = DEFAULT_LINK_LENGTHS,
    frames_per_leg: int = 60,
) -> PickPlacePath:
    """Plan a joint-limited path from the straight pose, through an object, to a destination.

    The arm approaches and transfers by interpolating between valid joint
    configurations, so every frame respects the requested joint ranges. The
    object stays at its input position until grasp, then follows the wrist.

    Parameters
    ----------
    object_position : Sequence[float] | NDArray[np.float64]
        Object XYZ coordinates in meters from the robot base.
    destination : Sequence[float] | NDArray[np.float64]
        Final object XYZ coordinates in meters from the robot base.
    link_lengths : Sequence[float], optional
        Vertical mast, upper-arm, and forearm lengths in meters.
    frames_per_leg : int, optional
        Number of intervals in each motion segment.

    Returns
    -------
    PickPlacePath
        Sampled joint and object positions, including segment endpoints.

    Raises
    ------
    ValueError
        If either coordinate is invalid or unreachable, or frames_per_leg is
        not a positive integer.
    """
    obj = _point3(object_position, "object_position")
    goal = _point3(destination, "destination")
    lengths = _lengths3(link_lengths)
    if isinstance(frames_per_leg, bool) or not isinstance(frames_per_leg, int) or frames_per_leg < 1:
        error_message = "frames_per_leg must be a positive integer"
        raise ValueError(error_message)

    initial_angles = np.zeros(4, dtype=np.float64)
    object_angles = inverse_kinematics_3d(obj, lengths, previous_angles=initial_angles)
    destination_angles = inverse_kinematics_3d(goal, lengths, previous_angles=object_angles)
    configurations = np.empty((2 * frames_per_leg + 1, 4), dtype=np.float64)
    configurations[: frames_per_leg + 1] = _interpolate_configurations(initial_angles, object_angles, frames_per_leg)
    configurations[frames_per_leg:] = _interpolate_configurations(object_angles, destination_angles, frames_per_leg)
    joint_positions = np.stack([forward_kinematics_3d(config, lengths) for config in configurations])
    object_positions = np.repeat(obj[np.newaxis, :], len(configurations), axis=0)
    object_positions[frames_per_leg:] = joint_positions[frames_per_leg:, -1]
    return PickPlacePath(joint_positions, object_positions, configurations, frames_per_leg)


def _interpolate_configurations(
    start: NDArray[np.float64],
    finish: NDArray[np.float64],
    intervals: int,
) -> NDArray[np.float64]:
    """Interpolate a pair of legal configurations along the shortest base yaw."""
    delta = finish - start
    delta[0] = _angle_distance(float(start[0]), float(finish[0]))
    ratios = np.linspace(0.0, 1.0, intervals + 1)
    configurations = start[np.newaxis, :] + ratios[:, np.newaxis] * delta[np.newaxis, :]
    configurations[:, 0] = np.asarray([_normalized_base_yaw(value) for value in configurations[:, 0]])
    return configurations
