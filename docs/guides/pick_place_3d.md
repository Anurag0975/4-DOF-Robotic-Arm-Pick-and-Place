# 3D Pick and Place

The standalone 3D pick-and-place demo moves an object between two XYZ
coordinates. The existing configurable skeleton, dynamics, and scenario
simulators remain planar; this tool does not change their physics model.

## Run it

From the project root, give the object's position and its destination in meters,
relative to the arm base:

```bash
uv run python tools/pick_place_3d.py --object 1.0 0.0 2.0 --target 0.0 1.0 2.0 --controller pd
```

Each launch writes results to a unique timestamped run folder under `output/`.
Override the parent folder with `--output-dir PATH`.

Both coordinates must be reachable with the configured joint limits. The arm
approaches the object from its straight-out pose, then moves the object to the
target along a joint-space path that stays within those limits. The GUI shows
the live 3D arm with cylindrical link geometry, the J1 rotation heading, an
animated wrist gripper, and a sampled joint-limited reachable workspace. Run
`uv run python tools/pick_place_3d.py --help` for CLI usage.
The live window is raised to the foreground when the command starts. Keep it
open to watch the motion; the MP4 is finalized and becomes playable after the
window closes.

Choose the feedback controller with `--controller pd`, `--controller pid`, or
`--controller computed-torque`. PD is the default. The selected controller
drives the joints toward the planned references on every animation step. PD
and PID use the demo's unit-inertia visualization servo. Computed torque uses a
nominal rigid-link model (assumed link masses and inertias, with gravity
compensation) to calculate joint torques and simulate the resulting motion.
These nominal properties are illustrative, so this remains a visualization
demo rather than a calibrated physical-arm simulation.

The computed-torque option simulates gravity for this fixed four-joint arm. The
gripper closes to a finite aperture and captures the object only when its
spherical collision proxy lies between the fingers. While held, the object
follows J4 and its nominal 0.1 kg payload is added to the computed-torque
inertia and gravity model; it is released at the destination. This is a
kinematic grasp/attachment rule, not rigid-body contact dynamics: it does not
compute contact forces, friction, impacts, collisions with the other links, or
object motion under gravity while released.

## Run outputs

Each run saves its data even if the window is closed before the animation
finishes. A folder such as `output/pick_place_3d_20261108_041500_123456_pd/`
contains:

| File | Contents |
|---|---|
| `animation.mp4` | Encoded live 3D animation, including early-stopped runs |
| `presentation_summary.png` | Presentation-ready status and key metrics |
| `trajectory_3d.png` | Joint-limited workspace, wrist path, object path, and endpoints |
| `joint_angles.png` | Actual and reference angles for all four joints |
| `joint_velocities.png` | Angular velocity for all four joints |
| `object_position.png` | Object and wrist XYZ positions over time |
| `gripper_aperture.png` | Gripper opening relative to the object proxy diameter |
| `final_scene.png` | 3D view captured when the run ended |
| `trajectory.csv` | Per-frame joint, wrist, object, gripper, and grasp state |
| `results.json` | Controller, completion state, dimensions, masses, and run metrics |

## Arm structure and joint limits

The arm has three links and four revolute joints:

| Joint | Name | Range | Motion |
|---|---|---:|---|
| J1 | Base rotation | -180° to +180° | Yaw about vertical Z; rotates the whole upper assembly. |
| J2 | Shoulder rotation | 0° to 180° | Rotates about local -Y; pitches the upper arm in the vertical arm plane. |
| J3 | Elbow rotation | 0° to 180° | Rotates about local -Y; pitches the forearm relative to the upper arm. |
| J4 | Wrist rotation | -90° to +90° | Rotates the gripper about local -Y; does not translate the wrist point. |

The first link (J1 to J2) is a fixed 1 m mast parallel to Z. It does not
articulate; J1 turns the mast and the rest of the arm around Z. The movable
links (J2 to J3 and J3 to J4) are each 1 m. Positive shoulder and elbow angles
rotate their respective links toward +Z in the local vertical arm plane. The
pitch axes rotate with J1. J4's orientation is unspecified by position-only
input, so it remains at 0°.

The animated gripper is mounted directly at J4: a short wrist mount connects
the joint to the palm, and two fingers extend from the palm. In the
computed-torque model, the gripper is represented by a nominal 0.2 kg mass at
its center of mass; this contributes to the modeled inertia and gravity
compensation.

## Reachable workspace

The wrist is geometrically within 0 to 2 m of the shoulder at `(0, 0, 1)` m.
Joint limits clip that geometric volume, so it is **not** a complete sphere.
Targets are accepted only when inverse kinematics finds a configuration within
all four ranges; the blue points in the GUI sample those valid configurations.
The object-gripper capture check uses a spherical object proxy. General
collision detection, self-collision, floor contact, and general-purpose spatial
robot dynamics are not provided.
