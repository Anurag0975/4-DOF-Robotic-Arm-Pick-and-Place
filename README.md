# skelarm

A lightweight, physics-based dynamics simulator for a configurable planar robot
arm. `skelarm` treats the robot as a "skeleton" of N links and focuses on
kinematics and dynamics simulation. The configurable planar model defaults to
zero gravity and can enable a configurable in-plane gravity vector; it does not
provide collision detection or detailed shape rendering.
Define a robot in TOML, pose it interactively, simulate it under torque control,
run controlled tasks from a single scenario file, and record every run to a
self-contained log that replays, plots, and exports to video.

Full documentation: **<https://hrshtst.github.io/skelarm/>**

![A controlled reach replayed with the side panel: the arm swings to the target while the sliders and readouts track every joint](docs/assets/reach.gif)

## Quick start

Requires Python 3.12+ and [`uv`](https://docs.astral.sh/uv/) (plain
`pip install .` also works):

```bash
git clone https://github.com/hrshtst/skelarm.git
cd skelarm
uv sync
```

Three commands, from posing to a controlled reach:

```bash
# 1. Pose a 4-DOF arm: joint sliders (FK) or drag the tip (IK)
uv run python tools/kinematics_inspector.py examples/four_dof_robot.toml

# 2. Simulate its dynamics: press Space to run, drag the tip to apply a force
uv run python tools/dynamics_simulator.py examples/four_dof_robot.toml

# 3. Run a controlled reach: the controller drives the arm to the target
uv run python tools/reaching_simulator.py examples/reach.toml
```

For a spatial pick-and-place animation, launch the separate 3D kinematic demo
with the object's XYZ coordinate and its destination (meters from the arm base):

```bash
uv run python tools/pick_place_3d.py --object 1.0 0.0 2.0 --target 0.0 1.0 2.0 --controller pd
```

It starts with the first link fixed vertically and the other two extended
horizontally along +X. It has three links and four revolute joints: J1 base
rotation (-180° to +180°), J2 shoulder (0° to 180°), J3 elbow (0° to 180°),
and J4 wrist (-90° to +90°). Enter the object's XYZ position and destination
in meters relative to the base. The live view renders cylindrical links and a
closing gripper, and shows the joint-limited workspace. The gripper can capture
the spherical object proxy, carry it attached to J4, and release it at the
destination.

The demo's nominal geometry and masses are:

| Component | Length / size | Mass used by computed-torque model |
| --- | ---: | ---: |
| Fixed vertical mast (J1–J2) | 1.00 m | Not modeled |
| Upper arm (J2–J3) | 1.00 m | 1.00 kg |
| Forearm (J3–J4) | 1.00 m | 0.75 kg |
| Gripper mount | 0.06 m | Included with gripper |
| Gripper fingers | 0.18 m long; 0.12 m maximum opening | 0.20 kg total gripper mass |
| Picked object | 0.04 m spherical-proxy radius | 0.10 kg while grasped |

Choose `pd`, `pid`, or `computed-torque` with `--controller`; PD is the default.
PD/PID use a unit-inertia visualization servo. Computed torque uses these
nominal link and tool properties and gravity compensation; dimensions and
masses are illustrative, not calibrated. This fixed-arm demo provides a
geometric grasp/attachment rule, not general 3D dynamics or contact-force,
friction, impact, self-collision, or floor-contact simulation. The configurable
robot dynamics and scenario tools below remain planar. See
[3D Pick and Place](docs/guides/pick_place_3d.md) for coordinate limits and
details. Each 3D run saves a timestamped presentation/results folder under
`output/` by default, including an MP4 of the live motion; use `--output-dir
PATH` to choose another parent folder. Running the command opens the live 3D
window in the foreground; close it after the animation to finalize the MP4.

The planar GUI simulators can export replayable `*.sklog.npz` logs with
**Export…**; replay them with `uv run python tools/player.py <log>`. The 3D
pick-and-place demo automatically saves its run data and graphs as described
above. See [Getting Started](docs/getting_started.md) for the guided version.

## Capabilities

From basic to advanced:

- **Configurable robot** — arbitrary planar chains from TOML: link lengths,
  masses, inertias, centers of mass, joint limits, optional base offset
  ([guide](docs/guides/robot_configuration.md)).
- **Kinematics** — recursive forward kinematics (positions, velocities,
  accelerations), endpoint Jacobian, and numerical inverse kinematics
  (Sugihara-style Levenberg-Marquardt and friends)
  ([guide](docs/guides/kinematics_and_posing.md)).
- **Dynamics** — Recursive Newton-Euler inverse dynamics and mass-matrix forward
  dynamics; fixed-step semi-implicit Euler and adaptive `solve_ivp` integration;
  gravity-free by default, with optional configurable planar gravity
  ([guide](docs/guides/simulate_dynamics.md)).
- **Tasks & control** — reaching, multi-target reaching, periodic curve tracing,
  and trajectory tracking, driven by joint PD, inverse-dynamics feedforward
  PD, computed torque, task-space spring-damper and reference-shaping
  controllers, or joint-space MPC — all from one scenario TOML, extensible at
  runtime ([guide](docs/guides/running_scenarios.md)).
- **Trajectory tools** — teach motions by dragging the tip, then smooth
  (zero-phase filters), resample (from-scratch interpolators), and track them
  ([guide](docs/guides/teaching_trajectories.md)).
- **Recording & replay** — self-contained `*.sklog.npz` logs with an analysis
  player, headless `.mp4`/`.gif` export, and reproducible headless
  re-simulation ([guide](docs/guides/recording_replay.md)).

## Choose a workflow

| I want to… | Run | Guide |
| --- | --- | --- |
| Pose or inspect an arm | `tools/kinematics_inspector.py <robot.toml>` | [Kinematics and Posing](docs/guides/kinematics_and_posing.md) |
| Simulate free dynamics | `tools/dynamics_simulator.py <robot.toml>` | [Simulate Dynamics](docs/guides/simulate_dynamics.md) |
| Run a controlled task | `tools/reaching_simulator.py <scenario.toml>` | [Run Controlled Scenarios](docs/guides/running_scenarios.md) |
| Animate a 3D pick and place | `tools/pick_place_3d.py --object X Y Z --target X Y Z --controller pd` (or `pid` / `computed-torque`) | [3D Pick and Place](docs/guides/pick_place_3d.md) |
| Replay / export a run | `tools/player.py <run.sklog.npz>` | [Record, Replay, and Re-simulate](docs/guides/recording_replay.md) |
| Teach and track a trajectory | `tools/trajectory_recorder.py <robot.toml>` | [Teach and Track Trajectories](docs/guides/teaching_trajectories.md) |
| Use the Python API | — | [Python API Quick Start](docs/guides/python_api.md) |

## Demos

<table>
  <tr>
    <td width="50%"><img src="docs/assets/reach_disturb.gif" alt="Dragging the arm away from its target; the controller pulls it back"></td>
    <td width="50%"><img src="docs/assets/teach_mouse.gif" alt="Teaching a trajectory by dragging the tip with the mouse"></td>
  </tr>
  <tr>
    <td align="center">Disturbing a controlled reach — the drag force is recorded and replayed</td>
    <td align="center">Teaching a trajectory by demonstration</td>
  </tr>
</table>

More demos — live target switching, curve tracing, MPC, and the tracked playback
of the taught motion — are embedded as smaller MP4 videos throughout the
[documentation](https://hrshtst.github.io/skelarm/).

## Minimal Python example

```python
from skelarm import load_scenario, rerun_log, run_scenario

scenario = load_scenario("examples/reach.toml")
log = run_scenario(scenario)  # headless controlled run
log.save("reach.sklog.npz")  # replay with tools/player.py
again = rerun_log(log)  # deterministic re-simulation from the embedded config
```

Lower-level building blocks (`Skeleton`, FK/IK, forward/inverse dynamics,
`simulate_robot`) are covered in the
[Python API Quick Start](docs/guides/python_api.md).
For an example vertical-plane scenario with gravity enabled, see
[`examples/reach_gravity.toml`](examples/reach_gravity.toml).

## Documentation

- [Getting Started](docs/getting_started.md)
- [User Guides](https://hrshtst.github.io/skelarm/guides/robot_configuration/) —
  configuration, simulation, scenarios, recording, joint limits, and the
  [tool & CLI reference](docs/guides/tools_reference.md)
- [Theory Reference](docs/reference/index.md) — the mathematics behind the
  implementation
- [API Reference](https://hrshtst.github.io/skelarm/api/skeleton/) — generated
  from the source
- [Developer Guides](docs/guides/development.md) — extending tasks/controllers,
  architecture, development workflow

## For developers

```bash
uv sync --all-extras && uv run pre-commit install
make all          # format + type-check + test — run before declaring a change done
make docs-serve   # preview the documentation site
```

Development is test-first (`pytest` + `hypothesis` property tests), fully typed
(`basedpyright` + `mypy`), and linted with `ruff`. See
[Development and Testing](docs/guides/development.md) for the workflow and
[Architecture](docs/api/architecture.md) for how the modules fit together.

## License

GPLv3

## AI Assistance & Development Workflow

This project is developed with the assistance of AI coding agents: the
maintainer ([@hrshtst](https://github.com/hrshtst)) writes the project
guidance and theoretical reference material, the AI implements against them, and
the maintainer reviews, tests, and revises every change. All responsibility for
the code in this repository lies with the maintainer.

External contributors are welcome to use AI tools under the same standard: if
you use AI to generate code for a pull request, **disclose it in the PR
description** and ensure you have thoroughly reviewed and tested the code. If
you identify problems, or find code that appears to be unoriginal or
rights-protected, please notify the maintainer by filing an issue. The full
workflow is described in
[Development and Testing](docs/guides/development.md).
