# Pick and Place Using a 4-DOF Robotic Arm

## Technical Project Report

**Author:** [Add author name]  
**Institution / department:** [Add institution]  
**Course / supervisor:** [Add course or supervisor, if applicable]  
**Project software:** `skelarm` 0.5.0  
**Report date:** 23 November 2026

> **Scope note.** This report describes the software and saved simulation
> evidence in this workspace. The project is not connected to a physical robot,
> and no physical-arm measurements are included. In particular, its configurable
> robot dynamics are planar; the separate 3D pick-and-place application is a
> nominal-model visualization with a geometric grasp rule.

## Abstract

This project develops and evaluates a software framework for modeling,
controlling, and visualizing a four-revolute-joint robot arm performing
pick-and-place motion. The main `skelarm` package provides a configurable
planar robot model, forward and inverse kinematics, Newton–Euler inverse
dynamics, forward dynamics, joint-limit handling, trajectory generation,
several feedback and model-based controllers, interactive tools, and
replayable simulation logs. A separate 3D application demonstrates a four-DOF
arm grasping and transferring a spherical object proxy.

The saved studies cover forward and inverse kinematics, gravity effects,
controller comparisons, task-space trajectory tracking, disturbance response,
and a reproducible 3D animation. In the planar studies, inverse-dynamics
feedforward PD and computed-torque control achieve sub-milliradian-scale joint
RMSE for the tested reference, while uncompensated PD performs poorly under
gravity and the tested MPC configuration is computationally expensive. The 3D
run reports successful grasp and placement, but its final object position is
set by the demo’s geometric attachment logic and is not evidence of physical
placement accuracy. The report therefore treats the work as a simulation and
visualization project, documents its model assumptions, and identifies the
validation needed before applying the methods to hardware.

**Keywords:** robotic manipulator, four degrees of freedom, inverse kinematics,
robot dynamics, computed torque, trajectory tracking, pick and place,
simulation

## Contents

1. [Introduction](#1-introduction)
2. [Project scope and requirements](#2-project-scope-and-requirements)
3. [System architecture](#3-system-architecture)
4. [Robot model and mathematical formulation](#4-robot-model-and-mathematical-formulation)
5. [Pick-and-place planning and control](#5-pick-and-place-planning-and-control)
6. [Implementation and experimental method](#6-implementation-and-experimental-method)
7. [Results](#7-results)
8. [Discussion](#8-discussion)
9. [Limitations and future work](#9-limitations-and-future-work)
10. [Conclusion](#10-conclusion)
11. [Reproducibility and project references](#11-reproducibility-and-project-references)

## 1. Introduction

Pick-and-place is a fundamental manipulation task: a robot must move its end
effector to an object, establish a grasp, carry the object to a destination, and
release it. A useful software prototype needs more than a rendered arm. It
needs a kinematic model to relate joint angles to tool position, an inverse
kinematics method to obtain joint targets, a trajectory representation, a
controller, and a way to inspect and reproduce results.

This workspace addresses those needs through two complementary
implementations:

1. **Configurable planar robotics framework.** The `skelarm` package supports
   planar chains with configurable link geometry, mass properties, and joint
   limits. It contains the project's general-purpose kinematics, dynamics,
   simulation, control, and recording functionality.
2. **Fixed-geometry 3D pick-and-place demonstrator.** The standalone
   `tools/pick_place_3d.py` application animates a specific four-revolute-joint
   arm in 3D. It solves position inverse kinematics and simulates nominal
   computed-torque motion, but models grasping geometrically rather than
   through general contact dynamics.

Separating these implementations is essential when interpreting the results:
the 3D demonstration is not a spatial extension of the configurable planar
dynamics engine, and its illustrative dimensions and masses are not measured
hardware parameters.

## 2. Project scope and requirements

### 2.1 Objectives

The implemented project aims to:

- represent a four-joint arm and compute its endpoint pose;
- solve for joint configurations corresponding to reachable targets;
- simulate motion under joint torque and optionally include gravity;
- compare feedback, inverse-dynamics, computed-torque, and predictive control;
- demonstrate a pick, transfer, and place sequence in an interactive 3D view;
- save numerical run data and replayable results for analysis.

### 2.2 Functional overview

| Requirement | Implemented capability |
|---|---|
| Robot representation | TOML-configurable planar link chain; separate fixed 3D demo geometry |
| Kinematics | Planar recursive FK, endpoint Jacobian, numerical IK; analytical position IK for the 3D demo |
| Dynamics | Planar recursive Newton–Euler inverse dynamics and mass-matrix forward dynamics |
| Motion generation | Point-to-point, periodic-curve, sampled, and joint-space references |
| Control | Joint PD, inverse-dynamics feedforward PD, computed torque, task-space controllers, and joint-space MPC |
| Pick and place | 3D joint-limited path, gripper visualization, spherical-proxy grasp test, object attachment and release |
| Analysis | Plots, CSV/JSON summaries, MP4 animation, and native planar replay logs |

### 2.3 Non-functional characteristics

The codebase is a typed Python package requiring Python 3.12 or later. Its
development configuration includes automated tests, linting, and type checking.
The numerical and GUI dependencies include NumPy, SciPy, Matplotlib, and
PyQt6. The project is licensed under GPL-3.0-only. These are software
characteristics; they do not establish real-time suitability or safety for a
physical robot.

## 3. System architecture

The source is organized as a reusable library plus command-line applications,
examples, tests, documentation, and experiment artifacts.

| Layer | Main responsibilities |
|---|---|
| Robot model | `Skeleton`, `Link`, and `LinkProp` store planar state, geometry, mass properties, and limits |
| Kinematics and dynamics | FK, Jacobians, numerical IK, inverse dynamics, forward dynamics, and integration |
| Task and control | Trajectories, references, tracking controllers, endpoint controllers, and MPC |
| Scenario and logging | TOML configuration, controlled simulation, state logs, replay, and export |
| User applications | PyQt6 posing/simulation tools and the separate 3D pick-and-place viewer |
| Verification and evidence | Unit/property tests, CSV/JSON measurements, plots, videos, and experiment manifest |

In the planar framework, a TOML scenario is loaded into a robot model, task,
simulator settings, and controller. A task-space reference can be converted
sample-by-sample to a joint-space reference using warm-started inverse
kinematics. A fixed-step controlled simulation then generates torques, advances
the dynamics, and records the result. The 3D application follows a separate
path: it obtains legal joint configurations for the object and destination,
interpolates between them, advances a joint servo, and updates the visualization
and saved artifacts.

The major implementation sources are
[`src/skelarm/`](./src/skelarm/),
[`tools/`](./tools/), and
[`tests/`](./tests/). The architecture and usage are documented in
[`docs/api/architecture.md`](./docs/api/architecture.md) and
[`README.md`](./README.md).

## 4. Robot model and mathematical formulation

### 4.1 Four-DOF 3D demonstrator

The 3D example has four revolute joints and three nominal link segments. Its
first segment is a fixed 1.00 m vertical mast; the upper arm and forearm are
each 1.00 m. Joint limits and motion are:

| Joint | Function | Range |
|---|---|---:|
| J1 | Base yaw about vertical Z | −180° to +180° |
| J2 | Shoulder pitch in the vertical arm plane | 0° to 180° |
| J3 | Elbow pitch relative to the upper arm | 0° to 180° |
| J4 | Wrist pitch / gripper orientation | −90° to +90° |

Let \(q=(\psi,\theta_2,\theta_3,\theta_4)\), let \(L_0\) be the fixed mast
length, and let \(L_1,L_2\) be the moving link lengths. Define the horizontal
radial direction
\[
\mathbf e_r=(\cos\psi,\ \sin\psi,\ 0).
\]
The joint positions are
\[
\begin{aligned}
\mathbf p_{\mathrm{shoulder}} &= (0,0,L_0),\\
\mathbf p_{\mathrm{elbow}} &=
 \mathbf p_{\mathrm{shoulder}}+
 L_1(\cos\theta_2\,\mathbf e_r+\sin\theta_2\,\mathbf e_z),\\
\mathbf p_{\mathrm{wrist}} &=
 \mathbf p_{\mathrm{elbow}}+
 L_2(\cos(\theta_2+\theta_3)\,\mathbf e_r+
       \sin(\theta_2+\theta_3)\,\mathbf e_z).
\end{aligned}
\]
J4 changes the gripper direction but not the wrist position. Thus the
position-only inverse-kinematics task does not uniquely prescribe tool
orientation; the solver retains the previous in-limit wrist angle.

Measured from the shoulder, the unrestricted two-link radial reach is 0–2 m.
This is only a geometric bound. The shoulder and elbow limits further clip the
workspace, so the accepted workspace is not an unrestricted sphere. The solver
rejects targets that cannot be reconstructed within the allowed joint ranges.

The nominal 3D computed-torque model uses an upper-arm mass of 1.00 kg, forearm
mass of 0.75 kg, gripper mass of 0.20 kg, and grasped payload of 0.10 kg. The
gripper has a 0.06 m mount, 0.18 m fingers, and a maximum 0.12 m aperture; the
object is represented by a sphere of 0.04 m radius. These are stated demo
assumptions, not calibrated properties.

### 4.2 Configurable planar model

The general `skelarm` model is a planar \(N\)-joint chain. Its example
four-joint configuration (`examples/four_dof_robot.toml`) uses a fixed 0.05 m
base offset and moving link lengths of 0.10, 0.25, 0.25, and 0.15 m. Each
actuated link specifies mass, planar inertia, center of mass, and angular
limits. This is distinct from the 3D demonstrator's 1 m mast and two 1 m
moving links.

For joint vector \(q\), endpoint position \(p(q)\), and Jacobian \(J(q)\), the
planar differential kinematics are
\[
\dot p=J(q)\dot q,\qquad
\ddot p=J(q)\ddot q+\dot J(q,\dot q)\dot q.
\]
The implementation provides recursive forward kinematics and numerical
inverse kinematics, including damped Levenberg–Marquardt variants. The
task-to-joint conversion warm-starts each IK sample from the preceding solution
to encourage joint continuity.

### 4.3 Dynamics and gravity

For the planar simulator, joint motion follows the standard manipulator form
\[
M(q)\ddot q+C(q,\dot q)\dot q+g(q)=\tau,
\]
with external loads included in the inverse-dynamics balance when configured.
The implementation computes inverse dynamics using a recursive
Newton–Euler sweep. Forward dynamics forms the mass matrix and bias terms, then
solves for acceleration. Gravity is an optional in-plane acceleration vector
and defaults to zero for backward compatibility. The simulation offers
fixed-step semi-implicit Euler and adaptive integration options; the controlled
loop uses fixed steps.

The 3D demo has its own nominal dynamics calculation for computed torque. It
builds the inertia matrix from point-mass Jacobians and link rotational
inertias, estimates configuration derivatives numerically for Coriolis/
centrifugal terms, and includes gravity compensation. The model includes a
payload contribution while the geometric grasp is held. Neither this model nor
the planar model is identified from a physical robot.

## 5. Pick-and-place planning and control

### 5.1 Sequence

The 3D command accepts the object's XYZ position and destination in meters
relative to the arm base. Its path builder:

1. starts at the all-zero pose (vertical mast, upper arm and forearm extended
   along +X);
2. solves position IK for the object and destination, choosing a solution near
   the preceding joint configuration;
3. linearly interpolates joint configurations from the initial pose to the
   object, then from the object to the destination;
4. keeps the object at its input position until the grasp point, follows the
   wrist while attached, and leaves it at the destination after release.

Interpolation is in joint space, not a Cartesian straight-line trajectory.
The gripper contact check asks whether a spherical proxy lies within the
configured finger span when the aperture is sufficiently closed. This is a
geometric capture condition, not a force-based grasp solver.

### 5.2 Control laws

The 3D viewer provides PD, PID, and computed-torque choices. PD/PID use a
unit-inertia visualization servo. Their bounded acceleration command has the
form
\[
v=K_p(q_r-q)-K_d\dot q+K_i\int(q_r-q)\,dt,
\]
where the integral term is used only for PID and is clamped. Computed torque
maps the same nominal tracking command through
\[
\tau=M(q)v+C(q,\dot q)+g(q).
\]
Joint positions are kept within the configured ranges, and the base angle uses
the shortest wrap-around error.

The broader planar framework additionally provides inverse-dynamics
feedforward PD, computed torque, task-space spring-damper and reference-shaping
controllers, and joint-space MPC. Their laws and configuration are documented
in [`docs/reference/07_control.md`](./docs/reference/07_control.md).

## 6. Implementation and experimental method

The saved study is under
[`results/presentation_results/`](./results/presentation_results/). Its
manifest records Python 3.14.0 on Windows 11, package versions, settings,
inputs, assumptions, and output paths. The planar dynamics and tracking runs
use a two-link illustrative plant with lengths 1.0 m and 0.8 m, masses 1.0 kg
and 0.8 kg, COM distances 0.5 m and 0.4 m, and inertias 0.10 and 0.05 kg·m².
The gravity vector is \([0,-9.81]\) m/s². Do not confuse these experimental
parameters with the separate four-link planar example or the 3D demo.

The experiments were organized as follows:

| Study | Method |
|---|---|
| Kinematics | Five FK poses, four reachable IK targets, and 6,561 sampled workspace configurations |
| Gravity | Matched 0.5 s, 0.01 s-step unforced runs with gravity enabled/disabled; static torque and energy analysis |
| Controller comparison | Four controllers track the same 2.5 s minimum-jerk joint reference at 0.02 s |
| Trajectory tracking | Gravity-aware computed torque tracks straight, circular, and figure-eight paths for 2.5 s at 0.01 s |
| Disturbance response | Nominal MPC, disturbed MPC, and disturbed PD; a 4 N end-effector force acts from 1.2 s to 1.5 s |
| 3D demonstration | Computed-torque pick-and-place animation, with 136 recorded frames over 4.05 simulated seconds |
| Reproducibility | CSV/JSON summaries, plots, replayable planar logs, video, and run manifest |

The stored data includes full time-series channels for the planar studies. The
3D run saves joint and object history, result metadata, plots, screenshots, and
MP4. The workspace samples are finite numerical samples, not a proof of the
continuous reachable-set boundary.

## 7. Results

### 7.1 Kinematics and gravity

All four recorded IK targets converged. The largest saved position residual
was \(5.285\times10^{-7}\) m. This quantifies those tested targets only; it is
not a universal accuracy guarantee.

In the matched unforced gravity study, the maximum difference in joint
position between the gravity-on and gravity-off trajectories was 1.3413 rad.
The gravity-on mechanical-energy range was \(1.07\times10^{-8}\) J over the
0.5 s run; the zero-gravity, initially stationary case had zero energy range.
At the reported horizontal pose \([0,0]\) rad, gravity holding torques were
\([15.8922,3.1392]\) N·m, compared with zero in the gravity-free model.

### 7.2 Controller comparison

The following values come from the saved comparison, not a physical test.
“Not settled” means the run did not meet the experiment's settling criterion
before its end.

| Controller | Joint RMSE (rad) | Max abs. error (rad) | Peak torque (N·m) | Settling |
|---|---:|---:|---:|---|
| Uncompensated joint PD | 0.5624 | 1.3416 | 469.85 | Not settled |
| Inverse-dynamics feedforward PD | 0.001013 | 0.001871 | 13.78 | 0.00 s* |
| Computed torque | 0.000928 | 0.001523 | 13.77 | 0.00 s* |
| MPC | 0.2119 | 0.3528 | 15.89 | Not settled |

*\*The metric records 0.00 s for the feedforward/computed-torque runs; it should
not be read as a general settling-time guarantee.*

In this particular modeled reference, the two inverse-dynamics methods gave
the smallest errors. Uncompensated PD showed both much larger error and a
substantially higher peak torque in the gravity-enabled plant. MPC produced
lower peak torque than uncompensated PD but greater error than the two
inverse-dynamics controllers. Its measured mean optimization call took
155.5 ms against a 20 ms simulation step, so the reported MPC setup did not
meet that step's real-time deadline.

### 7.3 Task-space tracking

| Reference path | Endpoint RMSE (m) | Maximum endpoint error (m) | Peak torque (N·m) | Maximum joint speed (rad/s) |
|---|---:|---:|---:|---:|
| Straight line | 0.000139 | 0.000198 | 12.41 | 0.291 |
| Circle | 0.001753 | 0.006973 | 23.40 | 0.469 |
| Figure eight | 0.002264 | 0.008027 | 12.48 | 0.799 |

The saved errors show good tracking for these paths in the selected planar
model and parameter settings. They do not measure sensor noise, parameter
uncertainty, actuator saturation, or hardware performance.

### 7.4 3D pick-and-place run

The saved computed-torque demo reports a completed run, a grasp, and placement
at the requested destination. The recorded start was \((1.45,0.20,0.50)\) m
and the destination was \((0.80,1.10,0.70)\) m. The final object-position
difference is approximately \(1.1\times10^{-16}\) m in the saved state; the
demo's attachment/release logic places the object at the target, so this is not
a physical placement-error measurement. The same run records a maximum joint
tracking error of 1.084 rad and maximum joint speed of 3.564 rad/s. These
values reinforce that success flags and exact target coordinates should not
be interpreted as evidence of high-fidelity dynamic tracking.

![Saved 3D pick-and-place result](./results/presentation_results/05_pick_and_place_3d/data/presentation_summary.png)

### 7.5 Disturbance response

The applied disturbance is a 4 N external end-effector force, not a generalized
joint-torque disturbance.

| Case | Joint RMSE (rad) | Maximum absolute error (rad) | Peak torque (N·m) | Settling |
|---|---:|---:|---:|---|
| Nominal MPC | 0.08069 | 0.1273 | 14.75 | Not settled |
| Disturbed MPC | 0.1598 | 0.3125 | 24.10 | Not settled |
| Disturbed uncompensated PD | 0.7279 | 1.1331 | 271.24 | Not settled |

For this experiment, the disturbance increased MPC's error and peak torque;
none of the reported cases settled within the run window. The result is
specific to the tested plant, controller configuration, disturbance, and
duration.

## 8. Discussion

The project demonstrates a useful software workflow from robot configuration
through reference generation, control, simulation, and saved analysis. The
planar results support the expected role of model compensation: gravity-aware
inverse-dynamics feedforward and computed torque track the selected reference
far better than uncompensated PD under the same modeled conditions. The MPC
result illustrates a different trade-off: predictive optimization can limit
torque relative to the failing uncompensated controller in this experiment,
but the tested horizon/optimizer settings incur substantial compute cost and
do not match the tracking quality of the inverse-dynamics methods.

The 3D application is strongest as a visualization and integration
demonstration. Its reachability checks, joint limits, gripper animation, saved
run artifacts, and explicit success stages provide a clear demonstration of
the task sequence. However, the grasp condition attaches the object by rule,
and the simulator lacks general contact, friction, impact, self-collision, and
floor-contact physics. In addition, the path ends after placement and does not
include a return-home segment. As a result, the 3D run establishes that the
application can complete its scripted geometric sequence, not that a physical
arm can safely or accurately manipulate an object.

## 9. Limitations and future work

### 9.1 Current limitations

- **No hardware validation.** The workspace contains no encoder, camera,
  force-sensor, actuator, or physical-arm experiment data.
- **Illustrative parameters.** The link dimensions, masses, centers of mass,
  inertias, servo behavior, and payload are assumptions rather than CAD,
  manufacturer, or experimentally identified values.
- **Different planar and 3D models.** The configurable dynamics engine is
  planar. The fixed 3D demo has its own nominal dynamics and must not be
  described as general 3D rigid-body simulation.
- **Simplified grasp physics.** The 3D contact test uses a spherical object
  proxy and finger geometry; it does not calculate contact forces or object
  dynamics.
- **No obstacle or collision planning.** Joint limits are checked, but the
  demo does not perform general self-collision or environment collision
  avoidance. Joint-space interpolation is not guaranteed to be collision-free.
- **Control-performance limits.** The tested MPC configuration is slower than
  the chosen control step. The 3D saved run has notable maximum joint tracking
  error; its success flag is not an accuracy metric.
- **Incomplete task cycle.** The 3D sequence does not return the arm to its
  home pose.
- **Finite workspace sampling.** Sampled points visualize reachability but do
  not constitute a formal workspace boundary.

### 9.2 Recommended next steps

1. Specify a single canonical four-DOF robot model and use the same geometry
   and parameter source in the simulator, controller, and report.
2. Replace illustrative values with CAD-derived or experimentally identified
   mass properties, then validate FK and static gravity torques against
   measurements.
3. Add a calibrated actuator model, torque/speed limits, sensor noise, and
   state-estimation assumptions before making real-time or hardware claims.
4. Extend the 3D simulator with rigid-body object dynamics, contact forces,
   friction, collision checks, and safe release behavior.
5. Plan and test approach, retreat, and return-home motions, with collision
   checking and trajectory constraints.
6. Tune and benchmark MPC using a control deadline that matches the intended
   application; report repeated runs and uncertainty, not only one trial.
7. Add hardware-in-the-loop tests and staged physical trials only after safety
   interlocks, emergency stop behavior, workspace limits, and grasp stability
   have been validated.

## 10. Conclusion

The workspace provides a substantial robotics simulation and visualization
project: it combines configurable planar kinematics and dynamics with
trajectory tracking, multiple control strategies, replayable experiments, and
a separate four-joint 3D pick-and-place demonstration. The recorded planar
experiments show that model-based compensation materially improves the tested
tracking task under gravity, while the MPC study exposes a compute-time
trade-off. The 3D application demonstrates a scripted grasp-transfer-release
sequence and produces useful presentation artifacts.

The results support the project as an educational and software prototyping
platform, but not as a validated physical pick-and-place robot. General 3D
contact physics, collision-aware planning, calibrated dynamics, hardware
feedback, and return-home behavior remain open engineering work.

## 11. Reproducibility and project references

### 11.1 Running the 3D demonstration

From the project root, install the declared dependencies with `uv sync`, then
run:

```powershell
uv run python tools/pick_place_3d.py --object 1.0 0.0 2.0 --target 0.0 1.0 2.0 --controller computed-torque
```

The demo opens a GUI and saves a timestamped output folder. Close the window to
finalize the animation. For the existing experiment set, see
[`results/presentation_results/README.md`](./results/presentation_results/README.md)
and
[`results/presentation_results/07_reproducibility/run_metadata/manifest.json`](./results/presentation_results/07_reproducibility/run_metadata/manifest.json).
The experiment runner intentionally refuses to overwrite an existing results
tree.

### 11.2 Key project sources

- [Project overview and quick start](./README.md)
- [3D pick-and-place guide](./docs/guides/pick_place_3d.md)
- [System architecture](./docs/api/architecture.md)
- [Kinematics implementation](./src/skelarm/kinematics.py)
- [Planar dynamics implementation](./src/skelarm/dynamics.py)
- [Trajectory tracking and control](./src/skelarm/control.py)
- [3D kinematics, path planning, and nominal dynamics](./src/skelarm/pick_place_3d.py)
- [3D controller and joint-limit tests](./tests/test_pick_place_3d_controller.py) and [3D geometry tests](./tests/test_pick_place_3d_joint_limits.py)
- [Recorded experiment results and interpretation](./results/presentation_results/README.md)

The experiment results README records a focused verification run with 96
passing tests and a full-suite run with 701 passing and 10 failing tests. It
attributes nine failures to Windows-path TOML parsing in temporary
configurations and one to a Qt player-layout width mismatch. These are
historical results documented with the experiment artifacts; the test suite
was not rerun specifically while preparing this report.
