# Gravity-enabled robotics experiment results

This folder contains the executed results for the seven experiments requested in
the accompanying task. The first six are simulation studies or demonstrations;
the seventh collects replay logs and run provenance. Raw numerical outputs are
CSV, native replay recordings are `.sklog.npz`, figures are PNG, and the 3D
demonstration is MP4.

## Status and interpretation

| Experiment | Status | What was actually run |
|---|---|---|
| 1. Kinematics | Complete | Five forward-kinematics poses, four reachable IK targets, and a 6,561-pose sampled workspace |
| 2. Gravity dynamics | Complete | Matched 0.5 s, unforced gravity/no-gravity runs, static holding torques, energy channels |
| 3. Controller comparison | Complete | Uncompensated PD, inverse-dynamics feedforward PD, computed torque, and MPC on the same gravity-enabled plant |
| 4. Trajectory tracking | Complete | Straight, circular, and figure-eight task-space references with gravity-aware computed torque |
| 5. 3D pick-and-place | Complete as a visual/geometric demo | Existing Qt demo completed grasp and placement; not a physical contact-dynamics validation |
| 6. Disturbance response | Complete with a supported disturbance path | A 4 N horizontal end-effector force was applied; the simulator does not expose a generalized joint-torque disturbance here |
| 7. Reproducibility | Complete | Twelve replayable planar logs, copied MP4, environment/configuration manifest, and summary |

These are reproducible simulator results, not measurements from a calibrated
physical robot. In particular, link properties are illustrative assumptions.
The sampled workspace is not a proof of the robot's reachable-set boundary.
No experiment is reported as blocked, but the unsupported joint-torque
disturbance, 3D contact physics, and 3D return-home segment are explicitly
identified below.

## Project and simulator

The main configurable simulator is the repository's planar (2D) model in
`src/skelarm/`: it provides forward/inverse kinematics, Newton-Euler inverse
and forward dynamics, gravity-aware controls, task references, scenario
configuration, and native state recording. Its gravity vector lies in the
motion plane. Coordinates here use X horizontal and Y upward; angles are
counterclockwise and gravity is `[0, -9.81] m/s²`.

The separate `tools/pick_place_3d.py` demo is a 3D Qt visualization and
controller. It is not part of the planar gravity experiment. Its nominal
computed-torque model and geometric spherical-proxy grasp/attachment rule
produce a successful illustration, but do not model general rigid-body
contact, collision, friction, or physical object dynamics. Do not interpret
the exact final object coordinate as physical accuracy.

## Gravity implementation and model assumptions

The planar dynamics use the existing recursive Newton-Euler implementation
with gravity as an external acceleration. Each link's effective inertial force
uses `m * (a_com - g)`, so gravity contributes to inverse-dynamics torques and
the forward-dynamics bias term; it does not change the mass matrix. The
potential-energy convention is `U = -Σ(m * g · r_com)`. Gravity remains
disabled by default for old configurations. The main implementation and
verification details are in
[`GRAVITY_AUDIT.md`](../gravity_implementation/GRAVITY_AUDIT.md) and
[`GRAVITY_VERIFICATION.md`](../gravity_implementation/GRAVITY_VERIFICATION.md).

The planar experiments use this illustrative two-link model:

| Link | Length (m) | Mass (kg) | COM along link (m) | Inertia (kg·m²) | Limits |
|---|---:|---:|---:|---:|---:|
| 1 | 1.0 | 1.0 | 0.5 | 0.10 | −180° to 180° |
| 2 | 0.8 | 0.8 | 0.4 | 0.05 | −180° to 180° |

The properties are simple test assumptions, not CAD, manufacturer, or
experimental measurements. Unless a row says otherwise, gravity is
`[0, -9.81] m/s²`. Each experiment's time step and duration are in the
manifest. No random seed was required because the generated runs are
deterministic.

Two copied example scenarios are available:

* [`reach_gravity.toml`](./configurations/reach_gravity.toml) enables gravity.
* [`reach_zero_gravity.toml`](./configurations/reach_zero_gravity.toml) keeps
  the same robot, task, and settings but disables it.

## 1. Kinematics

Five valid joint configurations and their end-effector coordinates are in
`01_kinematics/data/forward_kinematics.csv`; the pose list is also in
`joint_configurations.csv`. Four reachable target positions were solved by
IK and checked by forward kinematics. All four converged; the largest
end-effector residual was `5.285e-7 m`. `inverse_kinematics.csv` records target,
solution, residual, iteration count, and convergence flag.

The workspace figure samples an 81 × 81 grid over the two joint ranges (6,561
poses). Each sampled point is saved in `workspace_samples.csv`. It is a
sampled reachable workspace only; it does not establish a continuous boundary.

![Five forward-kinematics configurations](./01_kinematics/plots/five_configurations.png)

![Sampled reachable workspace](./01_kinematics/plots/sampled_workspace.png)

## 2. Gravity-enabled dynamics

The two unforced runs use the same initial joint position `[0.6, 0.8] rad`,
zero initial velocity, robot, 0.01 s time step, and 0.5 s duration. Only
gravity differs. Each has 51 samples. CSV channels include `q`, `dq`, `ddq`,
applied torque, gravitational generalized torque, kinetic energy, potential
energy, and total mechanical energy. The applied torque is zero in both runs.
The maximum absolute joint-position difference between gravity-on and
gravity-off runs was `1.3413 rad`. The zero-gravity robot starts at rest and
remains stationary, so its mechanical-energy range is zero. Gravity-on
mechanical energy varied by only `1.07e-8 J` over this unforced run.

Static holding torques are tabulated at four representative stationary poses.
At `[0, 0] rad`, the required gravity-on torques were `[15.8922, 3.1392] N·m`;
the gravity-free values are zero. The initial pose was chosen and the duration
limited so the motion stays within the configured joint limits.

![Gravity-enabled joint positions](./02_gravity_enabled_dynamics/plots/q.png)

![Gravity-enabled mechanical energy](./02_gravity_enabled_dynamics/plots/mechanical_energy.png)

## 3. Controller comparison

All controllers use the same gravity-enabled two-link plant, initial position
`[0.35, 0.8] rad`, minimum-jerk reference to `[0.8, 0.45] rad`, 2.5 s
duration, and 0.02 s time step. The three PD-style controllers use `Kp=15`,
`Kd=7`; MPC uses horizon 3, 10 optimizer iterations maximum, and the same
sampling interval.

* **Joint PD** is uncompensated; gravity is not added to its control law.
* **Inverse-dynamics feedforward PD** evaluates inverse dynamics along the
  reference, including gravity, then adds PD feedback.
* **Computed torque** uses the mass matrix and Coriolis/gravity bias.
* **MPC** includes gravity in its prediction model.

| Controller | Joint RMSE (rad) | Max abs. error (rad) | Mean abs. error (rad) | Settling time (s) | Overshoot (rad) | Peak torque (N·m) | ISE (rad²·s) | Wall time (s) | MPC call mean (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Joint PD | 0.5624 | 1.3416 | 0.4319 | Not settled | 0.3603 | 469.85 | 1.5892 | 0.078 | — |
| Inverse-dynamics feedforward PD | 0.001013 | 0.001871 | 0.000859 | 0.00 | 0.000 | 13.78 | 5.153e-6 | 0.098 | — |
| Computed torque | 0.000928 | 0.001523 | 0.000793 | 0.00 | 0.000 | 13.77 | 4.306e-6 | 0.136 | — |
| MPC | 0.2119 | 0.3528 | 0.1697 | Not settled | 0.0898 | 15.89 | 0.2249 | 19.677 | 155.5 |

“Not settled” means the run did not satisfy the script's settling criterion
before its end. ISE is integrated squared joint error. The non-compensated
PD's large peak torque and error are part of this run, not hidden or
saturated. MPC's measured mean optimizer call took about 155 ms against a
20 ms simulation step, so this configuration is not real-time at the recorded
settings. Runtime is host-dependent. The results show a trade-off: the two
inverse-dynamics controllers tracked this reference accurately with modest
torque, whereas MPC used less peak torque than uncompensated PD but had larger
error and substantially higher compute cost. They do not establish an
overall-best controller.

![Joint tracking comparison](./03_controller_comparison/plots/joint_tracking.png)

![Controller torque comparison](./03_controller_comparison/plots/torque_comparison.png)

All per-controller metrics are in
`03_controller_comparison/data/controller_metrics.csv`.

## 4. Trajectory tracking

Three 2.5 s task-space references were converted to joint references by IK and
tracked with gravity-aware computed torque at 0.01 s:

| Reference | Endpoint RMSE (m) | Max error (m) | Mean error (m) | Peak torque (N·m) | Max joint speed (rad/s) |
|---|---:|---:|---:|---:|---:|
| Straight line | 0.000139 | 0.000198 | 0.000125 | 12.41 | 0.291 |
| Circle (radius 0.14 m) | 0.001753 | 0.006973 | 0.001144 | 23.40 | 0.469 |
| Vertical figure eight | 0.002264 | 0.008027 | 0.001670 | 12.48 | 0.799 |

Desired and actual paths, per-sample endpoint errors, joint states, speeds,
references, and torques are in the three CSV files under
`04_trajectory_tracking/data/`. The paths are generated inside the selected
workspace; the runner does not silently clip unreachable points.

![Straight-line tracking](./04_trajectory_tracking/plots/straight_line_path.png)

![Circular tracking](./04_trajectory_tracking/plots/circular_path.png)

![Figure-eight tracking](./04_trajectory_tracking/plots/figure_eight_path.png)

## 5. Existing 3D pick-and-place demo

The existing Qt demo ran offscreen with its computed-torque controller. It
recorded 136 frames over 4.05 simulated seconds, and reported `completed`,
`grasped`, and `placed` as true. The final target-position difference was
approximately `1.1e-16 m` in the demo's geometric state. This is a result of
the demo's object attachment/placement logic, not evidence of physical contact
accuracy. The demo has no return-home segment.

Seven stage captures are in `05_pick_and_place_3d/screenshots/`; the history,
plots, and result metadata are in `trajectory/`, `data/`, and `analysis/`.
The generated video is
[`pick_place_demo.mp4`](./05_pick_and_place_3d/videos/pick_place_demo.mp4).
The result records a maximum joint tracking error of 1.084 rad, so the exact
object placement should not be read as a measure of accurate arm tracking.

![3D pick-and-place presentation summary](./05_pick_and_place_3d/data/presentation_summary.png)

![3D pick-and-place final scene](./05_pick_and_place_3d/data/final_scene.png)

## 6. MPC disturbance response

The same initial state `[0.35, 0.8] rad`, minimum-jerk reference, gravity,
3.0 s duration, and 0.03 s time step were used for nominal MPC, disturbed MPC,
and uncompensated PD under the disturbance. The physical disturbance path
already supported by the simulator is an external end-effector force, not an
external generalized joint torque. The disturbed runs apply `[+4, 0] N` from
1.2 s inclusive to 1.5 s exclusive.

| Case | Joint RMSE (rad) | Max abs. error (rad) | Peak torque (N·m) | Settling time |
|---|---:|---:|---:|---|
| Nominal MPC | 0.08069 | 0.1273 | 14.75 | Not settled |
| Disturbed MPC | 0.1598 | 0.3125 | 24.10 | Not settled |
| Disturbed uncompensated PD | 0.7279 | 1.1331 | 271.24 | Not settled |

The disturbance increased MPC's error and peak torque in this run; it did not
settle within the run window. The displayed force is applied through the
existing tip-force path and must not be described as a joint-torque
disturbance.

![Disturbance response](./06_mpc_disturbance_response/plots/tracking_response.png)

![Applied end-effector force](./06_mpc_disturbance_response/plots/disturbance_input.png)

## 7. Reproducibility and replay

[`manifest.json`](./07_reproducibility/run_metadata/manifest.json) records the
experiment ID, UTC run time, OS/Python/dependency versions, absent Git
provenance, robot assumptions, gravity vector, time steps, initial conditions,
controllers, experiment settings, status, outputs, and numerical summaries.
[`summary.json`](./07_reproducibility/experiment_summary/summary.json) is the
compact results summary. Twelve unique planar `.sklog.npz` files are stored in
`07_reproducibility/simulation_logs/`; experiment-specific copies are beside
the corresponding results. The native logs include their time series and
embedded skeleton for inspection/replay.

From the repository root, an example log can be loaded with:

```python
from skelarm.recording import StateLog

log = StateLog.load(
    "results/presentation_results/07_reproducibility/simulation_logs/"
    "gravity_enabled.sklog.npz"
)
print(len(log), log.channel_names, log.build_skeleton().num_joints)
```

The runner is [`scripts/run_experiments.py`](./scripts/run_experiments.py).
Execute it from a clean checkout at the repository root:

```powershell
uv run python -m results.presentation_results.scripts.run_experiments
```

It intentionally refuses to overwrite an existing results tree. To repeat the
run without losing these artifacts, use a fresh working copy of the repository
or archive this generated results folder first. The runner's configured
simulation parameters and output layout are in the script and manifest.

## Output map

* `configurations/` — gravity-on and zero-gravity TOML configurations.
* `01_kinematics/` — FK/IK tables, sampled workspace, configuration plots.
* `02_gravity_enabled_dynamics/` — matched gravity-on/off channels, static
  holding table, energy and dynamics plots.
* `03_controller_comparison/` — one replay log per controller, metric CSV,
  tracking/error/torque plots.
* `04_trajectory_tracking/` — one CSV and replay log per path, plus path,
  error, joint, velocity, and torque plots.
* `05_pick_and_place_3d/` — stage screenshots, native demo output, history,
  summary, plots, and video.
* `06_mpc_disturbance_response/` — nominal/disturbed logs, metrics, and plots.
* `07_reproducibility/` — 12 unique planar logs, copied MP4, manifest, and
  machine-readable summary.

The per-run generator writes 47 PNGs, 14 CSVs, 12 unique planar replay logs,
and one 3D video (also copied into the reproducibility folder). Paths to the
media figures in this document are relative to this README.

## Verification, limitations, and presentation sequence

The focused gravity/control/scenario regression suite passed: **96 passed**.
The experiment runner passed Ruff and Python syntax validation. All 14 CSVs,
12 replay logs, and both MP4 copies were separately checked for readable
structure, finite numeric values/channels, and decodable frames. The complete
repository suite was also run during the implementation: **701 passed, 10
failed**. The ten failures were unrelated to this change: nine tracking tests
encounter Windows-path TOML escape parsing in temporary configs, and one Qt
player-layout test has a 1011-vs-1024-pixel width mismatch. Full details are in
[`GRAVITY_VERIFICATION.md`](../gravity_implementation/GRAVITY_VERIFICATION.md).

Other important limits:

* Link parameters are illustrative, not calibrated; no physical experiment
  was performed.
* The kinematics workspace is a finite sample, not a proven boundary.
* The uncompensated PD has no gravity feedforward and did not settle in the
  main comparison. The MPC setup is computationally slower than its sample
  interval and did not settle in the reported runs.
* The disturbance study uses a physical external tip force because the
  required generalized joint-torque disturbance interface is not available in
  this path.
* The 3D demo's grasp is geometric; it has no general contact-dynamics model
  or return-home trajectory.

Suggested presentation order: sampled workspace and FK poses; gravity-on/off
motion and energy; controller tracking plus torque/cost trade-offs; the three
task-space paths; the 3D demo with its limitations stated; then disturbance
response and the manifest/replay evidence.
