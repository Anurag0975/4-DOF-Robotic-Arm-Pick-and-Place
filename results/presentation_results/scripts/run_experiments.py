# Copyright (C) 2025-2026 Hiroshi Atsuta <atsuta@ieee.org>
# SPDX-License-Identifier: GPL-3.0-only
# ruff: noqa: INP001

"""Generate deterministic kinematics, gravity, controller, tracking, and 3D results."""

from __future__ import annotations

import csv
import json
import os
import platform
import shutil
import sys
import time
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path
from typing import TYPE_CHECKING, Any

import matplotlib as mpl

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
mpl.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
from PyQt6.QtCore import QTimer
from PyQt6.QtWidgets import QApplication

from skelarm.control import (
    ComputedTorque,
    InverseDynamicsFeedforwardPD,
    JointPD,
    ik_joint_reference,
    simulate_controlled,
)
from skelarm.curves import PeriodicTaskReference, build_curve
from skelarm.dynamics import (
    compute_forward_dynamics,
    compute_gravitational_potential_energy,
    compute_inverse_dynamics,
    compute_kinetic_energy,
    simulate_robot,
)
from skelarm.kinematics import compute_forward_kinematics, compute_inverse_kinematics
from skelarm.mpc import JointSpaceMPC
from skelarm.pick_place_3d import (
    PickPlacePath,
    build_joint_controller,
    build_pick_place_path,
)
from skelarm.recording import StateLog
from skelarm.skeleton import LinkProp, Skeleton
from skelarm.trajectory import Trajectory
from tools.pick_place_3d import PickPlace3DWindow, write_run_artifacts

if TYPE_CHECKING:
    from collections.abc import Callable, Iterable, Sequence

    from matplotlib.axes import Axes
    from numpy.typing import ArrayLike, NDArray

    from skelarm.control import Controller, JointReference

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parents[1]
GRAVITY = np.array([0.0, -9.81], dtype=np.float64)
DT = 0.01
_DISTURBANCE_START_S = 1.2
_DISTURBANCE_END_S = 1.5
_DISTURBANCE_FORCE_N = 4.0
_MAX_GUI_SECONDS = 120.0
_MOVING_STAGE_FRAME = 10
_APPROACH_STAGE_FRAME = 30
ARM_PROPERTIES = (
    LinkProp(1.0, 1.0, 0.1, 0.5, 0.0, -np.pi, np.pi),
    LinkProp(0.8, 0.8, 0.05, 0.4, 0.0, -np.pi, np.pi),
)

DIRECTORIES = (
    "configurations",
    "01_kinematics/forward_kinematics",
    "01_kinematics/inverse_kinematics",
    "01_kinematics/workspace",
    "01_kinematics/joint_configurations",
    "01_kinematics/plots",
    "01_kinematics/data",
    "02_gravity_enabled_dynamics/joint_motion",
    "02_gravity_enabled_dynamics/gravity_torque",
    "02_gravity_enabled_dynamics/energy_analysis",
    "02_gravity_enabled_dynamics/gravity_comparison",
    "02_gravity_enabled_dynamics/plots",
    "02_gravity_enabled_dynamics/data",
    "03_controller_comparison/pd",
    "03_controller_comparison/inverse_dynamics_feedforward_pd",
    "03_controller_comparison/computed_torque",
    "03_controller_comparison/mpc",
    "03_controller_comparison/comparison",
    "03_controller_comparison/plots",
    "03_controller_comparison/data",
    "04_trajectory_tracking/straight_line",
    "04_trajectory_tracking/circular",
    "04_trajectory_tracking/figure_eight",
    "04_trajectory_tracking/plots",
    "04_trajectory_tracking/data",
    "05_pick_and_place_3d/screenshots",
    "05_pick_and_place_3d/videos",
    "05_pick_and_place_3d/trajectory",
    "05_pick_and_place_3d/data",
    "05_pick_and_place_3d/analysis",
    "06_mpc_disturbance_response/nominal",
    "06_mpc_disturbance_response/disturbed",
    "06_mpc_disturbance_response/comparison",
    "06_mpc_disturbance_response/plots",
    "06_mpc_disturbance_response/data",
    "07_reproducibility/simulation_logs",
    "07_reproducibility/replay",
    "07_reproducibility/exported_videos",
    "07_reproducibility/run_metadata",
    "07_reproducibility/experiment_summary",
)

plt.rcParams.update(
    {
        "font.size": 10,
        "axes.titlesize": 13,
        "axes.labelsize": 11,
        "legend.fontsize": 9,
        "figure.figsize": (8.5, 5.2),
        "axes.grid": True,
        "grid.alpha": 0.25,
    }
)


class TimedMPC(JointSpaceMPC):
    """MPC controller that records measured time spent in each optimization call."""

    def __init__(
        self,
        reference: JointReference,
        *,
        horizon: int,
        dt: float,
        q_weight: float = 10.0,
        dq_weight: float = 1.0,
        tau_weight: float = 1e-3,
        terminal_weight: float = 50.0,
        tau_max: float | None = None,
        limit_weight: float = 0.0,
        max_iter: int = 20,
        grav_vec: ArrayLike | None = None,
    ) -> None:
        """Store MPC settings and initialize the per-call timer."""
        super().__init__(
            reference,
            horizon=horizon,
            dt=dt,
            q_weight=q_weight,
            dq_weight=dq_weight,
            tau_weight=tau_weight,
            terminal_weight=terminal_weight,
            tau_max=tau_max,
            limit_weight=limit_weight,
            max_iter=max_iter,
            grav_vec=grav_vec,
        )
        self.call_seconds: list[float] = []

    def control(self, t: float, skeleton: Skeleton) -> NDArray[np.float64]:
        """Measure and return one optimizer-generated torque command."""
        start = time.perf_counter()
        result = super().control(t, skeleton)
        self.call_seconds.append(time.perf_counter() - start)
        return result


def arm(q: Sequence[float] = (0.35, 0.8), dq: Sequence[float] = (0.0, 0.0)) -> Skeleton:
    """Create the illustrative two-link model and initialize its state."""
    model = Skeleton(list(ARM_PROPERTIES))
    model.set_state(q=np.asarray(q, dtype=np.float64), dq=np.asarray(dq, dtype=np.float64))
    return model


def endpoint(model: Skeleton, q: NDArray[np.float64]) -> NDArray[np.float64]:
    """Return endpoint position for a joint configuration without mutating model."""
    copy = model.clone()
    copy.q = q
    tip = copy.links[-1]
    return np.array([tip.xe, tip.ye], dtype=np.float64)


def save_csv(path: Path, columns: dict[str, NDArray[Any] | Sequence[Any]]) -> None:
    """Write finite numeric columns to CSV and reject malformed experiment output."""
    arrays = {name: np.asarray(values) for name, values in columns.items()}
    lengths = {len(values) for values in arrays.values()}
    if len(lengths) != 1:
        msg = f"CSV columns have mismatched lengths for {path}"
        raise ValueError(msg)
    for name, values in arrays.items():
        if np.issubdtype(values.dtype, np.number) and not np.all(np.isfinite(values)):
            msg = f"CSV column {name!r} contains non-finite values in {path}"
            raise ValueError(msg)
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(arrays)
        writer.writerows(zip(*(arrays[name] for name in arrays), strict=True))


def save_figure(figure: plt.Figure, path: Path) -> None:
    """Save a presentation-sized PNG and close its figure."""
    figure.tight_layout()
    figure.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(figure)


def log_from_arrays(
    model: Skeleton,
    times: NDArray[np.float64],
    q: NDArray[np.float64],
    dq: NDArray[np.float64],
    tau: NDArray[np.float64],
    *,
    producer: str,
    extra: dict[str, Any],
    channels: dict[str, NDArray[np.float64]] | None = None,
) -> StateLog:
    """Create a replayable state log from sampled simulation arrays."""
    log = StateLog(model, producer=producer, extra=extra)
    for index, timestamp in enumerate(times):
        log.record(
            float(timestamp),
            q=q[index],
            dq=dq[index],
            tau=tau[index],
            **{name: values[index] for name, values in (channels or {}).items()},
        )
    return log


def plot_arm(axis: Axes, model: Skeleton, q: NDArray[np.float64], title: str) -> None:
    """Draw a planar arm configuration."""
    current = model.clone()
    current.q = q
    xs = [0.0, *(link.xe for link in current.links[1:])]
    ys = [0.0, *(link.ye for link in current.links[1:])]
    axis.plot(xs, ys, "-o", linewidth=2.2, markersize=5)
    axis.set(title=title, xlabel="X (m)", ylabel="Y (m)", xlim=(-1.9, 1.9), ylim=(-1.9, 1.9))
    axis.set_aspect("equal", adjustable="box")
    axis.grid(alpha=0.25)


def make_kinematics() -> dict[str, float]:
    """Generate FK, IK, workspace, and configuration data."""
    folder = OUT / "01_kinematics"
    model = arm()
    configurations = np.array(
        [[0.0, 0.0], [0.45, 0.65], [-0.75, 0.9], [1.0, -0.55], [-1.15, -0.7]],
        dtype=np.float64,
    )
    positions = np.array([endpoint(model, q) for q in configurations])
    save_csv(
        folder / "data" / "forward_kinematics.csv",
        {
            "q1_rad": configurations[:, 0],
            "q2_rad": configurations[:, 1],
            "x_m": positions[:, 0],
            "y_m": positions[:, 1],
        },
    )
    save_csv(
        folder / "data" / "joint_configurations.csv",
        {
            "configuration": np.arange(1, len(configurations) + 1),
            "q1_rad": configurations[:, 0],
            "q2_rad": configurations[:, 1],
        },
    )
    figure, axes = plt.subplots(2, 3, figsize=(12, 8))
    for index, axis in enumerate(axes.flat[: len(configurations)]):
        plot_arm(axis, model, configurations[index], f"Configuration {index + 1}")
    axes.flat[-1].axis("off")
    save_figure(figure, folder / "plots" / "five_configurations.png")

    target_configurations = configurations[1:]
    targets = np.array([endpoint(model, q) for q in target_configurations])
    ik_rows: list[tuple[float, ...]] = []
    solved_q: list[NDArray[np.float64]] = []
    for target, known_q in zip(targets, target_configurations, strict=True):
        result = compute_inverse_kinematics(model, target, q0=known_q + np.array([0.04, -0.03]))
        solved_q.append(result.q.copy())
        ik_rows.append(
            (
                float(target[0]),
                float(target[1]),
                float(result.q[0]),
                float(result.q[1]),
                result.residual_norm,
                float(result.iterations),
                float(result.success),
            )
        )
    ik_data = np.asarray(ik_rows, dtype=np.float64)
    save_csv(
        folder / "data" / "inverse_kinematics.csv",
        {
            "target_x_m": ik_data[:, 0],
            "target_y_m": ik_data[:, 1],
            "q1_rad": ik_data[:, 2],
            "q2_rad": ik_data[:, 3],
            "position_error_m": ik_data[:, 4],
            "iterations": ik_data[:, 5],
            "converged": ik_data[:, 6],
        },
    )
    figure, axis = plt.subplots()
    axis.bar(np.arange(1, len(ik_data) + 1), ik_data[:, 4] * 1e6)
    axis.set(title="Inverse-Kinematics Position Residual", xlabel="Target", ylabel="Residual (µm)")
    save_figure(figure, folder / "plots" / "ik_position_error.png")
    figure, axes = plt.subplots(2, 2, figsize=(10, 8))
    for index, (axis, config) in enumerate(zip(axes.flat, solved_q, strict=True)):
        plot_arm(axis, model, config, f"IK target {index + 1}")
    save_figure(figure, folder / "plots" / "ik_solutions.png")

    q1 = np.linspace(-np.pi, np.pi, 81)
    q2 = np.linspace(-np.pi, np.pi, 81)
    samples = np.array([endpoint(model, np.array([a, b])) for a in q1 for b in q2])
    save_csv(folder / "data" / "workspace_samples.csv", {"x_m": samples[:, 0], "y_m": samples[:, 1]})
    figure, axis = plt.subplots()
    axis.scatter(samples[:, 0], samples[:, 1], s=2, alpha=0.25, rasterized=True)
    axis.set(title="Sampled Reachable Workspace (6,561 Configurations)", xlabel="X (m)", ylabel="Y (m)")
    axis.set_aspect("equal", adjustable="box")
    save_figure(figure, folder / "plots" / "sampled_workspace.png")
    return {
        "forward_configurations": float(len(configurations)),
        "inverse_targets": float(len(targets)),
        "max_ik_residual_m": float(np.max(ik_data[:, 4])),
        "successful_ik_targets": float(np.sum(ik_data[:, 6])),
        "sampled_workspace_points": float(len(samples)),
    }


def gravity_channels(
    model: Skeleton,
    times: NDArray[np.float64],
    q: NDArray[np.float64],
    dq: NDArray[np.float64],
    grav_vec: NDArray[np.float64],
) -> dict[str, NDArray[np.float64]]:
    """Evaluate acceleration, gravity torque, and energy along a sampled motion."""
    ddq = np.empty_like(q)
    gravity_torque = np.empty_like(q)
    kinetic = np.empty(len(times), dtype=np.float64)
    potential = np.empty(len(times), dtype=np.float64)
    for index in range(len(times)):
        state = model.clone()
        state.set_state(q=q[index], dq=dq[index])
        compute_forward_kinematics(state)
        ddq[index] = compute_forward_dynamics(state, np.zeros(model.num_joints), grav_vec=grav_vec)
        kinetic[index] = compute_kinetic_energy(state)
        potential[index] = compute_gravitational_potential_energy(state, grav_vec=grav_vec)
        static_state = model.clone()
        static_state.set_state(q=q[index], dq=np.zeros(model.num_joints), ddq=np.zeros(model.num_joints))
        compute_inverse_dynamics(static_state, grav_vec=grav_vec)
        gravity_torque[index] = static_state.tau
    return {
        "ddq": ddq,
        "gravity_torque": gravity_torque,
        "kinetic": kinetic,
        "potential": potential,
        "mechanical": kinetic + potential,
    }


def make_gravity_dynamics(log_paths: list[Path]) -> dict[str, Any]:
    """Generate unforced gravity/no-gravity comparison and holding torque results."""
    folder = OUT / "02_gravity_enabled_dynamics"
    model = arm((0.6, 0.8))
    duration = 0.5
    zero = np.zeros(2, dtype=np.float64)
    results: dict[str, dict[str, NDArray[np.float64]]] = {}
    for label, gravity in (("gravity_free", zero), ("gravity_enabled", GRAVITY)):
        times, q, dq = simulate_robot(
            model,
            (0.0, duration),
            lambda _t, _model: np.zeros(2),
            grav_vec=gravity,
            dt=DT,
            rtol=1e-9,
            atol=1e-11,
        )
        channels = gravity_channels(model, times, q, dq, gravity)
        tau = np.zeros_like(q)
        results[label] = {"time": times, "q": q, "dq": dq, "tau": tau, **channels}
        save_csv(
            folder / "data" / f"{label}.csv",
            {
                "time_s": times,
                "q1_rad": q[:, 0],
                "q2_rad": q[:, 1],
                "dq1_rad_s": dq[:, 0],
                "dq2_rad_s": dq[:, 1],
                "ddq1_rad_s2": channels["ddq"][:, 0],
                "ddq2_rad_s2": channels["ddq"][:, 1],
                "tau1_Nm": tau[:, 0],
                "tau2_Nm": tau[:, 1],
                "gravity_tau1_Nm": channels["gravity_torque"][:, 0],
                "gravity_tau2_Nm": channels["gravity_torque"][:, 1],
                "kinetic_J": channels["kinetic"],
                "potential_J": channels["potential"],
                "mechanical_J": channels["mechanical"],
            },
        )
        log = log_from_arrays(
            model,
            times,
            q,
            dq,
            tau,
            producer="gravity_comparison",
            extra={"gravity_enabled": label == "gravity_enabled", "grav_vec": gravity.tolist(), "dt": DT},
            channels={
                "ddq": channels["ddq"],
                "gravity_tau": channels["gravity_torque"],
                "kinetic_energy": channels["kinetic"],
                "potential_energy": channels["potential"],
                "mechanical_energy": channels["mechanical"],
            },
        )
        log_path = OUT / "07_reproducibility" / "simulation_logs" / f"{label}.sklog.npz"
        log.save(log_path)
        log_paths.append(log_path)

    charts = (
        ("q", "Joint Position", "Angle (rad)"),
        ("dq", "Joint Velocity", "Angular velocity (rad/s)"),
        ("ddq", "Joint Acceleration", "Angular acceleration (rad/s²)"),
        ("tau", "Applied Torque", "Torque (N·m)"),
        ("gravity_torque", "Static Gravity Torque", "Torque (N·m)"),
    )
    for key, title, ylabel in charts:
        figure, axis = plt.subplots()
        for label, result in results.items():
            values = result[key]
            for joint in range(2):
                axis.plot(
                    result["time"],
                    values[:, joint],
                    label=f"{label.replace('_', ' ')} J{joint + 1}",
                    linewidth=1.5,
                )
        axis.set(title=title, xlabel="Time (s)", ylabel=ylabel)
        axis.legend(ncol=2)
        save_figure(figure, folder / "plots" / f"{key}.png")
    for key in ("kinetic", "potential", "mechanical"):
        figure, axis = plt.subplots()
        for label, result in results.items():
            axis.plot(result["time"], result[key], label=label.replace("_", " "))
        axis.set(title=f"{key.title()} Energy", xlabel="Time (s)", ylabel="Energy (J)")
        axis.legend()
        save_figure(figure, folder / "plots" / f"{key}_energy.png")

    configurations = np.array([[0.0, 0.0], [0.6, 0.8], [-0.7, 1.0], [1.0, -0.6]], dtype=np.float64)
    holding_rows = []
    for config in configurations:
        zero_state, gravity_state = model.clone(), model.clone()
        for state in (zero_state, gravity_state):
            state.set_state(q=config, dq=np.zeros(2), ddq=np.zeros(2))
        compute_inverse_dynamics(zero_state, grav_vec=zero)
        compute_inverse_dynamics(gravity_state, grav_vec=GRAVITY)
        holding_rows.append([*config, *zero_state.tau, *gravity_state.tau])
    holding = np.asarray(holding_rows)
    save_csv(
        folder / "data" / "static_holding_torques.csv",
        {
            "q1_rad": holding[:, 0],
            "q2_rad": holding[:, 1],
            "zero_g_tau1_Nm": holding[:, 2],
            "zero_g_tau2_Nm": holding[:, 3],
            "gravity_tau1_Nm": holding[:, 4],
            "gravity_tau2_Nm": holding[:, 5],
        },
    )
    return {
        "samples": len(results["gravity_enabled"]["time"]),
        "duration_s": duration,
        "gravity_vs_zero_max_q_difference_rad": float(
            np.max(np.abs(results["gravity_enabled"]["q"] - results["gravity_free"]["q"]))
        ),
        "gravity_energy_range_J": float(np.ptp(results["gravity_enabled"]["mechanical"])),
        "zero_gravity_energy_range_J": float(np.ptp(results["gravity_free"]["mechanical"])),
        "static_holding_rows": len(holding),
    }


def controller_metrics(
    log: StateLog, model: Skeleton, wall_seconds: float, mpc: TimedMPC | None = None
) -> dict[str, float]:
    """Compute tracking, torque, and timing measures from a recorded run."""
    q, q_ref, tau = log.channel("q"), log.channel("q_ref"), log.channel("tau")
    error = q_ref - q
    absolute = np.abs(error)
    threshold = max(0.02, 0.02 * float(np.max(np.abs(q_ref[-1] - q_ref[0]))))
    settling = next(
        (float(log.times[index]) for index in range(len(log)) if np.all(np.max(absolute[index:], axis=0) <= threshold)),
        -1.0,
    )
    actual_xy = np.array([endpoint(model, pose) for pose in q])
    reference_xy = np.array([endpoint(model, pose) for pose in q_ref])
    return {
        "joint_rmse_rad": float(np.sqrt(np.mean(error**2))),
        "joint_max_abs_error_rad": float(np.max(absolute)),
        "joint_mean_abs_error_rad": float(np.mean(absolute)),
        "settling_time_s": settling,
        "overshoot_rad": float(np.max(np.maximum(0.0, np.sign(q_ref[-1] - q_ref[0]) * (q - q_ref[-1])))),
        "peak_torque_Nm": float(np.max(np.abs(tau))),
        "integrated_squared_error_rad2_s": float(np.trapezoid(np.sum(error**2, axis=1), log.times)),
        "endpoint_rmse_m": float(np.sqrt(np.mean(np.sum((reference_xy - actual_xy) ** 2, axis=1)))),
        "wall_runtime_s": wall_seconds,
        "mpc_mean_call_ms": 1000.0 * float(np.mean(mpc.call_seconds)) if mpc and mpc.call_seconds else 0.0,
    }


def make_controller_comparison(log_paths: list[Path]) -> dict[str, dict[str, float]]:
    """Compare PD variants, computed torque, and gravity-aware MPC."""
    folder = OUT / "03_controller_comparison"
    initial = np.array([0.35, 0.8])
    target = np.array([0.8, 0.45])
    duration = 2.5
    dt = 0.02
    reference = Trajectory(initial, target, duration, "minimum_jerk")
    model = arm(initial)
    controllers: dict[str, Controller] = {
        "pd": JointPD(reference, kp=15.0, kd=7.0),
        "inverse_dynamics_feedforward_pd": InverseDynamicsFeedforwardPD(reference, kp=15.0, kd=7.0, grav_vec=GRAVITY),
        "computed_torque": ComputedTorque(reference, kp=15.0, kd=7.0, grav_vec=GRAVITY),
    }
    mpc = TimedMPC(reference, horizon=3, dt=dt, max_iter=10, grav_vec=GRAVITY)
    controllers["mpc"] = mpc
    result_metrics: dict[str, dict[str, float]] = {}
    logs: dict[str, StateLog] = {}
    for name, controller in controllers.items():
        start = time.perf_counter()
        log = simulate_controlled(model, controller, duration=duration, dt=dt, grav_vec=GRAVITY)
        elapsed = time.perf_counter() - start
        logs[name] = log
        log_path = OUT / "07_reproducibility" / "simulation_logs" / f"controller_{name}.sklog.npz"
        log.save(log_path)
        log_paths.append(log_path)
        result_metrics[name] = controller_metrics(log, model, elapsed, mpc if name == "mpc" else None)
        log_path_in_experiment = folder / name / f"{name}.sklog.npz"
        shutil.copy2(log_path, log_path_in_experiment)
    save_csv(
        folder / "data" / "controller_metrics.csv",
        {
            "controller": list(result_metrics),
            **{key: [item[key] for item in result_metrics.values()] for key in next(iter(result_metrics.values()))},
        },
    )
    colors = {
        "pd": "tab:blue",
        "inverse_dynamics_feedforward_pd": "tab:red",
        "computed_torque": "tab:orange",
        "mpc": "tab:green",
    }
    figure, axes = plt.subplots(2, 1, sharex=True, figsize=(9, 7))
    for name, log in logs.items():
        axes[0].plot(log.times, log.channel("q")[:, 0], label=f"{name} J1", color=colors[name])
        axes[1].plot(log.times, log.channel("q")[:, 1], label=f"{name} J2", color=colors[name])
    axes[0].axhline(target[0], color="black", linestyle="--", label="reference")
    axes[1].axhline(target[1], color="black", linestyle="--")
    for axis in axes:
        axis.set_ylabel("Angle (rad)")
        axis.legend(ncol=2)
    axes[1].set_xlabel("Time (s)")
    axes[0].set_title("Controller Joint-Position Tracking")
    save_figure(figure, folder / "plots" / "joint_tracking.png")

    figure, axis = plt.subplots()
    for name, log in logs.items():
        axis.plot(log.times, np.linalg.norm(log.channel("error"), axis=1), label=name.replace("_", " "))
    axis.set(title="Joint Tracking Error", xlabel="Time (s)", ylabel="Error norm (rad)")
    axis.legend()
    save_figure(figure, folder / "plots" / "tracking_error.png")
    figure, axis = plt.subplots()
    for name, log in logs.items():
        axis.plot(log.times, np.linalg.norm(log.channel("tau"), axis=1), label=name.replace("_", " "))
    axis.set(title="Applied Torque Norm", xlabel="Time (s)", ylabel="Torque norm (N·m)")
    axis.legend()
    save_figure(figure, folder / "plots" / "torque_comparison.png")
    figure, axis = plt.subplots()
    labels = list(result_metrics)
    metric_names = ("joint_rmse_rad", "peak_torque_Nm", "wall_runtime_s")
    x = np.arange(len(labels))
    width = 0.25
    for index, metric in enumerate(metric_names):
        values = np.array([result_metrics[label][metric] for label in labels])
        scale = np.max(values) if np.max(values) > 0 else 1.0
        axis.bar(x + (index - 1) * width, values / scale, width, label=f"{metric} (normalized)")
    axis.set(
        title="Controller Metrics (Each Metric Normalized Separately)",
        xticks=x,
        xticklabels=labels,
        ylabel="Normalized value",
    )
    axis.legend()
    save_figure(figure, folder / "plots" / "metrics.png")
    return result_metrics


def make_trajectory_tracking(log_paths: list[Path]) -> dict[str, dict[str, float]]:
    """Track straight, circular, and figure-eight task-space references under gravity."""
    folder = OUT / "04_trajectory_tracking"
    duration = 2.5
    dt = DT
    references: dict[str, Any] = {
        "straight_line": Trajectory([0.72, 0.45], [0.95, 0.62], duration, "minimum_jerk"),
        "circular": PeriodicTaskReference(
            build_curve("circle", {"center": [0.83, 0.48], "radius": 0.14}),
            period=duration,
            duration=duration,
        ),
        "figure_eight": PeriodicTaskReference(
            build_curve("vertical_lemniscate", {"center": [0.83, 0.48], "a": 0.16, "b": 0.20}),
            period=duration,
            duration=duration,
        ),
    }
    metrics: dict[str, dict[str, float]] = {}
    for name, task_reference in references.items():
        seed = arm()
        start_position = task_reference.sample(0.0)[0]
        start_solution = compute_inverse_kinematics(seed, start_position, q0=seed.q)
        seed.q = start_solution.q
        joint_reference = ik_joint_reference(seed, task_reference, dt=dt)
        controller = ComputedTorque(joint_reference, kp=180.0, kd=28.0, grav_vec=GRAVITY)
        log = simulate_controlled(seed, controller, duration=duration, dt=dt, grav_vec=GRAVITY)
        log_path = OUT / "07_reproducibility" / "simulation_logs" / f"trajectory_{name}.sklog.npz"
        log.save(log_path)
        log_paths.append(log_path)
        q_actual, q_ref = log.channel("q"), log.channel("q_ref")
        actual_xy = np.array([endpoint(seed, pose) for pose in q_actual])
        reference_xy = np.array([task_reference.sample(float(t))[0] for t in log.times])
        path_error = np.linalg.norm(actual_xy - reference_xy, axis=1)
        dq = log.channel("dq")
        tau = log.channel("tau")
        metrics[name] = {
            "endpoint_rmse_m": float(np.sqrt(np.mean(path_error**2))),
            "endpoint_max_error_m": float(np.max(path_error)),
            "endpoint_mean_error_m": float(np.mean(path_error)),
            "duration_s": float(log.times[-1]),
            "peak_torque_Nm": float(np.max(np.abs(tau))),
            "max_joint_speed_rad_s": float(np.max(np.abs(dq))),
        }
        save_csv(
            folder / "data" / f"{name}.csv",
            {
                "time_s": log.times,
                "desired_x_m": reference_xy[:, 0],
                "desired_y_m": reference_xy[:, 1],
                "actual_x_m": actual_xy[:, 0],
                "actual_y_m": actual_xy[:, 1],
                "endpoint_error_m": path_error,
                "q1_rad": q_actual[:, 0],
                "q2_rad": q_actual[:, 1],
                "q1_ref_rad": q_ref[:, 0],
                "q2_ref_rad": q_ref[:, 1],
                "dq1_rad_s": dq[:, 0],
                "dq2_rad_s": dq[:, 1],
                "tau1_Nm": tau[:, 0],
                "tau2_Nm": tau[:, 1],
            },
        )
        shutil.copy2(log_path, folder / name / log_path.name)
        figure, axis = plt.subplots()
        axis.plot(reference_xy[:, 0], reference_xy[:, 1], "--", label="desired", linewidth=1.8)
        axis.plot(actual_xy[:, 0], actual_xy[:, 1], label="actual", linewidth=1.6)
        axis.set(title=f"{name.replace('_', ' ').title()} Tracking", xlabel="X (m)", ylabel="Y (m)")
        axis.set_aspect("equal", adjustable="box")
        axis.legend()
        save_figure(figure, folder / "plots" / f"{name}_path.png")
        figure, axis = plt.subplots()
        axis.plot(log.times, path_error)
        axis.set(title=f"{name.replace('_', ' ').title()} Endpoint Error", xlabel="Time (s)", ylabel="Error (m)")
        save_figure(figure, folder / "plots" / f"{name}_error.png")
        for channel, title, unit in (
            ("q", "Joint Position", "Angle (rad)"),
            ("dq", "Joint Velocity", "Angular velocity (rad/s)"),
            ("tau", "Applied Torque", "Torque (N·m)"),
        ):
            figure, axis = plt.subplots()
            values = log.channel(channel)
            axis.plot(log.times, values[:, 0], label="Joint 1")
            axis.plot(log.times, values[:, 1], label="Joint 2")
            axis.set(title=f"{name.replace('_', ' ').title()} — {title}", xlabel="Time (s)", ylabel=unit)
            axis.legend()
            save_figure(figure, folder / "plots" / f"{name}_{channel}.png")
    return metrics


def make_disturbance_response(log_paths: list[Path]) -> dict[str, dict[str, float]]:
    """Compare nominal MPC, tip-force-disturbed MPC, and disturbed plain PD."""
    folder = OUT / "06_mpc_disturbance_response"
    initial = np.array([0.35, 0.8])
    target = np.array([0.8, 0.45])
    duration = 3.0
    dt = 0.03
    reference = Trajectory(initial, target, duration, "minimum_jerk")
    model = arm(initial)

    def force(t: float, _state: Skeleton) -> NDArray[np.float64]:
        """Apply the configured horizontal tip force only during its time window."""
        if _DISTURBANCE_START_S <= t < _DISTURBANCE_END_S:
            return np.array([_DISTURBANCE_FORCE_N, 0.0])
        return np.zeros(2)

    cases: dict[str, Controller] = {
        "nominal_mpc": JointSpaceMPC(reference, horizon=3, dt=dt, max_iter=8, grav_vec=GRAVITY),
        "disturbed_mpc": JointSpaceMPC(reference, horizon=3, dt=dt, max_iter=8, grav_vec=GRAVITY),
        "disturbed_pd": JointPD(reference, kp=15.0, kd=7.0),
    }
    logs: dict[str, StateLog] = {}
    metrics: dict[str, dict[str, float]] = {}
    for name, controller in cases.items():
        external = force if name.startswith("disturbed") else None
        start = time.perf_counter()
        log = simulate_controlled(
            model, controller, duration=duration, dt=dt, grav_vec=GRAVITY, external_force=external
        )
        elapsed = time.perf_counter() - start
        logs[name] = log
        metrics[name] = controller_metrics(log, model, elapsed)
        log_path = OUT / "07_reproducibility" / "simulation_logs" / f"disturbance_{name}.sklog.npz"
        log.save(log_path)
        log_paths.append(log_path)
        subdir = "nominal" if name == "nominal_mpc" else "disturbed"
        shutil.copy2(log_path, folder / subdir / log_path.name)
    save_csv(
        folder / "data" / "disturbance_metrics.csv",
        {
            "case": list(metrics),
            **{key: [value[key] for value in metrics.values()] for key in next(iter(metrics.values()))},
        },
    )
    figure, axes = plt.subplots(2, 1, sharex=True, figsize=(9, 7))
    for name, log in logs.items():
        axes[0].plot(log.times, log.channel("q")[:, 0], label=name.replace("_", " "))
        axes[1].plot(log.times, np.linalg.norm(log.channel("error"), axis=1), label=name.replace("_", " "))
    axes[0].axvspan(
        _DISTURBANCE_START_S,
        _DISTURBANCE_END_S,
        alpha=0.15,
        color="red",
        label=f"{_DISTURBANCE_FORCE_N:g} N tip force",
    )
    axes[0].set_ylabel("Joint 1 (rad)")
    axes[1].set(xlabel="Time (s)", ylabel="Joint error norm (rad)")
    axes[0].set_title("MPC and PD Response to a Reproducible Tip Disturbance")
    for axis in axes:
        axis.legend()
    save_figure(figure, folder / "plots" / "tracking_response.png")
    figure, axis = plt.subplots()
    axis.plot(logs["disturbed_mpc"].times, logs["disturbed_mpc"].channel("ext_force")[:, 0], label="Fx")
    axis.plot(logs["disturbed_mpc"].times, logs["disturbed_mpc"].channel("ext_force")[:, 1], label="Fy")
    axis.set(title="Applied External Tip Force", xlabel="Time (s)", ylabel="Force (N)")
    axis.legend()
    save_figure(figure, folder / "plots" / "disturbance_input.png")
    return metrics


def save_3d_stage_screenshots(
    reference_index: int,
    grasp_index: int,
    *,
    grasped: bool,
    placed: bool,
    screenshot: Callable[[str], None],
) -> None:
    """Capture a stage screenshot when the run reaches its corresponding phase."""
    if reference_index >= _MOVING_STAGE_FRAME:
        screenshot("02_moving_to_object")
    if reference_index >= _APPROACH_STAGE_FRAME:
        screenshot("03_approach")
    if reference_index == grasp_index and not grasped:
        screenshot("04_alignment")
    if grasped:
        screenshot("05_gripper_closure")
    if reference_index >= grasp_index + 15 and grasped:
        screenshot("06_transfer")
    if placed:
        screenshot("07_release")


def capture_3d_stages(window: PickPlace3DWindow, path: PickPlacePath, folder: Path, app: QApplication) -> set[str]:
    """Capture major stages while the existing demo advances its reference state."""
    captured: set[str] = set()

    def screenshot(name: str) -> None:
        if name not in captured:
            window.grab().save(str(folder / "screenshots" / f"{name}.png"))
            captured.add(name)

    screenshot("01_initial")
    started = time.monotonic()

    def drive() -> None:
        history = window.run_history
        reference = np.asarray(history[-1]["reference_angles_rad"], dtype=np.float64)
        reference_index = int(np.argmin(np.max(np.abs(path.joint_angles - reference), axis=1)))
        grasped = bool(history[-1]["grasped"])
        save_3d_stage_screenshots(
            reference_index,
            path.grasp_index,
            grasped=grasped,
            placed=window.placed,
            screenshot=screenshot,
        )
        if window.completed or time.monotonic() - started > _MAX_GUI_SECONDS:
            app.quit()
            return
        QTimer.singleShot(100, drive)

    QTimer.singleShot(100, drive)
    app.exec()
    return captured


def make_3d_demo() -> dict[str, Any]:
    """Run the existing 3D Qt demo offscreen and save its actual stages and history."""
    folder = OUT / "05_pick_and_place_3d"
    object_position = np.array([1.45, 0.2, 0.5], dtype=np.float64)
    destination = np.array([0.8, 1.1, 0.7], dtype=np.float64)
    path = build_pick_place_path(object_position, destination, frames_per_leg=40)
    app = QApplication.instance() or QApplication([])
    video_path = folder / "videos" / "pick_place_demo.mp4"
    window = PickPlace3DWindow(
        path,
        object_position,
        destination,
        build_joint_controller("computed-torque"),
        video_path=video_path,
    )
    window.show()
    app.processEvents()
    window.record_initial_video_frame()
    captured = capture_3d_stages(window, path, folder, app)
    window.finish_video()
    data_directory = folder / "data"
    write_run_artifacts(
        data_directory,
        history=window.run_history,
        object_position=object_position,
        destination=destination,
        controller_name="computed-torque",
        complete=window.completed,
        grasped=window.was_grasped,
        placed=window.placed,
        scene_figure=window.scene_figure,
    )
    shutil.copy2(data_directory / "trajectory.csv", folder / "trajectory" / "joint_object_history.csv")
    shutil.copy2(video_path, OUT / "07_reproducibility" / "exported_videos" / video_path.name)
    result = json.loads((data_directory / "results.json").read_text(encoding="utf-8"))
    result["return_home_supported"] = False
    result["return_home_note"] = "The existing path ends at placement; it has no return-home segment."
    result["physical_contact_model"] = False
    (folder / "analysis" / "summary.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    result["screenshots"] = sorted(captured)
    return result


def write_manifest(log_paths: Iterable[Path], summaries: dict[str, Any]) -> None:
    """Write environment, provenance, parameters, and generated-file manifest."""
    packages: dict[str, str] = {}
    for name in ("numpy", "scipy", "matplotlib", "imageio", "PyQt6", "skelarm"):
        try:
            packages[name] = version(name)
        except PackageNotFoundError:
            packages[name] = "not installed as a package"
    generated_files = sorted(
        str(path.relative_to(OUT))
        for path in OUT.rglob("*")
        if path.is_file() and "__pycache__" not in path.parts and path.suffix != ".pyc"
    )
    for expected in ("README.md", "07_reproducibility/run_metadata/manifest.json"):
        if expected not in generated_files:
            generated_files.append(expected)
    manifest = {
        "experiment_id": "skelarm-gravity-presentation-2026-11-11",
        "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "python": sys.version,
        "platform": platform.platform(),
        "execution_status": "completed",
        "repository_commit": None,
        "repository_commit_note": "Unavailable: this workspace has no Git metadata.",
        "robot_parameters": {
            "links": [
                {"length_m": prop.length, "mass_kg": prop.m, "inertia_kg_m2": prop.i, "com_m": [prop.rgx, prop.rgy]}
                for prop in ARM_PROPERTIES
            ],
            "parameter_status": "Illustrative assumptions; not CAD-calibrated.",
        },
        "gravity": {"enabled": True, "magnitude_m_s2": 9.81, "direction": [0.0, -1.0]},
        "time_step_s": {
            "gravity_dynamics": DT,
            "controller_comparison": 0.02,
            "trajectory_tracking": DT,
            "mpc_disturbance": 0.03,
            "pick_place_3d": None,
        },
        "random_seed": None,
        "packages": packages,
        "initial_conditions": {
            "gravity_dynamics_q_rad": [0.6, 0.8],
            "controller_comparison_q_rad": [0.35, 0.8],
            "mpc_disturbance_q_rad": [0.35, 0.8],
            "trajectory_tracking": "Each trajectory starts from IK for its first task-space point.",
            "pick_place_3d_object_position_m": [1.45, 0.2, 0.5],
            "pick_place_3d_destination_m": [0.8, 1.1, 0.7],
        },
        "experiment_settings": {
            "kinematics": {
                "status": "completed",
                "output_files": ["01_kinematics/"],
                "forward_configurations": 5,
                "inverse_targets": 4,
                "workspace_samples": 6561,
            },
            "gravity_dynamics": {
                "status": "completed",
                "gravity_vectors_m_s2": {"enabled": [0.0, -9.81], "disabled": [0.0, 0.0]},
                "duration_s": 0.5,
                "dt_s": DT,
                "applied_torque_Nm": [0.0, 0.0],
                "output_files": ["02_gravity_enabled_dynamics/"],
            },
            "controller_comparison": {
                "status": "completed",
                "controllers": [
                    "uncompensated joint PD",
                    "inverse-dynamics feedforward PD with gravity",
                    "computed torque with gravity",
                    "MPC with gravity",
                ],
                "pd_gains": {"kp": 15.0, "kd": 7.0},
                "mpc": {"horizon": 3, "max_iter": 10, "dt_s": 0.02},
                "reference": "minimum-jerk joint trajectory",
                "duration_s": 2.5,
                "dt_s": 0.02,
                "output_files": ["03_controller_comparison/"],
            },
            "trajectory_tracking": {
                "status": "completed",
                "controller": "computed torque with gravity",
                "duration_s": 2.5,
                "dt_s": DT,
                "curves": ["straight line", "circle", "vertical lemniscate"],
                "output_files": ["04_trajectory_tracking/"],
            },
            "pick_place_3d": {
                "status": "completed",
                "controller": "computed torque",
                "frames_per_leg": 40,
                "physical_contact_model": False,
                "return_home_supported": False,
                "output_files": ["05_pick_and_place_3d/"],
            },
            "mpc_disturbance": {
                "status": "completed",
                "controllers": ["MPC", "uncompensated PD"],
                "pd_gains": {"kp": 15.0, "kd": 7.0},
                "mpc": {"horizon": 3, "max_iter": 8, "dt_s": 0.03},
                "disturbance": {
                    "type": "external end-effector force",
                    "force_N": [4.0, 0.0],
                    "start_s": _DISTURBANCE_START_S,
                    "end_s_exclusive": _DISTURBANCE_END_S,
                },
                "duration_s": 3.0,
                "dt_s": 0.03,
                "output_files": ["06_mpc_disturbance_response/"],
            },
        },
        "simulation_logs": [str(path.relative_to(OUT)) for path in log_paths],
        "generated_files": generated_files,
        "summaries": summaries,
    }
    (OUT / "07_reproducibility" / "run_metadata" / "manifest.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf-8"
    )


def main() -> None:
    """Create all deterministic outputs under a new presentation-results directory."""
    existing = [path for path in OUT.iterdir() if path.name != "scripts"]
    if existing:
        msg = f"Refusing to overwrite existing presentation outputs: {existing}"
        raise FileExistsError(msg)
    for relative in DIRECTORIES:
        (OUT / relative).mkdir(parents=True, exist_ok=True)
    example = ROOT / "examples" / "reach_gravity.toml"
    shutil.copy2(example, OUT / "configurations" / "reach_gravity.toml")
    zero_config = example.read_text(encoding="utf-8").replace("gravity_enabled = true", "gravity_enabled = false")
    (OUT / "configurations" / "reach_zero_gravity.toml").write_text(zero_config, encoding="utf-8")

    log_paths: list[Path] = []
    summaries = {
        "kinematics": make_kinematics(),
        "gravity_dynamics": make_gravity_dynamics(log_paths),
        "controllers": make_controller_comparison(log_paths),
        "trajectory_tracking": make_trajectory_tracking(log_paths),
        "3d_pick_place": make_3d_demo(),
        "mpc_disturbance": make_disturbance_response(log_paths),
    }
    summary_path = OUT / "07_reproducibility" / "experiment_summary" / "summary.json"
    summary_path.write_text(json.dumps(summaries, indent=2), encoding="utf-8")
    write_manifest(log_paths, summaries)
    print(json.dumps({"output": str(OUT), "logs": len(log_paths), "summaries": summaries}, indent=2))


if __name__ == "__main__":
    main()
