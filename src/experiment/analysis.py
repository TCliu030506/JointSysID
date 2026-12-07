"""Create diagnostic plots from a recorded single-joint run."""

import csv
import json
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from raitdog_identification_core.signal import estimate_acceleration


def compare_compensation(run: Path, output_dir: Path) -> None:
    files = {mode: run / "compensation" / mode / "compensation_measurements.csv"
             for mode in ("off", "on")}
    if not all(path.is_file() for path in files.values()):
        return
    comparison = {}
    series = {}
    configurations = []
    for mode, path in files.items():
        directory = path.parent
        with (directory / "metadata.json").open(encoding="utf-8") as stream:
            metadata = json.load(stream)
        if metadata.get("status") != "completed":
            raise ValueError(f"{mode} compensation run did not complete")
        with (directory / "experiment_config.json").open(encoding="utf-8") as stream:
            configurations.append(json.load(stream).get("comparison"))
        with path.open(newline="", encoding="utf-8") as stream:
            rows = [row for row in csv.DictReader(stream) if row["phase"] == "trajectory"]
        if not rows:
            raise ValueError(f"{mode} compensation run has no trajectory samples")
        try:
            time = np.array([float(row["timestamp_s"]) for row in rows])
            reference = np.array([float(row["reference_torque_nm"]) for row in rows])
            sensor = np.array([float(row["sensor_torque_nm"]) for row in rows])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"{mode} compensation requires reference and sensor torque values") from exc
        if not all(np.isfinite(value).all() for value in (time, reference, sensor)):
            raise ValueError(f"{mode} compensation requires finite time and torque values")
        error = reference - sensor
        series[mode] = (time, reference, sensor, error)
        comparison[mode] = {
            "sample_count": len(rows),
            "torque_error_rms_nm": float(np.sqrt(np.mean(error ** 2))),
            "torque_error_mean_abs_nm": float(np.mean(np.abs(error))),
            "torque_error_max_abs_nm": float(np.max(np.abs(error))),
        }
    if configurations[0] is None or configurations[0] != configurations[1]:
        raise ValueError("compensation comparison requires matching configuration and parameters")
    with (output_dir / "compensation_comparison.json").open("w", encoding="utf-8") as stream:
        json.dump(comparison, stream, ensure_ascii=False, indent=2)
    figure, axes = plt.subplots(2, 1, sharex=True)
    for mode, (time, reference, sensor, error) in series.items():
        axes[0].plot(time, reference, linestyle="--", label=f"{mode} reference")
        axes[0].plot(time, sensor, label=f"{mode} sensor")
        axes[1].plot(time, error, label=mode)
    axes[0].set_ylabel("Torque (Nm)")
    axes[1].set(xlabel="Time (s)", ylabel="Error (Nm)")
    for axis in axes:
        axis.legend()
    figure.tight_layout()
    figure.savefig(output_dir / "compensation_torque_comparison.png", dpi=150)
    plt.close(figure)


def analyze(input_path: Path, result_path: Path, output_dir: Path,
            overwrite: bool = False) -> None:
    if output_dir.exists() and not overwrite:
        raise FileExistsError(f"output directory already exists: {output_dir}")
    output_dir.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".analysis-", dir=output_dir.parent) as temporary:
        staging = Path(temporary)
        _render(input_path, result_path, output_dir.parent, staging)
        output_dir.mkdir(parents=True, exist_ok=overwrite)
        for path in staging.iterdir():
            path.replace(output_dir / path.name)


def _render(input_path: Path, result_path: Path, run: Path, output_dir: Path) -> None:
    with input_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError("CSV contains no samples")
    time = np.array([float(row["timestamp_s"]) for row in rows])
    velocity = np.array([float(row["velocity_rad_s"]) for row in rows])
    has_torque_pair = {"mit_target_torque_nm", "sensor_torque_nm"} <= rows[0].keys()
    if has_torque_pair:
        try:
            target = np.array([float(row["mit_target_torque_nm"]) for row in rows])
            sensor = np.array([float(row["sensor_torque_nm"]) for row in rows])
        except (TypeError, ValueError) as exc:
            raise ValueError("analysis requires numeric MIT target and sensor torque values") from exc
        if not np.isfinite(target).all() or not np.isfinite(sensor).all():
            raise ValueError("analysis requires finite MIT target and sensor torque values")
        torque = target - sensor
    elif result_path.is_file():
        raise ValueError("residual analysis requires MIT target and sensor torque columns")
    else:
        torque = np.array([float(row["torque_nm"]) for row in rows])
    figure, axes = plt.subplots(3, 1, sharex=True)
    if "position_rad" in rows[0]:
        axes[0].plot(time, [float(row["position_rad"]) for row in rows])
    axes[0].set_ylabel("Position (rad)")
    axes[1].plot(time, velocity)
    axes[1].set_ylabel("Velocity (rad/s)")
    axes[2].plot(time, torque)
    axes[2].set_ylabel("Fit torque (Nm)" if has_torque_pair else "Feedback torque (Nm)")
    axes[2].set_xlabel("Time (s)")
    figure.tight_layout()
    figure.savefig(output_dir / "signals.png", dpi=150)
    plt.close(figure)
    compare_compensation(run, output_dir)

    if not result_path.is_file():
        return
    with result_path.open(encoding="utf-8") as stream:
        result = json.load(stream)
    joints = result.get("joints", {})
    if len(joints) != 1:
        raise ValueError("analysis currently requires a single-joint result")
    fit = next(iter(joints.values()))
    if not fit.get("valid"):
        raise ValueError("cannot plot residual for an invalid result")
    params = fit["parameters"]
    metadata = result.get("metadata", {})
    acceleration = estimate_acceleration(
        time, velocity, metadata.get("filter_method", "savgol"),
        metadata.get("filter_window", 11), metadata.get("filter_polyorder", 3),
    )[:, 0]
    prediction = (params["coulomb_friction_nm"] * np.sign(velocity)
                  + params["viscous_damping_nms_rad"] * velocity
                  + params["equivalent_inertia_kgm2"] * acceleration)
    figure, axis = plt.subplots()
    axis.plot(time, torque - prediction)
    axis.set(xlabel="Time (s)", ylabel="Residual (Nm)")
    figure.tight_layout()
    figure.savefig(output_dir / "residual.png", dpi=150)
    plt.close(figure)
