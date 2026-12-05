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
    for mode, path in files.items():
        with path.open(newline="", encoding="utf-8") as stream:
            rows = [row for row in csv.DictReader(stream) if row["phase"] == "trajectory"]
        if not rows:
            raise ValueError(f"{mode} compensation run has no trajectory samples")
        position_error = np.array([float(row["position_error_rad"]) for row in rows])
        velocity_error = np.array([float(row["velocity_error_rad_s"]) for row in rows])
        torque = np.array([float(row["torque_nm"]) for row in rows])
        comparison[mode] = {
            "sample_count": len(rows),
            "position_error_rms_rad": float(np.sqrt(np.mean(position_error ** 2))),
            "velocity_error_rms_rad_s": float(np.sqrt(np.mean(velocity_error ** 2))),
            "feedback_torque_rms_nm": float(np.sqrt(np.mean(torque ** 2))),
        }
    with (output_dir / "compensation_comparison.json").open("w", encoding="utf-8") as stream:
        json.dump(comparison, stream, ensure_ascii=False, indent=2)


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
    torque = np.array([float(row["torque_nm"]) for row in rows])
    figure, axes = plt.subplots(3, 1, sharex=True)
    if "position_rad" in rows[0]:
        axes[0].plot(time, [float(row["position_rad"]) for row in rows])
    axes[0].set_ylabel("Position (rad)")
    axes[1].plot(time, velocity)
    axes[1].set_ylabel("Velocity (rad/s)")
    axes[2].plot(time, torque)
    axes[2].set_ylabel("Torque (Nm)")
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
