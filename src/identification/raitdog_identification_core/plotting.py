"""Headless diagnostic plots for offline RaitDog identification."""

from pathlib import Path
import re

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .estimator import predict_torque
from .types import IdentificationDataset, RobotIdentificationResult


def _filename_stem(name: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", name).strip("_") or "joint"


def _save(figure: plt.Figure, path: Path) -> Path:
    figure.tight_layout()
    figure.savefig(path, dpi=150)
    plt.close(figure)
    return path


def plot_identification(
    dataset: IdentificationDataset, result: RobotIdentificationResult, output_dir: Path
) -> list[Path]:
    """Write four diagnostic PNGs for each fitted output-axis joint."""
    if dataset.acceleration_rad_s2 is None:
        raise ValueError("dataset.acceleration_rad_s2 is required for diagnostic plots")
    if dataset.joint_names is None:
        raise ValueError("dataset.joint_names is required for diagnostic plots")
    destination = Path(output_dir)
    destination.mkdir(parents=True, exist_ok=True)
    paths: list[Path] = []
    for index, name in enumerate(dataset.joint_names):
        if name not in result.joint_results:
            continue
        fit = result.joint_results[name]
        velocity = dataset.velocity_rad_s[:, index]
        torque = dataset.torque_nm[:, index]
        prediction = predict_torque(fit, velocity, dataset.acceleration_rad_s2[:, index])
        residual = torque - prediction
        stem = _filename_stem(name)

        figure, axis = plt.subplots()
        axis.scatter(torque, prediction, s=12, alpha=0.75)
        limits = np.array([np.min((torque, prediction)), np.max((torque, prediction))])
        axis.plot(limits, limits, "k--", linewidth=1)
        axis.set(xlabel="Measured output-axis torque (Nm)", ylabel="Predicted output-axis torque (Nm)", title=f"{name}: measured vs predicted")
        paths.append(_save(figure, destination / f"{stem}_measured_vs_predicted.png"))

        figure, axis = plt.subplots()
        axis.hist(residual, bins=min(100, max(10, int(np.sqrt(residual.size)))))
        axis.set(xlabel="Output-axis torque residual (Nm)", ylabel="Samples", title=f"{name}: residual distribution")
        paths.append(_save(figure, destination / f"{stem}_residual_histogram.png"))

        figure, axis = plt.subplots()
        axis.hist(velocity, bins=min(100, max(10, int(np.sqrt(velocity.size)))))
        axis.set(xlabel="Output-axis velocity (rad/s)", ylabel="Samples", title=f"{name}: velocity coverage")
        paths.append(_save(figure, destination / f"{stem}_velocity_coverage.png"))

        figure, axis = plt.subplots()
        labels = ["Coulomb\n(Nm)", "Viscous\n(Nm s/rad)", "Inertia\n(kg m²)"]
        axis.bar(labels, [fit.f_coulomb, fit.b_viscous, fit.inertia])
        axis.set(title=f"{name}: identified output-axis parameters", ylabel="Parameter value")
        paths.append(_save(figure, destination / f"{stem}_parameter_summary.png"))
    return paths
