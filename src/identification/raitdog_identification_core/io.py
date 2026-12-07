"""Load supported offline identification data formats."""

import csv
import json
import math
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from .types import IdentificationDataset, RobotIdentificationResult


def _freeze(array: Any, name: str, *, matrix: bool = False) -> np.ndarray:
    try:
        result = np.array(array, dtype=float, copy=True)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name}: expected numeric values") from exc
    if matrix and result.ndim == 1:
        result = result[:, None]
    if (matrix and result.ndim != 2) or (not matrix and result.ndim != 1):
        expected = "(N, J)" if matrix else "(N,)"
        raise ValueError(f"{name}: expected shape {expected}, got {result.shape}")
    result.setflags(write=False)
    return result


def _first_present(data: Mapping[str, Any], names: Sequence[str], label: str) -> Any:
    for name in names:
        if name in data:
            return data[name]
    raise ValueError(f"missing required {label}; expected one of {', '.join(names)}")


def _prepared_splits(data: Mapping[str, Any]) -> set[str]:
    """Return prepared-array suffixes with both velocity and torque data."""
    suffixes = {
        name.removeprefix("dq_joint_")
        for name in data
        if name.startswith("dq_joint_")
    }
    return {
        suffix
        for suffix in suffixes
        if f"friction_target_{suffix}" in data or f"tau_joint_{suffix}" in data
    }


def _dataset(
    timestamp_s: Any,
    velocity_rad_s: Any,
    torque_nm: Any,
    *,
    position_rad: Any | None = None,
    acceleration_rad_s2: Any | None = None,
    joint_names: Any | None = None,
) -> IdentificationDataset:
    names = None
    if joint_names is not None:
        name_array = np.asarray(joint_names)
        if name_array.ndim != 1:
            raise ValueError(f"joint_names: expected shape (J,), got {name_array.shape}")
        names = name_array.tolist()
    return IdentificationDataset(
        timestamp_s=_freeze(timestamp_s, "timestamp_s"),
        velocity_rad_s=_freeze(velocity_rad_s, "velocity_rad_s", matrix=True),
        torque_nm=_freeze(torque_nm, "torque_nm", matrix=True),
        position_rad=None if position_rad is None else _freeze(position_rad, "position_rad", matrix=True),
        acceleration_rad_s2=(
            None
            if acceleration_rad_s2 is None
            else _freeze(acceleration_rad_s2, "acceleration_rad_s2", matrix=True)
        ),
        joint_names=names,
    )


def _load_prepared_split(data: Mapping[str, Any], suffix: str) -> IdentificationDataset:
    velocity = data[f"dq_joint_{suffix}"]
    torque = _first_present(
        data,
        (f"friction_target_{suffix}", f"tau_joint_{suffix}"),
        "torque",
    )
    acceleration = data.get(f"ddv_joint_{suffix}")
    timestamp = data.get(f"timestamp_{suffix}", data.get(f"time_{suffix}"))
    if timestamp is None:
        dt = np.asarray(_first_present(data, ("dt",), "dt"))
        if dt.ndim != 0 or not np.isfinite(dt.item()) or dt.item() <= 0:
            raise ValueError("dt: expected a positive scalar")
        timestamp = np.arange(np.asarray(velocity).shape[0], dtype=float) * dt.item()
    return _dataset(
        timestamp,
        velocity,
        torque,
        acceleration_rad_s2=acceleration,
        joint_names=data.get("joint_names"),
    )


def _concatenate_prepared(datasets: Sequence[IdentificationDataset]) -> IdentificationDataset:
    timestamps: list[np.ndarray] = []
    for dataset in datasets:
        timestamp = np.array(dataset.timestamp_s, copy=True)
        if timestamps and timestamp[0] <= timestamps[-1][-1]:
            if timestamp.size > 1:
                interval = timestamp[1] - timestamp[0]
            elif timestamps[-1].size > 1:
                interval = timestamps[-1][-1] - timestamps[-1][-2]
            else:
                raise ValueError("timestamp: cannot concatenate single-sample prepared splits")
            timestamp += timestamps[-1][-1] + interval - timestamp[0]
        timestamps.append(timestamp)

    accelerations = [dataset.acceleration_rad_s2 for dataset in datasets]
    acceleration = (
        np.concatenate(accelerations, axis=0)
        if all(value is not None for value in accelerations)
        else None
    )
    names = datasets[0].joint_names
    if any(dataset.joint_names != names for dataset in datasets[1:]):
        raise ValueError("joint_names: prepared splits must use the same names")
    return _dataset(
        np.concatenate(timestamps),
        np.concatenate([dataset.velocity_rad_s for dataset in datasets], axis=0),
        np.concatenate([dataset.torque_nm for dataset in datasets], axis=0),
        acceleration_rad_s2=acceleration,
        joint_names=names,
    )


def load_npz(path: Path, split: str = "train") -> IdentificationDataset:
    """Load generic or Project 2 NPZ data, selecting ``train``, ``val``, or ``all``."""
    if split not in ("train", "val", "all"):
        raise ValueError("split: expected one of 'train', 'val', or 'all'")
    with np.load(Path(path), allow_pickle=False) as archive:
        data = {name: archive[name] for name in archive.files}
    prepared_splits = _prepared_splits(data)
    if prepared_splits:
        selected = [name for name in ("train", "val") if name in prepared_splits]
        if split != "all":
            if split not in prepared_splits:
                raise ValueError(
                    f"split: requested {split!r}, available prepared splits are "
                    f"{', '.join(sorted(prepared_splits))}"
                )
            return _load_prepared_split(data, split)
        if not selected:
            raise ValueError("split: no train or val prepared split is available")
        return _concatenate_prepared(
            [_load_prepared_split(data, suffix) for suffix in selected]
        )
    if split == "val":
        raise ValueError("split: validation split requested but NPZ contains no prepared splits")

    return _dataset(
        _first_present(data, ("time", "timestamp", "timestamp_s"), "timestamp"),
        _first_present(data, ("dq", "velocity", "velocity_rad_s"), "velocity"),
        _first_present(data, ("tau", "torque", "torque_nm"), "torque"),
        position_rad=next((data[name] for name in ("q", "position", "position_rad") if name in data), None),
        acceleration_rad_s2=next(
            (data[name] for name in ("ddq", "acceleration", "acceleration_rad_s2") if name in data),
            None,
        ),
        joint_names=data.get("joint_names"),
    )


def load_csv(
    path: Path, column_map: Mapping[str, str | Sequence[str]]
) -> IdentificationDataset:
    """Load explicitly mapped one-joint or wide multi-joint CSV measurements.

    Map ``timestamp_s`` to one column and map velocity/torque fields to either
    one column or an equally sized sequence of joint columns.
    """
    differential = "mit_target_torque_nm" in column_map or "sensor_torque_nm" in column_map
    required = (("timestamp_s", "velocity_rad_s", "mit_target_torque_nm", "sensor_torque_nm")
                if differential else ("timestamp_s", "velocity_rad_s", "torque_nm"))
    missing_map = [name for name in required if name not in column_map]
    if missing_map:
        raise ValueError(f"missing column mappings: {', '.join(missing_map)}")
    with Path(path).open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        available = set(reader.fieldnames or ())
        rows = list(reader)
    if not rows:
        raise ValueError("CSV contains no data rows")
    timestamp_column = column_map["timestamp_s"]
    if not isinstance(timestamp_column, str):
        raise ValueError("timestamp_s mapping must name exactly one column")

    def columns_for(field: str) -> list[str]:
        value = column_map[field]
        columns = [value] if isinstance(value, str) else list(value)
        if not columns or not all(isinstance(column, str) for column in columns):
            raise ValueError(f"{field} mapping must name one or more columns")
        return columns

    velocity_columns = columns_for("velocity_rad_s")
    torque_columns = columns_for("mit_target_torque_nm" if differential else "torque_nm")
    sensor_columns = columns_for("sensor_torque_nm") if differential else []
    if len(velocity_columns) != len(torque_columns):
        raise ValueError("velocity_rad_s and torque_nm mappings must have the same column count")
    if differential and len(sensor_columns) != len(torque_columns):
        raise ValueError("sensor and target torque mappings must have the same column count")
    for field, columns in (
        ("timestamp_s", [timestamp_column]),
        ("velocity_rad_s", velocity_columns),
        ("torque_nm", torque_columns),
        ("sensor_torque_nm", sensor_columns),
    ):
        for column in columns:
            if column not in available:
                raise ValueError(f"missing mapped column for {field}: {column}")
    try:
        timestamp = [float(row[timestamp_column]) for row in rows]
        velocity = [[float(row[column]) for column in velocity_columns] for row in rows]
        torque = [[float(row[column]) for column in torque_columns] for row in rows]
        if differential:
            sensor = [[float(row[column]) for column in sensor_columns] for row in rows]
            if not np.isfinite(sensor).all() or not np.isfinite(torque).all():
                raise ValueError("target and sensor torque values must be finite")
            torque = np.asarray(torque) - np.asarray(sensor)
    except (TypeError, ValueError) as exc:
        raise ValueError("CSV mapped columns must contain finite numeric values; sensor torque cannot be empty") from exc
    return _dataset(timestamp, velocity, torque)


def _json_value(value: Any) -> Any:
    """Convert metadata into portable YAML/JSON primitives."""
    if isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, Mapping):
        return {str(key): _json_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_value(item) for item in value]
    return value


def _result_document(result: RobotIdentificationResult) -> dict[str, Any]:
    """Return a format-neutral result document with output-axis units."""
    joints: dict[str, dict[str, Any]] = {}
    for name in result.joint_names:
        fit = result.joint_results[name]
        joints[name] = {
            "parameters": {
                "coulomb_friction_nm": fit.f_coulomb,
                "viscous_damping_nms_rad": fit.b_viscous,
                "equivalent_inertia_kgm2": fit.inertia,
            },
            "metrics": {
                "rmse_nm": fit.rmse_nm,
                "validation_rmse_nm": fit.validation_rmse_nm,
                "relative_rmse": fit.relative_rmse,
                "validation_relative_rmse": fit.validation_relative_rmse,
                "condition_number": fit.condition_number,
                "validation_sample_count": fit.validation_sample_count,
            },
            "sample_count": fit.sample_count,
            "valid": fit.valid,
            "warnings": list(fit.warnings),
        }
        if fit.regressor_rank is not None:
            joints[name]["metrics"]["regressor_rank"] = fit.regressor_rank
    return _json_value(
        {
            "model_name": result.metadata.get("model_name", "coulomb_viscous_inertia"),
            "output_axis": {
                "coordinate_convention": "positive torque, velocity, and acceleration follow the output-axis joint coordinate",
                "torque_unit": "Nm",
                "velocity_unit": "rad/s",
                "acceleration_unit": "rad/s^2",
            },
            "backend": result.metadata.get("backend", {"name": "scipy.optimize.lsq_linear"}),
            "filter_configuration": {
                key: result.metadata[key]
                for key in ("filter_method", "filter_window", "filter_polyorder")
                if key in result.metadata
            },
            "metadata": result.metadata,
            "joints": joints,
        }
    )


def save_result_yaml(result: RobotIdentificationResult, path: Path) -> None:
    """Serialize a robot identification result to a human-readable YAML file."""
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(_result_document(result), stream, sort_keys=False)


def save_result_json(result: RobotIdentificationResult, path: Path) -> None:
    """Serialize a robot identification result to portable JSON."""
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(json.dumps(_result_document(result), indent=2, allow_nan=False) + "\n", encoding="utf-8")
