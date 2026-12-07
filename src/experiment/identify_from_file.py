#!/usr/bin/env python3
"""Run hardware-free RaitDog output-axis identification from a measurement file."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from dataclasses import replace
from pathlib import Path

import yaml
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "identification"))

from raitdog_identification_core.estimator import fit_joint_collection, fit_robot
from raitdog_identification_core.io import load_csv, load_npz, save_result_json, save_result_yaml
from raitdog_identification_core.plotting import plot_identification
from raitdog_identification_core.signal import estimate_acceleration
from raitdog_identification_core.types import (
    IdentificationConfig,
    IdentificationDataset,
    RobotIdentificationResult,
)


def _default_config(script_path: Path) -> Path:
    """Locate config beside an installed CLI, or beside the source scripts directory."""
    script_directory = script_path.resolve().parent
    installed_config = script_directory / "config" / "offline_identification.yaml"
    if installed_config.is_file():
        return installed_config
    return script_directory / "config" / "offline_identification.yaml"


DEFAULT_CONFIG = _default_config(Path(__file__))


def _arguments(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, help="NPZ or explicitly mapped CSV input")
    parser.add_argument("--format", choices=("auto", "npz", "csv"), default=None)
    parser.add_argument(
        "--split",
        choices=("train", "val", "all"),
        default=None,
        help="Prepared NPZ split to load (default: train)",
    )
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--solver", choices=("ols", "nonnegative"))
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--joint-names", help="Comma-separated, ordered output-axis names; one per input column")
    parser.add_argument(
        "--no-plots", action="store_true", default=None,
        help="Export results without PNG diagnostics",
    )
    parser.add_argument(
        "--overwrite", action="store_true", default=None,
        help="Allow writing into an existing output directory",
    )
    return parser.parse_args(argv)


def _load_config(path: Path) -> tuple[IdentificationConfig, dict[str, object]]:
    with path.open(encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError("config: expected a YAML mapping")
    required = (
        "velocity_deadband", "regularization", "filter_method", "filter_window",
        "filter_polyorder", "validation_fraction", "min_samples",
    )
    missing = [key for key in required if key not in data]
    if missing:
        raise ValueError(f"config: missing required values: {', '.join(missing)}")
    return IdentificationConfig(
        **{key: data[key] for key in required},
        solver=data.get("solver", "nonnegative"),
    ), data


def _yaml_bool(config_data: dict[str, object], key: str, default: bool) -> bool:
    value = config_data.get(key, default)
    if not isinstance(value, bool):
        raise ValueError(f"config: {key} must be boolean")
    return value


def _resolve_runtime_options(args: argparse.Namespace, config_data: dict[str, object]) -> None:
    input_value = args.input if args.input is not None else config_data.get("input")
    if input_value is None or not isinstance(input_value, (str, Path)) or not str(input_value):
        raise ValueError("input: provide --input or config.input")
    args.input = Path(input_value)

    format_value = args.format if args.format is not None else config_data.get("format", "auto")
    if not isinstance(format_value, str) or format_value not in ("auto", "npz", "csv"):
        raise ValueError("format: expected one of 'auto', 'npz', or 'csv'")
    args.format = format_value

    split_value = args.split if args.split is not None else config_data.get("split", "train")
    if not isinstance(split_value, str) or split_value not in ("train", "val", "all"):
        raise ValueError("split: expected one of 'train', 'val', or 'all'")
    args.split = split_value

    output_value = args.output_dir if args.output_dir is not None else config_data.get("output_dir")
    if output_value is None or not isinstance(output_value, (str, Path)) or not str(output_value):
        raise ValueError("output_dir: provide --output-dir or config.output_dir")
    args.output_dir = Path(output_value)

    if args.joint_names is None and "joint_names" in config_data:
        joint_names = config_data["joint_names"]
        if isinstance(joint_names, str):
            args.joint_names = joint_names
        elif isinstance(joint_names, list) and all(isinstance(name, str) for name in joint_names):
            args.joint_names = joint_names
        else:
            raise ValueError("config: joint_names must be a string or a list of strings")

    args.no_plots = (
        args.no_plots if args.no_plots is not None
        else _yaml_bool(config_data, "no_plots", False)
    )
    args.overwrite = (
        args.overwrite if args.overwrite is not None
        else _yaml_bool(config_data, "overwrite", False)
    )


def _load_dataset(args: argparse.Namespace, config_data: dict[str, object]) -> IdentificationDataset:
    data_format = args.format if args.format != "auto" else args.input.suffix.lower().lstrip(".")
    if data_format == "npz":
        return load_npz(args.input, split=args.split)
    if data_format == "csv":
        column_map = config_data.get("csv_column_map")
        if not isinstance(column_map, dict):
            raise ValueError("CSV input requires config.csv_column_map")
        if not {"mit_target_torque_nm", "sensor_torque_nm"} <= column_map.keys():
            raise ValueError("CSV identification requires MIT target and sensor torque mappings")
        return load_csv(args.input, column_map)
    raise ValueError("input format must be NPZ or CSV; use --format to select it explicitly")


def _joint_names(args: argparse.Namespace, dataset: IdentificationDataset) -> list[str]:
    if args.joint_names:
        if isinstance(args.joint_names, str):
            names = [name.strip() for name in args.joint_names.split(",") if name.strip()]
        else:
            names = [name.strip() for name in args.joint_names if name.strip()]
    elif dataset.joint_names is not None:
        names = dataset.joint_names
    else:
        names = [f"joint_{index:02d}" for index in range(dataset.velocity_rad_s.shape[1])]
    if len(names) != dataset.velocity_rad_s.shape[1]:
        raise ValueError(f"joint names: expected {dataset.velocity_rad_s.shape[1]} names, got {len(names)}")
    return names


def _input_metadata(path: Path) -> dict[str, object]:
    metadata = {"torque_source": "unknown", "axis_side": "unknown",
                "load_description": "unknown", "capture_status": "unknown",
                "identification_time_axis": "timestamp_s"}
    metadata_path = path.parent / "metadata.json"
    if metadata_path.is_file():
        with metadata_path.open(encoding="utf-8") as stream:
            recorded = json.load(stream)
        for key in ("torque_source", "axis_side", "load_description"):
            if key in recorded:
                metadata[key] = recorded[key]
        if "status" in recorded:
            metadata["capture_status"] = recorded["status"]
    if path.suffix.lower() == ".csv":
        with path.open(newline="", encoding="utf-8") as stream:
            reader = csv.DictReader(stream)
            if "feedback_received_timestamp_s" in (reader.fieldnames or ()):
                times = []
                missing = 0
                for row in reader:
                    try:
                        value = float(row["feedback_received_timestamp_s"])
                    except (TypeError, ValueError):
                        missing += 1
                        continue
                    if not np.isfinite(value):
                        missing += 1
                        continue
                    times.append(value)
                intervals = np.diff(times)
                metadata["feedback_missing_timestamp_count"] = missing
                metadata["feedback_out_of_order_count"] = int(np.count_nonzero(intervals < 0))
                metadata["feedback_duplicate_count"] = int(np.count_nonzero(intervals == 0))
                nonnegative_intervals = intervals[intervals >= 0]
                if nonnegative_intervals.size:
                    metadata["feedback_max_interval_s"] = float(np.max(nonnegative_intervals))
    return metadata


def main(argv: list[str] | None = None) -> int:
    args = _arguments(argv)
    config, config_data = _load_config(args.config)
    if args.solver is not None:
        config = replace(config, solver=args.solver)
    _resolve_runtime_options(args, config_data)
    if args.output_dir.exists() and not args.overwrite:
        raise ValueError(f"output directory already exists: {args.output_dir}; pass --overwrite to reuse it")
    dataset = _load_dataset(args, config_data)
    acceleration = dataset.acceleration_rad_s2
    if acceleration is None:
        acceleration = estimate_acceleration(
            dataset.timestamp_s, dataset.velocity_rad_s, config.filter_method,
            config.filter_window, config.filter_polyorder,
        )
    names = _joint_names(args, dataset)
    prepared = IdentificationDataset(
        timestamp_s=dataset.timestamp_s,
        velocity_rad_s=dataset.velocity_rad_s,
        acceleration_rad_s2=acceleration,
        torque_nm=dataset.torque_nm,
        joint_names=names,
    )
    if dataset.velocity_rad_s.shape[1] == 16:
        result = fit_robot(dataset.velocity_rad_s, acceleration, dataset.torque_nm, names, config)
    else:
        result = fit_joint_collection(
            dataset.velocity_rad_s,
            acceleration,
            dataset.torque_nm,
            names,
            config,
        )
    result.metadata.update(
        {
            "model_name": "coulomb_viscous_inertia",
            "backend": (
                {"name": "numpy.linalg.lstsq", "bounds": "none"}
                if config.solver == "ols"
                else {"name": "scipy.optimize.lsq_linear", "bounds": "non-negative"}
            ),
            "filter_method": config.filter_method,
            "filter_window": config.filter_window,
            "filter_polyorder": config.filter_polyorder,
            "velocity_deadband_rad_s": config.velocity_deadband,
            "regularization": config.regularization,
            "validation_fraction": config.validation_fraction,
        }
    )
    result.metadata.update(_input_metadata(args.input))
    result.metadata["fitting_torque_definition"] = (
        "mit_target_torque_nm - sensor_torque_nm" if (args.format == "csv" or
            (args.format == "auto" and args.input.suffix.lower() == ".csv"))
        else "precomputed target supplied in NPZ; meaning determined by the input")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    save_result_yaml(result, args.output_dir / "result.yaml")
    save_result_json(result, args.output_dir / "result.json")
    any_valid = any(fit.valid for fit in result.joint_results.values())
    if not args.no_plots and any_valid:
        plot_identification(prepared, result, args.output_dir)
    for name in result.joint_names:
        fit = result.joint_results[name]
        print(f"{name}: valid={fit.valid} samples={fit.sample_count} rmse_nm={fit.rmse_nm:.6g}")
    return 0 if any_valid else 2


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError) as exc:
        print(f"identify_from_file: {exc}", file=sys.stderr)
        raise SystemExit(1)
