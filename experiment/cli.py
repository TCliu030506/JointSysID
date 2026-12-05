"""Command-line entry point for single-joint experiments."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import signal
import subprocess
import sys
from pathlib import Path

import yaml


def run_native(command: list[str]) -> int:
    options = ({"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP}
               if sys.platform == "win32" else {"start_new_session": True})
    process = subprocess.Popen(command, **options)
    try:
        return process.wait()
    except KeyboardInterrupt:
        try:
            process.send_signal(signal.CTRL_BREAK_EVENT if sys.platform == "win32" else signal.SIGINT)
        except ProcessLookupError:
            pass
        return process.wait()


def compensation_parameters(path: Path, joint: str | None) -> tuple[float, float, float]:
    with path.open(encoding="utf-8") as stream:
        document = json.load(stream)
    joints = document.get("joints", {})
    if joint is None:
        if len(joints) != 1:
            raise ValueError("select a joint for a multi-joint result")
        joint = next(iter(joints))
    result = joints.get(joint)
    if not isinstance(result, dict) or result.get("valid") is not True:
        raise ValueError("a valid identification result is required")
    parameters = result.get("parameters", {})
    names = ("coulomb_friction_nm", "viscous_damping_nms_rad", "equivalent_inertia_kgm2")
    values = tuple(float(parameters[name]) for name in names)
    if any(not math.isfinite(value) or value < 0 for value in values):
        raise ValueError("compensation parameters must be finite and non-negative")
    return values


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="jointsysid")
    subparsers = parser.add_subparsers(dest="command", required=True)
    for name in ("collect", "identify", "analyze", "compensate"):
        sub = subparsers.add_parser(name)
        sub.add_argument("--run-id", required=True)
        sub.add_argument("--data-dir", type=Path, default=Path("data/runs"))
        sub.add_argument("--config", type=Path)
        if name in ("collect", "compensate"):
            sub.add_argument("--native-bin-dir", type=Path, required=True)
            sub.add_argument("--dry-run", action="store_true")
        if name in ("identify", "analyze"):
            sub.add_argument("--input", type=Path)
        if name == "identify":
            sub.add_argument("--solver", choices=("ols", "nonnegative"), default="ols")
        if name == "analyze":
            sub.add_argument("--overwrite", action="store_true")
        if name == "compensate":
            sub.add_argument("--mode", choices=("on", "off"), required=True)
            sub.add_argument("--parameters", type=Path)
            sub.add_argument("--joint")
    args = parser.parse_args(argv)
    try:
        if args.run_id in (".", "..") or Path(args.run_id).name != args.run_id or "/" in args.run_id or "\\" in args.run_id:
            raise ValueError("run-id must be a single directory name")
        run = args.data_dir / args.run_id
        if args.command == "identify":
            if args.config is None:
                raise ValueError("--config is required")
            from identify_from_file import main as identify
            return identify(["--config", str(args.config), "--input", str(args.input or run / "raw/raw_measurements.csv"),
                             "--output-dir", str(run / "identification"), "--solver", args.solver])
        if args.command == "analyze":
            from experiment.analysis import analyze
            analyze(args.input or run / "raw/raw_measurements.csv",
                    run / "identification/result.json", run / "analysis", args.overwrite)
            return 0
        if args.config is None:
            raise ValueError("--config is required")
        executable = "single_module_identification" if args.command == "collect" else "single_module_compensation_test"
        if sys.platform == "win32":
            executable += ".exe"
        output = run / ("raw" if args.command == "collect" else f"compensation/{args.mode}")
        if not args.dry_run and output.exists():
            raise ValueError(f"output directory already exists: {output}")
        command = [str(args.native_bin_dir / executable), "--config", str(args.config), "--output", str(output)]
        snapshot = None
        if not args.dry_run:
            with args.config.open(encoding="utf-8") as stream:
                configuration = yaml.safe_load(stream)
            if not isinstance(configuration, dict):
                raise ValueError("configuration must be a YAML mapping")
            snapshot = {"configuration": configuration}
        if args.command == "compensate":
            parameter_path = args.parameters or run / "identification/result.json"
            values = compensation_parameters(parameter_path, args.joint)
            if snapshot is not None:
                comparison_config = dict(configuration)
                for key in ("output_dir", "compensation_enabled", "plot_enabled"):
                    comparison_config.pop(key, None)
                snapshot["comparison"] = {
                    "configuration": comparison_config,
                    "parameters": values,
                    "result_sha256": hashlib.sha256(parameter_path.read_bytes()).hexdigest(),
                    "joint": args.joint,
                }
                other_mode = "off" if args.mode == "on" else "on"
                other_dir = run / "compensation" / other_mode
                if other_dir.exists():
                    with (other_dir / "experiment_config.json").open(encoding="utf-8") as stream:
                        previous = json.load(stream)
                    comparison = snapshot["comparison"]
                    previous_comparison = previous["comparison"]
                    if (previous_comparison["configuration"] != comparison_config
                            or tuple(previous_comparison["parameters"]) != values
                            or previous_comparison.get("result_sha256") != comparison["result_sha256"]
                            or previous_comparison.get("joint") != comparison["joint"]):
                        raise ValueError("compensation comparison requires matching configuration and parameters")
            for key, value in zip(("--friction", "--damping", "--inertia"), values):
                command.extend((key, str(value)))
            command.append("--enable-compensation" if args.mode == "on" else "--no-compensation")
            command.append("--no-plot")
        if args.dry_run:
            command.append("--dry-run")
        result = run_native(command)
        if snapshot is not None and output.is_dir():
            with (output / "experiment_config.json").open("w", encoding="utf-8") as stream:
                json.dump(snapshot, stream, ensure_ascii=False, indent=2)
        if result == 0 and not args.dry_run and args.command == "compensate":
            from plot_compensation_result import main as plot_compensation
            plot_compensation([
                "--input", str(output / "compensation_measurements.csv"),
                "--output", str(output / "tracking_position.png"),
                "--velocity-output", str(output / "tracking_velocity.png"),
            ])
        return result
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        print(f"jointsysid: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
