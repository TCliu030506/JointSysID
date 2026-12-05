#!/usr/bin/env python3
"""Plot target/measured position and velocity from a compensation test CSV."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--velocity-output", type=Path)
    args = parser.parse_args(argv)

    time_s: list[float] = []
    target_position: list[float] = []
    measured_position: list[float] = []
    target_velocity: list[float] = []
    measured_velocity: list[float] = []
    with args.input.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if row["phase"] != "trajectory":
                continue
            time_s.append(float(row["timestamp_s"]))
            target_position.append(float(row["target_position_rad"]))
            measured_position.append(float(row["position_rad"]))
            if args.velocity_output is not None:
                target_velocity.append(float(row["target_velocity_rad_s"]))
                measured_velocity.append(float(row["velocity_rad_s"]))

    if not time_s:
        raise ValueError("CSV contains no trajectory samples")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.velocity_output is not None:
        args.velocity_output.parent.mkdir(parents=True, exist_ok=True)
    figure, axis = plt.subplots(figsize=(10, 5.5))
    axis.plot(time_s, target_position, label="target position", linewidth=1.8)
    axis.plot(time_s, measured_position, label="measured position", linewidth=1.2)
    axis.set_xlabel("Time (s)")
    axis.set_ylabel("Position (rad)")
    axis.set_title("Single-module position tracking")
    axis.grid(True, alpha=0.3)
    axis.legend()
    figure.tight_layout()
    figure.savefig(args.output, dpi=150)
    plt.close(figure)
    print(args.output)

    if args.velocity_output is not None:
        velocity_figure, velocity_axis = plt.subplots(figsize=(10, 5.5))
        velocity_axis.plot(time_s, target_velocity, label="target velocity", linewidth=1.8)
        velocity_axis.plot(time_s, measured_velocity, label="measured velocity", linewidth=1.2)
        velocity_axis.set_xlabel("Time (s)")
        velocity_axis.set_ylabel("Velocity (rad/s)")
        velocity_axis.set_title("Single-module velocity tracking")
        velocity_axis.grid(True, alpha=0.3)
        velocity_axis.legend()
        velocity_figure.tight_layout()
        velocity_figure.savefig(args.velocity_output, dpi=150)
        plt.close(velocity_figure)
        print(args.velocity_output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
