import json
import importlib.util
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from raitdog_identification_core.io import load_csv, load_npz, save_result_json, save_result_yaml
from raitdog_identification_core.plotting import plot_identification
from raitdog_identification_core.types import (
    IdentificationDataset,
    JointIdentificationResult,
    RobotIdentificationResult,
)


def _identify_from_file_module():
    script = Path(__file__).parents[2] / "experiment" / "identify_from_file.py"
    spec = importlib.util.spec_from_file_location("identify_from_file", script)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_configuration_selects_ols(tmp_path):
    config = {
        "velocity_deadband": 0.05, "regularization": 0.0,
        "filter_method": "savgol", "filter_window": 11, "filter_polyorder": 2,
        "validation_fraction": 0.2, "min_samples": 30, "solver": "ols",
    }
    path = tmp_path / "config.yaml"
    path.write_text(yaml.safe_dump(config))
    loaded, _ = _identify_from_file_module()._load_config(path)
    assert loaded.solver == "ols"


def test_command_line_accepts_solver():
    args = _identify_from_file_module()._arguments(["--solver", "ols"])
    assert args.solver == "ols"


def test_feedback_timing_and_unknown_metadata(tmp_path):
    path = tmp_path / "raw.csv"
    path.write_text("feedback_received_timestamp_s\n0.01\n0.01\n0.03\n")
    info = _identify_from_file_module()._input_metadata(path)
    assert info["torque_source"] == "unknown"
    assert info["feedback_duplicate_count"] == 1
    assert info["feedback_max_interval_s"] == pytest.approx(0.02)


@pytest.fixture
def fitted_result() -> RobotIdentificationResult:
    return RobotIdentificationResult(
        joint_names=["hip"],
        joint_results={
            "hip": JointIdentificationResult(
                f_coulomb=0.42,
                b_viscous=0.13,
                inertia=0.07,
                rmse_nm=0.02,
                validation_rmse_nm=0.03,
                relative_rmse=0.04,
                validation_relative_rmse=0.05,
                condition_number=11.0,
                sample_count=120,
                validation_sample_count=24,
                valid=True,
            )
        },
        metadata={"model_name": "coulomb_viscous_inertia", "filter_method": "savgol"},
    )


@pytest.mark.parametrize(
    ("writer", "filename", "reader"),
    [
        (save_result_yaml, "result.yaml", lambda path: yaml.safe_load(path.read_text())),
        (save_result_json, "result.json", lambda path: json.loads(path.read_text())),
    ],
)
def test_result_exports_preserve_output_axis_parameters_units_and_metrics(
    tmp_path, fitted_result, writer, filename, reader
) -> None:
    """Break caught: omitted units, parameter, or metric fields in exported results."""
    path = tmp_path / filename

    writer(fitted_result, path)

    exported = reader(path)
    joint = exported["joints"]["hip"]
    assert exported["output_axis"]["torque_unit"] == "Nm"
    assert exported["output_axis"]["velocity_unit"] == "rad/s"
    assert exported["output_axis"]["acceleration_unit"] == "rad/s^2"
    assert joint["parameters"] == {
        "coulomb_friction_nm": 0.42,
        "viscous_damping_nms_rad": 0.13,
        "equivalent_inertia_kgm2": 0.07,
    }
    assert joint["sample_count"] == 120
    assert joint["valid"] is True
    assert joint["metrics"] == {
        "rmse_nm": 0.02,
        "validation_rmse_nm": 0.03,
        "relative_rmse": 0.04,
        "validation_relative_rmse": 0.05,
        "condition_number": 11.0,
        "validation_sample_count": 24,
    }


def test_diagnostic_plots_are_headless_and_written_per_joint(tmp_path, fitted_result) -> None:
    """Break caught: missing or non-file-producing diagnostic plot generation."""
    dataset = IdentificationDataset(
        timestamp_s=np.array([0.0, 0.1, 0.2]),
        velocity_rad_s=np.array([[-1.0], [1.0], [2.0]]),
        acceleration_rad_s2=np.array([[0.0], [1.0], [1.0]]),
        torque_nm=np.array([[-0.55], [0.62], [0.75]]),
        joint_names=["hip"],
    )

    paths = plot_identification(dataset, fitted_result, tmp_path)

    assert {path.name for path in paths} == {
        "hip_measured_vs_predicted.png",
        "hip_residual_histogram.png",
        "hip_velocity_coverage.png",
        "hip_parameter_summary.png",
    }
    assert all(path.is_file() and path.stat().st_size > 0 for path in paths)


def test_compensation_plotter_writes_position_and_velocity_plots(tmp_path) -> None:
    """Break caught: compensation output lacks the target/measured velocity plot."""
    input_path = tmp_path / "compensation.csv"
    position_output = tmp_path / "tracking_position.png"
    velocity_output = tmp_path / "tracking_velocity.png"
    input_path.write_text(
        "timestamp_s,target_position_rad,position_rad,target_velocity_rad_s,velocity_rad_s,phase\n"
        "0.0,0.0,0.0,1.0,0.8,trajectory\n"
        "0.1,0.1,0.08,0.9,0.7,trajectory\n",
        encoding="utf-8",
    )

    completed = subprocess.run(
        [
            sys.executable,
            str(Path(__file__).parents[2] / "experiment" / "plot_compensation_result.py"),
            "--input",
            str(input_path),
            "--output",
            str(position_output),
            "--velocity-output",
            str(velocity_output),
        ],
        check=False,
        capture_output=True,
        text=True,
    )

    assert completed.returncode == 0, completed.stderr
    assert position_output.is_file() and position_output.stat().st_size > 0
    assert velocity_output.is_file() and velocity_output.stat().st_size > 0


@pytest.mark.parametrize("joint_count", [12, 16])
def test_offline_cli_exports_results_without_hardware_or_plots(tmp_path, joint_count) -> None:
    """Break caught: a file-only CLI that cannot run the identification pipeline."""
    sample_count = 40
    velocity = np.tile(np.linspace(-2.0, 2.0, sample_count)[:, None], (1, joint_count))
    acceleration = np.ones_like(velocity)
    torque = 0.2 * np.sign(velocity) + 0.1 * velocity + 0.05 * acceleration
    input_path = tmp_path / "measurements.npz"
    output_dir = tmp_path / "result"
    np.savez(
        input_path,
        time=np.arange(sample_count) * 0.01,
        dq=velocity,
        ddq=acceleration,
        tau=torque,
    )

    completed = subprocess.run(
        [
            sys.executable,
            str(Path(__file__).parents[2] / "experiment" / "identify_from_file.py"),
            "--input",
            str(input_path),
            "--output-dir",
            str(output_dir),
            "--no-plots",
        ],
        check=False,
        capture_output=True,
        text=True,
    )

    assert completed.returncode == 0, completed.stderr
    assert (output_dir / "result.yaml").is_file()
    assert (output_dir / "result.json").is_file()


def test_offline_cli_accepts_complete_yaml_configuration(tmp_path) -> None:
    """Break caught: a complete YAML file still requiring input/output CLI arguments."""
    sample_count = 60
    velocity = np.linspace(-2.0, 2.0, sample_count)[:, None]
    acceleration = np.ones_like(velocity)
    torque = 0.2 * np.sign(velocity) + 0.1 * velocity + 0.05 * acceleration
    input_path = tmp_path / "measurements.npz"
    output_dir = tmp_path / "result"
    config_path = tmp_path / "offline.yaml"
    np.savez(
        input_path,
        time=np.arange(sample_count) * 0.01,
        dq=velocity,
        ddq=acceleration,
        tau=torque,
    )
    config_path.write_text(
        yaml.safe_dump(
            {
                "input": str(input_path),
                "format": "npz",
                "split": "train",
                "output_dir": str(output_dir),
                "joint_names": ["motor_02"],
                "no_plots": True,
                "overwrite": False,
                "velocity_deadband": 0.05,
                "regularization": 1.0e-6,
                "filter_method": "savgol",
                "filter_window": 11,
                "filter_polyorder": 3,
                "validation_fraction": 0.2,
                "min_samples": 25,
            }
        ),
        encoding="utf-8",
    )

    completed = subprocess.run(
        [
            sys.executable,
            str(Path(__file__).parents[2] / "experiment" / "identify_from_file.py"),
            "--config",
            str(config_path),
        ],
        check=False,
        capture_output=True,
        text=True,
    )

    assert completed.returncode == 0, completed.stderr
    assert (output_dir / "result.yaml").is_file()
    assert (output_dir / "result.json").is_file()


def test_default_config_resolves_below_installed_cli_path(tmp_path) -> None:
    """Break caught: installed CLI looks for config outside its package directory."""
    installed_cli = tmp_path / "prefix" / "lib" / "raitdog_parameter_identification" / "identify_from_file"
    expected = installed_cli.parent / "config" / "offline_identification.yaml"
    expected.parent.mkdir(parents=True)
    expected.write_text("velocity_deadband: 0.05\n", encoding="utf-8")

    assert _identify_from_file_module()._default_config(installed_cli) == expected


def test_offline_cli_returns_nonzero_when_every_joint_is_invalid(tmp_path) -> None:
    """Break caught: invalid data causes plotting errors instead of the documented exit status."""
    input_path = tmp_path / "stationary.npz"
    output_dir = tmp_path / "result"
    np.savez(
        input_path,
        time=np.arange(40) * 0.01,
        dq=np.zeros((40, 16)),
        ddq=np.zeros((40, 16)),
        tau=np.zeros((40, 16)),
    )

    completed = subprocess.run(
        [
            sys.executable,
            str(Path(__file__).parents[2] / "experiment" / "identify_from_file.py"),
            "--input",
            str(input_path),
            "--output-dir",
            str(output_dir),
        ],
        check=False,
        capture_output=True,
        text=True,
    )

    assert completed.returncode == 2, completed.stderr
    assert (output_dir / "result.json").is_file()


def test_offline_cli_keeps_excited_joint_samples_when_another_joint_is_stationary(tmp_path) -> None:
    """Break caught: matrix-wide deadband filtering invalidates otherwise excited joints."""
    input_path = tmp_path / "mixed_motion.npz"
    output_dir = tmp_path / "result"
    sample_count = 40
    velocity = np.column_stack((np.zeros(sample_count), np.linspace(-2.0, 2.0, sample_count)))
    acceleration = np.column_stack((np.zeros(sample_count), np.ones(sample_count)))
    torque = np.column_stack((np.zeros(sample_count), 0.2 * np.sign(velocity[:, 1]) + 0.1 * velocity[:, 1] + 0.05))
    np.savez(
        input_path,
        time=np.arange(sample_count) * 0.01,
        dq=velocity,
        ddq=acceleration,
        tau=torque,
    )

    completed = subprocess.run(
        [
            sys.executable,
            str(Path(__file__).parents[2] / "experiment" / "identify_from_file.py"),
            "--input",
            str(input_path),
            "--output-dir",
            str(output_dir),
            "--no-plots",
        ],
        check=False,
        capture_output=True,
        text=True,
    )

    exported = json.loads((output_dir / "result.json").read_text())
    assert completed.returncode == 0, completed.stderr
    assert exported["joints"]["joint_00"]["valid"] is False
    assert exported["joints"]["joint_01"]["valid"] is True
    assert exported["joints"]["joint_01"]["sample_count"] == 32  # 40 valid samples less 20% validation.


def test_load_npz_accepts_project2_training_arrays_and_synthesizes_timestamps(tmp_path) -> None:
    path = tmp_path / "prepared.npz"
    velocity = np.array([[1.0, 2.0], [3.0, 4.0]])
    acceleration = np.array([[5.0, 6.0], [7.0, 8.0]])
    torque = np.array([[9.0, 10.0], [11.0, 12.0]])
    np.savez(
        path,
        dq_joint_train=velocity,
        ddv_joint_train=acceleration,
        friction_target_train=torque,
        dt=np.array(0.02),
        joint_names=np.array(["hip", "knee"]),
    )

    dataset = load_npz(path)

    np.testing.assert_array_equal(dataset.timestamp_s, np.array([0.0, 0.02]))
    np.testing.assert_array_equal(dataset.velocity_rad_s, velocity)
    np.testing.assert_array_equal(dataset.acceleration_rad_s2, acceleration)
    np.testing.assert_array_equal(dataset.torque_nm, torque)
    assert dataset.joint_names == ["hip", "knee"]
    assert not dataset.velocity_rad_s.flags.writeable


def test_load_npz_accepts_project2_validation_arrays_with_matching_suffix(tmp_path) -> None:
    path = tmp_path / "prepared_validation.npz"
    np.savez(
        path,
        dq_joint_val=np.array([[1.0], [2.0]]),
        ddv_joint_val=np.array([[3.0], [4.0]]),
        friction_target_val=np.array([[5.0], [6.0]]),
        dt=np.array(0.1),
    )

    dataset = load_npz(path, split="val")

    np.testing.assert_array_equal(dataset.timestamp_s, np.array([0.0, 0.1]))
    np.testing.assert_array_equal(dataset.velocity_rad_s, np.array([[1.0], [2.0]]))
    np.testing.assert_array_equal(dataset.acceleration_rad_s2, np.array([[3.0], [4.0]]))
    np.testing.assert_array_equal(dataset.torque_nm, np.array([[5.0], [6.0]]))


def test_load_npz_explicit_split_uses_supplied_validation_data(tmp_path) -> None:
    path = tmp_path / "prepared_splits.npz"
    np.savez(
        path,
        dq_joint_train=np.array([[1.0], [2.0]]),
        ddv_joint_train=np.array([[3.0], [4.0]]),
        friction_target_train=np.array([[5.0], [6.0]]),
        dq_joint_val=np.array([[10.0], [20.0]]),
        ddv_joint_val=np.array([[30.0], [40.0]]),
        friction_target_val=np.array([[50.0], [60.0]]),
        dt=np.array(0.1),
    )

    default_dataset = load_npz(path)
    validation_dataset = load_npz(path, split="val")
    all_dataset = load_npz(path, split="all")

    np.testing.assert_array_equal(default_dataset.velocity_rad_s[:, 0], [1.0, 2.0])
    np.testing.assert_array_equal(validation_dataset.velocity_rad_s[:, 0], [10.0, 20.0])
    np.testing.assert_array_equal(all_dataset.velocity_rad_s[:, 0], [1.0, 2.0, 10.0, 20.0])
    np.testing.assert_allclose(all_dataset.timestamp_s, [0.0, 0.1, 0.2, 0.3])


def test_load_npz_rejects_unknown_split(tmp_path) -> None:
    path = tmp_path / "generic.npz"
    np.savez(path, time=[0.0], dq=[1.0], tau=[2.0])

    with pytest.raises(ValueError, match="split"):
        load_npz(path, split="test")


def test_offline_cli_selects_prepared_validation_split(tmp_path) -> None:
    input_path = tmp_path / "prepared_splits.npz"
    output_dir = tmp_path / "result"
    sample_count = 40
    velocity = np.linspace(-2.0, 2.0, sample_count)[:, None]
    acceleration = np.sin(np.linspace(0.0, 2.0 * np.pi, sample_count))[:, None]
    torque = 0.2 * np.sign(velocity) + 0.1 * velocity + 0.05 * acceleration
    np.savez(
        input_path,
        dq_joint_train=np.zeros_like(velocity),
        ddv_joint_train=np.zeros_like(acceleration),
        friction_target_train=np.zeros_like(torque),
        dq_joint_val=velocity,
        ddv_joint_val=acceleration,
        friction_target_val=torque,
        dt=np.array(0.01),
    )

    completed = subprocess.run(
        [
            sys.executable,
            str(Path(__file__).parents[2] / "experiment" / "identify_from_file.py"),
            "--input",
            str(input_path),
            "--split",
            "val",
            "--output-dir",
            str(output_dir),
            "--no-plots",
        ],
        check=False,
        capture_output=True,
        text=True,
    )

    assert completed.returncode == 0, completed.stderr
    exported = json.loads((output_dir / "result.json").read_text())
    assert exported["joints"]["joint_00"]["valid"] is True


def test_load_npz_accepts_generic_keys_and_normalizes_single_joint_arrays(tmp_path) -> None:
    path = tmp_path / "generic.npz"
    np.savez(path, time=np.array([0.0, 0.1]), dq=np.array([1.0, 2.0]), tau=np.array([3.0, 4.0]))

    dataset = load_npz(path)

    assert dataset.velocity_rad_s.shape == (2, 1)
    np.testing.assert_array_equal(dataset.torque_nm, np.array([[3.0], [4.0]]))


def test_load_csv_reports_missing_mapped_column(tmp_path) -> None:
    path = tmp_path / "measurements.csv"
    path.write_text("time,velocity\n0.0,1.0\n", encoding="utf-8")

    with pytest.raises(ValueError, match="torque"):
        load_csv(
            path,
            {"timestamp_s": "time", "velocity_rad_s": "velocity", "torque_nm": "torque"},
        )


def test_load_csv_normalizes_explicit_single_joint_columns(tmp_path) -> None:
    path = tmp_path / "measurements.csv"
    path.write_text("time,velocity,torque\n0.0,1.0,3.0\n0.1,2.0,4.0\n", encoding="utf-8")

    dataset = load_csv(
        path,
        {"timestamp_s": "time", "velocity_rad_s": "velocity", "torque_nm": "torque"},
    )

    np.testing.assert_array_equal(dataset.velocity_rad_s, np.array([[1.0], [2.0]]))
    np.testing.assert_array_equal(dataset.torque_nm, np.array([[3.0], [4.0]]))


def test_load_csv_accepts_explicit_wide_multi_joint_columns(tmp_path) -> None:
    path = tmp_path / "wide_measurements.csv"
    path.write_text(
        "time,dq_hip,dq_knee,tau_hip,tau_knee\n0.0,1.0,2.0,3.0,4.0\n",
        encoding="utf-8",
    )

    dataset = load_csv(
        path,
        {
            "timestamp_s": "time",
            "velocity_rad_s": ["dq_hip", "dq_knee"],
            "torque_nm": ["tau_hip", "tau_knee"],
        },
    )

    np.testing.assert_array_equal(dataset.velocity_rad_s, np.array([[1.0, 2.0]]))
    np.testing.assert_array_equal(dataset.torque_nm, np.array([[3.0, 4.0]]))


def test_feedback_metadata_tolerates_missing_and_reordered_timestamps(tmp_path):
    path = tmp_path / "raw.csv"
    path.write_text('feedback_received_timestamp_s\n0.01\n""\n0.02\n0.015\n')
    info = _identify_from_file_module()._input_metadata(path)
    assert info["feedback_missing_timestamp_count"] == 1
    assert info["feedback_out_of_order_count"] == 1
    assert info["feedback_max_interval_s"] == pytest.approx(0.01)


def test_input_metadata_preserves_capture_status_and_load(tmp_path):
    path = tmp_path / "input.csv"
    path.write_text("timestamp_s,velocity_rad_s,torque_nm\n0,1,1\n")
    (tmp_path / "metadata.json").write_text(json.dumps({
        "status": "aborted", "axis_side": "output", "load_description": "fixture",
    }))
    info = _identify_from_file_module()._input_metadata(path)
    assert info["capture_status"] == "aborted"
    assert info["load_description"] == "fixture"


def test_plot_histogram_uses_bounded_bins(tmp_path, fitted_result, monkeypatch):
    import matplotlib.axes
    calls = []
    original = matplotlib.axes.Axes.hist

    def track_histogram(self, values, *args, **kwargs):
        calls.append(kwargs.get("bins"))
        assert isinstance(kwargs.get("bins"), int) and kwargs["bins"] <= 100
        return original(self, values, *args, **kwargs)

    monkeypatch.setattr(matplotlib.axes.Axes, "hist", track_histogram)
    samples = 500
    velocity = np.ones((samples, 1))
    torque = np.full((samples, 1), 0.55)
    torque[0] = 1e6
    dataset = IdentificationDataset(
        timestamp_s=np.arange(samples) * 0.002,
        velocity_rad_s=velocity,
        torque_nm=torque,
        acceleration_rad_s2=np.zeros((samples, 1)),
        joint_names=["hip"],
    )
    plot_identification(dataset, fitted_result, tmp_path)
    assert len(calls) == 2
    assert all(isinstance(count, int) and 1 <= count <= 100 for count in calls)
