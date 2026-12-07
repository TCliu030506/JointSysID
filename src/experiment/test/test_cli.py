import json
from pathlib import Path

import pytest

from experiment.cli import main, compensation_parameters


def test_compensation_parameters_selects_single_valid_joint(tmp_path):
    path = tmp_path / "result.json"
    path.write_text(json.dumps({"joints": {"joint": {
        "valid": True,
        "parameters": {"coulomb_friction_nm": 0.8, "viscous_damping_nms_rad": 0.3,
                       "equivalent_inertia_kgm2": 0.12},
    }}}))
    assert compensation_parameters(path, None) == (0.8, 0.3, 0.12)


def test_compensation_rejects_invalid_result(tmp_path):
    path = tmp_path / "result.json"
    path.write_text(json.dumps({"joints": {"joint": {"valid": False}}}))
    with pytest.raises(ValueError, match="valid"):
        compensation_parameters(path, None)


def test_invalid_run_name_rejected(tmp_path):
    assert main(["identify", "--run-id", "../escape", "--data-dir", str(tmp_path)]) != 0


def test_identification_requires_sensor_and_fits_torque_difference(tmp_path):
    import csv
    import math

    run = tmp_path / "trial"
    (run / "raw").mkdir(parents=True)
    path = run / "raw/raw_measurements.csv"
    config = Path(__file__).parents[1] / "config/offline_identification.yaml"
    args = ["identify", "--data-dir", str(tmp_path), "--run-id", "trial", "--config", str(config)]
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["timestamp_s", "velocity_rad_s", "mit_target_torque_nm", "sensor_torque_nm"])
        for i in range(300):
            t = i * 0.01
            velocity = math.sin(2 * t)
            acceleration = 2 * math.cos(2 * t)
            model = 0.4 * (1 if velocity > 0 else -1) + 0.2 * velocity + 0.1 * acceleration
            writer.writerow([t, velocity, model + 2, "" if i == 0 else 2])
    assert main(args) != 0
    assert not (run / "identification").exists()
    text = path.read_text().replace(",\n", ",2\n", 1)
    path.write_text(text)
    assert main(args) == 0
    result = json.loads((run / "identification/result.json").read_text())
    fit = result["joints"]["joint_00"]["parameters"]
    assert fit["coulomb_friction_nm"] == pytest.approx(0.4, abs=0.01)
    assert fit["viscous_damping_nms_rad"] == pytest.approx(0.2, abs=0.01)
    assert fit["equivalent_inertia_kgm2"] == pytest.approx(0.1, abs=0.01)
    assert main(["analyze", "--data-dir", str(tmp_path), "--run-id", "trial"]) == 0


def test_analysis_creates_plots_from_recording_and_result(tmp_path):
    import csv

    run = tmp_path / "run_01"
    (run / "raw").mkdir(parents=True)
    (run / "identification").mkdir()
    with (run / "raw/raw_measurements.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["timestamp_s", "position_rad", "velocity_rad_s", "mit_target_torque_nm", "sensor_torque_nm"])
        for index in range(50):
            writer.writerow([index * 0.002, index * 0.01, index * 0.1, 1.0, 0.25])
    result = {"joints": {"motor": {"valid": True, "parameters": {
        "coulomb_friction_nm": 0.8, "viscous_damping_nms_rad": 0.3,
        "equivalent_inertia_kgm2": 0.12}}},
        "metadata": {"filter_method": "savgol", "filter_window": 11, "filter_polyorder": 3}}
    (run / "identification/result.json").write_text(json.dumps(result))
    assert main(["analyze", "--data-dir", str(tmp_path), "--run-id", "run_01"]) == 0
    assert (run / "analysis/signals.png").is_file()
    assert (run / "analysis/residual.png").is_file()


def test_compensation_on_overrides_disabled_configuration(tmp_path, monkeypatch):
    run = tmp_path / "run 01"
    (run / "identification").mkdir(parents=True)
    (run / "identification/result.json").write_text(json.dumps({"joints": {"joint": {
        "valid": True, "parameters": {"coulomb_friction_nm": 1.0,
        "viscous_damping_nms_rad": 2.0, "equivalent_inertia_kgm2": 3.0}}}}))
    captured = []
    monkeypatch.setattr("experiment.cli.run_native", lambda args: captured.append(args) or 0)
    assert main(["compensate", "--data-dir", str(tmp_path), "--run-id", "run 01",
                 "--config", str(tmp_path / "config file.yaml"),
                 "--native-bin-dir", str(tmp_path / "bin"), "--mode", "on", "--dry-run"]) == 0
    assert "--enable-compensation" in captured[0]
    assert captured[0][captured[0].index("--friction") + 1] == "1.0"
    assert Path(captured[0][captured[0].index("--output") + 1]).parts[-2:] == ("compensation", "on")


def test_compensation_comparison_rejects_different_experiment_config(tmp_path, monkeypatch):
    run = tmp_path / "trial"
    (run / "identification").mkdir(parents=True)
    (run / "identification/result.json").write_text(json.dumps({"joints": {"joint": {
        "valid": True, "parameters": {"coulomb_friction_nm": 1.0,
        "viscous_damping_nms_rad": 2.0, "equivalent_inertia_kgm2": 3.0}}}}))
    config = tmp_path / "config.yaml"
    config.write_text("kp: 10\ncompensation_enabled: false\n")
    def execute(command):
        directory = Path(command[command.index("--output") + 1])
        directory.mkdir(parents=True)
        (directory / "compensation_measurements.csv").write_text(
            "phase,timestamp_s,target_position_rad,position_rad,target_velocity_rad_s,velocity_rad_s\n"
            "trajectory,0,0,0,0,0\n")
        return 0
    monkeypatch.setattr("experiment.cli.run_native", execute)
    arguments = ["compensate", "--data-dir", str(tmp_path), "--run-id", "trial",
                 "--config", str(config), "--native-bin-dir", str(tmp_path)]
    assert main(arguments + ["--mode", "off"]) == 0
    config.write_text("kp: 20\ncompensation_enabled: false\n")
    assert main(arguments + ["--mode", "on"]) != 0
    assert not (run / "compensation/on").exists()


def test_interrupt_is_forwarded_and_child_is_waited(monkeypatch):
    import signal
    import sys
    from experiment.cli import run_native

    class Child:
        waits = 0
        received = None
        def wait(self):
            self.waits += 1
            if self.waits == 1:
                raise KeyboardInterrupt
            return 1
        def send_signal(self, value):
            self.received = value
    child = Child()
    monkeypatch.setattr("experiment.cli.subprocess.Popen", lambda *args, **kwargs: child)
    assert run_native(["fake"]) == 1
    assert child.waits == 2
    expected = signal.CTRL_BREAK_EVENT if sys.platform == "win32" else signal.SIGINT
    assert child.received == expected


def test_analysis_compares_compensation_runs(tmp_path):
    import csv

    run = tmp_path / "trial"
    (run / "raw").mkdir(parents=True)
    with (run / "raw/raw_measurements.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["timestamp_s", "position_rad", "velocity_rad_s", "torque_nm"])
        for index in range(20):
            writer.writerow([index * 0.002, 0, 0.1, 1])
    for mode, error in (("off", 0.2), ("on", 0.1)):
        directory = run / "compensation" / mode
        directory.mkdir(parents=True)
        (directory / "compensation_measurements.csv").write_text(
            "phase,timestamp_s,reference_torque_nm,sensor_torque_nm\n"
            f"trajectory,0,1.0,{1.0 - error}\n")
        (directory / "metadata.json").write_text(json.dumps({"status": "completed"}))
        (directory / "experiment_config.json").write_text(json.dumps({"comparison": {"trial": 1}}))
    assert main(["analyze", "--data-dir", str(tmp_path), "--run-id", "trial"]) == 0
    result = json.loads((run / "analysis/compensation_comparison.json").read_text())
    assert result["off"]["torque_error_rms_nm"] == pytest.approx(0.2)
    assert result["on"]["torque_error_rms_nm"] == pytest.approx(0.1)
    assert (run / "analysis/compensation_torque_comparison.png").is_file()


@pytest.mark.parametrize("bad_status, sensor", [("aborted", "0.5"), ("completed", "")])
def test_compensation_comparison_rejects_aborted_or_missing_sensor(tmp_path, bad_status, sensor):
    from experiment.analysis import compare_compensation
    for mode in ("off", "on"):
        directory = tmp_path / "compensation" / mode
        directory.mkdir(parents=True)
        (directory / "metadata.json").write_text(json.dumps({"status": bad_status}))
        (directory / "experiment_config.json").write_text(json.dumps({"comparison": {"trial": 1}}))
        (directory / "compensation_measurements.csv").write_text(
            "phase,timestamp_s,reference_torque_nm,sensor_torque_nm\n"
            f"trajectory,0,1,{sensor}\n")
    with pytest.raises(ValueError):
        compare_compensation(tmp_path, tmp_path)


def test_analysis_can_be_repeated_with_overwrite(tmp_path):
    run = tmp_path / "run"
    (run / "raw").mkdir(parents=True)
    (run / "raw/raw_measurements.csv").write_text(
        "timestamp_s,velocity_rad_s,torque_nm\n0,0.1,1\n0.002,0.2,1\n")
    args = ["analyze", "--data-dir", str(tmp_path), "--run-id", "run"]
    assert main(args) == 0
    assert main(args) != 0
    assert main(args + ["--overwrite"]) == 0


def test_compensation_rejects_a_different_result_file(tmp_path, monkeypatch):
    run = tmp_path / "trial"
    (run / "identification").mkdir(parents=True)
    result = {"joints": {"joint": {"valid": True, "parameters": {
        "coulomb_friction_nm": 1.0, "viscous_damping_nms_rad": 2.0,
        "equivalent_inertia_kgm2": 3.0}}}}
    first = run / "identification/result.json"
    first.write_text(json.dumps(result))
    second = tmp_path / "other.json"
    second.write_text(json.dumps(dict(result, metadata={"run": "other"})))
    config = tmp_path / "config.yaml"
    config.write_text("kp: 10\n")
    def execute(command):
        directory = Path(command[command.index("--output") + 1])
        directory.mkdir(parents=True)
        (directory / "compensation_measurements.csv").write_text(
            "phase,timestamp_s,target_position_rad,position_rad,target_velocity_rad_s,velocity_rad_s\n"
            "trajectory,0,0,0,0,0\n")
        return 0
    monkeypatch.setattr("experiment.cli.run_native", execute)
    args = ["compensate", "--data-dir", str(tmp_path), "--run-id", "trial",
            "--config", str(config), "--native-bin-dir", str(tmp_path)]
    assert main(args + ["--mode", "off"]) == 0
    assert main(args + ["--mode", "on", "--parameters", str(second)]) != 0


def test_failed_analysis_leaves_no_partial_output(tmp_path):
    run = tmp_path / "broken"
    (run / "raw").mkdir(parents=True)
    (run / "identification").mkdir()
    (run / "raw/raw_measurements.csv").write_text(
        "timestamp_s,velocity_rad_s,torque_nm\n0,0.1,1\n0.002,0.2,1\n")
    (run / "identification/result.json").write_text(
        json.dumps({"joints": {"joint": {"valid": False}}}))
    assert main(["analyze", "--data-dir", str(tmp_path), "--run-id", "broken"]) != 0
    assert not (run / "analysis").exists()
