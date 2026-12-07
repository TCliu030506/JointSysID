import numpy as np
import pytest

from raitdog_identification_core import (
    IdentificationConfig,
    IdentificationDataset,
    JointIdentificationResult,
    RobotIdentificationResult,
)


def _joint_result() -> JointIdentificationResult:
    return JointIdentificationResult(0.1, 0.01, 0.2, 0.3, 0.4, 0.05, 12.0, 100, 20, True)


def test_dataset_rejects_complex_numeric_arrays() -> None:
    with pytest.raises(ValueError, match="timestamp_s.*complex"):
        IdentificationDataset(
            timestamp_s=np.array([0.0, 0.1], dtype=np.complex128),
            velocity_rad_s=np.zeros((2, 1)),
            torque_nm=np.zeros((2, 1)),
        )


def test_robot_result_rejects_duplicate_joint_names() -> None:
    with pytest.raises(ValueError, match="joint_names.*duplicate"):
        RobotIdentificationResult(["hip", "hip"], {"hip": _joint_result()})


def test_robot_result_rejects_non_string_joint_names() -> None:
    with pytest.raises(ValueError, match="joint_names.*strings"):
        RobotIdentificationResult(["hip", 1], {"hip": _joint_result(), 1: _joint_result()})


def _config(**overrides: object) -> IdentificationConfig:
    values: dict[str, object] = {
        "velocity_deadband": 0.05,
        "regularization": 1.0e-6,
        "filter_method": "savgol",
        "filter_window": 11,
        "filter_polyorder": 3,
        "validation_fraction": 0.2,
        "min_samples": 25,
    }
    values.update(overrides)
    return IdentificationConfig(**values)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("velocity_deadband", "0.05"),
        ("velocity_deadband", -0.1),
        ("regularization", True),
        ("regularization", -1.0),
        ("filter_method", "median"),
        ("filter_window", 4),
        ("filter_window", 3.0),
        ("filter_polyorder", 0),
        ("filter_polyorder", 11),
        ("validation_fraction", 1.0),
        ("validation_fraction", "0.2"),
        ("min_samples", -1),
        ("min_samples", 2.0),
    ],
)
def test_identification_config_rejects_invalid_field_values(field: str, value: object) -> None:
    with pytest.raises(ValueError, match=f"^{field}:"):
        _config(**{field: value})


def test_identification_config_accepts_nonnegative_zero_values() -> None:
    config = _config(velocity_deadband=0, regularization=0, min_samples=0)

    assert config.velocity_deadband == 0
    assert config.regularization == 0
    assert config.min_samples == 0
