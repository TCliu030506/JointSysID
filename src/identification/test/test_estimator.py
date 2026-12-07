import numpy as np
import pytest

from raitdog_identification_core import fit_joint_collection
from raitdog_identification_core.estimator import (
    build_regressor,
    fit_joint,
    fit_robot,
    predict_torque,
)
from raitdog_identification_core.types import IdentificationConfig, JointIdentificationResult


def _config(**overrides: object) -> IdentificationConfig:
    values: dict[str, object] = {
        "velocity_deadband": 0.05,
        "regularization": 1e-8,
        "filter_method": "savgol",
        "filter_window": 11,
        "filter_polyorder": 2,
        "validation_fraction": 0.2,
        "min_samples": 30,
    }
    values.update(overrides)
    return IdentificationConfig(**values)  # type: ignore[arg-type]


def _synthetic_measurements() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    rng = np.random.default_rng(8)
    samples = 240
    velocity = np.linspace(-2.0, 2.0, samples)
    velocity[np.abs(velocity) < 0.1] = 0.2
    acceleration = 1.5 * np.sin(np.linspace(0.0, 6.0 * np.pi, samples))
    torque = 0.20 * np.sign(velocity) + 0.035 * velocity + 0.004 * acceleration
    return velocity, acceleration, torque + rng.normal(0.0, 0.002, samples)


def test_fit_joint_recovers_nonnegative_parameters_from_noisy_synthetic_data() -> None:
    velocity, acceleration, torque = _synthetic_measurements()

    result = fit_joint(velocity, acceleration, torque, _config())

    assert result.valid
    assert result.regressor_rank == 3
    np.testing.assert_allclose(
        [result.f_coulomb, result.b_viscous, result.inertia],
        [0.20, 0.035, 0.004],
        rtol=0.05,
    )
    assert result.rmse_nm < 0.01
    assert result.validation_rmse_nm < 0.01
    assert result.validation_relative_rmse < 0.1


def test_ols_recovers_parameters_and_rejects_negative_coefficients() -> None:
    velocity, acceleration, _ = _synthetic_measurements()
    torque = 0.8 * np.sign(velocity) + 0.3 * velocity + 0.12 * acceleration
    config = _config(solver="ols", validation_fraction=0.0)
    result = fit_joint(velocity, acceleration, torque, config)
    assert result.valid
    np.testing.assert_allclose([result.f_coulomb, result.b_viscous, result.inertia],
                               [0.8, 0.3, 0.12], atol=1e-9)
    negative = fit_joint(velocity, acceleration, -torque, config)
    assert not negative.valid
    assert negative.f_coulomb < 0
    assert any("negative" in warning for warning in negative.warnings)


def test_build_regressor_and_prediction_use_distinct_parameter_axes() -> None:
    velocity = np.array([-2.0, 3.0])
    acceleration = np.array([4.0, -5.0])
    result = JointIdentificationResult(0.2, 0.035, 0.004, 0.0, 0.0, 0.0, 1.0, 2, 0, True)

    np.testing.assert_array_equal(
        build_regressor(velocity, acceleration), np.array([[-1.0, -2.0, 4.0], [1.0, 3.0, -5.0]])
    )
    np.testing.assert_allclose(predict_torque(result, velocity, acceleration), [-0.254, 0.285])


def test_fit_joint_marks_insufficient_valid_samples_without_solving() -> None:
    result = fit_joint(
        np.array([0.01, np.nan, 0.02]),
        np.ones(3),
        np.ones(3),
        _config(min_samples=3),
    )

    assert not result.valid
    assert result.sample_count == 0
    assert any("insufficient valid samples" in warning for warning in result.warnings)


def test_fit_joint_enforces_nonnegative_solution_and_reports_active_bound() -> None:
    velocity = np.array([-2.0, -1.0, 1.0, 2.0] * 10)
    acceleration = np.sin(np.linspace(0.0, 4.0 * np.pi, velocity.size))
    torque = -0.5 * np.sign(velocity) - 0.1 * velocity - 0.2 * acceleration

    result = fit_joint(velocity, acceleration, torque, _config(validation_fraction=0.0))

    assert result.valid
    assert min(result.f_coulomb, result.b_viscous, result.inertia) >= 0.0
    assert any("bound" in warning for warning in result.warnings)
    assert any("unconstrained" in warning for warning in result.warnings)


def test_fit_joint_marks_rank_deficient_regressor_invalid() -> None:
    velocity = np.linspace(-2.0, 2.0, 80)
    velocity[np.abs(velocity) < 0.1] = 0.2
    acceleration = 2.0 * velocity
    torque = 0.2 * np.sign(velocity) + 0.1 * velocity

    result = fit_joint(
        velocity,
        acceleration,
        torque,
        _config(validation_fraction=0.0),
    )

    assert not result.valid
    assert any("rank deficient" in warning for warning in result.warnings)
    assert result.regressor_rank < 3


def test_fit_joint_warns_for_severely_ill_conditioned_full_rank_regressor() -> None:
    velocity = np.linspace(-2.0, 2.0, 120)
    velocity[np.abs(velocity) < 0.1] = 0.2
    phase = np.linspace(0.0, 4.0 * np.pi, velocity.size)
    acceleration = velocity + 1.0e-7 * np.sin(phase)
    torque = 0.2 * np.sign(velocity) + 0.1 * velocity + 0.05 * acceleration

    result = fit_joint(
        velocity,
        acceleration,
        torque,
        _config(validation_fraction=0.0),
    )

    assert result.valid
    assert result.condition_number >= 1.0e12
    assert any("ill-conditioned" in warning for warning in result.warnings)


def test_fit_robot_rejects_non_16_joint_input() -> None:
    velocity, acceleration, torque = _synthetic_measurements()
    velocity_matrix = np.column_stack((velocity, velocity))
    acceleration_matrix = np.column_stack((acceleration, acceleration))
    torque_matrix = np.column_stack((torque, torque))

    with pytest.raises(ValueError, match="\\(N, 16\\)"):
        fit_robot(velocity_matrix, acceleration_matrix, torque_matrix, ["joint_0", "joint_1"], _config())


def test_fit_robot_preserves_provided_16_joint_order() -> None:
    velocity, acceleration, torque = _synthetic_measurements()
    scales = np.linspace(1.0, 1.5, 16)
    velocity_matrix = velocity[:, None] * scales
    acceleration_matrix = acceleration[:, None] * scales
    torque_matrix = 0.2 * np.sign(velocity_matrix) + 0.035 * velocity_matrix + 0.004 * acceleration_matrix
    names = [f"joint_{index}" for index in range(16)]

    result = fit_robot(velocity_matrix, acceleration_matrix, torque_matrix, names, _config())

    assert result.joint_names == names
    assert list(result.joint_results) == names
    assert result.metadata["joint_count"] == 16


def test_fit_joint_collection_supports_project2_width_and_preserves_order() -> None:
    velocity, acceleration, torque = _synthetic_measurements()
    velocity_matrix = np.tile(velocity[:, None], (1, 12))
    acceleration_matrix = np.tile(acceleration[:, None], (1, 12))
    torque_matrix = np.tile(torque[:, None], (1, 12))
    names = [f"project2_joint_{index}" for index in range(12)]

    result = fit_joint_collection(
        velocity_matrix,
        acceleration_matrix,
        torque_matrix,
        names,
        _config(),
    )

    assert result.joint_names == names
    assert list(result.joint_results) == names
    assert result.metadata["joint_count"] == 12
