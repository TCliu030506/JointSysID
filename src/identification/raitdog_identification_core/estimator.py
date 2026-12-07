"""Constrained linear estimators for offline RaitDog joint identification."""

from __future__ import annotations

import math

import numpy as np
from numpy.typing import ArrayLike, NDArray
from scipy.optimize import lsq_linear

from .signal import select_valid_samples
from .types import IdentificationConfig, JointIdentificationResult, RobotIdentificationResult


SEVERE_CONDITION_NUMBER = 1.0e12


def _vector(values: ArrayLike, name: str) -> NDArray[np.float64]:
    array = np.asarray(values, dtype=float)
    if array.ndim == 2 and array.shape[1] == 1:
        array = array[:, 0]
    if array.ndim != 1:
        raise ValueError(f"{name}: expected shape (N,) or (N, 1), got {array.shape}")
    return array


def _validate_config(config: IdentificationConfig) -> None:
    if not isinstance(config, IdentificationConfig):
        raise ValueError("config: expected IdentificationConfig")


def build_regressor(
    velocity_rad_s: ArrayLike, acceleration_rad_s2: ArrayLike
) -> NDArray[np.float64]:
    """Build ``[Coulomb, viscous, inertia]`` torque-model columns."""
    velocity = _vector(velocity_rad_s, "velocity_rad_s")
    acceleration = _vector(acceleration_rad_s2, "acceleration_rad_s2")
    if velocity.shape != acceleration.shape:
        raise ValueError("velocity_rad_s and acceleration_rad_s2 must share shape")
    return np.column_stack((np.sign(velocity), velocity, acceleration))


def _invalid_result(sample_count: int, warnings: list[str]) -> JointIdentificationResult:
    return JointIdentificationResult(
        0.0,
        0.0,
        0.0,
        float("nan"),
        float("nan"),
        float("nan"),
        float("nan"),
        sample_count,
        0,
        False,
        warnings,
        float("nan"),
    )


def _relative_rmse(prediction: NDArray[np.float64], target: NDArray[np.float64]) -> float:
    torque_rms = float(np.sqrt(np.mean(np.square(target))))
    if torque_rms == 0.0:
        return float("nan")
    return float(np.sqrt(np.mean(np.square(prediction - target))) / torque_rms)


def fit_joint(
    velocity_rad_s: ArrayLike,
    acceleration_rad_s2: ArrayLike,
    torque_nm: ArrayLike,
    config: IdentificationConfig,
) -> JointIdentificationResult:
    """Fit one joint with non-negative Tikhonov-regularized least squares."""
    _validate_config(config)
    velocity = _vector(velocity_rad_s, "velocity_rad_s")
    acceleration = _vector(acceleration_rad_s2, "acceleration_rad_s2")
    torque = _vector(torque_nm, "torque_nm")
    if velocity.shape != acceleration.shape or velocity.shape != torque.shape:
        raise ValueError("velocity_rad_s, acceleration_rad_s2, and torque_nm must share shape")

    valid_velocity, valid_acceleration, valid_torque, _ = select_valid_samples(
        velocity, acceleration, torque, config.velocity_deadband
    )
    valid_velocity = valid_velocity[:, 0]
    valid_acceleration = valid_acceleration[:, 0]
    valid_torque = valid_torque[:, 0]
    sample_count = valid_torque.size
    if sample_count < config.min_samples:
        return _invalid_result(
            sample_count,
            [f"insufficient valid samples: got {sample_count}, need {config.min_samples}"],
        )

    validation_count = int(math.floor(sample_count * config.validation_fraction))
    train_count = sample_count - validation_count
    if train_count < 3:
        return _invalid_result(sample_count, ["insufficient training samples after validation split"])

    # A suffix of the valid sample index is held out, making the split stable.
    train_velocity, validation_velocity = valid_velocity[:train_count], valid_velocity[train_count:]
    train_acceleration = valid_acceleration[:train_count]
    validation_acceleration = valid_acceleration[train_count:]
    train_torque, validation_torque = valid_torque[:train_count], valid_torque[train_count:]
    regressor = build_regressor(train_velocity, train_acceleration)
    regressor_rank = int(np.linalg.matrix_rank(regressor))
    condition_number = float(np.linalg.cond(regressor.T @ regressor))
    augmented_regressor = np.vstack(
        (regressor, np.sqrt(config.regularization) * np.eye(regressor.shape[1]))
    )
    augmented_torque = np.concatenate((train_torque, np.zeros(regressor.shape[1])))
    solver = None
    if config.solver == "ols":
        parameters, *_ = np.linalg.lstsq(regressor, train_torque, rcond=None)
        unconstrained = parameters
    else:
        unconstrained, *_ = np.linalg.lstsq(augmented_regressor, augmented_torque, rcond=None)
        solver = lsq_linear(augmented_regressor, augmented_torque, bounds=(0.0, np.inf))
        parameters = solver.x
    warnings: list[str] = []
    if regressor_rank < regressor.shape[1]:
        warnings.append(
            f"regressor is rank deficient: rank {regressor_rank} of {regressor.shape[1]}"
        )
    if not np.isfinite(condition_number) or condition_number >= SEVERE_CONDITION_NUMBER:
        warnings.append(
            "regressor is severely ill-conditioned: "
            f"condition number {condition_number:.6g}"
        )
    material_threshold = max(1e-10, float(np.max(np.abs(unconstrained))) * 1e-6)
    if np.any(unconstrained < -material_threshold):
        warnings.append("unconstrained solution contains materially negative parameters")
    if config.solver == "ols" and np.any(parameters < -1e-9):
        warnings.append("ordinary least squares solution contains negative parameters")
    if solver is not None and np.any(solver.active_mask == -1):
        warnings.append("constrained solver reached a non-negative parameter bound")
    if solver is not None and not solver.success:
        warnings.append(f"constrained solver did not converge: {solver.message}")

    training_prediction = regressor @ parameters
    validation_prediction = build_regressor(validation_velocity, validation_acceleration) @ parameters
    rmse = float(np.sqrt(np.mean(np.square(training_prediction - train_torque))))
    validation_rmse = (
        float(np.sqrt(np.mean(np.square(validation_prediction - validation_torque))))
        if validation_count
        else float("nan")
    )
    relative_rmse = _relative_rmse(training_prediction, train_torque)
    validation_relative_rmse = (
        _relative_rmse(validation_prediction, validation_torque)
        if validation_count
        else float("nan")
    )
    if not np.isfinite(relative_rmse):
        warnings.append("training torque RMS is zero; relative RMSE is undefined")
    if validation_count and not np.isfinite(validation_relative_rmse):
        warnings.append("validation torque RMS is zero; relative RMSE is undefined")

    return JointIdentificationResult(
        float(parameters[0]),
        float(parameters[1]),
        float(parameters[2]),
        rmse,
        validation_rmse,
        relative_rmse,
        condition_number,
        train_count,
        validation_count,
        bool((solver is None or solver.success) and regressor_rank == regressor.shape[1]
             and (config.solver != "ols" or np.all(parameters >= -1e-9))),
        warnings,
        validation_relative_rmse,
        regressor_rank,
    )


def predict_torque(
    result: JointIdentificationResult,
    velocity_rad_s: ArrayLike,
    acceleration_rad_s2: ArrayLike,
) -> NDArray[np.float64]:
    """Evaluate the fitted output-axis torque model."""
    return build_regressor(velocity_rad_s, acceleration_rad_s2) @ np.array(
        [result.f_coulomb, result.b_viscous, result.inertia]
    )


def fit_robot(
    velocity_rad_s: ArrayLike,
    acceleration_rad_s2: ArrayLike,
    torque_nm: ArrayLike,
    joint_names: list[str],
    config: IdentificationConfig,
) -> RobotIdentificationResult:
    """Fit exactly 16 robot joints independently, preserving supplied order."""
    velocity = np.asarray(velocity_rad_s, dtype=float)
    acceleration = np.asarray(acceleration_rad_s2, dtype=float)
    torque = np.asarray(torque_nm, dtype=float)
    if velocity.ndim != 2 or acceleration.shape != velocity.shape or torque.shape != velocity.shape:
        raise ValueError("velocity_rad_s, acceleration_rad_s2, and torque_nm must share shape (N, 16)")
    if velocity.shape[1] != 16:
        raise ValueError(f"velocity_rad_s: expected shape (N, 16), got {velocity.shape}")
    if len(joint_names) != 16:
        raise ValueError(f"joint_names: expected length 16, got {len(joint_names)}")

    return fit_joint_collection(velocity, acceleration, torque, joint_names, config)


def fit_joint_collection(
    velocity_rad_s: ArrayLike,
    acceleration_rad_s2: ArrayLike,
    torque_nm: ArrayLike,
    joint_names: list[str],
    config: IdentificationConfig,
) -> RobotIdentificationResult:
    """Fit an arbitrary non-empty collection of joints independently."""
    velocity = np.asarray(velocity_rad_s, dtype=float)
    acceleration = np.asarray(acceleration_rad_s2, dtype=float)
    torque = np.asarray(torque_nm, dtype=float)
    if velocity.ndim != 2 or acceleration.shape != velocity.shape or torque.shape != velocity.shape:
        raise ValueError(
            "velocity_rad_s, acceleration_rad_s2, and torque_nm must share shape (N, J)"
        )
    if velocity.shape[1] < 1:
        raise ValueError("velocity_rad_s: expected at least one joint column")
    if len(joint_names) != velocity.shape[1]:
        raise ValueError(
            f"joint_names: expected length {velocity.shape[1]}, got {len(joint_names)}"
        )
    if len(set(joint_names)) != len(joint_names) or not all(
        isinstance(name, str) for name in joint_names
    ):
        raise ValueError("joint_names: expected unique string names")

    joint_results = {
        name: fit_joint(velocity[:, index], acceleration[:, index], torque[:, index], config)
        for index, name in enumerate(joint_names)
    }
    return RobotIdentificationResult(
        joint_names=list(joint_names),
        joint_results=joint_results,
        metadata={"joint_count": velocity.shape[1], "sample_count": velocity.shape[0]},
    )
