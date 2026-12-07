"""Validated public data types used by the identification pipeline."""

from dataclasses import dataclass, field
from numbers import Integral, Real
from typing import Any

import numpy as np
from numpy.typing import NDArray


# Keep this alias runtime-compatible with older NumPy versions commonly
# shipped by ROS 2 Humble installations. Some of them expose
# ``numpy.typing.NDArray`` but do not support ``np.floating[Any]`` at runtime.
# The project validates concrete dtypes in ``_array`` below; this alias is
# only used for annotations.
FloatArray = np.ndarray


def _array(value: Any, field_name: str) -> np.ndarray:
    """Convert a value to an array and provide a field-specific error."""
    try:
        result = np.asarray(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field_name}: expected a numeric array") from exc
    if not np.issubdtype(result.dtype, np.number):
        raise ValueError(f"{field_name}: expected a numeric array, got dtype {result.dtype}")
    if np.issubdtype(result.dtype, np.complexfloating):
        raise ValueError(
            f"{field_name}: expected a real-valued array, got complex dtype "
            f"{result.dtype} and shape {result.shape}"
        )
    if not np.all(np.isfinite(result)):
        raise ValueError(f"{field_name}: all values must be finite, got shape {result.shape}")
    return result


@dataclass
class IdentificationDataset:
    """Time-series measurements for one identification experiment."""

    timestamp_s: FloatArray
    velocity_rad_s: FloatArray
    torque_nm: FloatArray
    position_rad: FloatArray | None = None
    acceleration_rad_s2: FloatArray | None = None
    joint_names: list[str] | None = None

    def __post_init__(self) -> None:
        self.timestamp_s = _array(self.timestamp_s, "timestamp_s")
        self.velocity_rad_s = _array(self.velocity_rad_s, "velocity_rad_s")
        self.torque_nm = _array(self.torque_nm, "torque_nm")

        if self.timestamp_s.ndim != 1:
            raise ValueError(f"timestamp_s: expected shape (N,), got {self.timestamp_s.shape}")
        if self.velocity_rad_s.ndim != 2:
            raise ValueError(
                f"velocity_rad_s: expected shape (N, J), got {self.velocity_rad_s.shape}"
            )
        if self.torque_nm.ndim != 2:
            raise ValueError(f"torque_nm: expected shape (N, J), got {self.torque_nm.shape}")

        sample_count = self.timestamp_s.shape[0]
        joint_shape = self.velocity_rad_s.shape
        if self.velocity_rad_s.shape[0] != sample_count:
            raise ValueError(
                f"velocity_rad_s: first dimension must match timestamp_s ({sample_count}), "
                f"got {self.velocity_rad_s.shape}"
            )
        if self.torque_nm.shape != joint_shape:
            raise ValueError(
                f"torque_nm: expected shape {joint_shape}, got {self.torque_nm.shape}"
            )
        if sample_count > 1 and np.any(np.diff(self.timestamp_s) <= 0):
            raise ValueError(
                f"timestamp_s: values must be strictly increasing, got shape {self.timestamp_s.shape}"
            )

        for field_name in ("position_rad", "acceleration_rad_s2"):
            value = getattr(self, field_name)
            if value is None:
                continue
            value = _array(value, field_name)
            if value.shape != joint_shape:
                raise ValueError(f"{field_name}: expected shape {joint_shape}, got {value.shape}")
            setattr(self, field_name, value)

        if self.joint_names is not None:
            if not all(isinstance(name, str) for name in self.joint_names):
                raise ValueError("joint_names: expected all names to be strings")
            if len(set(self.joint_names)) != len(self.joint_names):
                raise ValueError("joint_names: duplicate names are not allowed")
            if len(self.joint_names) != joint_shape[1]:
                raise ValueError(
                    f"joint_names: expected length {joint_shape[1]}, got {len(self.joint_names)}"
                )


@dataclass(frozen=True)
class IdentificationConfig:
    velocity_deadband: float
    regularization: float
    filter_method: str
    filter_window: int
    filter_polyorder: int
    validation_fraction: float
    min_samples: int
    solver: str = "nonnegative"

    def __post_init__(self) -> None:
        if self.solver not in ("ols", "nonnegative"):
            raise ValueError("solver: expected 'ols' or 'nonnegative'")
        for field_name in ("velocity_deadband", "regularization"):
            value = getattr(self, field_name)
            if isinstance(value, bool) or not isinstance(value, Real):
                raise ValueError(f"{field_name}: expected a real number")
            if not np.isfinite(value) or value < 0:
                raise ValueError(f"{field_name}: expected a finite non-negative value")

        if not isinstance(self.filter_method, str):
            raise ValueError("filter_method: expected a string")
        if self.filter_method != "savgol":
            raise ValueError("filter_method: expected 'savgol'")

        if isinstance(self.filter_window, bool) or not isinstance(self.filter_window, Integral):
            raise ValueError("filter_window: expected an odd integer")
        if self.filter_window < 1 or self.filter_window % 2 == 0:
            raise ValueError("filter_window: expected a positive odd integer")

        if isinstance(self.filter_polyorder, bool) or not isinstance(self.filter_polyorder, Integral):
            raise ValueError("filter_polyorder: expected an integer")
        if self.filter_polyorder < 1:
            raise ValueError("filter_polyorder: expected a value greater than or equal to 1")
        if self.filter_polyorder >= self.filter_window:
            raise ValueError("filter_polyorder: expected a value less than filter_window")

        if isinstance(self.validation_fraction, bool) or not isinstance(self.validation_fraction, Real):
            raise ValueError("validation_fraction: expected a real number")
        if not np.isfinite(self.validation_fraction) or not 0.0 <= self.validation_fraction < 1.0:
            raise ValueError("validation_fraction: expected a finite value in [0, 1)")

        if isinstance(self.min_samples, bool) or not isinstance(self.min_samples, Integral):
            raise ValueError("min_samples: expected an integer")
        if self.min_samples < 0:
            raise ValueError("min_samples: expected a non-negative integer")


@dataclass
class JointIdentificationResult:
    f_coulomb: float
    b_viscous: float
    inertia: float
    rmse_nm: float
    validation_rmse_nm: float
    relative_rmse: float
    condition_number: float
    sample_count: int
    validation_sample_count: int
    valid: bool
    warnings: list[str] = field(default_factory=list)
    validation_relative_rmse: float = float("nan")
    regressor_rank: int | None = None


@dataclass
class RobotIdentificationResult:
    joint_names: list[str]
    joint_results: dict[str, JointIdentificationResult]
    metadata: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not all(isinstance(name, str) for name in self.joint_names):
            raise ValueError("joint_names: expected all names to be strings")
        if len(set(self.joint_names)) != len(self.joint_names):
            raise ValueError("joint_names: duplicate names are not allowed")
        missing = [name for name in self.joint_names if name not in self.joint_results]
        extra = [name for name in self.joint_results if name not in self.joint_names]
        if missing or extra:
            details = []
            if missing:
                details.append(f"missing {missing}")
            if extra:
                details.append(f"unexpected {extra}")
            raise ValueError(f"joint_results: {'; '.join(details)}")
