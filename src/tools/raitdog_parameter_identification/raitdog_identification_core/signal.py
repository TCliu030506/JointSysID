"""Signal processing helpers for offline joint identification."""

import numpy as np
from numpy.typing import ArrayLike, NDArray
from scipy.signal import savgol_filter


def _as_matrix(values: ArrayLike, name: str) -> NDArray[np.float64]:
    array = np.asarray(values, dtype=float)
    if array.ndim == 1:
        array = array[:, None]
    if array.ndim != 2:
        raise ValueError(f"{name}: expected shape (N, J), got {array.shape}")
    return array


def estimate_acceleration(
    time_s: ArrayLike,
    velocity_rad_s: ArrayLike,
    method: str,
    window: int,
    polyorder: int,
) -> NDArray[np.float64]:
    """Estimate joint acceleration from velocity with a Savitzky-Golay derivative."""
    timestamps = np.asarray(time_s, dtype=float)
    velocity = _as_matrix(velocity_rad_s, "velocity_rad_s")
    if timestamps.ndim != 1 or timestamps.shape[0] != velocity.shape[0]:
        raise ValueError("time_s: expected shape (N,) matching velocity_rad_s")
    if not np.all(np.isfinite(timestamps)) or not np.all(np.isfinite(velocity)):
        raise ValueError("time_s and velocity_rad_s must contain only finite values")
    intervals = np.diff(timestamps)
    if timestamps.size < 2 or np.any(intervals <= 0):
        raise ValueError("time_s: values must be strictly increasing")
    if not np.allclose(intervals, intervals[0], rtol=1e-9, atol=0.0):
        raise ValueError("time_s: Savitzky-Golay filtering requires uniform sample spacing")
    if method != "savgol":
        raise ValueError(f"method: expected 'savgol', got {method!r}")
    if not isinstance(window, int) or window <= polyorder or window % 2 == 0:
        raise ValueError("window: expected an odd integer greater than polyorder")
    if not isinstance(polyorder, int) or polyorder < 0:
        raise ValueError("polyorder: expected a non-negative integer")
    if window > timestamps.size:
        raise ValueError("window: cannot exceed the number of samples")

    return savgol_filter(
        velocity,
        window_length=window,
        polyorder=polyorder,
        deriv=1,
        delta=float(intervals[0]),
        axis=0,
        mode="interp",
    )


def select_valid_samples(
    velocity_rad_s: ArrayLike,
    acceleration_rad_s2: ArrayLike,
    torque_nm: ArrayLike,
    velocity_deadband: float,
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64], NDArray[np.bool_]]:
    """Filter samples for exactly one joint and return its one-dimensional mask.

    Use :func:`valid_sample_masks` when evaluating a multi-joint collection.
    """
    velocity = _as_matrix(velocity_rad_s, "velocity_rad_s")
    acceleration = _as_matrix(acceleration_rad_s2, "acceleration_rad_s2")
    torque = _as_matrix(torque_nm, "torque_nm")
    if acceleration.shape != velocity.shape or torque.shape != velocity.shape:
        raise ValueError("velocity_rad_s, acceleration_rad_s2, and torque_nm must share shape")
    if velocity.shape[1] != 1:
        raise ValueError(
            "select_valid_samples accepts exactly one joint; "
            "use valid_sample_masks for multi-joint input"
        )

    masks = valid_sample_masks(velocity, acceleration, torque, velocity_deadband)
    mask = masks[:, 0]
    return velocity[mask], acceleration[mask], torque[mask], mask


def valid_sample_masks(
    velocity_rad_s: ArrayLike,
    acceleration_rad_s2: ArrayLike,
    torque_nm: ArrayLike,
    velocity_deadband: float,
) -> NDArray[np.bool_]:
    """Return an independent ``(N, J)`` validity mask for each joint."""
    velocity = _as_matrix(velocity_rad_s, "velocity_rad_s")
    acceleration = _as_matrix(acceleration_rad_s2, "acceleration_rad_s2")
    torque = _as_matrix(torque_nm, "torque_nm")
    if acceleration.shape != velocity.shape or torque.shape != velocity.shape:
        raise ValueError("velocity_rad_s, acceleration_rad_s2, and torque_nm must share shape")
    if not np.isfinite(velocity_deadband) or velocity_deadband < 0:
        raise ValueError("velocity_deadband: expected a finite non-negative value")

    return (
        np.isfinite(velocity)
        & np.isfinite(acceleration)
        & np.isfinite(torque)
        & (np.abs(velocity) >= velocity_deadband)
    )
