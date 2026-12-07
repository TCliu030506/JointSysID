import numpy as np
import pytest

from raitdog_identification_core.signal import (
    estimate_acceleration,
    select_valid_samples,
    valid_sample_masks,
)


def test_estimate_acceleration_recovers_constant_acceleration_away_from_endpoints() -> None:
    time_s = np.linspace(0.0, 2.0, 101)
    velocity_rad_s = (3.0 * time_s + 1.0)[:, None]

    acceleration = estimate_acceleration(
        time_s, velocity_rad_s, method="savgol", window=11, polyorder=2
    )

    np.testing.assert_allclose(acceleration[5:-5], 3.0, atol=1e-12)


def test_estimate_acceleration_rejects_non_increasing_timestamps() -> None:
    with pytest.raises(ValueError, match="strictly increasing"):
        estimate_acceleration(
            np.array([0.0, 0.1, 0.1]),
            np.zeros((3, 1)),
            method="savgol",
            window=3,
            polyorder=1,
        )


def test_estimate_acceleration_supports_jittered_loop_timestamps() -> None:
    time = np.array([0.0, 0.001, 0.003, 0.0045, 0.007, 0.01, 0.012])
    velocity = np.column_stack([3.0 * time + 1, -2.0 * time])
    acceleration = estimate_acceleration(time, velocity, method="savgol", window=5, polyorder=2)
    np.testing.assert_allclose(acceleration[:, 0], 3.0, atol=1e-10)
    np.testing.assert_allclose(acceleration[:, 1], -2.0, atol=1e-10)

@pytest.mark.parametrize("window, polyorder", [(4, 2), (5, 5), (3, 3)])
def test_estimate_acceleration_rejects_invalid_savgol_configuration(
    window: int, polyorder: int
) -> None:
    with pytest.raises(ValueError):
        estimate_acceleration(
            np.arange(7, dtype=float),
            np.zeros((7, 1)),
            method="savgol",
            window=window,
            polyorder=polyorder,
        )


def test_select_valid_samples_filters_one_joint() -> None:
    velocity = np.array([0.2, 0.01, np.nan, -0.2])
    acceleration = np.array([1.0, 3.0, 5.0, 7.0])
    torque = np.array([9.0, 11.0, 13.0, 15.0])

    filtered_velocity, filtered_acceleration, filtered_torque, mask = select_valid_samples(
        velocity, acceleration, torque, velocity_deadband=0.1
    )

    np.testing.assert_array_equal(mask, np.array([True, False, False, True]))
    np.testing.assert_array_equal(filtered_velocity[:, 0], np.array([0.2, -0.2]))
    np.testing.assert_array_equal(filtered_acceleration[:, 0], np.array([1.0, 7.0]))
    np.testing.assert_array_equal(filtered_torque[:, 0], np.array([9.0, 15.0]))


def test_select_valid_samples_rejects_multi_joint_input() -> None:
    values = np.ones((4, 2))

    with pytest.raises(ValueError, match="one joint"):
        select_valid_samples(values, values, values, velocity_deadband=0.1)


def test_valid_sample_masks_keep_excited_joint_when_neighbor_is_stationary() -> None:
    velocity = np.array([[0.0, 0.2], [0.0, -0.3], [0.0, np.nan]])
    acceleration = np.ones((3, 2))
    torque = np.ones((3, 2))

    masks = valid_sample_masks(velocity, acceleration, torque, velocity_deadband=0.1)

    np.testing.assert_array_equal(
        masks,
        np.array([[False, True], [False, True], [False, False]]),
    )
