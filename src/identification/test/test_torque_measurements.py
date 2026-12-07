import numpy as np
import pytest

from raitdog_identification_core.io import load_csv


MAPPING = {
    "timestamp_s": "timestamp_s",
    "velocity_rad_s": "velocity_rad_s",
    "mit_target_torque_nm": "mit_target_torque_nm",
    "sensor_torque_nm": "sensor_torque_nm",
}


def test_fit_input_is_target_less_sensor_not_feedback(tmp_path):
    path = tmp_path / "samples.csv"
    path.write_text("timestamp_s,velocity_rad_s,mit_target_torque_nm,sensor_torque_nm,torque_nm\n"
                    "0,1,3.2,0.7,99\n1,-1,-2,-0.5,99\n")
    dataset = load_csv(path, MAPPING)
    np.testing.assert_allclose(dataset.torque_nm[:, 0], [2.5, -1.5])


@pytest.mark.parametrize("sensor", ["", "nan", "inf"])
def test_missing_or_nonfinite_sensor_is_rejected(tmp_path, sensor):
    path = tmp_path / "samples.csv"
    path.write_text("timestamp_s,velocity_rad_s,mit_target_torque_nm,sensor_torque_nm\n"
                    f"0,1,3,{sensor}\n")
    with pytest.raises(ValueError, match="sensor"):
        load_csv(path, MAPPING)
