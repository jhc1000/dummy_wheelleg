import math
from pathlib import Path

import pytest

from robot_control.WheellegController.wheelleg_kinematics import WheellegKinematics


URDF = Path(__file__).resolve().parents[2] / 'robot_description/urdf/dummy_wheelleg.urdf'


def test_zero_angles_match_urdf_joint_origins():
    centers = WheellegKinematics(URDF).wheel_centers([0.0] * 12)
    assert centers['LF'] == pytest.approx((0.2515, 0.38585, -0.6535))
    assert centers['RF'] == pytest.approx((0.2515, -0.37585, -0.6535))


def test_legacy_sign_conversion_and_independent_legs():
    kinematics = WheellegKinematics(URDF)
    angles = [0.0] * 12
    angles[2] = 90.0
    centers = kinematics.wheel_centers(angles)
    assert all(math.isfinite(v) for point in centers.values() for v in point)
    assert centers['LF'][0] > 0.2515
    assert centers['RF'] == pytest.approx(kinematics.wheel_centers([0.0] * 12)['RF'])


@pytest.mark.parametrize('angles', [[0.0] * 11, [float('nan')] * 12])
def test_invalid_angles_rejected(angles):
    with pytest.raises(ValueError):
        WheellegKinematics(URDF).wheel_centers(angles)
