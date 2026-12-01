import math
import numpy as np
from himat_field import frames as F


def test_position_swap():
    assert np.allclose(F.ned_to_enu([1.0, 2.0, -3.0]), [2.0, 1.0, 3.0])
    assert np.allclose(F.enu_to_ned(F.ned_to_enu([0.3, -0.2, 0.7])), [0.3, -0.2, 0.7])


def test_yaw_and_attitude():
    # heading north (NED yaw 0) == ENU yaw +90 deg; body x forward maps to ENU +y
    R = F.att_ned_frd_to_enu_flu(F.R_from_euler_ned(0, 0, 0))
    assert np.allclose(R[:, 0], [0, 1, 0]) and np.allclose(R[:, 2], [0, 0, 1])
    # NED yaw 60 deg (east of north) -> ENU yaw 30 deg
    R = F.att_ned_frd_to_enu_flu(F.R_from_euler_ned(0, 0, math.radians(60)))
    assert abs(math.degrees(math.atan2(R[1, 0], R[0, 0])) - 30.0) < 1e-9
    assert abs(math.degrees(F.yaw_enu_to_ned(math.radians(30))) - 60.0) < 1e-9
    # nose down 5 deg (NED pitch -5) -> FLU body x points below horizontal
    R = F.att_ned_frd_to_enu_flu(F.R_from_euler_ned(0, math.radians(-5), 0))
    assert R[2, 0] < 0


def test_mask_matches_ros_node():
    assert F.MASK_VEL_YAW == 2503
