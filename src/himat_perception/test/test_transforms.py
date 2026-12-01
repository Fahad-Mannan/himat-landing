import math

import numpy as np
import pytest

from himat_perception.transforms import (PoseBuffer, R_to_quat, quad_pixel_size, quat_to_R,
                                         slerp, tag_in_frames)


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def test_quat_roundtrip():
    for a in (0.0, 0.7, -2.5, math.pi):
        R = Rz(a) @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])
        assert np.allclose(quat_to_R(R_to_quat(R)), R)


def test_down_camera_tag_directly_below():
    # down camera: optical x = body +x, optical z = body -z (cameras.yaml convention)
    R_bc = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1.0]])
    t_bc = [0.0, 0.0, -0.05]
    # tag 2.95 m along the optical axis, tag z (normal) points back at the camera, tag y = image-top
    R_ct = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1.0]])
    yaw = math.radians(90)  # vehicle facing north
    p_body, p_local, R_lt, rng, view = tag_in_frames(
        [0, 0, 2.95], R_to_quat(R_ct), t_bc, R_bc, [5.0, 7.0, 3.0], R_to_quat(Rz(yaw)))
    assert np.allclose(p_body, [0, 0, -3.0])
    assert np.allclose(p_local, [5.0, 7.0, 0.0])
    assert np.allclose(R_lt[:, 2], [0, 0, 1])          # tag normal up in local frame
    assert rng == pytest.approx(2.95) and view == pytest.approx(0.0, abs=1e-6)


def test_view_angle_oblique():
    R_ct = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0.0]])  # tag normal = -y_cam (pointing up in image)
    *_, view = tag_in_frames([0, 0, 5], R_to_quat(R_ct), [0, 0, 0], np.eye(3), [0, 0, 0], [0, 0, 0, 1])
    assert view == pytest.approx(90.0)


def test_pose_buffer_interpolation_and_extrapolation():
    b = PoseBuffer(2.0)
    q0 = R_to_quat(Rz(0.0)); q1 = R_to_quat(Rz(0.2))
    b.add(10.0, [0, 0, 0], q0)
    b.add(10.1, [1, 0, 0], q1)
    p, q, dt, ex = b.lookup(10.05, 0.05)
    assert np.allclose(p, [0.5, 0, 0]) and not ex
    assert np.allclose(quat_to_R(q), Rz(0.1))
    assert b.lookup(10.2, 0.05) is None
    p, q, dt, ex = b.lookup(10.1, 0.05)               # exact newest stamp: not extrapolated
    assert not ex and dt == 0.0 and np.allclose(p, [1, 0, 0])
    p, q, dt, ex = b.lookup(10.12, 0.05)
    assert ex and dt == pytest.approx(0.02)
    b.add(12.5, [2, 0, 0], q1)           # horizon trims old samples
    assert b.t[0] >= 10.5


def test_slerp_halfway():
    q = slerp(R_to_quat(Rz(0)), R_to_quat(Rz(1.0)), 0.5)
    assert np.allclose(quat_to_R(q), Rz(0.5))


def test_quad_pixel_size():
    assert quad_pixel_size([[0, 0], [10, 0], [10, 10], [0, 10]]) == pytest.approx(10.0)
