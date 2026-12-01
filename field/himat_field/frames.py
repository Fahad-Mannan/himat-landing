"""MAVLink (NED / FRD) <-> ROS-convention (ENU / FLU) conversions, identical to what MAVROS does, so the
pure-Python HiMAT core sees the same frames on the Pi as through MAVROS in SITL.

  position   : ENU = (N->y, E->x): (x_e, y_e, z_e) = (y_n, x_n, -z_n)
  attitude   : R_enu_flu = R_NE @ R_ned_frd @ R_FF,  R_NE = [[0,1,0],[1,0,0],[0,0,-1]], R_FF = diag(1,-1,-1)
  velocity   : same swap as position
  yaw        : yaw_ned = pi/2 - yaw_enu
SET_POSITION_TARGET_LOCAL_NED with velocity + yaw: type_mask = MASK_VEL_YAW (same bits as the ROS node).
"""
from __future__ import annotations

import math

import numpy as np

R_NE = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
R_FF = np.diag([1.0, -1.0, -1.0])
# MAV_FRAME_LOCAL_NED type_mask bits: ignore x,y,z (1,2,4), ax,ay,az (64,128,256), yaw_rate (2048)
MASK_VEL_YAW = 1 | 2 | 4 | 64 | 128 | 256 | 2048


def ned_to_enu(v):
    v = np.asarray(v, float)
    return np.array([v[1], v[0], -v[2]])


enu_to_ned = ned_to_enu     # the swap is its own inverse


def quat_wxyz_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_from_euler_ned(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def att_ned_frd_to_enu_flu(R_ned_frd):
    return R_NE @ np.asarray(R_ned_frd) @ R_FF


def yaw_enu_to_ned(yaw_enu):
    return math.atan2(math.cos(yaw_enu), math.sin(yaw_enu))      # pi/2 - yaw, wrapped


def R_to_quat_xyzw(R):
    from himat_perception.transforms import R_to_quat     # same helper as the ROS localizer
    return R_to_quat(R)
