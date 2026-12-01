"""plnd_bridge: landing-tag (ID 1) observations from the down camera -> MAVLink LANDING_TARGET.

Feeds ArduPilot's built-in precision landing (PLND_TYPE=1, PLND_ORIENT=25 down). ArduPilot accepts a
position only with position_valid=1 and frame=MAV_FRAME_BODY_FRD; it uses (x, y, z)/distance as the
line of sight and PLND_CAM_POS_* for the camera lever arm, so (x, y, z) is the camera->tag vector in
body FRD axes.

transport:
  mavros_raw (default): mavros_msgs/LandingTarget on /mavros/landing_target/raw (MAVROS landing_target
      plugin with listen_lt=true; its BODY_FRD branch converts FLU->FRD, so we publish body FLU).
      NOT ~/pose: that path always applies ENU->NED regardless of mav_frame.
  mavlink_direct (SITL fallback): own MAVLink2 encoder to SITL SERIAL2 (tcp 127.0.0.1:5763).
"""
from __future__ import annotations

import socket

import numpy as np
import rclpy
import yaml
from mavros_msgs.msg import LandingTarget
from rclpy.node import Node
from himat_msgs.msg import TagObservationArray

MAV_FRAME_BODY_FRD = 12          # MAVLink value; the MAVROS raw path switches on MAVLink MAV_FRAME
VISION_FIDUCIAL = 2


class PlndBridge(Node):
    def __init__(self):
        super().__init__("plnd_bridge")
        cams = yaml.safe_load(open(self.declare_parameter("cameras_yaml", "").value))
        self.cam = self.declare_parameter("camera", "down").value
        self.tag_id = int(self.declare_parameter("tag_id", 1).value)
        self.tag_size = float(self.declare_parameter("tag_size_m", 0.169).value)
        self.transport = self.declare_parameter("transport", "mavros_raw").value
        self.R_bc = np.array(cams[self.cam]["T_body_optical"]["R"], float)
        self.n = 0
        if self.transport == "mavros_raw":
            self.pub = self.create_publisher(LandingTarget, "/mavros/landing_target/raw", 20)
        else:
            from himat_simtools.mavlink_lite import landing_target_v2
            self.enc = landing_target_v2
            self.addr = ("127.0.0.1", int(self.declare_parameter("sitl_port", 5763).value))
            self.sock, self.seq = None, 0
        self.create_subscription(TagObservationArray, "/himat/tags", self._tags, 20)
        self.create_timer(5.0, lambda: self.get_logger().info(f"sent {self.n} LANDING_TARGET ({self.transport})"))

    def _tags(self, m):
        for o in m.observations:
            if o.camera != self.cam or o.tag_id != self.tag_id:
                continue
            v_flu = self.R_bc @ np.array([o.p_cam.x, o.p_cam.y, o.p_cam.z])   # camera->tag, body FLU axes
            dist = float(np.linalg.norm(v_flu))
            size = float(2 * np.arctan(self.tag_size / (2 * dist)))
            if self.transport == "mavros_raw":
                lt = LandingTarget()
                lt.header.stamp = o.header.stamp
                lt.header.frame_id = "landing_target_0"
                lt.target_num = 0
                lt.frame = MAV_FRAME_BODY_FRD
                lt.distance = dist
                lt.size = [size, size]
                lt.pose.position.x, lt.pose.position.y, lt.pose.position.z = (float(a) for a in v_flu)
                lt.type = VISION_FIDUCIAL
                self.pub.publish(lt)
            else:
                v_frd = np.array([v_flu[0], -v_flu[1], -v_flu[2]])
                t_us = o.header.stamp.sec * 1_000_000 + o.header.stamp.nanosec // 1000
                self._send(self.enc(self.seq, 250, 191, t_us, *v_frd, dist, size_x=size, size_y=size))
                self.seq = (self.seq + 1) & 0xFF
            self.n += 1

    def _send(self, b):
        try:
            if self.sock is None:
                self.sock = socket.create_connection(self.addr, timeout=1.0)
                self.sock.setblocking(False)
            self.sock.sendall(b)
            try:
                while self.sock.recv(65536):
                    pass
            except BlockingIOError:
                pass
        except OSError:
            self.sock = None


def main():
    rclpy.init()
    n = PlndBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
