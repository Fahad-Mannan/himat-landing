"""gps_error_injector: drives SITL SIM_GPS_GLITCH_X/Y with a seeded Gauss-Markov GPS error.

SITL ONLY. Connects to ArduPilot SITL SERIAL1 (tcp:127.0.0.1:5762, MAVLink2) over a plain socket and sends
PARAM_SET (own encoder, mavlink_lite.py); it never talks to MAVROS and the controller never sees the injected error.
Parameters: level (G1/G2/custom), run_seed, sigma_h / tau (override, for sweeps), levels_yaml,
lat_deg (world latitude for m->deg), mavlink_url, rate_hz (5, = SIM_GPS_HZ),
gps_free (false): GPS-free runs (M6) - when /himat/ext_nav_active becomes true (EKF switched to tag external
nav), set SIM_GPS_DISABLE 1 (GPS denied for the rest of the run) and log it on /himat/sim/gps_disabled.
Publishes /himat/sim/gps_error (geometry_msgs/Vector3Stamped: x = east, y = north [m], z = 1 if a
step glitch is active) for logging.
"""
from __future__ import annotations

import rclpy
import yaml
from geometry_msgs.msg import Vector3Stamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
import socket

from rclpy.node import Node

from .mavlink_lite import param_set_v2

from .gps_model import GpsErrorProcess, derive_seed, metres_to_deg


class Injector(Node):
    def __init__(self):
        super().__init__("gps_error_injector")
        level = self.declare_parameter("level", "G1").value
        run_seed = int(self.declare_parameter("run_seed", 0).value)
        levels = yaml.safe_load(open(self.declare_parameter("levels_yaml", "").value))
        spec = dict(levels.get(level, {}))
        for k in ("sigma_h", "tau"):
            v = self.declare_parameter(k, -1.0).value
            if v >= 0:
                spec[k] = v
        self.lat = float(self.declare_parameter("lat_deg", -35.363262).value)
        self.addr = (self.declare_parameter("sitl_host", "127.0.0.1").value,
                     int(self.declare_parameter("sitl_port", 5762).value))
        rate = float(self.declare_parameter("rate_hz", 5.0).value)
        seed = derive_seed(run_seed, level)
        self.proc = GpsErrorProcess(spec["sigma_h"], spec["tau"], seed, dt=1.0 / rate,
                                    glitch_m=spec.get("glitch_m", 0.0), glitch_s=spec.get("glitch_s", 0.0),
                                    glitch_every_s=spec.get("glitch_every_s", 0.0))
        self.get_logger().info(f"level {level} {spec} run_seed {run_seed} -> seed {seed}; SITL {self.addr}")
        self.sock = None
        self.seq = 0
        self.n_sent = 0
        self.pub = self.create_publisher(Vector3Stamped, "/himat/sim/gps_error", 20)
        self.acc_sent = 0
        self.sigma = float(spec["sigma_h"])
        self.gps_free = bool(self.declare_parameter("gps_free", False).value)
        self.gps_disabled_sent = 0
        self.dis_pub = self.create_publisher(Bool, "/himat/sim/gps_disabled",
                                             QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if self.gps_free:
            self.create_subscription(Bool, "/himat/ext_nav_active", self._extnav,
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0 / rate, self._tick)

    def _extnav(self, m):
        if m.data and self.gps_disabled_sent == 0:
            self.gps_disabled_sent = 1
            self.get_logger().info("ext nav active -> SIM_GPS_DISABLE 1")
            self.dis_pub.publish(Bool(data=True))

    def _connect(self):
        try:
            s = socket.create_connection(self.addr, timeout=1.0)
            s.setblocking(False)
            self.sock = s
            self.get_logger().info("connected to SITL SERIAL1")
        except OSError:
            self.sock = None

    def _set(self, name, value):
        if self.sock is None:
            return
        try:
            self.sock.sendall(param_set_v2(self.seq, 250, 190, 1, 1, name, value))
            self.seq = (self.seq + 1) & 0xFF
            self.n_sent += 1
        except (BlockingIOError, OSError):
            self.sock = None

    def _drain(self):
        try:
            while self.sock is not None and self.sock.recv(65536):
                pass
        except (BlockingIOError, OSError):
            pass

    def _tick(self):
        if self.sock is None:
            self._connect()
        self._drain()
        t = self.get_clock().now().nanoseconds * 1e-9
        if 0 < self.gps_disabled_sent <= 10:             # repeat: no ack handling
            self._set("SIM_GPS_DISABLE", 1.0)
            self.gps_disabled_sent += 1
        e = self.proc.at(t)
        dlat, dlon = metres_to_deg(e[1], e[0], self.lat)
        self._set("SIM_GPS_GLITCH_X", dlat)
        self._set("SIM_GPS_GLITCH_Y", dlon)
        if self.sock is not None and self.acc_sent < 5:   # SIM_GPS_ACC = sigma_h (repeat: no ack handling)
            self._set("SIM_GPS_ACC", self.sigma)
            self.acc_sent += 1
        m = Vector3Stamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "enu"
        m.vector.x, m.vector.y = float(e[0]), float(e[1])
        m.vector.z = 1.0 if self.proc.glitch_active() else 0.0
        self.pub.publish(m)


def main():
    rclpy.init()
    node = Injector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
