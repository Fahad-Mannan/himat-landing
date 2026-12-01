"""Gazebo camera over gz-transport (SITL tests of the field app on the OMEN; no ROS).

Image time: Gazebo stamps images in sim time. The app clock is time.monotonic(). The sim -> monotonic offset is
the sliding MINIMUM of (monotonic receipt - sim time) over the /clock messages of the last 5 s (least-delayed
clock message; real-time factor ~1 in our runs), and image time = sim stamp + offset.
(Until 2026-11-29 it was receipt time - (latest /clock - stamp); with a stale /clock sample that made the 1.6 MP
down images 15-33 ms too late, bimodal; found by analysis/field_app_shadow_compare.py.)
Needs the system Python (gz bindings are built against numpy 1.26 there, like the ROS apriltag wrapper).
"""
from __future__ import annotations

import collections
import threading
import time

import numpy as np

from .cameras import Frame


class GzCamera:
    name = "gz"

    def __init__(self, topic, clock_topic="/clock"):
        from gz.transport13 import Node
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.clock_pb2 import Clock
        self.node = Node()
        self.cv = threading.Condition()
        self.latest = None
        self.sim_now = None
        self.clk = collections.deque()          # (monotonic receipt, sim) of recent /clock messages
        self.seq = 0
        self.width = self.height = None
        self.node.subscribe(Image, topic, self._img)
        self.node.subscribe(Clock, clock_topic, self._clock)
        self.info = {"camera": topic, "driver": "gz-transport13", "clock_topic": clock_topic}

    def _clock(self, m):
        t_rx = time.monotonic()
        self.sim_now = m.sim.sec + 1e-9 * m.sim.nsec
        with self.cv:
            self.clk.append((t_rx, self.sim_now))
            while self.clk and t_rx - self.clk[0][0] > 5.0:
                self.clk.popleft()

    def sim_to_mono(self):
        with self.cv:
            return min(tr - ts for tr, ts in self.clk) if self.clk else None

    def _img(self, m):
        t_rx = time.monotonic_ns()
        stamp = m.header.stamp.sec + 1e-9 * m.header.stamp.nsec
        a = np.frombuffer(m.data, np.uint8)
        h, w = m.height, m.width
        if a.size == h * w * 3:
            import cv2
            g = cv2.cvtColor(a.reshape(h, w, 3), cv2.COLOR_RGB2GRAY)
        else:
            g = a.reshape(h, w)
        off = self.sim_to_mono()
        t_sensor = int((stamp + off) * 1e9) if off is not None else t_rx
        with self.cv:
            self.seq += 1
            self.width, self.height = w, h
            self.latest = Frame(g, t_sensor, t_rx, self.seq, {"sim_stamp": stamp})
            self.cv.notify_all()

    def read(self):
        with self.cv:
            s = self.seq
            if not self.cv.wait_for(lambda: self.seq > s, timeout=5.0):
                raise RuntimeError("no gz image")
            return self.latest

    def close(self):
        pass
