"""
pose_history.py - short time-indexed history of vehicle pose (NED), used for LiDAR latency compensation.

The LiDAR scan reaches the forwarder/processor ~0.1 s after the Vicon pose for the same instant
(measured from scan_data.csv: 0.07-0.14 s). Pairing a scan with the *latest* pose then rotates it by
yaw_rate * latency in the world frame during fast yaw. With compensation enabled, the scan is paired
with the pose at (scan stamp - lidar_latency) instead.

Times are receipt times on the local ROS clock (same clock used to stamp the scans in lidar_data_forwarder).
"""

import bisect
import math
from collections import deque

import numpy as np


def quaternion_slerp(q0, q1, s):
    """Spherical linear interpolation between quaternions [w, x, y, z], s in [0, 1]."""
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:          # take the short path
        q1 = -q1
        dot = -dot
    if dot > 0.9995:       # nearly identical -> normalized lerp
        q = q0 + s * (q1 - q0)
        return q / np.linalg.norm(q)
    theta_0 = math.acos(dot)
    theta = theta_0 * s
    return (math.sin(theta_0 - theta) * q0 + math.sin(theta) * q1) / math.sin(theta_0)


def _lerp(a, b, s):
    return a + s * (b - a)


class _History:
    def __init__(self, maxlen, interp):
        self.t = deque(maxlen=maxlen)
        self.v = deque(maxlen=maxlen)
        self.interp = interp

    def add(self, t, value):
        if self.t and t < self.t[-1]:   # clock jumped back (e.g. sim time reset) -> start over
            self.t.clear()
            self.v.clear()
        self.t.append(t)
        self.v.append(np.asarray(value, dtype=float))

    def at(self, t):
        """Value at time t, interpolated; clamped to the oldest/newest sample. None if empty."""
        n = len(self.t)
        if n == 0:
            return None
        if t <= self.t[0]:
            return self.v[0]
        if t >= self.t[-1]:
            return self.v[-1]
        i = bisect.bisect_left(self.t, t)    # t[i-1] < t <= t[i]
        t0, t1 = self.t[i - 1], self.t[i]
        s = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
        return self.interp(self.v[i - 1], self.v[i], s)


class PoseHistory:
    """Orientation (NED quaternion [w, x, y, z]) and position (NED [x, y, z]) histories."""

    def __init__(self, maxlen=1000):
        self.orientation = _History(maxlen, quaternion_slerp)
        self.position = _History(maxlen, _lerp)

    def add_orientation(self, t, q):
        self.orientation.add(t, q)

    def add_position(self, t, p):
        self.position.add(t, p)

    def orientation_at(self, t):
        return self.orientation.at(t)

    def position_at(self, t):
        return self.position.at(t)
