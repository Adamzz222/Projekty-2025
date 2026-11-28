"""Gazebo Harmonic transport for the simulation-only demo; no flight commands."""
from collections import deque
from dataclasses import replace
import math
import sys
import threading
import time

# Ubuntu's Gazebo bindings are apt packages, not PyPI packages. Keep the module
# venv's dependencies first and expose only the system Python package directory.
SYSTEM_PACKAGES = "/usr/lib/python3/dist-packages"
if SYSTEM_PACKAGES not in sys.path:
    sys.path.append(SYSTEM_PACKAGES)

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.vector3d_pb2 import Vector3d
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node


class Scene:
    """Set a kinematic car pose, then observe Gazebo's confirmed model pose.

    Position comes from PosePublisher. Analytic velocity / acceleration are
    associated with the matching commanded trajectory point. Unknown poses
    are never turned into target observations.
    """

    def __init__(self, world="gepard_follow"):
        self.node = Node()
        self.world = world
        self.lock = threading.Lock()
        self.commands = deque(maxlen=80)
        self.observation = None
        self.drone = None
        self.sim_time = None
        self.stats_received = 0.0
        self._last_stats_ns = None
        self._pose_stamps = {}
        self._clock_error = None
        self.pose_count = 0
        self.drone_pose_count = 0
        if not self.node.subscribe(Pose_V, "/model/follow_car/pose", self._car_pose):
            raise RuntimeError("Cannot subscribe to Gazebo car ground truth")
        if not self.node.subscribe(Pose_V, "/model/iris/pose", self._drone_pose):
            raise RuntimeError("Cannot subscribe to Gazebo drone ground truth")
        if not self.node.subscribe(WorldStatistics, f"/world/{world}/stats", self._stats):
            raise RuntimeError("Cannot subscribe to Gazebo simulation clock")

    def _stats(self, msg):
        stamp = msg.sim_time.sec * 1_000_000_000 + msg.sim_time.nsec
        with self.lock:
            if self._last_stats_ns is not None and stamp < self._last_stats_ns:
                self._clock_error = "Gazebo simulation clock moved backwards"
                return
            if self._last_stats_ns is None or stamp > self._last_stats_ns:
                self._last_stats_ns = stamp
                self.sim_time = max(self.sim_time or 0, stamp / 1e9)
                self.stats_received = time.monotonic()

    def _new_pose(self, pose):
        """Called with lock held: a repeated physics sample cannot become fresh."""
        if not pose.HasField("header") or not pose.header.HasField("stamp"):
            return False
        stamp = pose.header.stamp.sec * 1_000_000_000 + pose.header.stamp.nsec
        if stamp < 0 or stamp <= self._pose_stamps.get(pose.name, -1):
            return False
        if self.sim_time is not None and self.sim_time - stamp / 1e9 > 0.25:
            return False
        if not all(math.isfinite(v) for v in (pose.position.x, pose.position.y, pose.position.z)):
            return False
        self._pose_stamps[pose.name] = stamp
        # /stats is comparatively slow. PosePublisher's header is the physics
        # clock at 20-50 Hz. The stamp is on each Pose, not on Pose_V.
        self.sim_time = max(self.sim_time or 0, stamp / 1e9)
        return True

    def _car_pose(self, msg):
        capture = time.monotonic_ns()
        for pose in msg.pose:
            if pose.name != "follow_car":
                continue
            north, east = pose.position.y, pose.position.x
            with self.lock:
                if not self._new_pose(pose) or not self.commands:
                    return
                # Prefer the newest command when stationary poses are equal;
                # old moving poses must not keep refreshing an old velocity.
                commanded, state = min(reversed(self.commands),
                    key=lambda item: math.hypot(item[1].north_m - north, item[1].east_m - east))
                if math.hypot(state.north_m - north, state.east_m - east) > 0.02:
                    return
                if capture / 1e9 - commanded > 0.2:
                    return
                self.observation = (capture, replace(state, north_m=north, east_m=east))
                self.pose_count += 1
            return

    def _drone_pose(self, msg):
        for pose in msg.pose:
            if pose.name == "iris":
                with self.lock:
                    if not self._new_pose(pose):
                        return
                    self.drone = (time.monotonic(), pose.position.y,
                                  pose.position.x, pose.position.z)
                    self.drone_pose_count += 1
                return

    def move_car(self, state, timeout_ms=35):
        request = Pose()
        request.name = "follow_car"
        request.position.x, request.position.y = state.east_m, state.north_m
        request.position.z = 0
        yaw = math.pi / 2 - state.heading_rad
        request.orientation.w = math.cos(yaw / 2)
        request.orientation.z = math.sin(yaw / 2)
        with self.lock:
            self.commands.append((time.monotonic(), state))
        ok, reply = self.node.request(f"/world/{self.world}/set_pose", request,
                                      Pose, Boolean, timeout_ms)
        return bool(ok and reply.data)

    def snapshot(self):
        with self.lock:
            return self.sim_time, self.stats_received, self.observation, self.drone

    def clock_error(self):
        with self.lock:
            return self._clock_error

    def follow_car_camera(self, timeout_ms=250):
        ok, reply = self.node.request("/gui/follow", StringMsg(data="follow_car"),
                                      StringMsg, Boolean, timeout_ms)
        if not ok or not reply.data:
            return False
        ok, reply = self.node.request("/gui/follow/offset", Vector3d(x=-12, y=-12, z=14),
                                      Vector3d, Boolean, timeout_ms)
        return bool(ok and reply.data)

    def screenshot(self, directory, timeout_ms=250):
        ok, reply = self.node.request("/gui/screenshot", StringMsg(data=str(directory)),
                                      StringMsg, Boolean, timeout_ms)
        return bool(ok and reply.data)
