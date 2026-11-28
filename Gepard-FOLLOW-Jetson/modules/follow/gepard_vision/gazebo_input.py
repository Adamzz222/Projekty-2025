"""SIM_VISION input subscribes ONLY to RGB images and the drone's own pose.

There is intentionally no car-pose subscription, route import, or target truth
argument. Simulation timestamps align image exposure and aircraft attitude.
"""
from collections import deque
from dataclasses import dataclass
import sys
import threading
import time

import numpy as np

sys.path.append('/usr/lib/python3/dist-packages')
from gz.msgs10.image_pb2 import Image, RGB_INT8
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
from .synchronization import PoseHistory, TimedPose


@dataclass(frozen=True)
class Frame:
    sim_ns: int
    received_ns: int
    width: int
    height: int
    step: int
    data: bytes

    def rgb(self):
        return np.frombuffer(self.data, dtype=np.uint8).reshape(self.height, self.step)[:, :self.width*3].reshape(self.height, self.width, 3).copy()


class GazeboVisionInput:
    def __init__(self, max_pose_gap_s=.15):
        self.node = Node()
        self.lock = threading.Lock()
        self.poses = PoseHistory(max_pose_gap_s)
        self.frames = deque(maxlen=32)
        self.last_frame_ns = -1
        self.clock_error = None
        if not self.node.subscribe(Image, '/gepard/drone_camera/image', self._image):
            raise RuntimeError('Cannot subscribe to camera image')
        if not self.node.subscribe(Pose_V, '/model/iris/pose', self._pose):
            raise RuntimeError('Cannot subscribe to own aircraft pose')
        self.display = self.node.advertise('/gepard/vision/image', Image)

    def _image(self, message):
        received = time.monotonic_ns()
        if message.pixel_format_type != RGB_INT8 or not message.HasField('header') or not message.header.HasField('stamp'):
            return
        if not 0 < message.width <= 4096 or not 0 < message.height <= 4096:
            return
        if message.step < message.width*3 or len(message.data) != message.step*message.height:
            return
        stamp = message.header.stamp.sec*1_000_000_000+message.header.stamp.nsec
        with self.lock:
            if stamp < self.last_frame_ns:
                self.clock_error = 'Image exposure clock moved backwards'
                return
            if stamp == self.last_frame_ns:
                return
            self.last_frame_ns = stamp
            self.frames.append(Frame(stamp, received, message.width, message.height, message.step, bytes(message.data)))

    def _pose(self, message):
        received = time.monotonic_ns()
        for pose in message.pose:
            if pose.name != 'iris' or not pose.HasField('header') or not pose.header.HasField('stamp'):
                continue
            sample = TimedPose(pose.header.stamp.sec*1_000_000_000+pose.header.stamp.nsec, received,
                (pose.position.x, pose.position.y, pose.position.z),
                (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z))
            with self.lock:
                self.poses.add(sample)

    def latest(self, delay_s=0):
        cutoff = time.monotonic_ns()-int(delay_s*1e9)
        with self.lock:
            for index in range(len(self.frames)-1, -1, -1):
                frame = self.frames[index]
                if frame.received_ns > cutoff:
                    continue
                pose = self.poses.at(frame.sim_ns)
                if pose is None:
                    continue
                for _ in range(index+1):
                    self.frames.popleft()
                # Interpolated pose receipt is an upper bound on exposure.
                # Capping it at image receipt preserves injected image delay.
                capture_ns = min(frame.received_ns, pose.received_ns)
                return frame, pose, capture_ns
        return None

    def show(self, rgb, sim_ns):
        height, width, _ = rgb.shape
        message = Image(width=width, height=height, step=width*3, pixel_format_type=RGB_INT8,
                        data=np.ascontiguousarray(rgb).tobytes())
        message.header.stamp.sec, message.header.stamp.nsec = divmod(sim_ns, 1_000_000_000)
        self.display.publish(message)
