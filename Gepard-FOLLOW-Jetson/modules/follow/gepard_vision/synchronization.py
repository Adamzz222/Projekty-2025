"""Match image exposure timestamps to own-aircraft poses without extrapolation."""
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TimedPose:
    sim_ns: int
    received_ns: int
    position_enu: tuple
    quaternion_wxyz: tuple


def slerp(a, b, fraction):
    dot = sum(x*y for x, y in zip(a, b))
    if dot < 0:
        b, dot = tuple(-x for x in b), -dot
    dot = min(1.0, max(-1.0, dot))
    angle = math.acos(dot)
    if angle < 1e-6:
        q = tuple((1-fraction)*x+fraction*y for x, y in zip(a, b))
    else:
        q = tuple((math.sin((1-fraction)*angle)*x+math.sin(fraction*angle)*y)/math.sin(angle)
                  for x, y in zip(a, b))
    length = math.sqrt(sum(v*v for v in q))
    return tuple(v/length for v in q)


class PoseHistory:
    def __init__(self, max_gap_s=.15):
        self.samples = deque(maxlen=100)
        self.max_gap_ns = int(max_gap_s*1e9)

    def add(self, sample):
        if self.samples and sample.sim_ns <= self.samples[-1].sim_ns:
            return False
        values = sample.position_enu + sample.quaternion_wxyz
        if not all(math.isfinite(v) for v in values):
            return False
        if abs(sum(v*v for v in sample.quaternion_wxyz)-1) > .01:
            return False
        self.samples.append(sample)
        return True

    def at(self, sim_ns):
        for right in range(len(self.samples)-1, -1, -1):
            b = self.samples[right]
            if b.sim_ns == sim_ns:
                return b
            if b.sim_ns < sim_ns:
                if right == len(self.samples)-1:
                    return None  # Future pose hasn't arrived; do not extrapolate.
                a, b = b, self.samples[right+1]
                gap = b.sim_ns-a.sim_ns
                if gap > self.max_gap_ns:
                    return None
                fraction = (sim_ns-a.sim_ns)/gap
                return TimedPose(sim_ns, round(a.received_ns+fraction*(b.received_ns-a.received_ns)),
                    tuple(x+fraction*(y-x) for x, y in zip(a.position_enu, b.position_enu)),
                    slerp(a.quaternion_wxyz, b.quaternion_wxyz, fraction))
        return None
