"""Quaternion interpolation for capture-time own-aircraft pose."""
import math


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
