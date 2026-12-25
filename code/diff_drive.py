"""
Time-optimal trajectories for a differential drive with bounded wheel speeds
from the conference and journal papers of Balkcom and Mason (2000, 2002).

The wheel speeds are limited to [-1, 1] and the half width of the robot is b,
so |v| + b |omega| <= 1. A time-optimal trajectory consists of turns in place
and straight segments. A segment is ("T", angle) or ("S", length), with
positive values for a left turn and for forward motion.

Trajectories with four or fewer segments are solved in closed form. The
five-segment trajectories of the paper, which occur only for equal start and
goal headings and take the same time as a four-segment one, are not generated.

The module uses only the Python standard library.
Source: https://dubinspaths.com
"""

import math

PI = math.pi
TAU = 2 * math.pi


def wrap(a):
    """Angle in [-pi, pi)."""
    return (a + PI) % TAU - PI


def _four(p0, p1):
    """Turn, straight, turn, straight (b = 1). The middle straight segment has
    the length 2 tan(alpha / 2), where alpha is the angle of the second turn."""
    dx, dy, th1 = p1[0] - p0[0], p1[1] - p0[1], p1[2]
    c = dx * math.sin(th1) - dy * math.cos(th1)
    if not 1e-12 < abs(c) < 4 - 1e-9:
        return
    alpha = math.acos(1 - abs(c) / 2)
    for sigma in (1, -1):                       # direction of the second turn
        gamma = sigma * alpha
        d = math.copysign(1, c) * sigma         # direction of the middle segment
        mid = d * 2 * math.tan(alpha / 2)
        beta = wrap(th1 - p0[2] - gamma)
        h = th1 - gamma
        last = (dx - mid * math.cos(h)) * math.cos(th1) + (dy - mid * math.sin(h)) * math.sin(th1)
        yield [("T", beta), ("S", mid), ("T", gamma), ("S", last)]


def candidates(p0, p1):
    """Extremal trajectories from p0 to p1 = (x, y, heading), for b = 1."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    th0, th1 = p0[2], p1[2]
    dist = math.hypot(dx, dy)
    dth = wrap(th1 - th0)
    # turn, straight, turn
    if dist < 1e-12:
        yield [("T", dth)]
    else:
        bearing = math.atan2(dy, dx)
        for sense in (1, -1):
            heading = bearing if sense > 0 else bearing + PI
            yield [("T", wrap(heading - th0)), ("S", sense * dist), ("T", wrap(th1 - heading))]
    # straight, turn, straight
    det = math.sin(th1 - th0)
    if abs(det) > 1e-9:
        s1 = (dx * math.sin(th1) - dy * math.cos(th1)) / det
        s2 = (dy * math.cos(th0) - dx * math.sin(th0)) / det
        yield [("S", s1), ("T", dth), ("S", s2)]
    # four segments, and the same family traversed in reverse order
    yield from _four(p0, p1)
    for segs in _four(p1, p0):
        yield [(k, -v) for k, v in reversed(segs)]


def solve(start, goal, b=1.0):
    """Return (time, segments) of a time-optimal trajectory."""
    p0 = (start[0] / b, start[1] / b, start[2])
    p1 = (goal[0] / b, goal[1] / b, goal[2])
    best = None
    for segs in candidates(p0, p1):
        t = sum(abs(v) for _, v in segs)
        if best is None or t < best[0] - 1e-12:
            best = (t, segs)
    t, segs = best
    return b * t, [(k, v * b if k == "S" else v) for k, v in segs if abs(v) > 1e-9]


def endpoint(start, segments):
    """Integrate the segments from the start configuration."""
    x, y, th = start
    for kind, v in segments:
        if kind == "T":
            th += v
        else:
            x, y = x + v * math.cos(th), y + v * math.sin(th)
    return x, y, th


if __name__ == "__main__":
    start, goal = (0.0, 0.0, 0.0), (1.0, 2.0, 2.0)
    time, segments = solve(start, goal, b=0.5)
    print(time, segments)
    print(endpoint(start, segments))
