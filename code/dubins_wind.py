"""
Convected Dubins path: minimum time among the six Dubins words for a vehicle
with unit airspeed in a steady, uniform wind (wx, wy) with |w| < 1.

In the air-relative frame the goal position moves as p1 - w*T. The path of
duration T is a Dubins path from p0 to that point, and so T solves
L_word(p1 - w*T) = T. The smallest root over the six words is selected.

Requires dubins_2d.py in the same directory.
"""
import math
from dubins_2d import _candidates, mod2pi, sample_path


def _word(p0, p1, r, w, T, word):
    dx, dy = p1[0] - w[0] * T - p0[0], p1[1] - w[1] * T - p0[1]
    th = math.atan2(dy, dx)
    tpq = _candidates(mod2pi(p0[2] - th), mod2pi(p1[2] - th), math.hypot(dx, dy) / r).get(word)
    return (sum(tpq) * r - T, tpq) if tpq else (None, None)


def convected_path(p0, p1, r, wind, step=0.05):
    """Return (word, T, (t, p, q)); the path is in the air-relative frame."""
    W = math.hypot(*wind)
    if W >= 1:
        raise ValueError("wind speed must be less than the airspeed (1)")
    Tmax = (math.hypot(p1[0] - p0[0], p1[1] - p0[1]) + 8 * math.pi * r) / (1 - W)
    words = ["LSL", "RSR", "LSR", "RSL", "RLR", "LRL"]
    arc = _single_arc(p0, p1, r, wind)
    prev = {k: _word(p0, p1, r, wind, 0.0, k)[0] for k in words}
    T = 0.0
    while T < Tmax:
        T += step
        roots = []
        for k in words:
            f = _word(p0, p1, r, wind, T, k)[0]
            a = prev[k]
            prev[k] = f
            if f is None or a is None or (f > 0) == (a > 0):
                continue
            lo, hi = T - step, T
            for _ in range(60):
                mid = 0.5 * (lo + hi)
                fm = _word(p0, p1, r, wind, mid, k)[0]
                if fm is None or (fm > 0) != (a > 0):
                    hi = mid
                else:
                    lo = mid
            res, tpq = _word(p0, p1, r, wind, hi, k)
            if res is not None and abs(res) < 1e-6:  # reject jumps in L(T)
                roots.append((hi, k, tpq))
        if roots:
            t, k, tpq = min(roots)
            return arc if arc and arc[1] < t else (k, t, tpq)
    return arc


def _single_arc(p0, p1, r, wind):
    """(word, T, tpq) if one arc reaches the goal, else None.

    L(T) jumps at such a time, so the sign test above can miss it.
    """
    found = []
    for sigma, word in ((1, "LSL"), (-1, "RSR")):
        a = mod2pi(sigma * (p1[2] - p0[2]))
        x = p0[0] + sigma * r * (math.sin(p1[2]) - math.sin(p0[2])) + wind[0] * r * a
        y = p0[1] - sigma * r * (math.cos(p1[2]) - math.cos(p0[2])) + wind[1] * r * a
        if a > 0 and math.hypot(x - p1[0], y - p1[1]) < 1e-9 * r:
            found.append((word, r * a, (a, 0.0, 0.0)))
    return min(found, key=lambda c: c[1], default=None)


def ground_path(p0, word, tpq, r, wind, step=0.05):
    """Ground-frame polyline: air-relative path plus wind drift."""
    pts, s = [], 0.0
    air = sample_path(p0, word, tpq, r, step)
    prev = air[0]
    for q in air:
        d = math.hypot(q[0] - prev[0], q[1] - prev[1])
        a = abs(math.remainder(q[2] - prev[2], 2 * math.pi))
        s += r * a if a > 1e-12 else d  # arc length equals elapsed time
        pts.append((q[0] + wind[0] * s, q[1] + wind[1] * s, q[2]))
        prev = q
    return pts
