"""
Feasible Dubins paths under a bounded velocity disturbance.

A. Wolek and C. Woolsey, "Feasible Dubins paths in presence of unknown,
unsteady velocity disturbances," Journal of Guidance, Control, and Dynamics,
38(4), 2015. https://doi.org/10.2514/1.G000629

The airspeed is one, so the disturbance bound eps (ratio of the maximum
disturbance speed to the airspeed) equals the maximum disturbance speed.

Requires dubins_2d.py in the same directory.
"""
import math
from dubins_2d import _candidates, mod2pi, sample_path


def feasible_radius(r, eps):
    """Eq. (4) of the reference: R0' = R0 (1 + eps)^2."""
    if not 0 <= eps < 1:
        raise ValueError("eps must be in [0, 1)")
    return r * (1 + eps) ** 2


def candidates(p0, p1, r, eps):
    """All Dubins words planned with R0', sorted by length: [(word, length, tpq)]."""
    R = feasible_radius(r, eps)
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    th = math.atan2(dy, dx)
    c = _candidates(mod2pi(p0[2] - th), mod2pi(p1[2] - th), math.hypot(dx, dy) / R)
    return sorted(((w, sum(t) * R, t) for w, t in c.items()), key=lambda x: x[1])


def robust_path(p0, p1, r, eps):
    """Return (word, length, (t, p, q), planning radius)."""
    word, length, tpq = candidates(p0, p1, r, eps)[0]
    return word, length, tpq, feasible_radius(r, eps)


def turn_ratio(chi, kappa, w, r):
    """Turn rate needed to stay on a path segment in a constant disturbance w,
    divided by the turn rate limit 1/r. chi is the ground course and kappa the
    signed curvature of the path."""
    c = w[0] * math.cos(chi) + w[1] * math.sin(chi)
    q = math.sqrt(c * c + 1 - w[0] ** 2 - w[1] ** 2)
    return r * abs(kappa) * (c + q) ** 2 / q


if __name__ == "__main__":
    p0, p1 = (0.0, 0.0, 0.0), (4.0, 2.0, math.pi / 2)
    word, length, tpq, R = robust_path(p0, p1, r=1.0, eps=0.25)
    print(word, length, R)
    print(sample_path(p0, word, tpq, R, 0.05)[-1])
