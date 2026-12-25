"""
Earliest rendezvous of a Dubins car with a point moving on a circle, with the
car's heading matching the direction of motion of the point.

The car has unit speed and turning radius r. The point has speed v on a circle
of center c and radius rho. For each of the six Dubins words, the time t is
scanned until the word length to the pose of the point at time t equals t.
Jumps in the word length are rejected.

Requires path_to_circle.py and dubins_2d.py in the same directory.
Source: https://dubinspaths.com
"""

import math

from path_to_circle import words

WORDS = ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")


def pose(c, rho, direction, a0, v, t):
    """Pose of the moving point at time t. direction: +1 ccw, -1 cw."""
    a = a0 + direction * v * t / rho
    return (c[0] + rho * math.cos(a), c[1] + rho * math.sin(a), a + direction * math.pi / 2)


def rendezvous(p0, c, rho, direction, a0, v, r, t_max=60.0, dt=0.02):
    """Return (t, word, (t_seg, p_seg, q_seg), end_pose), or None."""
    def lag(word, t):
        w = words(p0, pose(c, rho, direction, a0, v, t), r).get(word)
        return math.inf if w is None else w[0] - t

    best = None
    previous = {word: lag(word, 0.0) for word in WORDS}
    for i in range(1, int(t_max / dt) + 1):
        t = i * dt
        for word in WORDS:
            f = lag(word, t)
            if previous[word] > 0 >= f:
                lo, hi = t - dt, t
                for _ in range(50):
                    mid = 0.5 * (lo + hi)
                    if lag(word, mid) > 0:
                        lo = mid
                    else:
                        hi = mid
                if abs(lag(word, hi)) < 1e-6 and (best is None or hi < best[0]):
                    end = pose(c, rho, direction, a0, v, hi)
                    best = (hi, word, words(p0, end, r)[word][1], end)
            previous[word] = f
        if best:
            return best
    return None


if __name__ == "__main__":
    print(rendezvous((-3.5, -2.0, 0.5), (1.5, 0.5), 2.0, 1, 0.0, 0.5, 1.0))
