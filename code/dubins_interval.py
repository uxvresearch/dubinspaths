"""
Dubins interval problem: the shortest forward path with bounded curvature
between two points when the start and goal headings are each restricted to an
interval.

The candidate types follow S. G. Manyam et al., "Tightly bounding the shortest
Dubins paths through a sequence of points," J. Intelligent & Robotic Systems,
2017, and P. Vana and J. Faigl, "Optimal solution of the generalized Dubins
interval problem," Robotics: Science and Systems, 2018. The positions are
fixed points here (the generalized problem also allows disk regions).

An interval is (lower bound, width) in radians, measured counterclockwise.
A segment is (letter, length).

Requires dubins_2d.py and free_heading.py in the same folder.
Source: https://dubinspaths.com
"""

import math

import dubins_2d
import free_heading
from free_heading import TAU, mod2pi


def inside(th, interval):
    lo, width = interval
    a = (th - lo) % TAU
    return a <= width + 1e-9 or a >= TAU - 1e-9


def bounds(interval):
    lo, width = interval
    return [lo] if width < 1e-12 else [lo, lo + width]


def candidates(p, q, first, second, r):
    """All candidate paths from point p to point q, shortest first.

    first and second are the heading intervals at p and q. Each candidate is
    a dict with keys word, length, segments, start_heading, and goal_heading.
    """
    out = []
    dx, dy = q[0] - p[0], q[1] - p[1]
    l = math.hypot(dx, dy)

    def add(word, segments, th0, th1):
        if inside(th0, first) and inside(th1, second):
            out.append({"word": word, "length": sum(s for _, s in segments),
                        "segments": segments, "start_heading": mod2pi(th0),
                        "goal_heading": mod2pi(th1)})

    # Straight line.
    line = math.atan2(dy, dx)
    add("S", [("S", l)], line, line)

    # Both headings at interval bounds: the six Dubins words.
    for th0 in bounds(first):
        for th1 in bounds(second):
            d = l / r
            a, b = mod2pi(th0 - line), mod2pi(th1 - line)
            for word, tpq in dubins_2d._candidates(a, b, d).items():
                # A turn of 2 pi from round-off is set to zero.
                tpq = [v if k == "S" else mod2pi(v) for k, v in zip(word, tpq)]
                add(word, [(k, v * r) for k, v in zip(word, tpq)], th0, th1)

    # Start heading at a bound, goal heading free.
    for th0 in bounds(first):
        for c in free_heading.candidates((p[0], p[1], th0), q, r):
            add(c["word"], c["segments"], th0, c["heading"])

    # Goal heading at a bound, start heading free: solve the reversed problem
    # from q to p, then reverse the order of the segments and swap L and R.
    swap = {"L": "R", "R": "L", "S": "S"}
    for th1 in bounds(second):
        for c in free_heading.candidates((q[0], q[1], th1 + math.pi), p, r):
            segments = [(swap[k], v) for k, v in reversed(c["segments"])]
            add("".join(k for k, _ in segments), segments, c["heading"] + math.pi, th1)

    # A single arc longer than half a circle, with both headings free.
    if 1e-12 < l < 2 * r:
        h = math.sqrt(r * r - 0.25 * l * l)
        for side in (1, -1):
            cx = 0.5 * (p[0] + q[0]) - side * h * dy / l
            cy = 0.5 * (p[1] + q[1]) + side * h * dx / l
            a0 = math.atan2(p[1] - cy, p[0] - cx)
            a1 = math.atan2(q[1] - cy, q[0] - cx)
            for d, letter in ((1, "L"), (-1, "R")):
                turn = mod2pi(d * (a1 - a0))
                if turn > math.pi:
                    add(letter, [(letter, r * turn)], a0 + d * math.pi / 2, a1 + d * math.pi / 2)

    return sorted(out, key=lambda c: c["length"])


def shortest(p, q, first, second, r):
    """The shortest candidate, or None."""
    out = candidates(p, q, first, second, r)
    return out[0] if out else None


if __name__ == "__main__":
    best = shortest((-2.0, 0.0), (2.0, 1.0), (1.0, 0.5), (-2.0, 1.0), 1.0)
    print(best["word"], round(best["length"], 6))
