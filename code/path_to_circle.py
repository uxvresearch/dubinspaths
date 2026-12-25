"""
Shortest Dubins path from a configuration to a target circle, arriving
tangent to the circle.

Problem: S. G. Manyam, D. Casbeer, A. L. Von Moll, and Z. Fuchs, "Shortest
Dubins path to a circle," AIAA Scitech 2019 Forum, doi:10.2514/6.2019-0919.
The general case was analyzed by Z. Chen, "On Dubins paths to a circle,"
Automatica, 117, 2020, doi:10.1016/j.automatica.2020.108996.

This file does not implement the closed-form solutions of those papers. The
final position on the circle is found by a one-dimensional numerical search
over its angle, separately for each of the six Dubins words.

A configuration is (x, y, heading). The direction on the circle is +1
(counterclockwise) or -1 (clockwise).

Requires dubins_2d.py in the same directory. Source: https://dubinspaths.com
"""

import math

from dubins_2d import TWO_PI, _candidates, mod2pi

GRID = 720         # samples of the angle on the circle
ITERATIONS = 50    # golden-section iterations per local minimum
SNAP = 1e-7        # arcs within SNAP of a full turn are set to zero
WORDS = ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")


def words(p0, p1, r):
    """All feasible Dubins words from p0 to p1: {word: (length, (t, p, q))}."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    d = math.hypot(dx, dy) / r
    base = math.atan2(dy, dx)
    out = {}
    raw = _candidates(mod2pi(p0[2] - base), mod2pi(p1[2] - base), d)
    for word, tpq in raw.items():
        tpq = [0.0 if word[i] != "S" and tpq[i] > TWO_PI - SNAP else tpq[i]
               for i in range(3)]
        out[word] = (sum(tpq) * r, tuple(tpq))
    return out


def end_pose(center, rho, direction, angle):
    """Configuration on the circle at the given angle, tangent to it."""
    return (center[0] + rho * math.cos(angle), center[1] + rho * math.sin(angle),
            angle + direction * math.pi / 2)


def golden(f, a, b):
    """Golden-section search for a minimum of f on [a, b]."""
    g = (math.sqrt(5) - 1) / 2
    x1, x2 = b - g * (b - a), a + g * (b - a)
    f1, f2 = f(x1), f(x2)
    for _ in range(ITERATIONS):
        if f1 <= f2:
            b, x2, f2 = x2, x1, f1
            x1 = b - g * (b - a)
            f1 = f(x1)
        else:
            a, x1, f1 = x1, x2, f2
            x2 = a + g * (b - a)
            f2 = f(x2)
    return (x1, f1) if f1 <= f2 else (x2, f2)


def candidates(p0, center, rho, r, directions=(1, -1)):
    """The best path of each word and circle direction, sorted by length."""
    step = TWO_PI / GRID
    found = []
    for direction in directions:
        table = [words(p0, end_pose(center, rho, direction, i * step), r)
                 for i in range(GRID)]
        for word in WORDS:
            values = [row[word][0] if word in row else math.inf for row in table]

            def length(angle):
                row = words(p0, end_pose(center, rho, direction, angle), r)
                return row[word][0] if word in row else math.inf

            best = None
            for i, v in enumerate(values):
                if v < math.inf and v <= values[i - 1] and v <= values[(i + 1) % GRID]:
                    angle, value = golden(length, (i - 1) * step, (i + 1) * step)
                    if v < value:
                        angle, value = i * step, v
                    if best is None or value < best[0]:
                        best = (value, angle)
            if best:
                end = end_pose(center, rho, direction, best[1])
                found.append({"word": word, "direction": direction,
                              "angle": mod2pi(best[1]), "length": best[0],
                              "tpq": words(p0, end, r)[word][1], "end": end})
    return sorted(found, key=lambda c: c["length"])


if __name__ == "__main__":
    best = candidates((-3.0, -2.0, 0.0), (2.0, 1.0), 1.5, 1.0)[0]
    print(f"word {best['word']}, direction {best['direction']:+d}, "
          f"angle {best['angle']:.4f} rad, length {best['length']:.4f}")
