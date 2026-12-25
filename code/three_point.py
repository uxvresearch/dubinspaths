"""
Shortest Dubins path through three points: the headings are given at the
first and last points, and the path passes through a middle point with a free
heading.

Problem: Z. Chen and T. Shima, "Shortest Dubins paths through three points,"
Automatica, 105, pp. 368-375, 2019, doi:10.1016/j.automatica.2019.04.007.

This file does not implement the polynomial method of that paper. The heading
at the middle point is found by a one-dimensional numerical search, separately
for each pair of Dubins words.

A configuration is (x, y, heading).

Requires dubins_2d.py and path_to_circle.py in the same directory.
Source: https://dubinspaths.com
"""

import math

from dubins_2d import TWO_PI
from path_to_circle import WORDS, golden, words

GRID = 720   # samples of the middle heading


def _arc_headings(p0, mid, p1, r):
    """Headings at mid if it lies on a turning circle of the start or goal."""
    out = []
    for x, y, th in (p0, p1):
        for sigma in (1, -1):
            cx, cy = x - sigma * r * math.sin(th), y + sigma * r * math.cos(th)
            if abs(math.hypot(mid[0] - cx, mid[1] - cy) - r) < 1e-9 * r:
                out.append(math.atan2(mid[1] - cy, mid[0] - cx) + sigma * math.pi / 2)
    return out


def candidates(p0, mid, p1, r):
    """The best path of each pair of words, sorted by length.

    p0, p1: (x, y, heading). mid: (x, y).
    """
    step = TWO_PI / GRID
    first = [words(p0, (mid[0], mid[1], i * step), r) for i in range(GRID)]
    second = [words((mid[0], mid[1], i * step), p1, r) for i in range(GRID)]
    found = []
    for w1 in WORDS:
        for w2 in WORDS:
            values = [a[w1][0] + b[w2][0] if w1 in a and w2 in b else math.inf
                      for a, b in zip(first, second)]

            def length(th):
                a = words(p0, (mid[0], mid[1], th), r)
                b = words((mid[0], mid[1], th), p1, r)
                return a[w1][0] + b[w2][0] if w1 in a and w2 in b else math.inf

            best = None
            for i, v in enumerate(values):
                if v < math.inf and v <= values[i - 1] and v <= values[(i + 1) % GRID]:
                    th, value = golden(length, (i - 1) * step, (i + 1) * step)
                    if v < value:
                        th, value = i * step, v
                    if best is None or value < best[0]:
                        best = (value, th)
            # An isolated minimum at these headings is missed by the sampling.
            for th in _arc_headings(p0, mid, p1, r):
                value = length(th)
                if value < math.inf and (best is None or value < best[0] - 1e-9):
                    best = (value, th)
            if best:
                m = (mid[0], mid[1], best[1])
                found.append({"words": (w1, w2), "heading": best[1] % TWO_PI,
                              "length": best[0],
                              "tpq": (words(p0, m, r)[w1][1], words(m, p1, r)[w2][1])})
    return sorted(found, key=lambda c: c["length"])


if __name__ == "__main__":
    best = candidates((-4.0, -2.0, 1.5), (0.0, 2.0), (4.0, -2.0, -1.5), 1.0)[0]
    print(f"words {best['words'][0]} + {best['words'][1]}, "
          f"middle heading {best['heading']:.4f} rad, length {best['length']:.4f}")
