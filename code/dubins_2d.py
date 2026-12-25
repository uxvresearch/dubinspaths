"""
Dubins path (2D) -- shortest path for a forward-only vehicle with a
bounded turning radius, connecting two configurations (x, y, heading).

Reference: L. E. Dubins, "On Curves of Minimal Length with a Constraint
on Average Curvature, and with Prescribed Initial and Terminal
Positions and Tangents," American Journal of Mathematics, 79(3), 1957.

Parametrization follows A. M. Shkel and V. Lumelsky, "Classification of
the Dubins set," Robotics and Autonomous Systems, 34(4), 2001, as used
in Andrew Walker's dubins-curves C library and S. M. LaValle, Planning
Algorithms, Cambridge University Press, 2006, Section 15.3.

The closed-form expressions for the six words follow src/dubins.c of
dubins-curves (https://github.com/AndrewWalker/Dubins-Curves). This file is
an unofficial Python adaptation of that code.

Notice for dubins-curves (MIT License):

Copyright (c) 2008-2018, Andrew Walker

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.

No third-party dependencies. Source: https://dubinspaths.com
"""

import math

TWO_PI = 2.0 * math.pi


def mod2pi(theta):
    """Wrap an angle into [0, 2*pi)."""
    a = theta % TWO_PI
    # Round-off can give 2*pi for an angle that is zero.
    return 0.0 if TWO_PI - a < 1e-6 else a


def _candidates(alpha, beta, D):
    """All six Dubins path types for the normalized problem (r = 1).

    alpha, beta: start/goal heading relative to the line connecting the
    two configurations. D: distance between the configurations, scaled
    by the turning radius.

    Returns a dict word -> (t, p, q) of segment parameters in radians
    (turn segments) / normalized length (straight segment), or omits a
    word if it has no real solution.
    """
    sa, ca = math.sin(alpha), math.cos(alpha)
    sb, cb = math.sin(beta), math.cos(beta)
    cab = math.cos(alpha - beta)
    out = {}

    # LSL
    tmp0 = D + sa - sb
    p_sq = 2 + D * D - 2 * cab + 2 * D * (sa - sb)
    if p_sq >= -1e-10:
        p = math.sqrt(max(0.0, p_sq))
        tmp1 = math.atan2(cb - ca, tmp0)
        out["LSL"] = (mod2pi(-alpha + tmp1), p, mod2pi(beta - tmp1))

    # RSR
    tmp0 = D - sa + sb
    p_sq = 2 + D * D - 2 * cab + 2 * D * (sb - sa)
    if p_sq >= -1e-10:
        p = math.sqrt(max(0.0, p_sq))
        tmp1 = math.atan2(ca - cb, tmp0)
        out["RSR"] = (mod2pi(alpha - tmp1), p, mod2pi(-beta + tmp1))

    # LSR
    p_sq = -2 + D * D + 2 * cab + 2 * D * (sa + sb)
    if p_sq >= -1e-10:
        p = math.sqrt(max(0.0, p_sq))
        tmp2 = math.atan2(-ca - cb, D + sa + sb) - math.atan2(-2, p)
        out["LSR"] = (mod2pi(-alpha + tmp2), p, mod2pi(-mod2pi(beta) + tmp2))

    # RSL
    p_sq = D * D - 2 + 2 * cab - 2 * D * (sa + sb)
    if p_sq >= -1e-10:
        p = math.sqrt(max(0.0, p_sq))
        tmp2 = math.atan2(ca + cb, D - sa - sb) - math.atan2(2, p)
        out["RSL"] = (mod2pi(alpha - tmp2), p, mod2pi(beta - tmp2))

    # RLR
    tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8
    if abs(tmp) <= 1:
        p = mod2pi(TWO_PI - math.acos(tmp))
        t = mod2pi(alpha - math.atan2(ca - cb, D - sa + sb) + p / 2)
        out["RLR"] = (t, p, mod2pi(alpha - beta - t + p))

    # LRL
    tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8
    if abs(tmp) <= 1:
        p = mod2pi(TWO_PI - math.acos(tmp))
        t = mod2pi(-alpha - math.atan2(ca - cb, D + sa - sb) + p / 2)
        out["LRL"] = (t, p, mod2pi(mod2pi(beta) - alpha - t + p))

    return out


def dubins_shortest_path(p0, p1, r):
    """Shortest Dubins path between two configurations.

    p0, p1: (x, y, heading_rad). r: minimum turning radius (> 0).

    Returns (word, length, (t, p, q)) for the shortest of the six
    candidate words, where length is in the same units as p0/p1 and
    (t, p, q) are the segment parameters for the *unnormalized* (r
    rescaled) path: turn segments in radians, the straight segment in
    length units divided by r (so segment length = param * r for all
    three).
    """
    x0, y0, th0 = p0
    x1, y1, th1 = p1
    dx, dy = x1 - x0, y1 - y0
    D = math.hypot(dx, dy) / r
    theta = math.atan2(dy, dx)
    alpha = mod2pi(th0 - theta)
    beta = mod2pi(th1 - theta)

    best_word, best_len, best_tpq = None, math.inf, None
    for word, tpq in _candidates(alpha, beta, D).items():
        length = sum(tpq) * r
        if length < best_len:
            best_word, best_len, best_tpq = word, length, tpq
    return best_word, best_len, best_tpq


def sample_path(p0, word, tpq, r, step=0.05):
    """Integrate the path forward into a polyline of (x, y, heading)."""
    sign = {"L": 1.0, "S": 0.0, "R": -1.0}
    x, y, th = p0
    pts = [(x, y, th)]
    for letter, length_norm in zip(word, tpq):
        length = length_norm * r
        n = max(1, round(length / step))
        ds = length / n
        s = sign[letter]
        for _ in range(n):
            if letter == "S":
                x += ds * math.cos(th)
                y += ds * math.sin(th)
            else:
                dth = (s / r) * ds
                x += r * (math.sin(th + dth) - math.sin(th)) * s
                y += r * (-math.cos(th + dth) + math.cos(th)) * s
                th += dth
            pts.append((x, y, th))
    return pts


if __name__ == "__main__":
    # Example: a 90-degree turn with radius 1.5
    p0 = (0.0, 0.0, 0.0)
    p1 = (2.0, 2.0, math.pi / 2)
    r = 1.5

    word, length, tpq = dubins_shortest_path(p0, p1, r)
    print(f"shortest word: {word}, length: {length:.4f}")

    path = sample_path(p0, word, tpq, r)

    try:
        import matplotlib.pyplot as plt

        xs = [pt[0] for pt in path]
        ys = [pt[1] for pt in path]
        plt.figure(figsize=(5, 5))
        plt.plot(xs, ys, "-", color="#e8792f", linewidth=2)
        plt.plot(*p0[:2], "o", color="#3fc1be", label="start")
        plt.plot(*p1[:2], "s", color="#3fc1be", label="goal")
        plt.gca().set_aspect("equal")
        plt.title(f"Dubins path ({word}), length = {length:.2f}")
        plt.legend()
        plt.grid(alpha=0.2)
        plt.show()
    except ImportError:
        print("(install matplotlib to see a plot: pip install matplotlib)")
