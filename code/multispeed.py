"""
Generalized multispeed Dubins motion model: Dubins words in which each segment
has its own constant speed.

Method: J. P. Wilson, S. Gupta, and T. A. Wettergren, "Generalized multispeed
Dubins motion model," IEEE Transactions on Robotics, 41, 2861-2878, 2025.
https://doi.org/10.1109/TRO.2025.3554436 (preprint arXiv:2402.01122)
Authors' C++ library (MIT license): https://github.com/LinksLabUConn/GMDM

This file is an unofficial implementation. No third-party dependencies.
Source: https://dubinspaths.com

Notice for GMDM (MIT License), included because the closed-form expressions
closely parallel those in src/gmdm/GMDM.cpp of that library:

Copyright (c) 2025 LinksLabUConn

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
"""

import math

TWO_PI = 2.0 * math.pi
WORDS = ("LSL", "LSR", "RSL", "RSR", "LRL", "RLR")
DIRECTION = {"L": 1, "S": 0, "R": -1}


def speeds(k, v_min, v_max):
    """k uniformly spaced speeds (only v_max if k = 1)."""
    if k == 1:
        return [v_max]
    return [v_min + i * (v_max - v_min) / (k - 1) for i in range(k)]


def _sweep(d, start, end):
    a = (d * (end - start)) % TWO_PI
    return 0.0 if a > TWO_PI - 1e-9 else a


def _clamp(q):
    return max(-1.0, min(1.0, q))


def solve(p0, p1, word, v, w):
    """Segment durations (Propositions III.3 and III.4), or None."""
    d_ = [DIRECTION[c] for c in word]
    r1, r2, r3 = (d * s / w for d, s in zip(d_, v))
    a = p1[0] - p0[0] + r1 * math.sin(p0[2]) - r3 * math.sin(p1[2])
    b = p1[1] - p0[1] - r1 * math.cos(p0[2]) + r3 * math.cos(p1[2])
    d, base = math.hypot(a, b), -math.atan2(-b, a)

    if d_[1] == 0:
        r31 = r3 - r1
        sq = d * d - r31 * r31
        if sq < -1e-12:
            return None
        th1 = base + math.asin(_clamp(-r31 / d)) if d > 1e-12 else p0[2]
        return (_sweep(d_[0], p0[2], th1) / w, math.sqrt(max(0.0, sq)) / v[1],
                _sweep(d_[2], th1, p1[2]) / w)

    r12, r23 = r1 - r2, r2 - r3
    if d < 1e-12:
        return None
    q1 = (d * d + r12 * r12 - r23 * r23) / (2 * r12 * d)
    q2 = (d * d + r23 * r23 - r12 * r12) / (2 * r23 * d)
    if abs(q1) > 1 + 1e-12 or abs(q2) > 1 + 1e-12:
        return None
    th1 = base + math.pi - math.asin(_clamp(q1))
    th2 = base + math.pi - math.asin(_clamp(q2))
    return (_sweep(d_[0], p0[2], th1) / w, _sweep(d_[1], th1, th2) / w,
            _sweep(d_[2], th2, p1[2]) / w)


def candidates(p0, p1, k=2, v_min=0.3, v_max=1.0, w=1.0):
    """All candidates as (time, word, speeds, durations), fastest first.

    As in the paper's GMDM' set, the straight segment is flown at v_max.
    """
    out = []
    vs = speeds(k, v_min, v_max)
    for word in WORDS:
        for v1 in vs:
            for v2 in ([v_max] if word[1] == "S" else vs):
                for v3 in vs:
                    tau = solve(p0, p1, word, (v1, v2, v3), w)
                    if tau:
                        out.append((sum(tau), word, (v1, v2, v3), tau))
    return sorted(out)


def end_pose(p0, word, v, tau, w=1.0):
    """Pose at the end of a path."""
    x, y, th = p0
    for c, s, t in zip(word, v, tau):
        d = DIRECTION[c]
        if d == 0:
            x, y = x + s * t * math.cos(th), y + s * t * math.sin(th)
        else:
            r, nxt = d * s / w, th + d * w * t
            x += r * (math.sin(nxt) - math.sin(th))
            y -= r * (math.cos(nxt) - math.cos(th))
            th = nxt
    return x, y, th


if __name__ == "__main__":
    start, goal = (-1.5, -0.5, math.pi / 2), (1.5, 0.5, math.pi / 2)
    time, word, v, tau = candidates(start, goal)[0]
    print(word, v, round(time, 4), [round(t, 4) for t in tau])
    print([round(q, 4) for q in end_pose(start, word, v, tau)])
