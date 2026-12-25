"""
Shortest paths with different minimum turning radii for left and right turns.

Problem and candidate family: E. Bakolas and P. Tsiotras, "Optimal synthesis
of the asymmetric sinistral/dextral Markov-Dubins problem," Journal of
Optimization Theory and Applications, 150(2), 233-250, 2011.
https://doi.org/10.1007/s10957-011-9841-3

The closed-form durations use signed radii, as in Wilson, Gupta, and
Wettergren, IEEE Transactions on Robotics, 2025.

No third-party dependencies. Source: https://dubinspaths.com
"""

import math

TWO_PI = 2.0 * math.pi
WORDS = ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")


def _sweep(d, start, end):
    """Turn angle in [0, 2 pi) in direction d (+1 left, -1 right)."""
    a = (d * (end - start)) % TWO_PI
    return 0.0 if a > TWO_PI - 1e-9 else a


def _clamp(q):
    return max(-1.0, min(1.0, q))


def solve_word(p0, p1, word, r_left, r_right):
    """Segment lengths of every path with the given word (poses are (x, y, th))."""
    radius = {"L": r_left, "R": -r_right, "S": 0.0}
    direction = {"L": 1, "R": -1}
    r1, r2, r3 = (radius[c] for c in word)
    a = p1[0] - p0[0] + r1 * math.sin(p0[2]) - r3 * math.sin(p1[2])
    b = p1[1] - p0[1] - r1 * math.cos(p0[2]) + r3 * math.cos(p1[2])
    d, base = math.hypot(a, b), -math.atan2(-b, a)
    d1, d3 = direction[word[0]], direction[word[2]]

    if word[1] == "S":
        r31 = r3 - r1
        sq = d * d - r31 * r31
        if sq < -1e-12:
            return []
        th1 = base + math.asin(_clamp(-r31 / d)) if d > 1e-12 else p0[2]
        return [(abs(r1) * _sweep(d1, p0[2], th1), math.sqrt(max(0.0, sq)),
                 abs(r3) * _sweep(d3, th1, p1[2]))]

    r12, r23 = r1 - r2, r2 - r3
    if d < 1e-12:
        return []
    q1 = (d * d + r12 * r12 - r23 * r23) / (2 * r12 * d)
    q2 = (d * d + r23 * r23 - r12 * r12) / (2 * r23 * d)
    if abs(q1) > 1 + 1e-12 or abs(q2) > 1 + 1e-12:
        return []
    q1, q2 = _clamp(q1), _clamp(q2)
    out = []
    # One solution on each side of the line between the outer circle centers.
    for side in (1, -1):
        th1, th2 = (base + (math.pi - math.asin(q) if side > 0 else math.asin(q))
                    for q in (q1, q2))
        out.append((abs(r1) * _sweep(d1, p0[2], th1),
                    abs(r2) * _sweep(-d1, th1, th2),
                    abs(r3) * _sweep(d3, th2, p1[2])))
    return out


def candidates(p0, p1, r_left, r_right):
    """All candidates as (length, word, segment lengths), shortest first."""
    return sorted((sum(seg), word, seg) for word in WORDS
                  for seg in solve_word(p0, p1, word, r_left, r_right))


def end_pose(p0, word, seg, r_left, r_right):
    """Pose at the end of a path."""
    x, y, th = p0
    for c, s in zip(word, seg):
        if c == "S":
            x, y = x + s * math.cos(th), y + s * math.sin(th)
        else:
            r = r_left if c == "L" else -r_right
            nxt = th + s / r
            x += r * (math.sin(nxt) - math.sin(th))
            y -= r * (math.cos(nxt) - math.cos(th))
            th = nxt
    return x, y, th


if __name__ == "__main__":
    start, goal = (-2.0, -1.0, 0.0), (2.0, 1.0, math.pi)
    length, word, seg = candidates(start, goal, 1.0, 2.0)[0]
    print(word, round(length, 4), [round(v, 4) for v in seg])
    print([round(v, 4) for v in end_pose(start, word, seg, 1.0, 2.0)])
