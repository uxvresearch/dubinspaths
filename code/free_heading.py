"""
Shortest forward path with bounded curvature from a pose to a point when the
final heading is free.

The candidate types (LS, RS, LR, RL) follow the synthesis of X.-N. Bui,
P. Soueres, J.-D. Boissonnat, and J.-P. Laumond, "Shortest path synthesis for
Dubins non-holonomic robot," IEEE ICRA, 1994.

A pose is (x, y, heading). A segment is (letter, length).

No third-party dependencies. Source: https://dubinspaths.com
"""

import math

TAU = 2.0 * math.pi


def mod2pi(a):
    """Wrap an angle into [0, 2 pi), with values near 2 pi set to zero."""
    a %= TAU
    return 0.0 if a > TAU - 1e-9 else a


def candidates(start, point, r):
    """All LS, RS, LR, and RL paths from start to point, shortest first.

    Each candidate is a dict with keys word, length, segments, and heading
    (the final heading). r is the minimum turning radius.
    """
    x0, y0, th0 = start
    px, py = point
    out = []
    for d, first, other in ((1, "L", "R"), (-1, "R", "L")):
        cx = x0 - d * r * math.sin(th0)
        cy = y0 + d * r * math.cos(th0)
        D = math.hypot(px - cx, py - cy)
        ang = math.atan2(py - cy, px - cx)

        # Turn, then a straight line along the tangent through the point.
        if D >= r - 1e-12:
            s = math.sqrt(max(D * D - r * r, 0.0))
            th = ang + d * math.atan2(r, s)
            t = mod2pi(d * (th - th0))
            out.append({"word": first + "S", "length": r * t + s,
                        "segments": [(first, r * t), ("S", s)], "heading": mod2pi(th)})

        # Two turns. The second circle touches the first and passes through
        # the point, so its center is at distance 2r and r from the two.
        if r - 1e-12 <= D <= 3 * r + 1e-12:
            a = (3 * r * r + D * D) / (2 * D)
            h = math.sqrt(max(4 * r * r - a * a, 0.0))
            ex, ey = math.cos(ang), math.sin(ang)
            for side in (1, -1):
                c2x = cx + a * ex - side * h * ey
                c2y = cy + a * ey + side * h * ex
                mx, my = 0.5 * (cx + c2x), 0.5 * (cy + c2y)
                th = math.atan2(my - cy, mx - cx) + d * math.pi / 2
                t = mod2pi(d * (th - th0))
                u = mod2pi(-d * (math.atan2(py - c2y, px - c2x) - math.atan2(my - c2y, mx - c2x)))
                out.append({"word": first + other, "length": r * (t + u),
                            "segments": [(first, r * t), (other, r * u)],
                            "heading": mod2pi(th - d * u)})
    return sorted(out, key=lambda c: c["length"])


def shortest(start, point, r):
    """The shortest candidate."""
    return candidates(start, point, r)[0]


def end_pose(start, segments, r):
    """Pose reached by following the segments from start."""
    x, y, th = start
    for letter, length in segments:
        if letter == "S":
            x += length * math.cos(th)
            y += length * math.sin(th)
        else:
            d = 1 if letter == "L" else -1
            th1 = th + d * length / r
            x += d * r * (math.sin(th1) - math.sin(th))
            y -= d * r * (math.cos(th1) - math.cos(th))
            th = th1
    return x, y, th


if __name__ == "__main__":
    best = shortest((0.0, 0.0, 0.0), (-1.0, 1.0), 1.0)
    print(best["word"], round(best["length"], 6), round(best["heading"], 6))
