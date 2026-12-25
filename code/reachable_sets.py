"""Sets of positions reachable by a unit-speed vehicle with a free final heading.

The start is at the origin with the heading along +x, and time equals length.
Models: turning radii r_left and r_right (equal for the Dubins car), the
Reeds-Shepp car, a uniform wind (wx, wy), and the unit sphere with turn circle
radius r <= 1/2. Run this file to plot the sets within time t and at exactly
time t (requires matplotlib).

References:
  E. J. Cockayne and G. W. C. Hall, doi:10.1137/0313012 (Dubins car)
  P. Soueres, J.-Y. Fourquet, and J.-P. Laumond, doi:10.1109/9.310037
  E. Bakolas and P. Tsiotras, doi:10.1007/s10957-011-9841-3 (two radii)
  D. P. Kumar et al., doi:10.1109/ICC61519.2023.10441900 (paths on a sphere)
"""
from math import acos, atan2, cos, hypot, inf, pi, sin, sqrt

TAU = 2 * pi


def mod(a):
    m = a % TAU
    return 0.0 if TAU - m < 1e-9 else m


def min_time(x, y, r_left=1.0, r_right=1.0):
    """Minimum time of a forward vehicle to the point (x, y), from the
    turn-straight and turn-turn paths."""
    best = inf
    for s, r1, r2 in ((1, r_left, r_right), (-1, r_right, r_left)):
        vx, vy = x, y - s * r1
        d2 = vx * vx + vy * vy
        if d2 >= r1 * r1 - 1e-12:
            length = sqrt(max(0.0, d2 - r1 * r1))
            a = mod(atan2(s * vy, vx) + atan2(r1, length))
            best = min(best, r1 * a + length)
        D, d = r1 + r2, sqrt(d2)
        if d < 1e-12:
            continue
        c = (D * D + d2 - r2 * r2) / (2 * D * d)
        if abs(c) > 1 + 1e-12:
            continue
        g = acos(max(-1.0, min(1.0, c)))
        for sign in (1, -1):
            beta = atan2(vy, vx) + sign * g
            a = mod(atan2(cos(beta), -s * sin(beta)))
            c2x, c2y = D * cos(beta), s * r1 + D * sin(beta)
            qx, qy = r1 * cos(beta), s * r1 + r1 * sin(beta)
            b = mod(-s * (atan2(y - c2y, x - c2x) - atan2(qy - c2y, qx - c2x)))
            best = min(best, r1 * a + r2 * b)
    return best


def min_time_reeds_shepp(x, y, r=1.0, n=384):
    """Forward and reverse. A forward or reverse turn-straight or turn-turn
    path, possibly preceded by one arc and a reversal."""
    best = min(min_time(x, y, r, r), min_time(-x, y, r, r))
    for side in (1, -1):
        for d0 in (1, -1):
            for i in range(1, n + 1):
                a = pi * i / n
                if r * a >= best:
                    break
                px, py = d0 * r * sin(a), side * r * (1 - cos(a))
                th = d0 * side * a
                bx = cos(th) * (x - px) + sin(th) * (y - py)
                by = -sin(th) * (x - px) + cos(th) * (y - py)
                best = min(best, r * a + min_time(-d0 * bx, by, r, r))
    return best


def path_end(segments):
    """End point of [(curvature, length), ...] from the origin."""
    x = y = th = 0.0
    for k, h in segments:
        if k:
            x += (sin(th + k * h) - sin(th)) / k
            y -= (cos(th + k * h) - cos(th)) / k
            th += k * h
        else:
            x += h * cos(th)
            y += h * sin(th)
    return x, y


def exact_points(t, r_left=1.0, r_right=1.0, wind=(0.0, 0.0), n=150):
    """End points of turn-straight-turn and turn-turn-turn paths of length t.
    Their union is the set at exactly time t."""
    words = [(1, 0, 1), (1, 0, -1), (-1, 0, 1), (-1, 0, -1), (1, -1, 1), (-1, 1, -1)]
    curvature = {1: 1 / r_left, -1: -1 / r_right, 0: 0.0}
    points = []
    for word in words:
        first = min(t, TAU * (r_left if word[0] > 0 else r_right))
        for i in range(n + 1):
            l1 = first * i / n
            for j in range(n + 1):
                l2 = (t - l1) * j / n
                x, y = path_end([(curvature[w], h) for w, h in zip(word, (l1, l2, t - l1 - l2))])
                points.append((x + wind[0] * t, y + wind[1] * t))
    return points


def min_time_wind(x, y, wx, wy, r=1.0, t_max=40.0, step=0.002):
    """Smallest t for which (x, y) - (wx, wy) t is reached in still air by a
    path of length exactly t. Each path family is followed in t, so a pair of
    roots closer than `step` can be missed."""
    def residuals(t):
        px, py = x - wx * t, y - wy * t
        out = {}
        for s in (1, -1):
            vx, vy = px, py - s * r
            d2 = vx * vx + vy * vy
            if d2 >= r * r:
                length = sqrt(d2 - r * r)
                a = mod(atan2(s * vy, vx) + atan2(r, length))
                out[s, 0] = r * a + length - t
            d = sqrt(d2)
            c = (3 * r * r + d2) / (4 * r * d) if d > 1e-12 else 2.0
            if abs(c) > 1:
                continue
            for sign in (1, -1):
                beta = atan2(vy, vx) + sign * acos(c)
                a = mod(atan2(cos(beta), -s * sin(beta)))
                c2x, c2y = 2 * r * cos(beta), s * r + 2 * r * sin(beta)
                b = mod(-s * (atan2(py - c2y, px - c2x) - atan2(-sin(beta), -cos(beta))))
                out[s, sign] = r * (a + b) - t
        return out

    if hypot(x, y) < 1e-9:
        return 0.0
    previous, t = residuals(0.0), step
    while t < t_max:
        current = residuals(t)
        for key, f in current.items():
            g = previous.get(key)
            if g is None or (f > 0) == (g > 0):
                continue
            lo, hi = t - step, t
            for _ in range(40):
                mid = (lo + hi) / 2
                v = residuals(mid).get(key)
                if v is not None and (v > 0) == (g > 0):
                    lo = mid
                else:
                    hi = mid
            v = residuals(hi).get(key)
            if v is not None and abs(v) < 1e-5:  # otherwise a jump, not a root
                return hi
        previous, t = current, t + step
    return inf


def min_time_sphere(p, r=0.35):
    """Unit sphere, start at (1, 0, 0) heading (0, 1, 0), goal point p. Turn
    followed by a great circle arc or by an opposite turn, r <= 1/2."""
    def dot(a, b):
        return sum(i * j for i, j in zip(a, b))

    def cross(a, b):
        return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

    def rotate(v, a, phi):
        k, w = dot(a, v) * (1 - cos(phi)), cross(a, v)
        return tuple(v[i] * cos(phi) + w[i] * sin(phi) + a[i] * k for i in range(3))

    def turn_angles(c, s, n, value):
        cp, cn = dot(c, p), dot(c, n)
        A, B, C = cp * cn - value, dot(p, n) - cp * cn, -s * dot(cross(c, p), n)
        R = hypot(B, C)
        if R < 1e-12 or abs(A) > R + 1e-12:
            return []
        u, v = atan2(C, B), acos(max(-1.0, min(1.0, -A / R)))
        return [mod(u + v), mod(u - v)]

    X, T, N = (1, 0, 0), (0, 1, 0), (0, 0, 1)
    h = sqrt(1 - r * r)
    best = 0.0 if p[0] > 1 - 1e-12 else inf
    for s in (1, -1):
        c, c2 = (h, 0, s * r), (h, 0, -s * r)
        for a in turn_angles(c, s, N, 0):
            q = rotate(p, c, -s * a)
            best = min(best, r * a + mod(atan2(dot(q, T), dot(q, X))))
        for a in turn_angles(c, s, c2, h):
            q = rotate(p, c, -s * a)
            u = tuple(X[i] - h * c2[i] for i in range(3))
            w = tuple(q[i] - h * c2[i] for i in range(3))
            b = mod(-s * atan2(dot(c2, cross(u, w)), dot(u, w)))
            best = min(best, r * (a + b))
    return best


def main():
    import matplotlib.pyplot as plt
    from matplotlib import font_manager

    if any(f.name == "Arial" for f in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = "Arial"
    t, n = 4.0, 300
    xs = [-5 + 10 * i / (n - 1) for i in range(n)]
    within = [[min_time(x, y) for x in xs] for y in xs]
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.contourf(xs, xs, within, levels=[0, 1, 2, 3, t], cmap="plasma_r", alpha=0.5)
    px, py = zip(*exact_points(t))
    ax.plot(px, py, ".", ms=0.5, color="black", label="at exactly time t")
    ax.plot(0, 0, ">", color="black")
    ax.set_aspect("equal")
    ax.set_title(f"Dubins car, t = {t:g} (colored: within time t)")
    ax.legend(loc="upper right", markerscale=10)
    plt.savefig("reachable_sets.png", dpi=150)
    plt.show()


if __name__ == "__main__":
    main()
