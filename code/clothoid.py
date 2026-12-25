"""
Continuous-curvature (CC) paths for a forward-only vehicle with bounded
curvature and bounded curvature derivative (sharpness), and the G1 fit of a
single clothoid between two poses.

The CC turns and tangency conditions follow T. Fraichard and A. Scheuer,
"From Reeds and Shepp's to continuous-curvature paths," IEEE Transactions on
Robotics, 20(6), 2004. Only the six forward words of Dubins are used here, and
the curvature is zero at the start and at the goal. The G1 fit follows
E. Bertolazzi and M. Frego, "G1 fitting with clothoids," Mathematical Methods
in the Applied Sciences, 38(5), 2015.

A pose is (x, y, heading). A segment is (length, initial curvature, sharpness).

No third-party dependencies. Source: https://dubinspaths.com
"""

import math

TAU = 2.0 * math.pi

# Five-point Gauss-Legendre nodes and weights on [-1, 1].
_NODES = (-0.906179845938664, -0.5384693101056831, 0.0, 0.5384693101056831, 0.906179845938664)
_WEIGHTS = (0.23692688505618908, 0.47862867049936647, 0.5688888888888889,
            0.47862867049936647, 0.23692688505618908)


def mod2pi(a):
    return a % TAU


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _quad(f, n):
    """Quadrature of f over [0, 1] with n panels."""
    total = 0.0
    for i in range(n):
        for x, w in zip(_NODES, _WEIGHTS):
            total += w * f((i + 0.5 + 0.5 * x) / n)
    return total / (2 * n)


def advance(q, k, c, s):
    """Pose after arc length s on a segment with curvature k + c*s."""
    def th(u):
        return q[2] + k * u + 0.5 * c * u * u

    n = 1 + int((abs(k * s) + abs(0.5 * c * s * s)) / 0.5)
    return (q[0] + s * _quad(lambda t: math.cos(th(t * s)), n),
            q[1] + s * _quad(lambda t: math.sin(th(t * s)), n),
            th(s))


def cc_circle(kmax, smax):
    """Radius r, angle mu, and minimum deflection of a regular CC turn."""
    x, y, th = advance((0.0, 0.0, 0.0), 0.0, smax, kmax / smax)
    xc, yc = x - math.sin(th) / kmax, y + math.cos(th) / kmax
    return {"kmax": kmax, "smax": smax, "r": math.hypot(xc, yc),
            "mu": math.atan2(xc, yc), "dmin": kmax * kmax / smax}


def cc_turn(delta, d, p):
    """Segments of a CC turn (d = +1 left, -1 right), deflection in [0, 2*pi)."""
    if delta < 1e-9 or delta > TAU - 1e-9:
        return [(2 * p["r"] * math.sin(p["mu"]), 0.0, 0.0)]
    # Elementary path (two symmetric clothoids) for small deflections.
    if delta < p["dmin"] and delta < 4.5948:
        u, h = math.sqrt(delta / math.pi), delta / 2
        D = u * _quad(lambda t: math.cos(h - math.pi * u * u * t * t / 2), 4)
        chord = p["r"] * math.sin(h + p["mu"])
        if chord > 0:
            sharp = math.pi * D * D / (chord * chord)
            if sharp <= p["smax"] * (1 + 1e-9):
                L = math.sqrt(delta / sharp)
                return [(L, 0.0, d * sharp), (L, d * sharp * L, -d * sharp)]
    L = p["kmax"] / p["smax"]
    return [(L, 0.0, d * p["smax"]),
            (mod2pi(delta - p["dmin"]) / p["kmax"], d * p["kmax"], 0.0),
            (L, d * p["kmax"], -d * p["smax"])]


def cc_candidates(p0, p1, kmax, smax):
    """All CC-Dubins candidates as (length, word, segments), sorted by length."""
    p = cc_circle(kmax, smax)
    r, mu = p["r"], p["mu"]
    sm, cm = math.sin(mu), math.cos(mu)
    name = {1: "L", -1: "R"}

    def centre(q, ax, ay):
        c, s = math.cos(q[2]), math.sin(q[2])
        return q[0] + r * (ax * c - ay * s), q[1] + r * (ax * s + ay * c)

    out = []

    def add(word, segs):
        out.append((sum(g[0] for g in segs), word, segs))

    # Turn, straight, turn.
    for d1 in (1, -1):
        for d2 in (1, -1):
            a, b = centre(p0, sm, d1 * cm), centre(p1, -sm, d2 * cm)
            dx, dy = b[0] - a[0], b[1] - a[1]
            D, phi = math.hypot(dx, dy), math.atan2(dy, dx)
            if d1 == d2:
                L = D - 2 * r * sm
            else:
                if D < 2 * r:
                    continue
                L = math.sqrt(D * D - 4 * r * r * cm * cm) - 2 * r * sm
                phi += d1 * math.atan2(2 * r * cm, L + 2 * r * sm)
            if L < -1e-9:
                continue
            add(name[d1] + "S" + name[d2],
                cc_turn(mod2pi(d1 * (phi - p0[2])), d1, p)
                + [(max(0.0, L), 0.0, 0.0)]
                + cc_turn(mod2pi(d2 * (p1[2] - phi)), d2, p))

    # Three turns.
    for d in (1, -1):
        a, b = centre(p0, sm, d * cm), centre(p1, -sm, d * cm)
        dx, dy = b[0] - a[0], b[1] - a[1]
        D = math.hypot(dx, dy)
        if D > 4 * r or D < 1e-12:
            continue
        h = math.sqrt(max(0.0, 4 * r * r - D * D / 4))
        for side in (1, -1):
            mx = (a[0] + b[0]) / 2 - side * h * dy / D
            my = (a[1] + b[1]) / 2 + side * h * dx / D
            phi1 = math.atan2(my - a[1], mx - a[0]) + d * (math.pi / 2 - mu)
            phi2 = math.atan2(b[1] - my, b[0] - mx) - d * (math.pi / 2 - mu)
            add(name[d] + name[-d] + name[d],
                cc_turn(mod2pi(d * (phi1 - p0[2])), d, p)
                + cc_turn(mod2pi(-d * (phi2 - phi1)), -d, p)
                + cc_turn(mod2pi(d * (p1[2] - phi2)), d, p))
    return sorted(out, key=lambda item: item[0])


def cc_path(p0, p1, kmax, smax):
    """Shortest candidate as (length, word, segments), or None."""
    cands = cc_candidates(p0, p1, kmax, smax)
    return cands[0] if cands else None


def sample(p0, segments, step=0.05):
    """Polyline of (x, y, heading, arc length, curvature)."""
    q, s = tuple(p0), 0.0
    pts = [(q[0], q[1], q[2], s, segments[0][1] if segments else 0.0)]
    for length, k, c in segments:
        if length <= 0:
            continue
        n = max(1, math.ceil(length / step))
        h = length / n
        pts.append((q[0], q[1], q[2], s, k))
        for i in range(n):
            q = advance(q, k + c * i * h, c, h)
            s += h
            pts.append((q[0], q[1], q[2], s, k + c * (i + 1) * h))
    return pts


def g1_clothoid(p0, p1):
    """Single clothoid segment (length, k0, sharpness) joining two poses.

    The end curvatures are not prescribed and no bounds are enforced.
    Returns None if the Newton iteration fails.
    """
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    R = math.hypot(dx, dy)
    if R < 1e-9:
        return None
    phi = math.atan2(dy, dx)
    a0, a1 = wrap(p0[2] - phi), wrap(p1[2] - phi)
    d = a1 - a0
    A = 3 * (a0 + a1)

    def ang(t):
        return A * t * t + (d - A) * t + a0

    def panels():
        return 4 + math.ceil((abs(A) + abs(d)) / 0.5)

    ok = False
    for _ in range(50):
        g = _quad(lambda t: math.sin(ang(t)), panels())
        if abs(g) < 1e-12:
            ok = True
            break
        dg = _quad(lambda t: math.cos(ang(t)) * (t * t - t), panels())
        if abs(dg) < 1e-14:
            break
        A -= g / dg
    X = _quad(lambda t: math.cos(ang(t)), panels())
    if not ok or X <= 1e-9:
        return None
    L = R / X
    return (L, (d - A) / L, 2 * A / (L * L))


if __name__ == "__main__":
    start, goal = (-3.0, -1.5, 0.3), (3.0, 2.0, 2.3562)
    length, word, segments = cc_path(start, goal, kmax=1.0, smax=1.0)
    end = sample(start, segments)[-1]
    print(word, round(length, 4), [round(v, 4) for v in end[:3]])
    print("single clothoid (length, k0, sharpness):", g1_clothoid(start, goal))
