"""
Dubins paths on the unit sphere with bounded geodesic curvature.

Model and candidate path types: S. Darbha, A. Pavan, K. R. Rajagopal,
S. Rathinam, D. W. Casbeer, and S. G. Manyam, "Optimal Geodesic Curvature
Constrained Dubins' Paths on a Sphere," Journal of Optimization Theory and
Applications, 197, 2023. https://doi.org/10.1007/s10957-023-02206-3
(preprint: https://arxiv.org/abs/2203.16426).

Larger turn radii: D. P. Kumar, S. Darbha, S. G. Manyam, and D. Casbeer,
"A New Approach to Motion Planning in 3D for a Dubins Vehicle: Special Case
on a Sphere," preprint, 2025. https://arxiv.org/abs/2504.01215. The authors'
code is at https://github.com/DeepakPrakashKumar/Motion-planning-on-sphere.
This file was written from the paper and does not use that code.

A configuration is the rotation matrix R = [X T N] (position, tangent, and
N = X x T). L and R are turns of radius r to the left and right as seen
from outside the sphere, and G is a great circle arc. For r <= 1/2, a
shortest path is of type CGC or CCC, or a subpath of one of these. CCCC paths
are added for r > 1/2, and CCCCC paths are added for r > 1/sqrt(2). The set
of candidates has been established for r <= sqrt(3)/2.

The arc angles are obtained from the rotation matrix equations. No
third-party dependencies. Source: https://dubinspaths.com
"""

import math

TWO_PI = 2.0 * math.pi
WORDS = ("LGL", "RGR", "LGR", "RGL", "LRL", "RLR",
         "LRLR", "RLRL", "LRLRL", "RLRLR")
R_MAX = math.sqrt(3.0) / 2.0
# Words with four (five) turns belong to the candidate set above this radius.
MIN_RADIUS = {4: 0.5, 5: math.sqrt(0.5)}


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _mul(A, B):
    return [[_dot(row, col) for col in zip(*B)] for row in A]


def _apply(A, v):
    return tuple(_dot(row, v) for row in A)


def _transpose(A):
    return [list(col) for col in zip(*A)]


def axis(letter, r):
    """Unit rotation axis of a segment, in the body frame."""
    if letter == "G":
        return (0.0, 0.0, 1.0)
    c = math.sqrt(1.0 - r * r)
    return (c if letter == "L" else -c, 0.0, r)


def rot(a, phi):
    """Rotation by the angle phi about the unit vector a (Rodrigues)."""
    c, s, (x, y, z) = math.cos(phi), math.sin(phi), a
    k = 1.0 - c
    return [[c + k * x * x, k * x * y - s * z, k * x * z + s * y],
            [k * x * y + s * z, c + k * y * y, k * y * z - s * x],
            [k * x * z - s * y, k * y * z + s * x, c + k * z * z]]


def frame(lat, lon, heading):
    """Configuration from latitude, longitude, and heading (from east)."""
    X = (math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat))
    E = (-math.sin(lon), math.cos(lon), 0.0)
    Nn = _cross(X, E)
    T = tuple(math.cos(heading) * e + math.sin(heading) * n for e, n in zip(E, Nn))
    return _transpose([X, T, _cross(X, T)])


def _wrap(phi):
    phi %= TWO_PI
    return 0.0 if phi > TWO_PI - 1e-7 else phi


def _angle(a, v, w):
    """Angle about the unit vector a that carries v onto w."""
    vp = tuple(x - _dot(a, v) * y for x, y in zip(v, a))
    wp = tuple(x - _dot(a, w) * y for x, y in zip(w, a))
    if _dot(vp, vp) < 1e-18:
        return 0.0
    return _wrap(math.atan2(_dot(a, _cross(vp, wp)), _dot(vp, wp)))


def _solve(word, Rf, r):
    """All solutions [(phi1, phi2, phi3)] of one word."""
    a1, a2, a3 = (axis(c, r) for c in word)
    w = _apply(Rf, a3)
    if word[1] == "G":
        cm = (_dot(a1, w) - a1[2] * a3[2]) / (a1[0] * a3[0])
    else:
        c12 = _dot(a1, a2)
        cm = (_dot(a1, w) - c12 * c12) / (1.0 - c12 * c12)
    if abs(cm) > 1.0 + 1e-9:
        return []
    phi = math.acos(max(-1.0, min(1.0, cm)))
    out = []
    for mid in (phi, -phi):
        mid = _wrap(mid)
        M2 = rot(a2, mid)
        first = _angle(a1, _apply(M2, a3), w)
        M = _mul(_transpose(_mul(rot(a1, first), M2)), Rf)
        p = (0.0, 1.0, 0.0)  # perpendicular to every segment axis
        last = _wrap(math.atan2(_dot(a3, _cross(p, _apply(M, p))), _dot(p, _apply(M, p))))
        E = _mul(_mul(rot(a1, first), M2), rot(a3, last))
        if max(abs(E[i][j] - Rf[i][j]) for i in range(3) for j in range(3)) < 1e-6:
            out.append((first, mid, last))
    return out


def _bisect(h, a, b):
    s = h(a) > 0.0
    for _ in range(50):
        m = 0.5 * (a + b)
        if (h(m) > 0.0) == s:
            a = m
        else:
            b = m
    return 0.5 * (a + b)


def _trig_roots(g, lo, hi):
    """Roots on [lo, hi] of a trigonometric polynomial of degree <= 3."""
    v = [g(TWO_PI * j / 7) for j in range(7)]
    coef = [(2 / 7 * sum(x * math.cos(TWO_PI * j * k / 7) for j, x in enumerate(v)),
             2 / 7 * sum(x * math.sin(TWO_PI * j * k / 7) for j, x in enumerate(v)))
            for k in (1, 2, 3)]
    c0 = sum(v) / 7
    if all(math.hypot(*c) < 1e-12 for c in coef):
        return [0.5 * (lo + hi)] if abs(c0) < 1e-9 else []

    def f(t):
        return c0 + sum(c * math.cos(k * t) + s * math.sin(k * t)
                        for k, (c, s) in enumerate(coef, 1))

    def df(t):
        return sum(k * (s * math.cos(k * t) - c * math.sin(k * t))
                   for k, (c, s) in enumerate(coef, 1))

    # The critical points split [lo, hi] into intervals where f is monotonic.
    grid = [lo + (hi - lo) * i / 48 for i in range(49)]
    knots = [lo]
    knots += [_bisect(df, a, b) for a, b in zip(grid, grid[1:])
              if (df(a) > 0.0) != (df(b) > 0.0)]
    knots.append(hi)
    out = [t for t in knots if abs(f(t)) < 1e-9]
    out += [_bisect(f, a, b) for a, b in zip(knots, knots[1:]) if f(a) * f(b) < 0.0]
    return out


def _solve_turns(word, Rf, r):
    """CCCC and CCCCC paths. The middle arcs share one angle in [pi, 2 pi]."""
    n = len(word)
    a, e = axis(word[0], r), axis(word[-1], r)
    w = _apply(Rf, e)

    def middle(t):
        K = rot(axis(word[1], r), t)
        for c in word[2:-1]:
            K = _mul(K, rot(axis(c, r), t))
        return K

    out = []
    for t in _trig_roots(lambda t: _dot(a, w) - _dot(a, _apply(middle(t), e)),
                         math.pi, TWO_PI):
        K = middle(t)
        first = _angle(a, _apply(K, e), w)
        M = _mul(_transpose(_mul(rot(a, first), K)), Rf)
        p = (0.0, 1.0, 0.0)
        last = _wrap(math.atan2(_dot(e, _cross(p, _apply(M, p))), _dot(p, _apply(M, p))))
        E = _mul(_mul(rot(a, first), K), rot(e, last))
        if max(abs(E[i][j] - Rf[i][j]) for i in range(3) for j in range(3)) < 1e-6:
            out.append((first,) + (t,) * (n - 2) + (last,))
    return out


def length(word, angles, r):
    return sum(phi * (1.0 if c == "G" else r) for c, phi in zip(word, angles))


def candidates(R0, R1, r):
    """Shortest solution of each word, sorted by length."""
    Rf = _mul(_transpose(R0), R1)
    out = []
    for word in WORDS:
        if len(word) > 3 and not r > MIN_RADIUS[len(word)] + 1e-9:
            continue
        sols = (_solve if len(word) == 3 else _solve_turns)(word, Rf, r)
        if sols:
            best = min(sols, key=lambda a: length(word, a, r))
            out.append((length(word, best, r), word, best))
    return sorted(out)


def shortest_path(R0, R1, r):
    """(length, word, angles) for 0 < r <= sqrt(3)/2."""
    if not 0.0 < r <= R_MAX + 1e-9:
        raise ValueError("the candidate set is established for 0 < r <= sqrt(3)/2")
    c = candidates(R0, R1, r)
    return c[0] if c else None


def sample(R0, word, angles, r, step=0.02):
    """Positions X along the path."""
    R = R0
    pts = [tuple(row[0] for row in R)]
    for c, phi in zip(word, angles):
        n = max(1, int(phi * (1.0 if c == "G" else r) / step))
        D = rot(axis(c, r), phi / n)
        for _ in range(n):
            R = _mul(R, D)
            pts.append(tuple(row[0] for row in R))
    return pts


if __name__ == "__main__":
    start = frame(0.0, 0.0, 0.0)
    goal = frame(math.radians(30), math.radians(80), math.radians(120))
    for L, word, angles in candidates(start, goal, 0.4):
        print(f"{word}: length {L:.4f}, angles", " ".join(f"{a:.4f}" for a in angles))
