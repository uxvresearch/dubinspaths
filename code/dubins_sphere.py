"""
Dubins paths on the unit sphere with bounded geodesic curvature.

Model and candidate path types: S. Darbha, A. Pavan, K. R. Rajagopal,
S. Rathinam, D. W. Casbeer, and S. G. Manyam, "Optimal Geodesic Curvature
Constrained Dubins' Paths on a Sphere," Journal of Optimization Theory and
Applications, 197, 2023. https://doi.org/10.1007/s10957-023-02206-3
(preprint: https://arxiv.org/abs/2203.16426).

A configuration is the rotation matrix R = [X T N] (position, tangent, and
N = X x T). L and R are turns of radius r to the left and right as seen
from outside the sphere, and G is a great circle arc. For r <= 1/2, a
shortest path is of type CGC or CCC, or a subpath of one of these.

The arc angles are obtained from the rotation matrix equations. No
third-party dependencies. Source: https://dubinspaths.com
"""

import math

TWO_PI = 2.0 * math.pi
WORDS = ("LGL", "RGR", "LGR", "RGL", "LRL", "RLR")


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


def length(word, angles, r):
    return sum(phi * (1.0 if c == "G" else r) for c, phi in zip(word, angles))


def candidates(R0, R1, r):
    """Shortest solution of each word, sorted by length."""
    Rf = _mul(_transpose(R0), R1)
    out = []
    for word in WORDS:
        sols = _solve(word, Rf, r)
        if sols:
            best = min(sols, key=lambda a: length(word, a, r))
            out.append((length(word, best, r), word, best))
    return sorted(out)


def shortest_path(R0, R1, r):
    """(length, word, angles) for 0 < r <= 1/2."""
    if not 0.0 < r <= 0.5:
        raise ValueError("the candidate set is established for 0 < r <= 1/2")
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
