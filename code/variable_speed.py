"""
Minimum-time candidate paths for a Dubins car with variable speed.

Method: A. Wolek, E. M. Cliff, and C. A. Woolsey, "Time-Optimal Path Planning
for a Kinematic Car with Variable Speed," Journal of Guidance, Control, and
Dynamics, 39(10), 2016, doi:10.2514/1.G001317.

The path types, parameter bounds, and linear constraints follow the author's
C++ library (https://github.com/robotics-uncc/VariableSpeedDubins),
Copyright (c) 2019 Artur Wolek, MIT License. That library uses IPOPT. Here
each four-parameter problem is instead solved by damped Newton iterations
from several starting points, followed by a descent in cost along the
one-dimensional set of solutions. The lowest cost found is not guaranteed to
be the global minimum.

The maximum speed is 1, R is the turning radius at maximum speed, and rho =
vmin/vmax so that the turning radius at minimum speed is rho*R. A state is
(x, y, heading). Extremals are B (maximum speed turn), C (minimum speed
turn), and S (maximum speed straight segment).

Requires dubins_2d.py in the same directory. Source: https://dubinspaths.com

Notice for VariableSpeedDubins (MIT License):

Copyright (c) 2019 Artur Wolek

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

from dubins_2d import _candidates, mod2pi

PI, TAU = math.pi, 2 * math.pi
P, Z = "P", None  # constant angle pi, absent segment

# name: (is_turn_straight_turn, layout, upper bounds, linear rows)
# The layout lists a1 b1 g1 L a2 b2 g2 (with a straight segment) or (a b g)
# for each turn. Integers index the free parameters p[0..3]. Bounds and row
# limits are in multiples of pi, "A" is alpha_subopt(pi), and "L" is the
# straight-segment bound. A row is (coefficients, lower, upper).
_R1 = ((1, -1, 0, 0), -1, 0)
_R2 = ((0, -1, 0, 1), -1, 0)
_R3 = ((1, 0, -1, 0), -1, 0)
_R4 = ((0, 0, -1, 1), -1, 0)
_S1 = ((1, 0, -1, 0), -2, 0)
_S2 = ((0, -1, 0, 1), -2, 0)
_S3 = ((0, 0, -1, 1), -2, 0)
_T1 = ((0, 1, 2, 0), 0, 2)
_T2 = ((0, 2, 1, 0), 0, 2)

TYPES = {
    "BCB-S-BCB": (True, (0, P, 1, 2, 1, P, 3), ("A", .5, "L", "A"), (_R1, _R2)),
    "BCB-S-BC": (True, (0, P, 1, 2, 1, 3, Z), ("A", .5, "L", 1), (_R1,)),
    "BCB-S-B": (True, (0, P, 1, 2, 3, Z, Z), ("A", .5, "L", 1), (_R1, _R2)),
    "CB-S-BCB": (True, (Z, 0, 1, 2, 1, P, 3), (1, .5, "L", "A"), (_R2,)),
    "CB-S-BC": (True, (Z, 0, 1, 2, 1, 3, Z), (1, 1, "L", 1),
                (((1, 2, 0, 1), 0, 2), ((0, 2, 0, 1), 0, 2))),
    "CB-S-B": (True, (Z, 0, 1, 2, 3, Z, Z), (1, 1, "L", 1),
               (((1, 2, 0, 1), 0, 2), _R2)),
    "B-S-BCB": (True, (Z, Z, 0, 1, 2, P, 3), (1, "L", 1, "A"), (_R3, _R4)),
    "B-S-BC": (True, (Z, Z, 0, 1, 2, 3, Z), (1, "L", 1, 1),
               (_R3, ((0, 0, 2, 1), 0, 2))),
    "BCB-BCB": (False, (0, 1, 2, 2, 1, 3), (1, 2, 1, 1), (_R3, _R4, _T1)),
    "BCB-BC": (False, (0, 1, 2, 2, 3, Z), (1, 2, 1, 2), (_R3, _S2, _T1)),
    "BCB-B": (False, (0, 1, 2, 3, Z, Z), (1, 2, 1, 1), (_R3, _R4, _T1)),
    "CB-BCB": (False, (Z, 0, 1, 1, 2, 3), (2, 1, 2, 1), (_S1, _R2, _T2)),
    "B-BCB": (False, (Z, Z, 0, 1, 2, 3), (1, 1, 1, 1), (_R1, _R2, _T2)),
    "CB-T-BCB": (False, (Z, 0, 1, 1, 2, 1, 1, 2, 3), (2, 1, 2, 1), (_S1, _R2, _T2)),
    "CB-T-BC": (False, (Z, 0, 1, 1, 2, 1, 1, 3, Z), (2, 1, 2, 2), (_S1, _S3, _T2)),
    "CB-T-B": (False, (Z, 0, 1, 1, 2, 1, 3, Z, Z), (2, 1, 2, 1), (_S1, _R2, _T2)),
    "B-T-BCB": (False, (Z, Z, 0, 1, 2, 1, 1, 2, 3), (1, 1, 2, 1), (_R1, _R2, _T2)),
    "B-T-BC": (False, (Z, Z, 0, 1, 2, 1, 1, 3, Z), (1, 1, 2, 2), (_R1, _S3, _T2)),
    "B-T-B": (False, (Z, Z, 0, 1, 2, 1, 3, Z, Z), (1, 1, 2, 1), (_R1, _R2, _T2)),
    "BCB-T-BC": (False, (0, 1, 2, 2, 1, 2, 2, 3, Z), (1, 2, 1, 2), (_R1, _S2, _T2)),
    "BCB-T-B": (False, (0, 1, 2, 2, 1, 2, 3, Z, Z), (1, 2, 1, 1), (_R3, _R4, _T2)),
    "CB-TT-BC": (False, (Z, 0, 1, 1, 2, 1, 1, 2, 1, 1, 3, Z), (2, 1, 2, 2), (_S1, _S3, _T2)),
    "CB-TT-B": (False, (Z, 0, 1, 1, 2, 1, 1, 2, 1, 3, Z, Z), (2, 1, 2, 1), (_S1, _R2, _T2)),
    "B-TT-BC": (False, (Z, Z, 0, 1, 2, 1, 1, 2, 1, 1, 3, Z), (1, 1, 2, 2), (_R1, _S3, _T2)),
    "B-TT-B": (False, (Z, Z, 0, 1, 2, 1, 1, 2, 1, 3, Z, Z), (1, 1, 2, 1), (_R1, _R2, _T2)),
}


def _halton(i, base):
    f, v = 1.0, 0.0
    while i > 0:
        f /= base
        v += f * (i % base)
        i //= base
    return v


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]


def _wrap(a):
    return math.remainder(a, TAU)


_cache = {}


def candidates(rho):
    """The 76 four-parameter candidates (path type and turn directions)."""
    if rho in _cache:
        return _cache[rho]
    asub = PI / 2 - math.asin((1 - rho) / (1 + rho))
    out = []
    for name, (tst, layout, ub, rows) in TYPES.items():
        hi = [asub if u == "A" else 1.0 if u == "L" else u * PI for u in ub]
        li = ub.index("L") if "L" in ub else -1
        A = [(a, lo * PI, up * PI) for a, lo, up in rows]
        starts, i = [], 1
        while len(starts) < 120 and i < 6000:
            p = [_halton(i, b) * hi[j] for j, b in enumerate((2, 3, 5, 7))]
            if all(lo <= _dot(a, p) <= up for a, lo, up in A):
                starts.append(p)
            i += 1
        turns = 2 if tst else len(layout) // 3
        if turns == 2:
            senses = [(1, 1), (1, -1), (-1, 1), (-1, -1)]
        else:
            senses = [tuple(-k if n % 2 else k for n in range(turns)) for k in (1, -1)]
        for k in senses:
            segs = []  # (parameter index or -1, type, turn sense, radius)
            for n, src in enumerate(layout):
                if src is Z:
                    continue
                if tst and n == 3:
                    segs.append((src, "S", 0, 1.0))
                    continue
                j = n - 1 if tst and n > 3 else n
                kind = "C" if j % 3 == 1 else "B"
                segs.append((-1 if src == P else src, kind, k[j // 3],
                             rho if kind == "C" else 1.0))
            cost, cost0 = [0, 0, 0, 0], 0.0
            for s in segs:
                if s[0] < 0:
                    cost0 += PI
                else:
                    cost[s[0]] += 1
            out.append(dict(name=name, tst=tst, segs=segs, hi=hi, li=li, A=A,
                            starts=starts, cost=cost, cost0=cost0))
    _cache[rho] = out
    return out


def endpoint(c, p, jacobian=False):
    """Endpoint from (0, 0, 0), and optionally its 3 x 4 Jacobian."""
    x = y = th = 0.0
    ends = []
    for src, kind, k, rad in c["segs"]:
        a = PI if src < 0 else p[src]
        if kind == "S":
            x += a * math.cos(th)
            y += a * math.sin(th)
        else:
            th1 = th + k * a
            x += k * rad * (math.sin(th1) - math.sin(th))
            y += k * rad * (math.cos(th) - math.cos(th1))
            th = th1
        if jacobian and src >= 0:
            ends.append((src, k, rad, x, y, th))
    if not jacobian:
        return (x, y, th)
    J = [[0.0] * 4 for _ in range(3)]
    for j, k, rad, xe, ye, te in ends:
        J[0][j] += rad * math.cos(te) - k * (y - ye)
        J[1][j] += rad * math.sin(te) + k * (x - xe)
        J[2][j] += k
    return (x, y, th), J


def _solve4(M, b):
    for i in range(4):
        for j in range(i + 1, 4):
            f = M[j][i] / M[i][i]
            for k in range(i, 4):
                M[j][k] -= f * M[i][k]
            b[j] -= f * b[i]
    for i in range(3, -1, -1):
        for k in range(i + 1, 4):
            b[i] -= M[i][k] * b[k]
        b[i] /= M[i][i]
    return b


def violation(c, p):
    return max([0.0] + [max(_dot(a, p) - up, lo - _dot(a, p)) for a, lo, up in c["A"]])


def _newton(c, p, goal, hi, max_iter):
    """Levenberg-Marquardt on the boundary conditions. Violated linear
    constraints are appended as residuals, and the box is enforced by
    clipping."""
    def residual(q):
        e, J = endpoint(c, q, jacobian=True)
        res = [e[0] - goal[0], e[1] - goal[1], _wrap(e[2] - goal[2])]
        for a, lo, up in c["A"]:
            v = _dot(a, q)
            d = v - up if v > up else v - lo if v < lo else 0.0
            if d:
                res.append(d)
                J.append(a)
        return res, J, sum(v * v for v in res)

    res, J, err = residual(p)
    lam = 1e-3
    for it in range(max_iter):
        if err <= 1e-20:
            break
        M = [[sum(row[i] * row[j] for row in J) for j in range(4)] for i in range(4)]
        g = [-sum(row[i] * r for row, r in zip(J, res)) for i in range(4)]
        for i in range(4):
            M[i][i] += lam
        d = _solve4(M, g)
        q = [min(hi[i], max(0.0, p[i] + d[i])) for i in range(4)]
        rq, Jq, eq = residual(q)
        if eq < err:
            slow = eq > 0.98 * err and err > 1e-4
            p, res, J, err = q, rq, Jq, eq
            lam = max(lam / 5, 1e-10)
            if slow and it > 8:
                break
        else:
            lam *= 8
            if lam > 1e6:
                break
    return p if err < 1e-16 and violation(c, p) < 1e-8 else None


def _det3(a, b, c, i, j, k):
    return (a[i] * (b[j] * c[k] - b[k] * c[j]) - a[j] * (b[i] * c[k] - b[k] * c[i])
            + a[k] * (b[i] * c[j] - b[j] * c[i]))


def _descend(c, p, goal, hi):
    """Move along the one-dimensional solution set toward lower cost."""
    h = 0.3
    for _ in range(80):
        if h <= 1e-6:
            break
        _, (a, b, d) = endpoint(c, p, jacobian=True)
        n = [_det3(a, b, d, 1, 2, 3), -_det3(a, b, d, 0, 2, 3),
             _det3(a, b, d, 0, 1, 3), -_det3(a, b, d, 0, 1, 2)]
        norm = math.sqrt(sum(v * v for v in n))
        if not norm > 1e-12:
            break
        slope = _dot(c["cost"], n) / norm
        if abs(slope) < 1e-7:
            break
        step = -math.copysign(h, slope) / norm
        q = _newton(c, [min(hi[i], max(0.0, p[i] + step * n[i])) for i in range(4)],
                    goal, hi, 8)
        if (q and _dot(c["cost"], q) < _dot(c["cost"], p) - 1e-10
                and math.dist(q, p) < 2 * h):
            p, h = q, min(2 * h, 0.6)
        else:
            h /= 2
    return p


def _solve_candidate(c, goal, D, n_starts):
    hi = list(c["hi"])
    li = c["li"]
    if li >= 0:
        hi[li] = D + 10
    scored = []
    for s in c["starts"]:
        p = list(s)
        if li >= 0:
            p[li] = s[li] * hi[li]
        e = endpoint(c, p)
        scored.append((math.hypot(e[0] - goal[0], e[1] - goal[1])
                       + abs(_wrap(e[2] - goal[2])), p))
    scored.sort(key=lambda t: t[0])
    chosen = []
    for _, p in scored:
        if len(chosen) >= n_starts:
            break
        if all(math.dist(p, q) > 0.8 for q in chosen):
            chosen.append(p)
    found = []
    for s in chosen:
        p = _newton(c, s, goal, hi, 30)
        if p is None or any(math.dist(f[0], p) < 1e-4 for f in found):
            continue
        p = _descend(c, p, goal, hi)
        found.append((p, c["cost0"] + _dot(c["cost"], p)))
    return found


def _describe(segs):
    """Merge zero-length and repeated segments, and name the result."""
    out = []
    for kind, k, a in segs:
        if a < 1e-5:
            continue
        if out and out[-1][0] == kind and out[-1][1] == k:
            out[-1] = (kind, k, out[-1][2] + a)
        else:
            out.append((kind, k, a))
    turns, prev = "", None
    for _, k, _a in out:
        if k != prev:
            turns += "L" if k > 0 else "R" if k < 0 else "S"
        prev = k
    word = "".join(s[0] for s in out) + " " + turns if out else "none"
    return word, out


def solve(start, goal, R=1.0, rho=0.3, starts=6):
    """All locally optimal paths found, sorted by travel time.

    Returns a list of dicts with keys word, cost, max_speed, and segments,
    where a segment is (type, turn sense, angle in radians or length / R).
    """
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    cs, sn = math.cos(start[2]), math.sin(start[2])
    X, Y, H = (cs * dx + sn * dy) / R, (-sn * dx + cs * dy) / R, goal[2] - start[2]
    D = math.hypot(X, Y)
    best = {}

    def add(segs, cost, max_speed):
        word, merged = _describe(segs)
        if word not in best or cost * R < best[word]["cost"] - 1e-9:
            best[word] = dict(word=word, segments=merged, cost=cost * R,
                              max_speed=max_speed)

    # Dubins paths: six words at maximum speed, and the two three-turn words
    # at minimum speed.
    th = math.atan2(Y, X)
    for rad, words in ((1.0, ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")),
                       (rho, ("RLR", "LRL"))):
        found = _candidates(mod2pi(-th), mod2pi(H - th), D / rad)
        for w in words:
            if w not in found:
                continue
            segs = [("S" if ch == "S" else "B" if rad == 1.0 else "C",
                     {"L": 1, "R": -1, "S": 0}[ch],
                     a * rad if ch == "S" else a) for ch, a in zip(w, found[w])]
            add(segs, sum(s[2] for s in segs), rad == 1.0)

    for c in candidates(rho):
        if not c["tst"] and D > 14:
            continue
        for p, cost in _solve_candidate(c, (X, Y, H), D, starts):
            add([(kind, k, PI if src < 0 else p[src]) for src, kind, k, _ in c["segs"]],
                cost, False)
    return sorted(best.values(), key=lambda s: s["cost"])


def sample_path(start, segments, R=1.0, rho=0.3, step=0.05):
    """Polyline of (x, y, heading, speed) for a list of segments."""
    x, y, th = start
    pts = [(x, y, th, 1.0)]
    for kind, k, a in segments:
        rad = (rho if kind == "C" else 1.0) * R
        length = a * R if kind == "S" else a * rad
        n = max(2, math.ceil(length / step))
        v = rho if kind == "C" else 1.0
        pts[-1] = (x, y, th, v)
        for _ in range(n):
            if kind == "S":
                x += length / n * math.cos(th)
                y += length / n * math.sin(th)
            else:
                th1 = th + k * a / n
                x += k * rad * (math.sin(th1) - math.sin(th))
                y += k * rad * (math.cos(th) - math.cos(th1))
                th = th1
            pts.append((x, y, th, v))
    return pts


if __name__ == "__main__":
    # Sec. VIII of the paper: R = 1, vmin = 0.3, terminal state (0, 2, 2 pi/3).
    for s in solve((0.0, 0.0, 0.0), (0.0, 2.0, 2 * PI / 3))[:10]:
        print(f"{s['cost']:8.3f}  {s['word']}")
