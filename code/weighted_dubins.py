"""
Weighted Markov-Dubins problem. A vehicle moves forward at unit speed with a
left turning radius r_l and a right turning radius r_r. The cost is the path
length plus mu_l per radian of left turn and mu_r per radian of right turn.

The candidate path types follow D. P. Kumar, S. Darbha, S. G. Manyam, and
D. Casbeer, "The weighted Markov-Dubins problem", IEEE Robotics and Automation
Letters, 2023, doi:10.1109/LRA.2023.3239316 (arXiv:2211.06908). This code was
written for this site from the statements in the paper. It is not the code of
the authors.

No packages outside the standard library are required.
Source: https://dubinspaths.com
"""

import math

TAU = 2 * math.pi
EPS = 1e-7
SIGN = {"L": 1, "R": -1}
GRID = 1500  # samples of the parameter of the four- and five-segment types


def mod2pi(a):
    a %= TAU
    return 0.0 if a > TAU - EPS else a


def advance(pose, kind, value, r_l, r_r):
    """Move along one segment. value is an angle for L, R and a length for S."""
    x, y, th = pose
    if kind == "S":
        return (x + value * math.cos(th), y + value * math.sin(th), th)
    sg, r = SIGN[kind], r_l if kind == "L" else r_r
    end = th + sg * value
    return (x + sg * r * (math.sin(end) - math.sin(th)),
            y - sg * r * (math.cos(end) - math.cos(th)), end)


def follow(pose, segments, r_l, r_r):
    for kind, value in segments:
        pose = advance(pose, kind, value, r_l, r_r)
    return pose


def cost_of(segments, r_l, r_r, mu_l, mu_r):
    weight = {"L": r_l + mu_l, "R": r_r + mu_r, "S": 1.0}
    return sum(weight[k] * v for k, v in segments)


def _center(pose, turn, r_l, r_r):
    k = SIGN[turn] * (r_l if turn == "L" else r_r)
    return (pose[0] - k * math.sin(pose[2]), pose[1] + k * math.cos(pose[2]))


def _csc(p0, p1, r_l, r_r):
    """CSC types. Zero lengths give the C, S, CC, CS and SC types."""
    for a in "LR":
        for b in "LR":
            c0, c1 = _center(p0, a, r_l, r_r), _center(p1, b, r_l, r_r)
            dx, dy = c1[0] - c0[0], c1[1] - c0[1]
            k = SIGN[b] * (r_l if b == "L" else r_r) - SIGN[a] * (r_l if a == "L" else r_r)
            d2 = dx * dx + dy * dy
            if d2 - k * k < -1e-9:
                continue
            length = math.sqrt(max(d2 - k * k, 0.0))
            h = p0[2] if d2 < 1e-18 else math.atan2(dy, dx) - math.atan2(k, length)
            yield [(a, mod2pi(SIGN[a] * (h - p0[2]))), ("S", length),
                   (b, mod2pi(SIGN[b] * (p1[2] - h)))]


def _scs(p0, p1, r_l, r_r):
    det = math.sin(p1[2] - p0[2])
    if abs(det) < 1e-9:  # these cases are covered by the CS and SC types
        return
    for c in "LR":
        angle = mod2pi(SIGN[c] * (p1[2] - p0[2]))
        arc = advance((0.0, 0.0, p0[2]), c, angle, r_l, r_r)
        dx, dy = p1[0] - p0[0] - arc[0], p1[1] - p0[1] - arc[1]
        s0 = (dx * math.sin(p1[2]) - dy * math.cos(p1[2])) / det
        s1 = (dy * math.cos(p0[2]) - dx * math.sin(p0[2])) / det
        if s0 > -EPS and s1 > -EPS:
            yield [("S", max(s0, 0.0)), (c, angle), ("S", max(s1, 0.0))]


def _roots(f):
    """Roots of f on (0, pi/2), including tangential roots."""
    ts = [1e-7, 1e-5, 1e-4] + [math.pi / 2 * i / GRID for i in range(1, GRID)]
    ts += [math.pi / 2 - 1e-5, math.pi / 2 - 1e-9]
    v = [f(t) for t in ts]
    for i in range(len(ts) - 1):
        if v[i] == 0 or v[i] * v[i + 1] < 0:
            lo, hi, flo = ts[i], ts[i + 1], v[i]
            for _ in range(60):
                mid = (lo + hi) / 2
                fm = f(mid)
                if fm * flo > 0:
                    lo, flo = mid, fm
                else:
                    hi = mid
            yield (lo + hi) / 2
    for i in range(1, len(ts) - 1):
        same = v[i - 1] * v[i] > 0 and v[i] * v[i + 1] > 0
        if same and abs(v[i]) < abs(v[i - 1]) and abs(v[i]) <= abs(v[i + 1]) and abs(v[i]) < 1e-2:
            lo, hi = ts[i - 1], ts[i + 1]
            for _ in range(70):
                m1, m2 = lo + (hi - lo) / 3, hi - (hi - lo) / 3
                if abs(f(m1)) < abs(f(m2)):
                    hi = m2
                else:
                    lo = m1
            if abs(f(lo)) < 1e-8:
                yield lo


def _long(p0, p1, r_l, r_r, mu_l, mu_r):
    """Four- and five-segment types. theta = acos(1/lambda) in the paper.
    A middle turn has the angle 2 pi - 2 theta and a straight segment between
    a left and a right turn has the length (mu_l + mu_r) / tan(theta)."""
    mu = mu_l + mu_r

    def shape(theta):
        return mu / math.tan(theta), TAU - 2 * theta

    for a, b in (("L", "R"), ("R", "L")):
        # A S B S
        def first(theta, a=a, b=b):
            ls, full = shape(theta)
            segs = [(a, mod2pi(SIGN[a] * (p1[2] - p0[2]) + full)), ("S", ls), (b, full)]
            q = follow(p0, segs, r_l, r_r)
            dx, dy = p1[0] - q[0], p1[1] - q[1]
            cross = math.cos(p1[2]) * dy - math.sin(p1[2]) * dx
            return segs, cross, dx * math.cos(p1[2]) + dy * math.sin(p1[2])

        for t in _roots(lambda t: first(t)[1]):
            segs, _, s = first(t)
            if s > -EPS:
                yield segs + [("S", max(s, 0.0))]

        # S A S B
        def last(theta, a=a, b=b):
            ls, full = shape(theta)
            end = mod2pi(SIGN[a] * (p0[2] - p1[2]) + full)
            segs = [(a, full), ("S", ls), (b, end)]
            q = follow(p0, segs, r_l, r_r)
            dx, dy = p1[0] - q[0], p1[1] - q[1]
            cross = math.cos(p0[2]) * dy - math.sin(p0[2]) * dx
            return segs, cross, dx * math.cos(p0[2]) + dy * math.sin(p0[2])

        for t in _roots(lambda t: last(t)[1]):
            segs, _, s = last(t)
            if s > -EPS:
                yield [("S", max(s, 0.0))] + segs

        # A S B S A: the distance between the two outer circle centers depends
        # on theta only.
        c0, c1 = _center(p0, a, r_l, r_r), _center(p1, a, r_l, r_r)
        gap = math.hypot(c1[0] - c0[0], c1[1] - c0[1])

        def between(theta, a=a, b=b):
            ls, full = shape(theta)
            start = (0.0, 0.0, 0.0)
            end = follow(start, [("S", ls), (b, full), ("S", ls)], r_l, r_r)
            u, w = _center(start, a, r_l, r_r), _center(end, a, r_l, r_r)
            return (w[0] - u[0], w[1] - u[1]), ls, full

        def miss(theta):
            v = between(theta)[0]
            return math.hypot(*v) - gap

        for t in _roots(miss):
            v, ls, full = between(t)
            heading = math.atan2(c1[1] - c0[1], c1[0] - c0[0]) - math.atan2(v[1], v[0])
            yield [(a, mod2pi(SIGN[a] * (heading - p0[2]))), ("S", ls), (b, full),
                   ("S", ls), (a, mod2pi(SIGN[a] * (p1[2] - heading) + full))]


def candidates(p0, p1, r_l=1.0, r_r=1.0, mu_l=0.0, mu_r=0.0):
    """Feasible candidate paths as (cost, word, segments)."""
    out = []
    for gen in (_csc(p0, p1, r_l, r_r), _scs(p0, p1, r_l, r_r),
                _long(p0, p1, r_l, r_r, mu_l, mu_r)):
        for segs in gen:
            q = follow(p0, segs, r_l, r_r)
            turn = (q[2] - p1[2] + math.pi) % TAU - math.pi
            if math.hypot(q[0] - p1[0], q[1] - p1[1]) > 1e-6 or abs(turn) > 1e-6:
                continue
            segs = [(k, v) for k, v in segs if v > EPS]
            word = "".join(k for k, _ in segs)
            out.append((cost_of(segs, r_l, r_r, mu_l, mu_r), word, segs))
    return out


def solve(p0, p1, r_l=1.0, r_r=1.0, mu_l=0.0, mu_r=0.0):
    """p0, p1: (x, y, heading). Return (cost, word, segments) or None."""
    if min(r_l, r_r) <= 0 or min(mu_l, mu_r) < 0:
        raise ValueError("radii must be positive and penalties non-negative")
    return min(candidates(p0, p1, r_l, r_r, mu_l, mu_r), key=lambda c: c[0], default=None)


if __name__ == "__main__":
    for mu in (0.0, 1.0):
        cost, word, segs = solve((0, 0, 0), (0, 0, math.pi), 1.0, 1.0, mu, mu)
        print("mu =", mu, word, round(cost, 4),
              [round(v if k == "S" else math.degrees(v), 2) for k, v in segs])
