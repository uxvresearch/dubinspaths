"""
Cooperative timing for several Dubins vehicles that must arrive together.

Each vehicle has its own start pose, goal pose, and a common minimum
turning radius r. The speed of vehicle i may be chosen (and then held
constant) in [vmin, 1]. Three ways to lengthen a path are implemented.

"exact"    Reachable lengths of Z. Chen, K. Wang, and H. Shi,
           "Elongation of curvature-bounded path," Automatica, 151:110936,
           2023 (preprint arXiv:2109.02125). The set of lengths is taken
           from that paper. The paths with a requested length are built
           here with constructions that follow the figures of the paper,
           plus additional path families for the cases that those do not
           cover.
"radius"   Increase the turning radius, found by bisection, as in
           M. Shanmugavel, A. Tsourdos, R. Zbikowski, and B. White, "Path
           planning of multiple UAVs using Dubins sets," AIAA GNC, 2005.
"straight" Add straight segments before and/or after the Dubins path, one
           of the two strategies of M. Feurgard et al., "Safe synchronous
           path planning for a fleet of fixed-wing constant speed
           aircraft," IMAV 2026. The authors' C++ planner (which also
           separates the vehicles) is at
           https://github.com/enacuavlab/DubinsFleetPlanner

Choosing one arrival time for the whole team follows the coordination
variable idea of T. W. McLain and R. W. Beard, J. Guidance, Control, and
Dynamics, 28(1), 2005.

The paths do not account for collisions between vehicles. This file was written for
https://dubinspaths.com and requires dubins_2d.py in the same directory.
"""

import math

from dubins_2d import _candidates, mod2pi

TWO_PI = 2.0 * math.pi
SIGN = {"L": 1, "S": 0, "R": -1}
WORDS = ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")
TIE = 1e-6      # word lengths closer than this are treated as equal


def _wrap(a):
    """Angle in [0, 2*pi), with values within round-off of 2*pi set to 0."""
    a = mod2pi(a)
    return 0.0 if a > TWO_PI - 1e-9 else a


def path_length(segs):
    return sum(length for _, length, _ in segs)


def advance(pose, seg):
    """Pose at the end of one segment (kind, length, radius)."""
    x, y, th = pose
    kind, length, rho = seg
    s = SIGN[kind]
    if s == 0:
        return (x + length * math.cos(th), y + length * math.sin(th), th)
    th1 = th + s * length / rho
    return (x + s * rho * (math.sin(th1) - math.sin(th)),
            y - s * rho * (math.cos(th1) - math.cos(th)), th1)


def end_pose(p0, segs):
    for seg in segs:
        p0 = advance(p0, seg)
    return p0


def pose_at(p0, segs, s):
    """Pose after traveling a distance s along the path."""
    for kind, length, rho in segs:
        if s <= length:
            return advance(p0, (kind, s, rho))
        p0 = advance(p0, (kind, length, rho))
        s -= length
    return p0


def _word(p0, p1, rho, word, tpq):
    return [(k, v * rho, rho) for k, v in zip(word, tpq)]


def dubins_words(p0, p1, rho):
    """Dubins words that exist, as {word: segments}."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    th = math.atan2(dy, dx)
    cands = _candidates(mod2pi(p0[2] - th), mod2pi(p1[2] - th),
                        math.hypot(dx, dy) / rho)
    out = {}
    for word, tpq in cands.items():
        tpq = [_wrap(v) if k != "S" else v for k, v in zip(word, tpq)]
        out[word] = _word(p0, p1, rho, word, tpq)
    return out


def shortest(p0, p1, r):
    words = dubins_words(p0, p1, r)
    return min(words.items(), key=lambda kv: path_length(kv[1]))


def _center(pose, sigma, r):
    """Center of the turning circle (sigma = +1 left, -1 right)."""
    x, y, th = pose
    return (x - sigma * r * math.sin(th), y + sigma * r * math.cos(th))


def _short_ccc(p0, p1, r, sigma):
    """CCC path with a middle arc shorter than pi, or None."""
    c1, c2 = _center(p0, sigma, r), _center(p1, sigma, r)
    vx, vy = c2[0] - c1[0], c2[1] - c1[1]
    d = math.hypot(vx, vy)
    if d > 4 * r or d < 1e-12:
        return None
    h = math.sqrt(max(0.0, 4 * r * r - d * d / 4))
    best = None
    for side in (1, -1):
        cm = ((c1[0] + c2[0]) / 2 - side * h * vy / d,
              (c1[1] + c2[1]) / 2 + side * h * vx / d)
        # headings at the two tangent points
        h1 = math.atan2(cm[1] - c1[1], cm[0] - c1[0]) + sigma * math.pi / 2
        h2 = math.atan2(c2[1] - cm[1], c2[0] - cm[0]) - sigma * math.pi / 2
        arcs = (_wrap(sigma * (h1 - p0[2])), _wrap(-sigma * (h2 - h1)),
                _wrap(sigma * (p1[2] - h2)))
        if arcs[1] <= math.pi:
            o, i = ("L", "R") if sigma > 0 else ("R", "L")
            segs = [(o, arcs[0] * r, r), (i, arcs[1] * r, r), (o, arcs[2] * r, r)]
            if best is None or path_length(segs) < path_length(best):
                best = segs
    return best


def _same_pose(p0, p1):
    turn = math.remainder(p1[2] - p0[2], TWO_PI)
    return math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-9 and abs(turn) < 1e-9


def _words_all(p0, p1, r):
    """Dubins words as {word: segments}, including the degenerate cases.

    The general formulas are ill-conditioned if a turning circle of the goal
    coincides with the circle of the same direction at the start (the shortest
    path is then one arc) or touches the circle of the opposite direction (two
    arcs). These two words are set from the geometry.
    """
    words = dubins_words(p0, p1, r)
    for sigma, turn, other in ((1, "L", "R"), (-1, "R", "L")):
        c1 = _center(p0, sigma, r)
        same, opposite = _center(p1, sigma, r), _center(p1, -sigma, r)
        if math.dist(c1, same) < 1e-9 * r:
            angle = (sigma * (p1[2] - p0[2])) % TWO_PI
            words[turn + "S" + turn] = [(turn, angle * r, r), ("S", 0.0, r), (turn, 0.0, r)]
        if abs(math.dist(c1, opposite) - 2 * r) < 1e-9 * r:
            # heading at the point where the two circles touch
            h = math.atan2(opposite[1] - c1[1], opposite[0] - c1[0]) + sigma * math.pi / 2
            a, b = ((sigma * (h - p0[2])) % TWO_PI, (-sigma * (p1[2] - h)) % TWO_PI)
            a, b = (0.0 if v > TWO_PI - TIE else v for v in (a, b))
            words[turn + "S" + other] = [(turn, a * r, r), ("S", 0.0, r), (other, b * r, r)]
    return words


def classify(p0, p1, r):
    """(lm, word, reason, l1, l2) of the set of reachable lengths.

    reason is "gap" if lengths in (l1, l2) are missing. Otherwise l1 and l2
    are None and reason names the condition of Theorem 1 of Chen, Wang, and
    Shi that applies: "ccc", "turn", "straight", "circles", or "order".
    """
    if _same_pose(p0, p1):
        return 0.0, "", "gap", 0.0, TWO_PI * r
    words = _words_all(p0, p1, r)
    word, best = min(words.items(), key=lambda kv: path_length(kv[1]))
    lm = path_length(best)

    # Several words can have the shortest length. Each of them is tested.
    for name, segs in words.items():
        if path_length(segs) > lm + TIE:
            continue
        (_, a, _), (_, m, _), (_, b, _) = segs
        if max(a, b) >= math.pi * r - 1e-9:
            return lm, word, "turn", None, None
        if name[1] != "S" and m >= math.pi * r - 1e-9:
            return lm, word, "ccc", None, None
        if name[1] == "S" and m >= 4 * r - 1e-9:
            return lm, word, "straight", None, None
    for sigma in (1, -1):
        if math.dist(_center(p0, sigma, r), _center(p1, sigma, r)) >= 4 * r - 1e-9:
            return lm, word, "circles", None, None

    short = [_short_ccc(p0, p1, r, s) for s in (1, -1)]
    l1 = max(path_length(q) for q in short if q)
    longer = [path_length(q) for q in words.values()]
    l2 = min([lm + TWO_PI * r] + [v for v in longer if v > lm + TIE])
    if l2 <= l1 + 1e-9:
        return lm, word, "order", None, None
    return lm, word, "gap", l1, l2


def reachable_lengths(p0, p1, r):
    """(lm, l1, l2): lengths in [lm, l1] or [l2, inf) are reachable.

    l1 and l2 are None when every length >= lm is reachable
    (Theorem 1 of Chen, Wang, and Shi).
    """
    lm, _, _, l1, l2 = classify(p0, p1, r)
    return lm, l1, l2


def _span_points(p0, segs):
    """Two distances along the path with opposite headings, or None."""
    th, s = 0.0, 0.0
    knots = [(0.0, 0.0)]                     # (distance, heading change)
    for kind, length, rho in segs:
        s += length
        th += SIGN[kind] * length / rho
        knots.append((s, th))
    lo = min(knots, key=lambda k: k[1])
    hi = max(knots, key=lambda k: k[1])
    if hi[1] - lo[1] < math.pi - 1e-9:
        return None
    a, b = sorted((lo, hi))                  # in order of distance
    target = a[1] + math.copysign(min(math.pi, abs(b[1] - a[1])), b[1] - a[1])
    for (s0, t0), (s1, t1) in zip(knots, knots[1:]):
        if s1 <= a[0] or t1 == t0:
            continue
        u = (target - t0) / (t1 - t0)
        if -1e-9 <= u <= 1 + 1e-9:
            return a[0], s0 + min(1.0, max(0.0, u)) * (s1 - s0)
    return None


def _insert(segs, at, new):
    """Insert the segments `new` at distance `at` along the path."""
    out, s, done = [], 0.0, False
    for kind, length, rho in segs:
        if not done and at <= s + length + 1e-12:
            cut = min(length, max(0.0, at - s))
            out += [(kind, cut, rho)] + new + [(kind, length - cut, rho)]
            done = True
        else:
            out.append((kind, length, rho))
        s += length
    return out


def _stretch_parallel(p0, segs, target):
    """Equal straights at two points with opposite headings (Lemma 1)."""
    pts = _span_points(p0, segs)
    if pts is None or path_length(segs) > target + 1e-9:
        return None
    h = max(0.0, target - path_length(segs)) / 2
    # insert at the later point first so the earlier distance is unchanged
    out = _insert(segs, pts[1], [("S", h, 1.0)])
    return _insert(out, pts[0], [("S", h, 1.0)])


def _stretch_straight(segs, r, target):
    """Bend a straight segment of length >= 4r into a bump (Lemma 2)."""
    extra = target - path_length(segs)
    i = next((k for k, (kind, length, _) in enumerate(segs)
              if kind == "S" and length >= 4 * r), None)
    if i is None or extra < 0:
        return None
    length = segs[i][1]
    full = (TWO_PI - 4) * r              # extra length of a 90 degree bump
    if extra <= full:
        lo, hi = 0.0, math.pi / 2
        for _ in range(60):
            a = (lo + hi) / 2
            lo, hi = (a, hi) if 4 * r * (a - math.sin(a)) < extra else (lo, a)
        a, h = hi, 0.0
    else:
        a, h = math.pi / 2, (extra - full) / 2
    bump = [("L", a * r, r), ("S", h, 1.0), ("R", 2 * a * r, r),
            ("S", h, 1.0), ("L", a * r, r), ("S", length - 4 * r * math.sin(a), 1.0)]
    return segs[:i] + bump + segs[i + 1:]


def _via_circle(p0, p1, r, sigma, cm):
    """sigma-arc, straight, opposite arc on a circle at cm, straight, sigma-arc."""
    c1, c2 = _center(p0, sigma, r), _center(p1, sigma, r)
    out = []
    for ca, cb, sa in ((c1, cm, sigma), (cm, c2, -sigma)):
        vx, vy = cb[0] - ca[0], cb[1] - ca[1]
        d2 = vx * vx + vy * vy - 4 * r * r
        if d2 < -1e-9:
            return None
        d = math.sqrt(d2) if d2 > 1e-12 * r * r else 0.0
        out.append((math.atan2(vy, vx) + sa * math.atan2(2 * r, d), d))
    (h1, d1), (h2, d2) = out
    o, i = ("L", "R") if sigma > 0 else ("R", "L")
    return [(o, _wrap(sigma * (h1 - p0[2])) * r, r), ("S", d1, 1.0),
            (i, _wrap(-sigma * (h2 - h1)) * r, r), ("S", d2, 1.0),
            (o, _wrap(sigma * (p1[2] - h2)) * r, r)]


def _stretch_circle(p0, p1, r, target):
    """Move a turning circle into the path until the length is `target`."""
    for sigma in (-1, 1):
        c1, c2 = _center(p0, sigma, r), _center(p1, sigma, r)
        mx, my = (c1[0] + c2[0]) / 2, (c1[1] + c2[1]) / 2
        d = math.dist(c1, c2)
        nx, ny = ((c1[1] - c2[1]) / d, (c2[0] - c1[0]) / d) if d > 1e-9 else (0.0, 1.0)
        h = math.sqrt(max(0.0, 4 * r * r - d * d / 4))
        reach = 2 * r + target
        curves = [
            # circle center on the perpendicular bisector (split at +-h)
            (-reach, -h, lambda y: (mx + y * nx, my + y * ny)),
            (h, reach, lambda y: (mx + y * nx, my + y * ny)),
            # circle center rolling around the start or goal circle
            (0.0, TWO_PI, lambda a: (c2[0] + 2 * r * math.cos(a), c2[1] + 2 * r * math.sin(a))),
            (0.0, TWO_PI, lambda a: (c1[0] + 2 * r * math.cos(a), c1[1] + 2 * r * math.sin(a))),
        ]
        for lo, hi, curve in curves:
            def res(t):
                q = _via_circle(p0, p1, r, sigma, curve(t))
                return None if q is None else path_length(q) - target
            t = _first_root(res, lo, hi, 240, 1e-7)
            if t is not None:
                return _via_circle(p0, p1, r, sigma, curve(t))
    return None


def _stretch_first_turn(p0, p1, r, target):
    """An extra arc at one end, followed or preceded by a Dubins word."""
    for turn in ("L", "R"):
        for at_start in (True, False):
            for word in WORDS + (1, -1):      # +-1: CCC with a short middle arc
                def build(a, turn=turn, at_start=at_start, word=word):
                    extra = (turn, a * r, r)
                    s = advance(p0, extra) if at_start else p0
                    g = p1 if at_start else advance(p1, (turn, -a * r, r))
                    q = (dubins_words(s, g, r).get(word) if isinstance(word, str)
                         else _short_ccc(s, g, r, word))
                    if q is None:
                        return None
                    return [extra] + q if at_start else q + [extra]

                def res(a):
                    q = build(a)
                    return None if q is None else path_length(q) - target
                a = _first_root(res, 0.0, TWO_PI, 180)
                if a is not None:
                    return build(a)
    return None


def elongate_exact(p0, p1, r, target):
    """Curvature-bounded path of length `target`, or None."""
    if _same_pose(p0, p1):               # one circle of circumference `target`
        if target < 1e-9:
            return []
        return [("L", target, target / TWO_PI)] if target >= TWO_PI * r - 1e-9 else None
    word, base = shortest(p0, p1, r)
    lm = path_length(base)
    if target < lm - 1e-9:
        return None
    if target < lm + 1e-9:
        return base
    bases = list(dubins_words(p0, p1, r).values())
    bases += [q for q in (_short_ccc(p0, p1, r, 1), _short_ccc(p0, p1, r, -1)) if q]
    bases.sort(key=path_length)
    for q in bases:
        out = _stretch_parallel(p0, q, target)
        if out:
            return out
    for q in bases:
        out = _stretch_straight(q, r, target)
        if out:
            return out
    for build in (_stretch_circle, _stretch_first_turn):
        out = build(p0, p1, r, target)
        if out:
            return out
    for build in (elongate_radius, elongate_straight):
        out = build(p0, p1, r, target)
        if out:
            return out
    # one full turn at the start, then lengthen as above
    return _stretch_parallel(p0, [("L", TWO_PI * r, r)] + base, target)


def _first_root(res, lo, hi, n, tol=1e-6):
    """Smallest t in [lo, hi] with res(t) = 0 (res may be None or jump)."""
    def bisect(a, fa, b):
        for _ in range(50):
            m = (a + b) / 2
            fm = res(m)
            if fm is None or (fm > 0) != (fa > 0):
                b = m
            else:
                a = m
        fb = res(b)
        return b if fb is not None and abs(fb) < tol else None

    prev_t, prev = lo, res(lo)
    if prev is not None and abs(prev) < 1e-7:
        return lo
    for k in range(1, n + 1):
        t = lo + (hi - lo) * k / n
        f = res(t)
        if f is not None and abs(f) < 1e-7:
            return t
        a, fa, b, fb = prev_t, prev, t, f
        if (fa is None) != (fb is None):
            # only one end is defined, so locate the edge of the domain
            good, bad = (a, b) if fb is None else (b, a)
            for _ in range(50):
                m = (good + bad) / 2
                if res(m) is None:
                    bad = m
                else:
                    good = m
            if fb is None:
                b, fb = good, res(good)
            else:
                a, fa = good, res(good)
            if abs(res(good)) < 1e-7:
                return good
        if fa is not None and fb is not None and (fa > 0) != (fb > 0):
            root = bisect(a, fa, b)
            if root is not None:
                return root
        prev_t, prev = t, f
    return None


def elongate_radius(p0, p1, r, target):
    """Path of length `target` with turning radius rho >= r, or None."""
    base = shortest(p0, p1, r)[1]
    if target < path_length(base) - 1e-9:
        return None
    if target < path_length(base) + 1e-9:
        return base
    best = None
    for word in WORDS:
        def res(u, word=word):
            q = dubins_words(p0, p1, r * math.exp(u)).get(word)
            return None if q is None else path_length(q) - target
        u = _first_root(res, 0.0, math.log(max(2.0, target / r)), 160)
        if u is not None and (best is None or u < best[0]):
            best = (u, dubins_words(p0, p1, r * math.exp(u))[word])
    return best[1] if best else None


def elongate_straight(p0, p1, r, target):
    """Dubins path of length `target` including straight extensions, or None."""
    base = shortest(p0, p1, r)[1]
    if target < path_length(base) - 1e-9:
        return None
    if target < path_length(base) + 1e-9:
        return base
    best = None
    for share in (1.0, 0.0, 0.5):        # fraction placed at the start
        for word in WORDS:
            def build(l, word=word, share=share):
                a, b = l * share, l * (1 - share)
                s = advance(p0, ("S", a, 1.0))
                g = (p1[0] - b * math.cos(p1[2]), p1[1] - b * math.sin(p1[2]), p1[2])
                q = dubins_words(s, g, r).get(word)
                return None if q is None else [("S", a, 1.0)] + q + [("S", b, 1.0)]

            def res(l):
                q = build(l)
                return None if q is None else path_length(q) - target
            l = _first_root(res, 0.0, target, 120)
            if l is not None and (best is None or l < best[0]):
                best = (l, build(l))
    return best[1] if best else None


ELONGATE = {"exact": elongate_exact, "radius": elongate_radius,
            "straight": elongate_straight}


def _fit(vehicle, r, vmin, T, method):
    """Path for one vehicle that takes time T at a speed in [vmin, 1]."""
    p0, p1 = vehicle
    lm, l1, l2 = reachable_lengths(p0, p1, r)
    target = max(lm, vmin * T)
    if target > T + 1e-9:
        return None
    if method == "exact":
        if l1 is not None and l1 + 1e-9 < target < l2 - 1e-9:
            target = l2
        if target > T + 1e-9:
            return None
        return elongate_exact(p0, p1, r, target)
    for k in range(5):                    # try longer paths (higher speeds)
        q = ELONGATE[method](p0, p1, r, target + (T - target) * k / 4)
        if q:
            return q
    return None


def plan(vehicles, r, vmin=1.0, method="exact"):
    """Common arrival time and one (segments, speed) pair per vehicle.

    vehicles: list of (start, goal) with poses (x, y, heading).
    vmin: smallest allowed speed, with the largest speed equal to one.
    Returns (T, [(segs, speed), ...]) or None.
    """
    info = [reachable_lengths(p0, p1, r) for p0, p1 in vehicles]
    first = max(v[0] for v in info)

    def attempt(T):
        out = []
        for vehicle in vehicles:
            q = _fit(vehicle, r, vmin, T, method)
            if q is None:
                return None
            out.append((q, path_length(q) / T))
        return (T, out)

    if method == "exact":
        # earliest time in the intersection of the reachable time sets
        times = {first} | {v[2] for v in info if v[2] is not None and v[2] > first}
        for T in sorted(times):
            out = attempt(T)
            if out:
                return out
        return None
    T = first                              # search upward in time
    while T <= 3 * first + 8 * math.pi * r:
        out = attempt(T)
        if out:
            return out
        T += max(0.05, 0.01 * first)
    return None


if __name__ == "__main__":
    goal = (0.0, 0.0, 0.0)
    vehicles = [((-7.0, 3.0, 0.0), (3.0, 1.5, 0.0)),
                ((-5.0, -4.0, 1.5), (3.0, 0.0, 0.0)),
                ((-1.0, 4.0, -2.0), (3.0, -1.5, 0.0))]
    for method in ELONGATE:
        T, paths = plan(vehicles, 1.0, vmin=1.0, method=method)
        print(f"{method:8s} arrival time {T:.4f}")
        for (p0, p1), (segs, v) in zip(vehicles, paths):
            x, y, _ = end_pose(p0, segs)
            print(f"   length {path_length(segs):.4f}  speed {v:.3f}  "
                  f"goal error {math.hypot(x - p1[0], y - p1[1]):.1e}")
