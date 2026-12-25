"""
Time-optimal paths for a Dubins airplane.

Model (Chitsaz and LaValle, 2007):

    x' = V cos(th),  y' = V sin(th),  z' = w u_z,  th' = (V / r) u_th,
    |u_z| <= 1,      |u_th| <= 1,

where V is the horizontal speed, w is the maximum vertical speed, and r is
the minimum turn radius. With climb = w / V, an altitude change dz requires
a horizontal path length of at least h = |dz| / climb. Let D be the length of
the shortest Dubins car path to the goal (x, y, heading). The regimes are

    low:     h <= D             shortest Dubins path, |u_z| = h / D
    medium:  D < h < D + 2 pi r a car path of length h, |u_z| = 1
    high:    h >= D + 2 pi r    shortest Dubins path and a circle, |u_z| = 1

A path whose horizontal length equals h attains the lower bound |dz| / w on
the travel time and is therefore time-optimal. In the medium regime, a path
of length h is searched for among a few families of paths. These families
are not the elastica-based construction of the paper. If no path of length h
is found, the shortest longer path found is returned with status "bound"; it
is feasible but is not shown to be optimal.

Reference: H. Chitsaz and S. M. LaValle, "Time-optimal paths for a Dubins
airplane," 46th IEEE Conference on Decision and Control, 2007,
pp. 2379-2384. https://doi.org/10.1109/cdc.2007.4434966

Requires dubins_2d.py in the same directory. Source: https://dubinspaths.com
"""

import math

from dubins_2d import TWO_PI, _candidates, mod2pi

WORDS = ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")
SIGN = {"L": 1.0, "R": -1.0, "S": 0.0}
TOL = 1e-8


def end_pose(p0, segs):
    """End pose after segments [(type, radius, length), ...] from p0."""
    x, y, th = p0
    for kind, rad, length in segs:
        sg = SIGN[kind]
        if sg == 0.0:
            x += length * math.cos(th)
            y += length * math.sin(th)
        else:
            th1 = th + sg * length / rad
            x += sg * rad * (math.sin(th1) - math.sin(th))
            y -= sg * rad * (math.cos(th1) - math.cos(th))
            th = th1
    return x, y, th


def path_length(segs):
    return sum(seg[2] for seg in segs)


def word_segments(p0, p1, rad, word):
    """Segments of one Dubins word with turn radius rad, or None."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    line = math.atan2(dy, dx)
    cands = _candidates(mod2pi(p0[2] - line), mod2pi(p1[2] - line),
                        math.hypot(dx, dy) / rad)
    if word not in cands:
        return None
    segs = []
    for kind, q in zip(word, cands[word]):
        # A turn within round-off of 2 pi is a zero turn.
        if kind != "S" and TWO_PI - q < 1e-9:
            q = 0.0
        segs.append((kind, rad, q * rad))
    return segs


def shortest(p0, p1, r):
    found = [word_segments(p0, p1, r, w) for w in WORDS]
    return min((s for s in found if s), key=path_length)


def _roots(build, lo, hi, n, target, pool):
    """Values of a parameter in [lo, hi] at which build(u) has length target.

    Every evaluated path at least as long as the target is offered to pool,
    which keeps the shortest one.
    """
    out = []
    prev_u = prev_f = None
    for i in range(n + 1):
        u = lo + (hi - lo) * i / n
        segs = build(u)
        if segs is None:
            prev_f = None
            continue
        f = path_length(segs) - target
        if f >= -TOL and (pool[0] is None or f < pool[0][0]):
            pool[0] = (f, segs)
        if abs(f) < TOL:
            out.append(segs)
        elif prev_f is not None and abs(prev_f) >= TOL and f * prev_f < 0:
            a, b, fa = prev_u, u, prev_f
            for _ in range(80):
                m = 0.5 * (a + b)
                sm = build(m)
                if sm is None:
                    break
                fm = path_length(sm) - target
                if fm * fa <= 0:
                    b = m
                else:
                    a, fa = m, fm
            sm = build(0.5 * (a + b))
            # A sign change across a jump in length is not a root.
            if sm is not None and abs(path_length(sm) - target) < TOL:
                out.append(sm)
        prev_u, prev_f = u, f
    return out


def _signature(segs, p0):
    """Points at fixed arc-length fractions, used to remove duplicates."""
    total = path_length(segs)
    sig = []
    for frac in (0.25, 0.5, 0.75):
        left, part = frac * total, []
        for kind, rad, length in segs:
            part.append((kind, rad, min(length, left)))
            left -= min(length, left)
        x, y, _ = end_pose(p0, part)
        sig += [x, y]
    return sig


def medium_paths(p0, p1, r, h):
    """Paths of length h, as ([(family, segments), ...], shortest_longer)."""
    found, pool = [], [None]

    def add(family, sols):
        for segs in sols:
            sig = _signature(segs, p0)
            if all(max(abs(a - b) for a, b in zip(sig, other)) > 0.05 * r
                   for _, _, other in found):
                found.append((family, segs, sig))

    # Family 1: one Dubins word with an enlarged turn radius.
    for w in WORDS:
        add("larger radius",
            _roots(lambda rho: word_segments(p0, p1, rho, w),
                   r, max(h, 2 * r), 300, h, pool))

    def with_prefix(prefix, w):
        tail = word_segments(end_pose(p0, prefix), p1, r, w)
        return None if tail is None else prefix + tail

    def with_extra(head, tail_piece, w):
        """One Dubins word between fixed first and last segments."""
        back = [(k, rad, -length) for k, rad, length in reversed(tail_piece)]
        before_goal = end_pose(p1, back)
        mid = word_segments(end_pose(p0, head), before_goal, r, w)
        return None if mid is None else head + mid + tail_piece

    def turn(side, phi):
        return [(side, r, r * phi)]

    def line(s):
        return [("S", r, s)]

    # Families 2 and 3: a turn or straight segment before or after one word.
    for w in WORDS:
        for side in "LR":
            add("initial turn", _roots(
                lambda u: with_extra(turn(side, u), [], w),
                0.0, TWO_PI, 180, h, pool))
            add("final turn", _roots(
                lambda u: with_extra([], turn(side, u), w),
                0.0, TWO_PI, 180, h, pool))
        add("initial straight", _roots(
            lambda u: with_extra(line(u), [], w), 0.0, h, 200, h, pool))
        add("final straight", _roots(
            lambda u: with_extra([], line(u), w), 0.0, h, 200, h, pool))

    # Family 4: a turn and a straight segment, searched only if needed.
    if not found:
        for i in range(1, 36):
            phi = TWO_PI * i / 36
            for side in "LR":
                for w in WORDS:
                    add("turn and straight", _roots(
                        lambda u: with_extra(turn(side, phi) + line(u), [], w),
                        0.0, h, 100, h, pool))
            if len(found) >= 4:
                break

    longer = pool[0][1] if pool[0] else None
    return [(fam, segs) for fam, segs, _ in found], longer


def dubins_airplane(start, goal, r=1.0, climb=0.3):
    """Time-optimal path from start = (x, y, z, th) to goal = (x, y, z, th).

    Returns a dict with keys regime, status ("optimal" or "bound"), D, h,
    length (horizontal), and solutions: a list of (label, segments). All
    solutions have the same length. Travel time is length / V.
    """
    p0 = (start[0], start[1], start[3])
    p1 = (goal[0], goal[1], goal[3])
    h = abs(goal[2] - start[2]) / climb
    base = shortest(p0, p1, r)
    D = path_length(base)
    out = {"D": D, "h": h, "status": "optimal"}
    if h <= D + TOL:
        out.update(regime="low", solutions=[("shortest Dubins path", base)])
    elif h >= D + TWO_PI * r - TOL:
        sols = []
        turns = max(1, int((h - D) / (TWO_PI * r) + 1e-9))
        for n in range(1, turns + 1):
            rad = max(r, (h - D) / (TWO_PI * n))
            for side in "LR":
                loop = (side, rad, TWO_PI * n * rad)
                for where in ("end", "start"):
                    segs = base + [loop] if where == "end" else [loop] + base
                    sols.append((f"{n} circle(s) {side} at {where}", segs))
        out.update(regime="high", solutions=sols)
    else:
        sols, longer = medium_paths(p0, p1, r, h)
        out.update(regime="medium", solutions=sols)
        if not sols:
            out.update(status="bound", solutions=[("feasible path", longer)])
    out["length"] = path_length(out["solutions"][0][1])
    return out


if __name__ == "__main__":
    for dz in (1.0, 3.0, 6.0):
        res = dubins_airplane((0, 0, 0, 0), (4, 2, dz, math.pi / 2))
        print(f"dz = {dz}: regime = {res['regime']}, status = "
              f"{res['status']}, D = {res['D']:.4f}, h = {res['h']:.4f}, "
              f"length = {res['length']:.4f}, "
              f"solutions = {len(res['solutions'])}")
