"""
Heuristics for the Dubins traveling salesman problem (closed tour).

Alternating Algorithm: K. Savla, E. Frazzoli, and F. Bullo, "On the
point-to-point and traveling salesperson problems for Dubins' vehicle,"
American Control Conference, 2005.

Nearest neighbor and heading discretization: J. Le Ny, E. Feron, and
E. Frazzoli, "On the Dubins traveling salesman problem," IEEE Transactions
on Automatic Control, 2012. Le Ny et al. solve the discretized problem as
an asymmetric TSP. Here the order is instead improved by a local search,
with a dynamic program over the headings.

Requires dubins_2d.py in the same directory. Source: https://dubinspaths.com
"""

import math
import random

from dubins_2d import _candidates, sample_path

TAU = 2.0 * math.pi


def _snap(a):
    """A turn that differs from a full circle only by round-off is zero."""
    return 0.0 if a > TAU - 1e-7 else a


def path(a, b, r):
    """Shortest Dubins path from a = (x, y, th) to b: (length, word, tpq)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    d = math.hypot(dx, dy) / r
    line = math.atan2(dy, dx) if d > 0 else 0.0
    best = None
    for word, s in _candidates((a[2] - line) % TAU, (b[2] - line) % TAU, d).items():
        tpq = (_snap(s[0]), s[1] if word[1] == "S" else _snap(s[1]), _snap(s[2]))
        length = sum(tpq) * r
        if best is None or length < best[0]:
            best = (length, word, tpq)
    return best


def heading(p, q):
    return math.atan2(q[1] - p[1], q[0] - p[0])


def cycle_length(pts, order):
    return sum(math.dist(pts[order[i - 1]], pts[order[i]]) for i in range(len(order)))


def held_karp(pts):
    """Exact Euclidean tour (practical for about 12 targets or fewer)."""
    n = len(pts)
    cost = {(1 << j, j): (math.dist(pts[0], pts[j]), 0) for j in range(1, n)}
    full = (1 << n) - 2
    for mask in range(2, full + 1, 2):
        for j in range(1, n):
            if (mask, j) not in cost:
                continue
            for k in range(1, n):
                if mask >> k & 1:
                    continue
                v = cost[mask, j][0] + math.dist(pts[j], pts[k])
                key = (mask | 1 << k, k)
                if key not in cost or v < cost[key][0]:
                    cost[key] = (v, j)
    j = min(range(1, n), key=lambda j: cost[full, j][0] + math.dist(pts[j], pts[0]))
    order, mask = [], full
    while j:
        order.append(j)
        mask, j = mask ^ (1 << j), cost[mask, j][1]
    return [0] + order[::-1]


def neighbors(order):
    """Segment moves (up to three entries) and reversals; entry 0 stays first."""
    n = len(order)
    for size in (1, 2, 3):
        for i in range(1, n - size + 1):
            seg = order[i:i + size]
            rest = order[:i] + order[i + size:]
            for k in range(1, len(rest) + 1):
                if k != i:
                    yield rest[:k] + seg + rest[k:]
                if size > 1:
                    yield rest[:k] + seg[::-1] + rest[k:]
    for i in range(1, n):
        for j in range(i + 4, n + 1):
            yield order[:i] + order[i:j][::-1] + order[j:]


def etsp(pts):
    """Euclidean tour: exact for n <= 12, local search otherwise."""
    n = len(pts)
    if n <= 12:
        return held_karp(pts)
    best = None
    for s in range(0, n, 4):
        order, left = [s], [j for j in range(n) if j != s]
        while left:
            j = min(left, key=lambda j: math.dist(pts[order[-1]], pts[j]))
            order.append(j)
            left.remove(j)
        z = order.index(0)
        cur = order[z:] + order[:z]
        length, improved = cycle_length(pts, cur), True
        while improved:
            improved = False
            for cand in neighbors(cur):
                v = cycle_length(pts, cand)
                if v < length - 1e-9:
                    cur, length, improved = cand, v, True
                    break
        if best is None or length < best[0]:
            best = (length, cur)
    return best[1]


def tour_length(configs, r):
    return sum(path(configs[i - 1], configs[i], r)[0] for i in range(len(configs)))


def alternating_headings(pts, order):
    """Keep every other edge of the Euclidean tour straight."""
    n = len(order)
    th = [0.0] * n
    for i in range(0, n, 2):
        a, b = order[i], order[(i + 1) % n]
        th[a] = heading(pts[a], pts[b])
        if i + 1 < n:
            th[b] = th[a]
    return th


def alternating(pts, r):
    order = etsp(pts)
    th = alternating_headings(pts, order)
    configs = [(*pts[i], th[i]) for i in order]
    return tour_length(configs, r), order, configs


def nearest_neighbor(pts, r, m=90):
    first = min(range(1, len(pts)), key=lambda j: math.dist(pts[0], pts[j]))
    order = [0]
    configs = [(*pts[0], heading(pts[0], pts[first]))]
    left = list(range(1, len(pts)))
    while left:
        _, j, q = min(
            ((path(configs[-1], (*pts[j], TAU * k / m), r)[0], j, (*pts[j], TAU * k / m))
             for j in left for k in range(m)),
            key=lambda item: item[0])
        order.append(j)
        configs.append(q)
        left.remove(j)
    return tour_length(configs, r), order, configs


def samples(pts, k, extra=None, delta=0.0, m=8):
    """k headings (plus extra[i]) at each target and on a circle of radius delta."""
    sets = []
    for i, (x, y) in enumerate(pts):
        where = [(x, y)]
        if delta > 0:
            where += [(x + delta * math.cos(TAU * j / m), y + delta * math.sin(TAU * j / m))
                      for j in range(m)]
        ths = [TAU * h / k for h in range(k)]
        if extra is not None:
            ths.append(extra[i])
        sets.append([(wx, wy, th) for wx, wy in where for th in ths])
    return sets


def length_table(sets, r):
    cache = {}

    def table(i, j):
        if (i, j) not in cache:
            cache[i, j] = [[path(a, b, r)[0] for b in sets[j]] for a in sets[i]]
        return cache[i, j]

    return table


def best_headings(sets, table, order, bound=math.inf):
    """Shortest closed tour through one sample per target in the given order."""
    size = len(sets[0])
    best, choice = bound, None
    for s in range(size):
        cost = [math.inf] * size
        cost[s] = 0.0
        back = []
        for i in range(1, len(order)):
            d = table(order[i - 1], order[i])
            new, arg = [math.inf] * size, [0] * size
            for a, c in enumerate(cost):
                if c >= best:
                    continue
                for b, step in enumerate(d[a]):
                    if c + step < new[b]:
                        new[b], arg[b] = c + step, a
            cost = new
            back.append(arg)
            if min(cost) >= best:
                break
        else:
            d = table(order[-1], order[0])
            end = min(range(size), key=lambda a: cost[a] + d[a][s])
            if cost[end] + d[end][s] < best - 1e-12:
                best = cost[end] + d[end][s]
                states = [end]
                for arg in reversed(back):
                    states.append(arg[states[-1]])
                choice = states[::-1]
    if choice is None:
        return None
    return best, list(order), [sets[t][c] for t, c in zip(order, choice)]


def search_order(sets, table, starts):
    cur = None
    for o in starts:
        cur = best_headings(sets, table, o, cur[0] if cur else math.inf) or cur
    improved = True
    while improved:
        improved = False
        for cand in neighbors(cur[1]):
            res = best_headings(sets, table, cand, cur[0] - 1e-9)
            if res:
                cur, improved = res, True
                break
    return cur


def solve(pts, r, method="joint", k=8, delta=0.0):
    """Return (length, order, configs).

    method: "alternating", "nearest", "fixed" (headings optimized on the
    Euclidean order), or "joint" (order and headings). delta > 0 applies to
    "fixed" only: each target may be visited anywhere on the sampled circle.
    """
    if method == "alternating":
        return alternating(pts, r)
    if method == "nearest":
        return nearest_neighbor(pts, r)
    order = etsp(pts)
    sets = samples(pts, k, alternating_headings(pts, order), delta if method == "fixed" else 0.0)
    table = length_table(sets, r)
    if method == "fixed":
        return best_headings(sets, table, order)
    return search_order(sets, table, [order, nearest_neighbor(pts, r)[1]])


if __name__ == "__main__":
    rng = random.Random(1)
    targets = [(rng.uniform(-5, 5), rng.uniform(-5, 5)) for _ in range(10)]
    radius = 1.0
    for name in ("alternating", "nearest", "fixed", "joint"):
        print(f"{name:12s} length = {solve(targets, radius, name)[0]:.3f}")

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("(install matplotlib to see a plot: pip install matplotlib)")
    else:
        _, _, configs = solve(targets, radius, "joint")
        xy = []
        for i, c in enumerate(configs):
            _, word, tpq = path(c, configs[(i + 1) % len(configs)], radius)
            xy += sample_path(c, word, tpq, radius)
        plt.rcParams["font.family"] = "Arial"
        plt.plot([p[0] for p in xy], [p[1] for p in xy])
        plt.plot(*zip(*targets), "ko")
        plt.gca().set_aspect("equal")
        plt.title("Dubins TSP tour")
        plt.show()
