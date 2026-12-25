"""
Heuristic for the multi-vehicle Dubins traveling salesman problem.

Vehicle k starts and ends at depot k mod D, and each target is visited by one
vehicle. The objective is the longest tour ("max") or the total length
("sum").

Problem: A. Nayak and S. Rathinam, "Heuristics and learning models for Dubins
minmax traveling salesman problem," Sensors, 2023 (one depot, longest tour).
The insertion and local search used here are simpler than the variable
neighborhood search of that paper.

Requires dubins_tsp.py and dubins_2d.py in the same directory.
Source: https://dubinspaths.com
"""

import math
import random

from dubins_2d import sample_path
from dubins_tsp import best_headings, length_table, path, samples

K = 8  # headings per node


def _insert(route, k, t):
    return route[:k] + [t] + route[k:]


def _moves(routes):
    """Move a target, exchange two targets, or reverse part of a route."""
    m = len(routes)
    for a in range(m):
        for i in range(1, len(routes[a])):
            t = routes[a][i]
            rest = routes[a][:i] + routes[a][i + 1:]
            for b in range(m):
                into = rest if a == b else routes[b]
                for k in range(1, len(into) + 1):
                    if a != b:
                        yield {a: rest, b: _insert(into, k, t)}
                    elif k != i:
                        yield {a: _insert(rest, k, t)}
            for b in range(a + 1, m):
                for j in range(1, len(routes[b])):
                    x, y = list(routes[a]), list(routes[b])
                    x[i], y[j] = y[j], t
                    yield {a: x, b: y}
            for j in range(i + 1, len(routes[a])):
                yield {a: routes[a][:i] + routes[a][i:j + 1][::-1] + routes[a][j + 1:]}


def solve(depots, targets, vehicles, r, objective="max", starts=6, seed=1):
    """Return (lengths, tours), one entry per vehicle.

    A tour is a list of configurations (x, y, heading) beginning at the depot.
    It is empty for a vehicle with no targets.
    """
    nodes = list(depots) + list(targets)
    sets = samples(nodes, K)
    table = length_table(sets, r)
    cache = {}

    def length(route):
        if len(route) < 2:
            return 0.0
        key = tuple(route)
        if key not in cache:
            cache[key] = best_headings(sets, table, route)[0]
        return cache[key]

    def score(lengths):
        if objective == "max":  # the total length breaks ties
            return max(lengths) + 1e-3 * sum(lengths)
        return sum(lengths)

    def construct(order):
        routes = [[k % len(depots)] for k in range(vehicles)]
        lengths = [0.0] * vehicles
        for t in order:
            options = []
            for v in range(vehicles):
                for k in range(1, len(routes[v]) + 1):
                    cand = _insert(routes[v], k, t)
                    new = lengths[:v] + [length(cand)] + lengths[v + 1:]
                    options.append((score(new), v, cand, new))
            _, v, cand, lengths = min(options, key=lambda o: o[0])
            routes[v] = cand
        return routes, lengths

    def improve(routes, lengths):
        cur, changed = score(lengths), True
        while changed:
            changed = False
            for move in _moves(routes):
                new = list(lengths)
                for v, route in move.items():
                    new[v] = length(route)
                if score(new) < cur - 1e-9:
                    routes = [move.get(v, route) for v, route in enumerate(routes)]
                    lengths, cur, changed = new, score(new), True
                    break
        return cur, routes, lengths

    rng = random.Random(seed)
    ids = list(range(len(depots), len(nodes)))
    best = None
    for s in range(starts):
        order = list(ids)
        if s == 0:  # farthest from the depots first
            order.sort(key=lambda t: -min(math.dist(nodes[t], d) for d in depots))
        else:
            rng.shuffle(order)
        result = improve(*construct(order))
        if best is None or result[0] < best[0]:
            best = result
    _, routes, lengths = best
    tours = [best_headings(sets, table, route)[2] if len(route) > 1 else []
             for route in routes]
    return lengths, tours


if __name__ == "__main__":
    rng = random.Random(1)
    targets = [(rng.uniform(-5, 5), rng.uniform(-5, 5)) for _ in range(10)]
    depots = [(-4.0, -4.0), (4.0, 4.0)]
    radius = 0.8
    for name in ("max", "sum"):
        lengths, tours = solve(depots, targets, 3, radius, name)
        print(f"{name}: longest = {max(lengths):.3f}, total = {sum(lengths):.3f}")

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("(install matplotlib to see a plot: pip install matplotlib)")
    else:
        plt.rcParams["font.family"] = "Arial"
        _, tours = solve(depots, targets, 3, radius, "max")
        for k, configs in enumerate(tours):
            xy = []
            for i, c in enumerate(configs):
                _, word, tpq = path(c, configs[(i + 1) % len(configs)], radius)
                xy += sample_path(c, word, tpq, radius)
            if xy:
                plt.plot([p[0] for p in xy], [p[1] for p in xy], label=f"vehicle {k + 1}")
        plt.plot(*zip(*targets), "ko")
        plt.plot(*zip(*depots), "ks")
        plt.gca().set_aspect("equal")
        plt.legend()
        plt.title("Multi-vehicle Dubins TSP tours")
        plt.show()
