"""
Closed Dubins tour through disks (Dubins TSP with neighborhoods), sampled.

The visiting order is the shortest closed tour of the disk centers (all
permutations). Each disk is sampled at its center and 8 boundary points, with 8
headings at each point, and the best closed tour over the samples in that order
is found by dynamic programming.

Requires dubins_2d.py in the same directory. Source: https://dubinspaths.com
"""

import itertools
import math

from dubins_2d import dubins_shortest_path

POINTS, HEADINGS = 8, 8


def order(centers):
    def length(seq):
        return sum(math.dist(centers[seq[i]], centers[seq[(i + 1) % len(seq)]]) for i in range(len(seq)))
    return min(((0,) + p for p in itertools.permutations(range(1, len(centers)))), key=length)


def samples(c, rho):
    pts = [tuple(c)]
    if rho > 0:
        pts += [(c[0] + rho * math.cos(2 * math.pi * i / POINTS), c[1] + rho * math.sin(2 * math.pi * i / POINTS))
                for i in range(POINTS)]
    return [(x, y, 2 * math.pi * h / HEADINGS) for x, y in pts for h in range(HEADINGS)]


def solve(centers, rho, r, leg):
    """leg(a, b, r) returns the Dubins length. Returns (length, order, poses)."""
    seq = order(centers)
    sets = [samples(centers[i], rho) for i in seq]
    n = len(sets)
    tables = [[[leg(a, b, r) for b in sets[(i + 1) % n]] for a in s] for i, s in enumerate(sets)]
    best = None
    for s in range(len(sets[0])):
        cost = [0.0 if j == s else math.inf for j in range(len(sets[0]))]
        back = []
        for i in range(n):
            size = len(sets[(i + 1) % n])
            options = [min((cost[j] + tables[i][j][k], j) for j in range(len(cost))) for k in range(size)]
            cost = [c for c, _ in options]
            back.append([j for _, j in options])
        if best is None or cost[s] < best[0]:
            k, poses = s, [None] * n
            for i in range(n - 1, -1, -1):
                k = back[i][k]
                poses[i] = sets[i][k]
            best = (cost[s], seq, poses)
    return best


if __name__ == "__main__":
    centers = [(-3.5, -2.5), (3, -3), (3.5, 2), (0, 0.5), (-3, 3)]
    length, seq, poses = solve(centers, 0.8, 1.0, lambda a, b, r: dubins_shortest_path(a, b, r)[1])
    print(round(length, 2), [i + 1 for i in seq])
