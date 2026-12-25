"""
Dubins orienteering with sampled headings: the closed tour from a depot that
collects the largest score within a length budget. The result is exact over 8
headings per target (dynamic program over visited subsets).

Requires dubins_2d.py in the same directory. Source: https://dubinspaths.com
"""

import math

from dubins_2d import dubins_shortest_path

H = 8


def solve(depot, targets, scores, budget, r):
    """Return (score, length, order)."""
    n = len(targets)
    node = [(x, y, 2 * math.pi * h / H) for x, y in targets for h in range(H)]
    length = lambda a, b: dubins_shortest_path(a, b, r)[1]
    table = [[length(a, b) for b in node] for a in node]
    home = [length(a, depot) for a in node]
    states = {(1 << (i // H), i): (length(depot, node[i]), (i // H,)) for i in range(n * H)}
    best = (0, 0.0, ())
    for mask in range(1, 1 << n):
        score = sum(scores[i] for i in range(n) if mask >> i & 1)
        for a in range(n * H):
            if (mask, a) not in states:
                continue
            cost, order = states[(mask, a)]
            if cost > budget:
                continue
            total = cost + home[a]
            if total <= budget and (score > best[0] or (score == best[0] and total < best[1])):
                best = (score, total, order)
            for b in range(n * H):
                j = b // H
                if mask >> j & 1:
                    continue
                key, value = (mask | 1 << j, b), cost + table[a][b]
                if key not in states or value < states[key][0]:
                    states[key] = (value, order + (j,))
    return best


if __name__ == "__main__":
    targets = [(-4, -1), (-1.5, -3.5), (2.5, -3), (4, 0.5), (1.5, 3.5), (-2.5, 2.5)]
    score, length, order = solve((0, 0, 0), targets, [2, 1, 3, 2, 3, 1], 18, 1.0)
    print(score, round(length, 3), [i + 1 for i in order])
