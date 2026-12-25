"""
Shortest Dubins path from a configuration onto a directed line, arriving
aligned with the line. The arrival point is found by sampling its position
along the line and resampling the neighborhood of the shortest samples.

Requires path_to_circle.py and dubins_2d.py in the same directory.
Source: https://dubinspaths.com
"""

import math

from path_to_circle import words

N, SPAN = 800, 25.0


def solve(p0, line, r):
    """line: (x, y, heading). Return (length, word, segments, end_pose)."""
    x, y, th = line
    pose = lambda s: (x + s * math.cos(th), y + s * math.sin(th), th)
    s0 = (p0[0] - x) * math.cos(th) + (p0[1] - y) * math.sin(th)
    grid = [s0 - SPAN + 2 * SPAN * i / N for i in range(N + 1)]
    table = [words(p0, pose(s), r) for s in grid]
    words_at = ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")
    ds = 2 * SPAN / N
    best = min((row[w][0], w, s) for s, row in zip(grid, table) for w in words_at if w in row)
    limit = best[0] + 2 * ds
    # Resample the neighborhood of every sample close to the best length.
    for s, row in zip(grid, table):
        for w in words_at:
            if w not in row or row[w][0] > limit:
                continue
            for j in range(-100, 101):
                q = s + ds * j / 100
                found = words(p0, pose(q), r).get(w)
                if found and found[0] < best[0]:
                    best = (found[0], w, q)
    length, word, s = best
    return (length, word, words(p0, pose(s), r)[word][1], pose(s))

if __name__ == "__main__":
    length, word, _, _ = solve((-3, -3, 2.0), (0, 2, 0.3), 1.0)
    print(word, round(length, 3))
