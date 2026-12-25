"""
Path of prescribed length between two configurations for one Dubins car.

A configuration is (x, y, heading) and r is the minimum turning radius.

The set of attainable lengths follows Z. Chen, K. Wang, and H. Shi,
"Elongation of curvature-bounded path," Automatica, 151:110936, 2023
(preprint arXiv:2109.02125). No code by those authors was found. The
handling of tied shortest paths and of identical start and goal was written
for this site, and so are the constructions of the paths in
cooperative_timing.py. This file requires cooperative_timing.py and
dubins_2d.py in the same directory. Written for https://dubinspaths.com.

Example:
    info = attainable((0, 0, 0), (1.5, 0, 0), 1.0)
    info["intervals"]     # [(lm, l1), (l2, inf)]
    path((0, 0, 0), (1.5, 0, 0), 1.0, 9.0)    # segments (kind, length, radius)
"""

import math

from cooperative_timing import (_same_pose as _same, _words_all as _words,
                                classify, elongate_exact, end_pose, path_length)

TWO_PI = 2.0 * math.pi
TOL = 1e-9


def shortest_path(p0, p1, r):
    """(word, segments) of the shortest path."""
    if _same(p0, p1):
        return "", []
    return min(_words(p0, p1, r).items(), key=lambda kv: path_length(kv[1]))


def attainable(p0, p1, r):
    """Attainable lengths as closed intervals, with the reason for the result.

    reason is "gap" if an interval of lengths is missing. Otherwise every
    length from the shortest one (lm) is attainable and reason names the
    condition that shows it: "ccc", "turn", "straight", "circles", or "order".
    """
    lm, word, reason, l1, l2 = classify(p0, p1, r)
    intervals = [(lm, math.inf)] if l1 is None else [(lm, l1), (l2, math.inf)]
    return {"lm": lm, "word": word, "reason": reason, "intervals": intervals}


def is_attainable(info, length):
    return any(lo - TOL <= length <= hi + TOL for lo, hi in info["intervals"])


def path(p0, p1, r, length):
    """Segments (kind, length, radius) of a path of the given length, or None.

    None is returned for a length outside the attainable set, and also if the
    constructions fail or miss the goal or the length by more than 1e-5.
    """
    info = attainable(p0, p1, r)
    if not is_attainable(info, length):
        return None
    if _same(p0, p1):
        # one circle of circumference `length`
        return [] if length < TOL else [("L", length, length / TWO_PI)]
    if length < info["lm"] + TOL:
        return shortest_path(p0, p1, r)[1]
    # In the ill-conditioned cases of degenerate words, the constructions are
    # repeated with the goal moved forward by a very small distance.
    for shift in (0.0, 1e-7 * r):
        goal = (p1[0] + shift * math.cos(p1[2]), p1[1] + shift * math.sin(p1[2]), p1[2])
        segs = elongate_exact(p0, goal, r, length)
        if segs is None:
            continue
        x, y, th = end_pose(p0, segs)
        miss = math.hypot(x - p1[0], y - p1[1]) + abs(math.remainder(th - p1[2], TWO_PI))
        if miss <= 1e-5 and abs(path_length(segs) - length) <= 1e-5:
            return segs
    return None


if __name__ == "__main__":
    start, goal = (0.0, 0.0, 0.0), (1.5, 0.0, 0.0)
    info = attainable(start, goal, 1.0)
    print("attainable lengths:", info["intervals"])
    for length in (1.5, 4.0, 9.0):
        print(length, path(start, goal, 1.0, length))
