"""
Unpowered (engine-out) glide paths to a runway.

The runway threshold is at the origin, at altitude zero, with landing heading
along +x. The airspeed is constant and there is no wind. The altitude lost on a
segment is its horizontal length divided by the glide ratio of that segment:
E in straight flight, k_left*E in a left turn, and k_right*E in a right turn.
The left and right turning radii may differ. The rule for losing excess height
is that of dubinspaths.com and is not taken from a publication.

Requires asymmetric_dubins.py in the same directory. No third-party
dependencies. Lengths share one unit and angles are in radians.
"""

import math
from asymmetric_dubins import WORDS, candidates

TWO_PI = 2 * math.pi
GRID = 400
TOL = 1e-6


def _factor(c, p):
    return {"L": p["k_left"], "R": p["k_right"], "S": 1.0}[c]


def _to_threshold(start, d, p):
    """Least-loss solution of each word to the point d short of the threshold,
    followed by the final straight. Returns {word: (loss, d, segments)}."""
    best = {}
    for _, word, seg in candidates(start[:3], (-d, 0.0, 0.0), p["r_left"], p["r_right"]):
        loss = d / p["E"] + sum(s / (p["E"] * _factor(c, p)) for c, s in zip(word, seg))
        if word not in best or loss < best[word][0]:
            best[word] = (loss, d, seg)
    return best


def _find_final(start, word, target, table, p):
    """Smallest final-approach length at which the word loses exactly target.
    A jump of the loss also changes sign, and so the residual is checked."""
    for i, row in enumerate(table):
        b = row.get(word)
        if b is None:
            continue
        if abs(b[0] - target) < TOL:
            return b
        a = table[i - 1].get(word) if i > 0 else None
        if a is None or (a[0] - target) * (b[0] - target) > 0:
            continue
        lo, hi = a, b
        for _ in range(60):
            mid = _to_threshold(start, (lo[1] + hi[1]) / 2, p).get(word)
            if mid is None:
                break
            if abs(mid[0] - target) < TOL:
                return mid
            if (mid[0] - target) * (lo[0] - target) > 0:
                lo = mid
            else:
                hi = mid
    return None


def plan(start, r_left=150.0, r_right=150.0, E=10.0, k_left=0.87, k_right=0.87,
         d_min=200.0, d_max=1500.0):
    """start = (x, y, heading, altitude). Returns (min_loss, paths), with paths
    sorted by horizontal length. Each path is a dict with the word, the number
    of full turns, their radius, the final-approach length, and the segments
    (letter, length, radius)."""
    p = dict(r_left=r_left, r_right=r_right, E=E, k_left=k_left, k_right=k_right)
    n = GRID if d_max > 0 else 0
    table = [_to_threshold(start, d_min + (d_max * i / n if n else 0.0), p)
             for i in range(n + 1)]
    min_loss = min(v[0] for row in table for v in row.values())
    h = start[3]
    paths = []
    if h < min_loss - TOL:
        return min_loss, paths
    for word in WORDS:
        turn = word[0]
        R = r_left if turn == "L" else r_right
        k = _factor(turn, p)
        per_turn = TWO_PI * R / (k * E)  # altitude lost in one full circle
        found, turns, radius = None, 0, R
        while turns * per_turn <= h and not found:
            found = _find_final(start, word, h - turns * per_turn, table, p)
            turns += 1
        turns -= 1
        if not found:
            # Circles of a larger radius at the start, with the shortest final.
            b = table[0].get(word)
            if b is None:
                continue
            excess = h - b[0]
            turns = math.floor(excess / per_turn)
            if turns < 1:
                continue
            radius = excess * k * E / (TWO_PI * turns)
            found = b
        segments = [(turn, TWO_PI * radius * turns, radius)] if turns > 0 else []
        radii = {"L": r_left, "R": r_right, "S": 0.0}
        segments += [(c, s, radii[c]) for c, s in zip(word, found[2])]
        segments.append(("S", found[1], 0.0))
        paths.append(dict(
            word=word, turns=turns, radius=radius, final=found[1], segments=segments,
            length=sum(s for _, s, _ in segments),
            loss=sum(s / (E * _factor(c, p)) for c, s, _ in segments)))
    paths.sort(key=lambda q: q["length"])
    return min_loss, paths


def end_pose(start, segments):
    """Position and heading at the end of a path."""
    x, y, th = start[:3]
    for c, s, r in segments:
        if c == "S":
            x, y = x + s * math.cos(th), y + s * math.sin(th)
        else:
            r = r if c == "L" else -r
            nxt = th + s / r
            x += r * (math.sin(nxt) - math.sin(th))
            y -= r * (math.cos(nxt) - math.cos(th))
            th = nxt
    return x, y, th


if __name__ == "__main__":
    min_loss, paths = plan((-600.0, 500.0, math.pi / 2, 250.0))
    print(f"least altitude loss {min_loss:.1f}")
    for q in paths:
        print(f"{q['word']}: turns {q['turns']}, final {q['final']:.1f}, "
              f"length {q['length']:.1f}, loss {q['loss']:.3f}")
