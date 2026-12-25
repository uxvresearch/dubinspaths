"""
A* search on a state lattice with bounded-curvature motion primitives.

The state is a grid point and one of 8 or 16 headings. State lattice planning
is due to M. Pivtoraiko, R. A. Knepper, and A. Kelly, "Differentially
constrained mobile robot motion planning in state lattices," Journal of Field
Robotics, 26(3), 2009, doi:10.1002/rob.20285. The primitives here are shortest
Dubins paths between lattice states, which is simpler than the paper.

This file was written for https://dubinspaths.com and contains no code from
the authors. Requires obstacles.py and dubins_2d.py in the same directory
(matplotlib is optional).
"""

import heapq
import math

from obstacles import World, pose_at, segments, words

TWO_PI = 2.0 * math.pi


def directions(count):
    """Lattice directions in grid cells, counterclockwise (count is 8 or 16)."""
    quad = [(1, 0), (2, 1), (1, 1), (1, 2)] if count == 16 else [(1, 0), (1, 1)]
    out = []
    for _ in range(4):
        out += quad
        quad = [(-j, i) for i, j in quad]
    return out


def headings(count):
    return [math.atan2(j, i) for i, j in directions(count)]


def turning(word, tpq):
    """Total turning angle of a Dubins word (rad)."""
    return sum(q for c, q in zip(word, tpq) if c != "S" and q <= TWO_PI - 1e-9)


def shortest_to(th, th1, h, r, accept):
    """Shortest Dubins path from heading th to a grid offset that passes accept."""
    n = math.ceil(3 * r / h) + 4
    best = None
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            if i == 0 and j == 0:
                continue
            if best and math.hypot(i, j) * h >= best[0]:
                continue  # a path is no shorter than its chord
            length, word, tpq = words((0.0, 0.0, th), (i * h, j * h, th1), r)[0]
            if (best and length >= best[0] - 1e-9) or not accept(i, j, word, tpq):
                continue
            best = (length, i, j, word, tpq)
    return best


def primitives(r=1.0, h=0.5, count=8):
    """For each heading, a list of (di, dj, dk, length, segments).

    The set has a short and a long straight motion, turns of one and two
    heading steps to each side, and a shift to each side.
    """
    ths = headings(count)
    out = []
    for k, (a, b) in enumerate(directions(count)):
        th, prims = ths[k], []
        for m in (1, 4):
            length = m * math.hypot(a, b) * h
            prims.append((m * a, m * b, 0, length, [("S", 0.0, 0.0, th, length)]))

        def add(best, dk):
            if best:
                length, i, j, word, tpq = best
                prims.append((i, j, dk, length, segments((0.0, 0.0, th), word, tpq, r)))

        for dk in (-2, -1, 1, 2):
            th1 = ths[(k + dk) % count]
            angle = (math.copysign(1.0, dk) * (th1 - th)) % TWO_PI
            add(shortest_to(th, th1, h, r,
                            lambda i, j, w, q: abs(turning(w, q) - angle) < 1e-6), dk)
        for side in (-1, 1):
            add(shortest_to(th, th, h, r,
                            lambda i, j, w, q: side * (a * j - b * i) > 0 and a * i + b * j > 0
                            and turning(w, q) <= math.pi / 2 + 1e-9), 0)
        out.append(prims)
    return out


def plan(start, goal, world, r=1.0, h=0.5, count=8, prims=None, heuristic=True):
    """A* from start to goal, poses (x, y, heading) moved to the nearest lattice states.

    Returns (segments, length, states), with segments = None if no path is found.
    The heuristic is the obstacle-free Dubins length.
    """
    prims = prims or primitives(r, h, count)
    ths = headings(count)
    n = int(world.half / h + 1e-9)

    def snap(p):
        def index(v):
            return max(-n, min(n, math.floor(v / h + 0.5)))
        k = max(range(count), key=lambda q: math.cos(ths[q] - p[2]))
        return (index(p[0]), index(p[1]), k)

    def pose(s):
        return (s[0] * h, s[1] * h, ths[s[2]])

    s, t = snap(start), snap(goal)
    if not (world.point_free(pose(s)) and world.point_free(pose(t))):
        return None, math.inf, []

    def estimate(state):
        return words(pose(state), pose(t), r)[0][0] if heuristic else 0.0

    cost = {s: 0.0}
    parent = {s: None}
    queue = [(estimate(s), 0, s)]
    closed, tick = set(), 0
    while queue:
        _, _, node = heapq.heappop(queue)
        if node in closed:
            continue
        closed.add(node)
        if node == t:
            segs, states = [], [pose(node)]
            while parent[node]:
                node, edge = parent[node]
                segs = edge + segs
                states.insert(0, pose(node))
            return segs, cost[t], states
        x, y, _ = pose(node)
        for di, dj, dk, length, rel in prims[node[2]]:
            nxt = (node[0] + di, node[1] + dj, (node[2] + dk) % count)
            new = cost[node] + length
            if nxt in closed or new >= cost.get(nxt, math.inf) - 1e-9:
                continue
            if abs(nxt[0]) > n or abs(nxt[1]) > n:
                continue
            segs = [(kind, sx + x, sy + y, th, d) for kind, sx, sy, th, d in rel]
            if not world.free(segs, r):
                continue
            cost[nxt], parent[nxt] = new, (node, segs)
            tick += 1
            heapq.heappush(queue, (new + estimate(nxt), tick, nxt))
    return None, math.inf, []


def main():
    obstacles = [(-1.8, -1.4, 1.3), (1, 0.8, 1.5), (2.4, -2.4, 1.2),
                 (-2.6, 2.4, 1.2), (0, -4.4, 1), (4.4, 0.4, 0.9)]
    world, r = World(obstacles), 1.0
    segs, length, states = plan((-4.5, -3.5, 0.0), (4.5, 3.5, 0.0), world, r)
    if segs is None:
        print("No path found.")
        return
    print(f"length {length:.3f}, {len(states) - 1} primitives")
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return
    plt.rcParams["font.family"] = "Arial"
    _, ax = plt.subplots(figsize=(6, 6))
    for x, y, rad in obstacles:
        ax.add_patch(plt.Circle((x, y), rad, color="0.6"))
    for seg in segs:
        pts = [pose_at(seg, seg[4] * i / 50, r) for i in range(51)]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color="C1", lw=2.5)
    ax.plot([s[0] for s in states], [s[1] for s in states], "k.")
    ax.set(xlim=(-6, 6), ylim=(-6, 6), aspect="equal", xlabel="x", ylabel="y")
    plt.show()


if __name__ == "__main__":
    main()
