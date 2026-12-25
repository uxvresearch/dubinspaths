"""
Tangent graph for a forward-only vehicle with minimum turning radius r among
disks of radius at least r.

The edges are tangent segments and arcs on the disk boundaries, and the start
and goal are joined to them by arcs of radius r. Dijkstra's algorithm gives the
shortest path in the graph, which is not necessarily the shortest path of
bounded curvature among the disks. Written for https://dubinspaths.com.

Requires dubins_2d.py in the same directory (matplotlib is optional).
"""

import heapq
import math

from dubins_2d import _candidates, mod2pi

TWO_PI = 2.0 * math.pi
TOL = 1e-7


def turn(a):
    """Wrap an arc angle into [0, 2*pi), with round-off near 2*pi set to zero."""
    b = a % TWO_PI
    return 0.0 if TWO_PI - b < 1e-6 else b


# ---------- geometry ----------
# A segment is (type, x, y, heading, length, radius) with the start pose.

def pose_at(seg, s):
    """Pose (x, y, heading) at distance s along a segment."""
    kind, x, y, th, _, r = seg
    if kind == "S":
        return (x + s * math.cos(th), y + s * math.sin(th), th)
    k = 1 if kind == "L" else -1
    th1 = th + k * s / r
    return (x + k * r * (math.sin(th1) - math.sin(th)),
            y - k * r * (math.cos(th1) - math.cos(th)), th1)


def distance(seg, px, py):
    """Exact distance from the point (px, py) to a line or arc segment."""
    kind, x, y, th, length, r = seg
    if kind == "S":
        ux, uy = math.cos(th), math.sin(th)
        s = max(0.0, min(length, (px - x) * ux + (py - y) * uy))
        return math.hypot(px - x - s * ux, py - y - s * uy)
    k = 1 if kind == "L" else -1
    cx, cy = x - k * r * math.sin(th), y + k * r * math.cos(th)
    a0 = math.atan2(y - cy, x - cx)
    a = math.atan2(py - cy, px - cx)
    if (k * (a - a0)) % TWO_PI <= length / r:
        return abs(math.hypot(px - cx, py - cy) - r)
    ex, ey, _ = pose_at(seg, length)
    return min(math.hypot(px - x, py - y), math.hypot(px - ex, py - ey))


def inside(seg, half):
    """Exact test that a segment stays inside the square |x|, |y| <= half."""
    kind, x, y, th, length, r = seg
    points = [(x, y), pose_at(seg, length)[:2]]
    if kind != "S":
        k = 1 if kind == "L" else -1
        cx, cy = x - k * r * math.sin(th), y + k * r * math.cos(th)
        a0 = math.atan2(y - cy, x - cx)
        for i in range(4):
            a = i * math.pi / 2
            if (k * (a - a0)) % TWO_PI <= length / r:
                points.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return all(abs(px) <= half + TOL and abs(py) <= half + TOL for px, py in points)


def free(segs, obstacles, half):
    """True if no segment enters a disk or leaves the square."""
    return all(g[4] <= 1e-9 or (inside(g, half) and all(
        distance(g, ox, oy) >= rad - TOL for ox, oy, rad in obstacles))
        for g in segs)


# A circle is (cx, cy, R, s), with s = 1 for counterclockwise travel.

def point_on(c, th):
    """Pose on circle c where the heading is th."""
    cx, cy, R, s = c
    return (cx + s * R * math.sin(th), cy - s * R * math.cos(th), th)


def arc(c, start, end):
    """Arc on circle c from heading start to heading end."""
    x, y, _ = point_on(c, start)
    return ("L" if c[3] > 0 else "R", x, y, start, c[2] * turn(c[3] * (end - start)), c[2])


def tangent(a, b):
    """(heading, segment) that leaves circle a and joins circle b, or None."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    d2 = dx * dx + dy * dy
    h = b[3] * b[2] - a[3] * a[2]
    length2 = d2 - h * h
    if d2 < 1e-12 or length2 < -1e-9:
        return None
    length = math.sqrt(max(0.0, length2))
    th = math.atan2(dy, dx) - math.atan2(h, length)
    x, y, _ = point_on(a, th)
    return th, ("S", x, y, th, length, 0.0)


def direct(start, goal, obstacles, r, half):
    """Shortest collision-free Dubins word from start to goal, or None."""
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    th = math.atan2(dy, dx)
    words = _candidates(mod2pi(start[2] - th), mod2pi(goal[2] - th), math.hypot(dx, dy) / r)
    best = None
    for word, tpq in words.items():
        pose, segs = start, []
        for kind, q in zip(word, tpq):
            if kind != "S" and q > TWO_PI - 1e-6:
                q = 0.0
            seg = (kind, pose[0], pose[1], pose[2], q * r, r)
            segs.append(seg)
            pose = pose_at(seg, seg[4])
        total = sum(g[4] for g in segs)
        if (best is None or total < best[0]) and free(segs, obstacles, half):
            best = (total, segs)
    return None if best is None else best[1]


# ---------- graph ----------

def plan(start, goal, obstacles, r, half=6.0):
    """Shortest path in the tangent graph.

    start, goal: (x, y, heading). obstacles: list of (x, y, radius) with every
    radius at least r. Returns (length, segments), or None if no path is found.
    """
    if any(rad < r - 1e-12 for _, _, rad in obstacles):
        raise ValueError("every obstacle radius must be at least r")
    for x, y, _ in (start, goal):
        if abs(x) > half or abs(y) > half or any(
                math.hypot(x - ox, y - oy) < rad - TOL for ox, oy, rad in obstacles):
            return None

    adj = [[], []]  # node 0 is the start and node 1 is the goal

    def add_node():
        adj.append([])
        return len(adj) - 1

    def add_edge(u, v, segs):
        if free(segs, obstacles, half):
            adj[u].append((v, sum(g[4] for g in segs), segs))

    # Two disks per obstacle, one for each direction of travel.
    disks = [((ox, oy, rad, s), i, []) for i, (ox, oy, rad) in enumerate(obstacles) for s in (1, -1)]

    def node_on(disk, th):
        node = add_node()
        disk[2].append((node, th))
        return node

    def turn_circle(p, s):
        return (p[0] - s * r * math.sin(p[2]), p[1] + s * r * math.cos(p[2]), r, s)

    starts = [turn_circle(start, s) for s in (1, -1)]
    goals = [turn_circle(goal, s) for s in (1, -1)]

    segs = direct(start, goal, obstacles, r, half)
    if segs:
        add_edge(0, 1, segs)
    for a in starts:
        for b in goals:
            t = tangent(a, b)
            if t:
                add_edge(0, 1, [arc(a, start[2], t[0]), t[1], arc(b, t[0], goal[2])])
        for disk in disks:
            t = tangent(a, disk[0])
            if t:
                segs = [arc(a, start[2], t[0]), t[1]]
                if free(segs, obstacles, half):
                    add_edge(0, node_on(disk, t[0]), segs)
    for first in disks:
        for second in disks:
            if first[1] == second[1]:
                continue
            t = tangent(first[0], second[0])
            if t and free([t[1]], obstacles, half):
                add_edge(node_on(first, t[0]), node_on(second, t[0]), [t[1]])
        for b in goals:
            t = tangent(first[0], b)
            if t:
                segs = [t[1], arc(b, t[0], goal[2])]
                if free(segs, obstacles, half):
                    add_edge(node_on(first, t[0]), 1, segs)
    # Arcs between consecutive points on each disk, in the direction of travel.
    for circle, _, on in disks:
        on.sort(key=lambda p: (circle[3] * p[1]) % TWO_PI)
        if len(on) > 1:
            for (u, th0), (v, th1) in zip(on, on[1:] + on[:1]):
                add_edge(u, v, [arc(circle, th0, th1)])

    # Dijkstra's algorithm
    dist, prev, queue = {0: 0.0}, {}, [(0.0, 0)]
    while queue:
        d, u = heapq.heappop(queue)
        if u == 1:
            break
        if d > dist[u]:
            continue
        for v, length, segs in adj[u]:
            if d + length < dist.get(v, math.inf):
                dist[v] = d + length
                prev[v] = (u, segs)
                heapq.heappush(queue, (d + length, v))
    if 1 not in prev:
        return None
    path, node = [], 1
    while node != 0:
        node, segs = prev[node]
        path = segs + path
    return dist[1], [g for g in path if g[4] > 1e-9]


def sample(segs, step=0.02):
    """Poses along a list of segments, at most `step` apart."""
    points = []
    for seg in segs:
        n = max(1, math.ceil(seg[4] / step))
        points.extend(pose_at(seg, seg[4] * k / n) for k in range(n + 1))
    return points


if __name__ == "__main__":
    start, goal, radius = (-4.5, -3.5, 0.0), (4.5, 3.5, 0.0), 0.8
    obstacles = [(-1.8, -1.4, 1.3), (1.0, 0.8, 1.5), (2.4, -2.4, 1.2),
                 (-2.6, 2.4, 1.2), (0.0, -4.4, 1.0), (4.4, 0.4, 0.9)]
    result = plan(start, goal, obstacles, radius)
    if result is None:
        print("no path found")
    else:
        length, path = result
        print(f"path length {length:.4f}, segments {''.join(g[0] for g in path)}")
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            pass
        else:
            plt.rcParams["font.family"] = "Arial"
            fig, ax = plt.subplots(figsize=(6, 6))
            for ox, oy, rad in obstacles:
                ax.add_patch(plt.Circle((ox, oy), rad, color="0.6"))
            points = sample(path)
            ax.plot([p[0] for p in points], [p[1] for p in points], lw=2)
            ax.set(xlim=(-6, 6), ylim=(-6, 6), xlabel="x", ylabel="y", aspect="equal")
            plt.show()
