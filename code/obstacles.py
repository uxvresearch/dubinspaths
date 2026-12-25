"""
Dubins paths among circular obstacles.

Four planners for a forward-only vehicle with minimum turning radius r:
RRT with Dubins steering, k-nearest RRT* (Karaman and Frazzoli, 2011),
Informed RRT* (Gammell, Srinivasa, and Barfoot, 2014), and Hybrid A*
(Dolgov, Thrun, Montemerlo, and Diebel, 2010) with forward motions only.
This file was written from the papers for https://dubinspaths.com and
contains no code from the authors.

Requires dubins_2d.py in the same directory (matplotlib is optional).
"""

import heapq
import math

from dubins_2d import _candidates, mod2pi

TWO_PI = 2.0 * math.pi


def rng(seed):
    """Seeded generator (mulberry32), the same sequence as the web page."""
    a = seed & 0xFFFFFFFF

    def next_value():
        nonlocal a
        a = (a + 0x6D2B79F5) & 0xFFFFFFFF
        t = ((a ^ (a >> 15)) * (a | 1)) & 0xFFFFFFFF
        t ^= (t + (((t ^ (t >> 7)) * (t | 61)) & 0xFFFFFFFF)) & 0xFFFFFFFF
        return (t ^ (t >> 14)) / 4294967296

    return next_value


# ---------- geometry ----------
# A segment is (type, x, y, heading, length) with the start pose.

def pose_at(seg, s, r):
    """Pose (x, y, heading) at distance s along a segment."""
    kind, x, y, th, _ = seg
    if kind == "S":
        return (x + s * math.cos(th), y + s * math.sin(th), th)
    k = 1 if kind == "L" else -1
    th1 = th + k * s / r
    return (x + k * r * (math.sin(th1) - math.sin(th)),
            y - k * r * (math.cos(th1) - math.cos(th)), th1)


def segment_param(kind, q):
    """An arc within round-off of a full circle has zero length."""
    return 0.0 if kind != "S" and q > TWO_PI - 1e-9 else q


def segments(p0, word, tpq, r):
    out, p = [], p0
    for kind, q in zip(word, tpq):
        seg = (kind, p[0], p[1], p[2], segment_param(kind, q) * r)
        out.append(seg)
        p = pose_at(seg, seg[4], r)
    return out


def length_of(segs):
    return sum(seg[4] for seg in segs)


def end_pose(segs, r):
    return pose_at(segs[-1], segs[-1][4], r)


def truncate(segs, limit):
    """The part of a path up to the distance limit."""
    out = []
    for kind, x, y, th, length in segs:
        out.append((kind, x, y, th, min(length, limit)))
        limit -= out[-1][4]
        if limit <= 0:
            break
    return out


def distance(seg, px, py, r):
    """Exact distance from the point (px, py) to a line or arc segment."""
    kind, x, y, th, length = seg
    if kind == "S":
        ux, uy = math.cos(th), math.sin(th)
        s = max(0.0, min(length, (px - x) * ux + (py - y) * uy))
        return math.hypot(px - x - s * ux, py - y - s * uy)
    k = 1 if kind == "L" else -1
    cx, cy = x - k * r * math.sin(th), y + k * r * math.cos(th)
    a0 = math.atan2(y - cy, x - cx)
    a = math.atan2(py - cy, px - cx)
    if mod2pi(k * (a - a0)) <= length / r:
        return abs(math.hypot(px - cx, py - cy) - r)
    ex, ey, _ = pose_at(seg, length, r)
    return min(math.hypot(px - x, py - y), math.hypot(px - ex, py - ey))


def inside(seg, r, half):
    """Exact test that a segment stays in the square |x|, |y| <= half."""
    kind, x, y, th, length = seg
    pts = [(x, y), pose_at(seg, length, r)[:2]]
    if kind != "S":
        k = 1 if kind == "L" else -1
        cx, cy = x - k * r * math.sin(th), y + k * r * math.cos(th)
        a0 = math.atan2(y - cy, x - cx)
        for i in range(4):
            a = i * math.pi / 2
            if mod2pi(k * (a - a0)) <= length / r:
                pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return all(abs(px) <= half + 1e-9 and abs(py) <= half + 1e-9 for px, py in pts)


class World:
    """Circular obstacles (x, y, radius) in the square |x|, |y| <= half."""

    def __init__(self, obstacles, clearance=0.1, half=6.0):
        self.obstacles, self.clearance, self.half = obstacles, clearance, half

    def free(self, segs, r):
        for seg in segs:
            if seg[4] <= 0:
                continue
            if not inside(seg, r, self.half):
                return False
            for ox, oy, rad in self.obstacles:
                if distance(seg, ox, oy, r) < rad + self.clearance:
                    return False
        return True

    def point_free(self, p):
        return (abs(p[0]) <= self.half and abs(p[1]) <= self.half
                and all(math.hypot(p[0] - ox, p[1] - oy) >= rad + self.clearance
                        for ox, oy, rad in self.obstacles))


def words(p0, p1, r):
    """Candidate Dubins words from p0 to p1 as (length, word, tpq), shortest first."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    th = math.atan2(dy, dx)
    cands = _candidates(mod2pi(p0[2] - th), mod2pi(p1[2] - th), math.hypot(dx, dy) / r)
    out = [(sum(segment_param(c, q) for c, q in zip(w, tpq)) * r, w, tpq)
           for w, tpq in cands.items()]
    return sorted(out, key=lambda item: item[0])


def connect(p0, p1, world, r, limit=math.inf):
    """Shortest collision-free Dubins word shorter than limit, or None."""
    for length, word, tpq in words(p0, p1, r):
        if length >= limit:
            return None
        segs = segments(p0, word, tpq, r)
        if world.free(segs, r):
            return segs, length
    return None


# ---------- sampling-based planners ----------

class Node:
    def __init__(self, pose, cost, parent, segs):
        self.pose, self.cost, self.parent, self.segs = pose, cost, parent, segs
        self.children = []


def sampling_planner(start, goal, world, r, method="rrtstar", iterations=1500,
                     eta=2.5, goal_bias=0.05, seed=1):
    """method is 'rrt', 'rrtstar', or 'informed'.

    Returns (segments, length, nodes), with segments = None if no path is found.
    """
    rand = rng(seed)
    star = method != "rrt"
    nodes = [Node(start, 0.0, None, None)]
    links = []  # collision-free connections to the goal: (node, segs, length)
    best = None
    if not (world.point_free(start) and world.point_free(goal)):
        return None, math.inf, nodes

    def update():
        if not links:
            return None
        return min(((n.cost + length, n, segs) for n, segs, length in links),
                   key=lambda item: item[0])

    def sample():
        if rand() < goal_bias:
            return goal
        cost = best[0] if method == "informed" and best else None
        half = world.half
        while True:
            if cost is None:
                x = half * (2 * rand() - 1)
                y = half * (2 * rand() - 1)
            else:
                # Uniform sample in the ellipse with foci at the start and goal.
                d = math.hypot(goal[0] - start[0], goal[1] - start[1])
                a, b = cost / 2, math.sqrt(max(0.0, cost * cost - d * d)) / 2
                rho = math.sqrt(rand())
                phi = TWO_PI * rand()
                psi = math.atan2(goal[1] - start[1], goal[0] - start[0])
                u, v = a * rho * math.cos(phi), b * rho * math.sin(phi)
                x = (start[0] + goal[0]) / 2 + u * math.cos(psi) - v * math.sin(psi)
                y = (start[1] + goal[1]) / 2 + u * math.sin(psi) + v * math.cos(psi)
                if abs(x) > half or abs(y) > half:
                    continue
            return (x, y, TWO_PI * rand() - math.pi)

    def near(p, k, outward):
        """The k nodes closest in Dubins length to p (from p if outward)."""
        out = []
        for n in nodes:
            # The Euclidean distance is a lower bound on the Dubins length.
            if len(out) == k and math.hypot(n.pose[0] - p[0], n.pose[1] - p[1]) >= out[-1][0]:
                continue
            length = (words(p, n.pose, r) if outward else words(n.pose, p, r))[0][0]
            if len(out) == k and length >= out[-1][0]:
                continue
            i = len(out)
            while i > 0 and out[i - 1][0] > length:
                i -= 1
            out.insert(i, (length, n))
            del out[k:]
        return out

    def shift(node, delta):
        stack = [node]
        while stack:
            m = stack.pop()
            m.cost += delta
            stack.extend(m.children)

    direct = connect(start, goal, world, r)
    if direct:
        links.append((nodes[0], direct[0], direct[1]))
    best = update()

    for _ in range(iterations):
        q = sample()
        source = near(q, 1, False)[0][1]
        length, word, tpq = words(source.pose, q, r)[0]
        segs = segments(source.pose, word, tpq, r)
        if length > eta:
            segs = truncate(segs, eta)
        if length_of(segs) < 1e-6 or not world.free(segs, r):
            continue
        x, y, th = end_pose(segs, r)
        p = (x, y, mod2pi(th + math.pi) - math.pi)
        parent, cost = source, source.cost + length_of(segs)
        k = math.ceil(2 * math.e * math.log(len(nodes) + 1))
        if star:
            for dist, n in near(p, k, False):
                if n.cost + dist >= cost:
                    continue
                c = connect(n.pose, p, world, r, cost - n.cost)
                if c:
                    parent, segs, cost = n, c[0], n.cost + c[1]
        node = Node(p, cost, parent, segs)
        parent.children.append(node)
        nodes.append(node)
        if star:
            for dist, n in near(p, k, True):
                if n is parent or n is node or cost + dist >= n.cost - 1e-9:
                    continue
                c = connect(p, n.pose, world, r, n.cost - cost - 1e-9)
                if not c:
                    continue
                n.parent.children.remove(n)
                n.parent, n.segs = node, c[0]
                node.children.append(n)
                shift(n, cost + c[1] - n.cost)
        g = connect(p, goal, world, r)
        if g:
            links.append((node, g[0], g[1]))
        best = update()

    if not best:
        return None, math.inf, nodes
    cost, node, segs = best
    segs = list(segs)
    while node.parent:
        segs = node.segs + segs
        node = node.parent
    return segs, cost, nodes


# ---------- Hybrid A* ----------

def grid_heuristic(goal, world, cell):
    """Eight-connected distance to the goal on a grid with obstacles (Dijkstra)."""
    n = math.ceil(2 * world.half / cell)

    def index(v):
        return max(0, min(n - 1, math.floor((v + world.half) / cell)))

    start = (index(goal[0]), index(goal[1]))
    dist, queue = {start: 0.0}, [(0.0, start)]
    while queue:
        du, (i, j) = heapq.heappop(queue)
        if du > dist[(i, j)]:
            continue
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                a, b = i + di, j + dj
                if (not di and not dj) or not (0 <= a < n and 0 <= b < n):
                    continue
                p = (-world.half + (a + 0.5) * cell, -world.half + (b + 0.5) * cell)
                d = du + cell * math.hypot(di, dj)
                if world.point_free(p) and d < dist.get((a, b), math.inf):
                    dist[(a, b)] = d
                    heapq.heappush(queue, (d, (a, b)))
    return lambda p: dist.get((index(p[0]), index(p[1])), math.inf)


def hybrid_astar(start, goal, world, r, cell=0.25, step=0.4, headings=72,
                 max_expansions=40000):
    """Returns (segments, length, expansions), with segments = None on failure."""
    if not (world.point_free(start) and world.point_free(goal)):
        return None, math.inf, 0
    grid = grid_heuristic(goal, world, cell)

    def h(p):
        g = grid(p)
        return max(words(p, goal, r)[0][0], g if math.isfinite(g) else 0.0)

    def key(p):
        return (math.floor(p[0] / cell), math.floor(p[1] / cell),
                math.floor(mod2pi(p[2]) / TWO_PI * headings))

    root = Node(start, 0.0, None, None)
    queue, count = [(h(start), 0, root)], 1
    best_cost, closed, expansions = {key(start): 0.0}, set(), 0
    best_segs, best_length = None, math.inf
    # The best Dubins connection is kept until no open node has a smaller cost estimate.
    while queue and expansions < max_expansions and queue[0][0] < best_length:
        node = heapq.heappop(queue)[2]
        k = key(node.pose)
        if k in closed:
            continue
        closed.add(k)
        # Analytic expansion: try to reach the goal exactly with one Dubins path.
        if expansions % 10 == 0 or math.hypot(node.pose[0] - goal[0], node.pose[1] - goal[1]) < 2 * r:
            c = connect(node.pose, goal, world, r)
            if c and node.cost + c[1] < best_length:
                segs, n = list(c[0]), node
                while n.parent:
                    segs = n.segs + segs
                    n = n.parent
                best_segs, best_length = segs, node.cost + c[1]
        expansions += 1
        for kind in "LSR":
            seg = (kind, node.pose[0], node.pose[1], node.pose[2], step)
            p = pose_at(seg, step, r)
            kc, cost = key(p), node.cost + step
            if kc in closed or cost >= best_cost.get(kc, math.inf) or not world.free([seg], r):
                continue
            best_cost[kc] = cost
            heapq.heappush(queue, (cost + h(p), count, Node(p, cost, node, [seg])))
            count += 1
    return best_segs, best_length, expansions


def sample_path(segs, r, ds=0.05):
    pts = []
    for seg in segs:
        n = max(1, math.ceil(seg[4] / ds))
        pts.extend(pose_at(seg, seg[4] * i / n, r) for i in range(n + 1))
    return pts


DEFAULT_OBSTACLES = [(-1.8, -1.4, 1.3), (1, 0.8, 1.5), (2.4, -2.4, 1.2),
                     (-2.6, 2.4, 1.2), (0, -4.4, 1), (4.4, 0.4, 0.9)]

if __name__ == "__main__":
    start, goal, r = (-4.5, -3.5, 0.0), (4.5, 3.5, 0.0), 1.2
    world = World(DEFAULT_OBSTACLES)
    results = {m: sampling_planner(start, goal, world, r, method=m)[:2]
               for m in ("rrt", "rrtstar", "informed")}
    results["hybrid"] = hybrid_astar(start, goal, world, r)[:2]
    for name, (segs, length) in results.items():
        print(f"{name:9s} length = {length:.3f}")

    try:
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(6, 6))
        for ox, oy, rad in world.obstacles:
            ax.add_patch(plt.Circle((ox, oy), rad, color="0.6"))
        for name, (segs, length) in results.items():
            if segs:
                pts = sample_path(segs, r)
                ax.plot([p[0] for p in pts], [p[1] for p in pts], label=f"{name} ({length:.2f})")
        ax.plot(*start[:2], "o", *goal[:2], "s")
        ax.set_aspect("equal")
        ax.set_xlim(-6, 6)
        ax.set_ylim(-6, 6)
        ax.legend()
        plt.show()
    except ImportError:
        print("(install matplotlib to see a plot: pip install matplotlib)")
