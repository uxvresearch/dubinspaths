"""
Orbiting Dubins traveling salesman problem (ODTSP): a minimum-time closed tour
for a Dubins vehicle that inspects each planar target along a circular arc.

Reference: A. Wolek, J. McMahon, B. R. Dzikowicz, and B. H. Houston,
Autonomous Robots, 45(1), 31-49, 2021, doi:10.1007/s10514-020-09946-5.
The authors' C++ code is at https://github.com/robotics-uncc/ODTSP

This file was written for this site. The combinatorial problems that the paper
solves with LKH and GLKH are solved here by an exact dynamic program over the
entry states (for a fixed visiting order) and a seeded local search over the
visiting order, which is not guaranteed to find the best order.

Frame: x to the right, y up, angles counterclockwise from the x axis. The
flow-relative speed is one. Requires dubins_2d.py in the same directory.
Source: https://dubinspaths.com
"""

import math
from itertools import combinations

from dubins_2d import dubins_shortest_path

TWO_PI = 2.0 * math.pi


def mod(a):
    return a % TWO_PI


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def rng(seed):
    """mulberry32 generator (the same sequence as in the JavaScript version)."""
    a = seed & 0xFFFFFFFF

    def next_value():
        nonlocal a
        a = (a + 0x6D2B79F5) & 0xFFFFFFFF
        t = a
        t = ((t ^ (t >> 15)) * (t | 1)) & 0xFFFFFFFF
        t ^= (t + (((t ^ (t >> 7)) * (t | 61)) & 0xFFFFFFFF)) & 0xFFFFFFFF
        return ((t ^ (t >> 14)) & 0xFFFFFFFF) / 4294967296

    return next_value


# ---------- motion in a steady current ----------

def ground_speed(chi, eps, direction):
    s = eps * math.sin(direction - chi)
    return eps * math.cos(direction - chi) + math.sqrt(1.0 - s * s)


def arc_time(chi0, dchi, r, p):
    length = r * abs(dchi)
    if not p["eps"]:
        return length
    n = max(1, math.ceil(abs(dchi) / 0.2))
    total = sum(1.0 / ground_speed(chi0 + dchi * (k + 0.5) / n, p["eps"], p["dir"])
                for k in range(n))
    return total * length / n


def dubins_time(a, b, r, p):
    """Time along the minimum-length Dubins path of turn radius r from a to b."""
    word, length, tpq = dubins_shortest_path(a, b, r)
    if not p["eps"]:
        return length
    chi, t = a[2], 0.0
    for c, q in zip(word, tpq):
        if c == "S":
            t += q * r / ground_speed(chi, p["eps"], p["dir"])
        else:
            d = q if c == "L" else -q
            t += arc_time(chi, d, r, p)
            chi += d
    return t


# ---------- sensing limits ----------

def limits(p):
    """Inflated turn radius, reduced pointing limit, and cluster radius r_max."""
    turn = p["R"] * (1 + p["eps"]) ** 2
    phi = p["phi"] - math.asin(p["eps"])
    rs = (p["smax"] - p["smin"]) / 2
    rphi = p["smax"] * math.sin(phi) / (1 + math.sin(phi))
    single = max(p["smin"], turn)
    return {"turn": turn, "phi": phi, "rmax": max(0.0, min(rs, rphi)), "single": single,
            "feasible": single <= p["smax"] + 1e-12 and phi >= -1e-12}


def orbit_radius(r, p, lim):
    """Smallest radius that inspects targets within r of the center, or None."""
    if r > lim["rmax"] + 1e-9:
        return None
    rho = max(lim["turn"], p["smin"] + r)
    if r > 1e-12:
        rho = max(rho, r / math.sin(lim["phi"]))
    return rho if rho + r <= p["smax"] + 1e-9 else None


# ---------- clustering ----------

def enclosing_circle(pts):
    """Smallest enclosing circle (x, y, r) of a small point set."""
    if len(pts) == 1:
        return pts[0][0], pts[0][1], 0.0
    cands = [((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, dist(a, b) / 2)
             for a, b in combinations(pts, 2)]
    for a, b, c in combinations(pts, 3):
        d = 2 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]))
        if abs(d) < 1e-12:
            continue
        a2, b2, c2 = (q[0] ** 2 + q[1] ** 2 for q in (a, b, c))
        x = (a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d
        y = (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d
        cands.append((x, y, dist((x, y), a)))
    return min((c for c in cands if all(dist(c, q) <= c[2] + 1e-9 for q in pts)),
               key=lambda c: c[2])


def maximal_cliques(adj):
    out = []

    def bk(r, p, x):  # Bron-Kerbosch
        if not p and not x:
            out.append(r)
            return
        for v in list(p):
            bk(r + [v], [u for u in p if adj[v][u]], [u for u in x if adj[v][u]])
            p = [u for u in p if u != v]
            x = x + [v]

    bk([], list(range(len(adj))), [])
    return out


def max_cluster_orbits(targets, p):
    """MaxCluster (Algorithm 5): largest maximal cliques of the disk graph first."""
    lim, n = limits(p), len(targets)
    adj = [[i != j and dist(a, b) <= 2 * lim["rmax"] for j, b in enumerate(targets)]
           for i, a in enumerate(targets)]
    bins = [[] for _ in range(n + 1)]
    for c in maximal_cliques(adj):
        bins[len(c)].append(c)
    used, orbits = set(), []
    for b in range(n, 1, -1):
        for clique in bins[b]:  # bin b does not grow while it is processed
            if not used.intersection(clique):
                pts = [targets[i] for i in clique]
                cx, cy, r = enclosing_circle(pts)
                rho = orbit_radius(r, p, lim)
                if rho is not None:
                    orbits.append({"members": list(clique), "x": cx, "y": cy, "rho": rho})
                    used.update(clique)
                elif b > 2:  # drop the target farthest from the centroid
                    m = (sum(q[0] for q in pts) / b, sum(q[1] for q in pts) / b)
                    far = max(range(b), key=lambda i: (dist(pts[i], m), -i))
                    bins[b - 1].append(clique[:far] + clique[far + 1:])
            else:
                rest = [i for i in clique if i not in used]
                if 2 <= len(rest) < b:
                    bins[len(rest)].append(rest)
    orbits += [{"members": [i], "x": t[0], "y": t[1], "rho": lim["single"]}
               for i, t in enumerate(targets) if i not in used]
    return orbits


# ---------- nodes and generalized TSP ----------

def orbit_node(o, xi, w, p):
    """Entry state, exit state, and orbit time for entry angle xi, direction w."""
    def at(a):
        return (o["x"] + o["rho"] * math.cos(a), o["y"] + o["rho"] * math.sin(a),
                mod(a + w * math.pi / 2))

    return {"xi": xi, "w": w, "entry": at(xi), "exit": at(xi + w * p["theta"]),
            "time": arc_time(xi + w * math.pi / 2, w * p["theta"], o["rho"], p)}


def best_nodes(order, cost, sizes):
    """Best node per set for a fixed cyclic order (layered dynamic program)."""
    n = len(order)
    best, choice = math.inf, None
    for s in range(sizes[order[0]]):
        cur, back = list(cost[order[0]][order[1]][s]), []
        for k in range(2, n):
            m = cost[order[k - 1]][order[k]]
            nxt, bk = [math.inf] * sizes[order[k]], [0] * sizes[order[k]]
            for a, v in enumerate(cur):
                for b, c in enumerate(m[a]):
                    if v + c < nxt[b]:
                        nxt[b], bk[b] = v + c, a
            back.append(bk)
            cur = nxt
        m = cost[order[-1]][order[0]]
        for a, v in enumerate(cur):
            total = v + m[a][s]
            if total < best - 1e-12:
                best = total
                choice = [s] + [0] * (n - 2) + [a]
                for k in range(n - 2, 0, -1):
                    choice[k] = back[k - 1][choice[k + 1]]
    return best, choice


def search_order(n, evaluate, initial, rand, restarts):
    """Local search over visiting orders (segment moves and reversals)."""
    def improve(order):
        cost, choice = evaluate(order, math.inf)
        better = True
        while better:
            better = False
            for length in range(1, min(3, n - 2) + 1):
                for i in range(n - length + 1):
                    for j in range(n - length + 1):
                        seg = order[i:i + length]
                        rest = order[:i] + order[i + length:]
                        variants = [seg, seg[::-1]] if length > 1 else [seg]
                        for v, s in enumerate(variants):
                            if j == i and v == 0:
                                continue
                            cand = rest[:j] + s + rest[j:]
                            c, ch = evaluate(cand, cost - 1e-9)
                            if c < cost - 1e-9:
                                order, cost, choice, better = cand, c, ch, True
        return cost, order, choice

    best = improve(initial)
    if n > 3:
        for _ in range(restarts):
            a, b, c = sorted(1 + int(rand() * (n - 1)) for _ in range(3))
            o = best[1]
            r = improve(o[:a] + o[b:c] + o[a:b] + o[c:])
            if r[0] < best[0] - 1e-9:
                best = r
    return best


def euclidean_order(pts):
    """Exact Euclidean TSP by the Held-Karp dynamic program (small n)."""
    n = len(pts)
    if n <= 3:
        return list(range(n))
    m = n - 1
    best = [[math.inf] * m for _ in range(1 << m)]
    parent = [[0] * m for _ in range(1 << m)]
    for j in range(m):
        best[1 << j][j] = dist(pts[n - 1], pts[j])
    for s in range(1, 1 << m):
        for j in range(m):
            v = best[s][j]
            if v == math.inf:
                continue
            for k in range(m):
                if s & (1 << k):
                    continue
                t, c = s | (1 << k), v + dist(pts[j], pts[k])
                if c < best[t][k]:
                    best[t][k], parent[t][k] = c, j
    s, j = (1 << m) - 1, 0
    for k in range(1, m):
        if best[s][k] + dist(pts[k], pts[n - 1]) < best[s][j] + dist(pts[j], pts[n - 1]):
            j = k
    order = []
    while s:
        order.append(j)
        s, j = s & ~(1 << j), parent[s][j]
    order = (order + [n - 1])[::-1]
    # fix the direction of travel, which the Euclidean length does not decide
    return order if order[1] < order[-1] else order[:1] + order[:0:-1]


def symmetric_orbit(a, b, c, theta):
    """Orbit about b that is symmetric about the bisector of a-b-c (Algorithm 3),
    with the sign conventions of the authors' C++ code. Returns (xi, w)."""
    def ang_dist(u, v):
        d = mod(u - v)
        return min(d, TWO_PI - d)

    ba = mod(math.atan2(a[1] - b[1], a[0] - b[0]))
    bc = mod(math.atan2(c[1] - b[1], c[0] - b[0]))
    bis = mod(min(ba, bc) + abs(ba - bc) / 2)
    if ang_dist(bis, ba) > ang_dist(bis + math.pi, ba):
        bis = mod(bis + math.pi)
    w = -1 if mod(bc - ba) <= math.pi else 1
    return mod(bis - w * math.pi - w * theta / 2), w


# ---------- solve ----------

def solve(targets, p, method="max", seed=1, restarts=12):
    """targets: [(x, y)]. p: R, theta, smin, smax, phi, ne, eps, dir (radians).
    method: max (MaxCluster), single (NoCluster), sym (SymAngle),
    points (Dubins TSP, sampled headings), alternating (Savla et al.)."""
    p = {"eps": 0.0, "dir": 0.0, **p}
    lim, n = limits(p), len(targets)
    points = method in ("points", "alternating")
    if n < 2:
        raise ValueError("at least two targets are needed")
    if not points and not lim["feasible"]:
        raise ValueError("no orbit meets the sensing limits")
    orbits = None

    def singles():
        return [{"members": [i], "x": t[0], "y": t[1], "rho": lim["single"]}
                for i, t in enumerate(targets)]

    def fixed(q):
        return {"entry": q, "exit": q, "time": 0.0}

    if method == "sym":
        orbits, order = singles(), euclidean_order(targets)
        nodes = [None] * n
        for k, i in enumerate(order):
            xi, w = symmetric_orbit(targets[order[k - 1]], targets[i],
                                    targets[order[(k + 1) % n]], p["theta"])
            nodes[i] = [orbit_node(orbits[i], xi, w, p)]
        choice = [0] * n
    elif method == "alternating":
        order, th = euclidean_order(targets), [0.0] * n
        for k in range(0, n, 2):
            a, b = targets[order[k]], targets[order[(k + 1) % n]]
            h = math.atan2(b[1] - a[1], b[0] - a[0])
            th[order[k]] = h
            if k + 1 < n:
                th[order[k + 1]] = h
        nodes = [[fixed((t[0], t[1], th[i]))] for i, t in enumerate(targets)]
        choice = [0] * n
    else:
        if method == "points":
            nodes = [[fixed((t[0], t[1], TWO_PI * k / (2 * p["ne"])))
                      for k in range(2 * p["ne"])] for t in targets]
        else:
            orbits = max_cluster_orbits(targets, p) if method == "max" else singles()
            nodes = [[orbit_node(o, TWO_PI * k / p["ne"], w, p)
                      for k in range(p["ne"]) for w in (1, -1)] for o in orbits]
        m = len(nodes)
        if m == 1:
            a = nodes[0]
            choice = [min(range(len(a)), key=lambda i: a[i]["time"] + dubins_time(
                a[i]["exit"], a[i]["entry"], lim["turn"], p))]
            order = [0]
        else:
            cost = [[None if i == j else
                     [[a["time"] + dubins_time(a["exit"], b["entry"], lim["turn"], p) for b in B]
                      for a in A] for j, B in enumerate(nodes)] for i, A in enumerate(nodes)]
            low = [[0 if c is None else min(map(min, c)) for c in row] for row in cost]
            sizes = [len(s) for s in nodes]

            def evaluate(o, bound):
                if sum(low[o[k - 1]][o[k]] for k in range(m)) >= bound:
                    return math.inf, None
                return best_nodes(o, cost, sizes)

            centers = [(o["x"], o["y"]) for o in orbits] if orbits else targets
            _, order, choice = search_order(m, evaluate, euclidean_order(centers),
                                            rng(seed), restarts)

    tour = [{"orbit": orbits[i] if orbits else None, "node": nodes[i][choice[k]]}
            for k, i in enumerate(order)]
    total = sum(s["node"]["time"] + dubins_time(
        s["node"]["exit"], tour[(k + 1) % len(tour)]["node"]["entry"], lim["turn"], p)
        for k, s in enumerate(tour))
    return {"tour": tour, "cost": total, "turn": lim["turn"]}


if __name__ == "__main__":
    rand = rng(3)
    targets = [(rand() * 10, rand() * 8) for _ in range(8)]
    params = {"R": 0.6, "theta": math.pi, "smin": 1.0, "smax": 4.0,
              "phi": math.pi / 4, "ne": 8}
    for name in ("max", "single", "sym", "points", "alternating"):
        sol = solve(targets, params, name)
        print(f"{name:12s} tour time {sol['cost']:.6f}  ({len(sol['tour'])} stops)")
