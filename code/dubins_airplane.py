"""
Dubins airplane: minimum-length paths between (x, y, z, heading) with a
minimum horizontal turn radius and a maximum flight path angle. The flight
path angle is constant along each path.

Method: M. Owen, R. W. Beard, and T. W. McLain, "Implementing Dubins Airplane
Paths on Fixed-Wing UAVs," Handbook of Unmanned Aerial Vehicles, Springer,
doi:10.1007/978-90-481-9707-1_120. The low, medium, and high altitude cases
are organized as in OwenStateSpace of the Open Motion Planning Library
(OMPL, https://github.com/ompl/ompl), written by Mark Moll.

Notice for the parts that follow OMPL (BSD 3-Clause License):
Copyright (c) 2024, Metron, Inc. All rights reserved.
Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
(1) redistributions of source code must retain the above copyright notice,
this list of conditions and the following disclaimer; (2) redistributions in
binary form must reproduce the above copyright notice, this list of
conditions and the following disclaimer in the documentation and/or other
materials provided with the distribution; (3) neither the name of Metron,
Inc. nor the names of its contributors may be used to endorse or promote
products derived from this software without specific prior written
permission. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT
NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

A segment is (letter, horizontal_length, radius) with letter "L", "S", or "R".
Requires dubins_2d.py in the same directory. No third-party dependencies.
"""
import math

from dubins_2d import _candidates, mod2pi

TWO_PI = 2.0 * math.pi
SIGN = {"L": 1, "S": 0, "R": -1}


def words(p0, p1, r):
    """All feasible planar Dubins words as {word: (segments, length)}."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    th = math.atan2(dy, dx)
    out = {}
    cands = _candidates(mod2pi(p0[2] - th), mod2pi(p1[2] - th), math.hypot(dx, dy) / r)
    for word, tpq in cands.items():
        segs = []
        for letter, v in zip(word, tpq):
            if letter != "S" and v > TWO_PI - 1e-9:  # round-off full circle
                v = 0.0
            segs.append((letter, v * r, r))
        out[word] = (segs, sum(s[1] for s in segs))
    return out


def advance(pose, letter, length, r):
    """Pose after a straight segment or arc of the given horizontal length."""
    x, y, th = pose
    s = SIGN[letter]
    if s == 0:
        return (x + length * math.cos(th), y + length * math.sin(th), th)
    th1 = th + s * length / r
    return (x + s * r * (math.sin(th1) - math.sin(th)),
            y - s * r * (math.cos(th1) - math.cos(th)), th1)


def backed_up(goal, letter, phi, r):
    """Pose from which an arc of angle phi ends at the goal pose."""
    x, y, th = goal
    s = SIGN[letter]
    th0 = th - s * phi
    return (x - s * r * (math.sin(th) - math.sin(th0)),
            y + s * r * (math.cos(th) - math.cos(th0)), th0)


def roots(f, grid):
    """Roots of f on a grid by bisection. Sign changes at jumps are rejected."""
    found = []
    a, fa = grid[0], f(grid[0])
    for b in grid[1:]:
        fb = f(b)
        if fa is not None and fb is not None and (fa <= 0) != (fb <= 0):
            lo, hi, flo = a, b, fa
            for _ in range(60):
                mid = 0.5 * (lo + hi)
                fm = f(mid)
                if fm is None:
                    break
                if (fm <= 0) == (flo <= 0):
                    lo, flo = mid, fm
                else:
                    hi = mid
            for x in (lo, hi):
                v = f(x)
                if v is not None and abs(v) < 1e-7:
                    found.append(x)
                    break
        a, fa = b, fb
    return found


def candidates(p0, p1, rmin, gmax):
    """List of feasible candidate paths, shortest first.

    p0, p1: (x, y, z, heading). Each candidate is a dict with keys kind, word,
    segments, horizontal, length, pitch, radius.
    """
    q0, q1 = (p0[0], p0[1], p0[3]), (p1[0], p1[1], p1[3])
    dz = p1[2] - p0[2]
    need = abs(dz) / math.tan(gmax)  # horizontal length needed at max pitch
    base = words(q0, q1, rmin)
    short = min(base, key=lambda w: base[w][1])
    lmin = base[short][1]
    out = []

    def add(kind, word, segs, radius, place="", turn=""):
        h = sum(s[1] for s in segs)
        if h * math.tan(gmax) < abs(dz) - 1e-6:
            return
        out.append(dict(kind=kind, word=word, segments=segs, radius=radius,
                        place=place, turn=turn, horizontal=h,
                        length=math.hypot(h, dz),
                        pitch=math.atan2(dz, h) if h > 0 else 0.0))

    for w, (segs, L) in base.items():  # planar word, constant pitch
        if L >= need - 1e-9:
            add("Dubins word", w, segs, rmin)

    if need > lmin:
        k = int((need - lmin) // (TWO_PI * rmin))
        for w in base:  # larger radius, with k full turns (high altitude)
            for kk in sorted({k, max(k - 1, 0)}, reverse=True):
                def f(r, w=w, kk=kk):
                    c = words(q0, q1, r).get(w)
                    return None if c is None else c[1] + TWO_PI * kk * r - need

                rhi = need / (TWO_PI * kk) * 1.01 if kk else max(need, 2 * rmin)
                rhi = max(rhi, 1.01 * rmin)
                grid = [rmin * (rhi / rmin) ** (i / 120) for i in range(121)]
                for r in roots(f, grid)[:1]:
                    segs = words(q0, q1, r)[w][0]
                    if kk == 0:
                        add("widened radius", w, segs, r)
                        continue
                    for turn in "LR":
                        helix = [(turn, TWO_PI * kk * r, r)]
                        add("helix", w, helix + segs, r, "start", turn)
                        add("helix", w, segs + helix, r, "end", turn)
        if k == 0:  # intermediate arc (medium altitude)
            grid = [TWO_PI * i / 180 for i in range(181)]
            for place in ("start", "end"):
                for turn in "LR":
                    for w in base:
                        def g(phi, w=w, place=place, turn=turn):
                            if place == "start":
                                a, b = advance(q0, turn, phi * rmin, rmin), q1
                            else:
                                a, b = q0, backed_up(q1, turn, phi, rmin)
                            c = words(a, b, rmin).get(w)
                            return None if c is None else phi * rmin + c[1] - need

                        for phi in roots(g, grid)[:1]:
                            arc = [(turn, phi * rmin, rmin)]
                            if place == "start":
                                a = advance(q0, turn, phi * rmin, rmin)
                                segs = arc + words(a, q1, rmin)[w][0]
                            else:
                                b = backed_up(q1, turn, phi, rmin)
                                segs = words(q0, b, rmin)[w][0] + arc
                            add("intermediate arc", w, segs, rmin, place, turn)
        # Always feasible: full turns at minimum radius and a reduced pitch.
        n = int(math.ceil((need - lmin) / (TWO_PI * rmin)))
        turns = [("L", TWO_PI * n * rmin, rmin)]
        add("full turns, reduced pitch", short, turns + base[short][0], rmin,
            "start", "L")

    # Ties: climb first (helix or arc at the start), descend last (at the end).
    preferred = "start" if dz >= 0 else "end"
    out.sort(key=lambda c: (round(c["length"], 6), c["place"] not in ("", preferred),
                            c["word"] != short, c["radius"]))
    return out


def shortest(p0, p1, rmin, gmax):
    return candidates(p0, p1, rmin, gmax)[0]


def lower_bound(p0, p1, rmin, gmax):
    """No path of this model is shorter than the returned value."""
    base = words((p0[0], p0[1], p0[3]), (p1[0], p1[1], p1[3]), rmin)
    lmin = min(v[1] for v in base.values())
    dz = abs(p1[2] - p0[2])
    return max(math.hypot(lmin, dz), dz / math.sin(gmax))


def sample(p0, path, step=0.05):
    """Polyline of (x, y, z, heading, pitch) along a candidate path."""
    pose, s = (p0[0], p0[1], p0[3]), 0.0
    k = math.tan(path["pitch"])
    pts = [(p0[0], p0[1], p0[2], p0[3], path["pitch"])]
    for letter, length, r in path["segments"]:
        n = max(1, math.ceil(length / step))
        for i in range(1, n + 1):
            x, y, th = advance(pose, letter, length * i / n, r)
            pts.append((x, y, p0[2] + k * (s + length * i / n), th, path["pitch"]))
        pose = advance(pose, letter, length, r)
        s += length
    return pts


if __name__ == "__main__":
    start, goal = (0.0, 0.0, 0.0, 0.0), (4.0, 2.0, 5.0, math.pi / 2)
    best = shortest(start, goal, 1.0, math.radians(15))
    print(best["kind"], best["word"], "length = %.4f" % best["length"],
          "radius = %.4f" % best["radius"])
