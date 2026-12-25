"""
3D Dubins paths with bounded curvature and pitch angle.

Method: P. Vana, A. Alves Neto, J. Faigl, and D. G. Macharet, "Minimal 3D
Dubins Path with Bounded Curvature and Pitch Angle," ICRA 2020,
doi:10.1109/ICRA40945.2020.9197084. The path is composed of a horizontal
Dubins path with radius rh and a vertical Dubins path (in the plane of
horizontal distance and altitude) with radius rv, where
1/rh^2 + 1/rv^2 = 1/rmin^2. This implementation follows the authors' code,
Dubins3D.jl (https://github.com/comrob/Dubins3D.jl), with these changes:
each horizontal word is optimized separately, the radius multiplier is
searched on a grid before local refinement, and the pitch limits are checked
on both vertical arcs.

Notice for Dubins3D.jl (BSD 2-Clause License):
Copyright (c) 2020, Petr Vana. All rights reserved.
Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
1. Redistributions of source code must retain the above copyright notice, this
list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright notice,
this list of conditions and the following disclaimer in the documentation
and/or other materials provided with the distribution.
THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

Requires dubins_2d.py and dubins_airplane.py (planar primitives) in the same
directory. No third-party dependencies.
"""
import math

from dubins_airplane import words, advance, SIGN, TWO_PI

CSC = ("LSL", "RSR", "LSR", "RSL")


def horizontal_words(p0, p1, r):
    q0, q1 = (p0[0], p0[1], p0[3]), (p1[0], p1[1], p1[3])
    out = words(q0, q1, r)
    # Same planar pose with an altitude change: one full circle.
    if math.hypot(q1[0] - q0[0], q1[1] - q0[1]) < 1e-9 and abs(math.sin((q1[2] - q0[2]) / 2)) < 1e-9:
        out["LLL"] = ([("L", TWO_PI * r, r)], TWO_PI * r)
    return out


def vertical(z0, g0, h, z1, g1, rv, gmin, gmax):
    """Shortest CSC path from (0, z0, g0) to (h, z1, g1) within pitch limits."""
    best = None
    for word, (segs, length) in words((0.0, z0, g0), (h, z1, g1), rv).items():
        if word not in CSC:
            continue
        gs = g0 + SIGN[word[0]] * segs[0][1] / rv          # straight segment
        ge = gs + SIGN[word[2]] * segs[2][1] / rv          # end, not wrapped
        if gs < gmin - 1e-9 or gs > gmax + 1e-9 or abs(ge - g1) > 1e-6:
            continue
        if best is None or length < best[2]:
            best = (word, segs, length)
    return best


def build(p0, p1, rmin, gmin, gmax, m, word):
    """Path with horizontal radius m*rmin (m > 1) and horizontal word, or None."""
    rh = m * rmin
    rv = 1.0 / math.sqrt(1.0 / rmin**2 - 1.0 / rh**2)
    options = horizontal_words(p0, p1, rh)
    if word is None:  # shortest horizontal word at this radius
        word = min(options, key=lambda w: options[w][1])
    hw = options.get(word)
    if hw is None or hw[1] <= 1e-9:
        return None
    v = vertical(p0[2], p0[4], hw[1], p1[2], p1[4], rv, gmin, gmax)
    if v is None:
        return None
    return dict(word=word, vword=v[0], m=m, rh=rh, rv=rv, hsegs=hw[0],
                horizontal=hw[1], vsegs=v[1], length=v[2])


# radius multipliers: fine up to about 30, coarse up to 4000
GRID = ([1.0 + 1e-3 * 3e4 ** (i / 400) for i in range(401)]
        + [31.0 * 130.0 ** (i / 60) for i in range(1, 61)])


def optimise(p0, p1, rmin, gmin, gmax, word):
    """Shortest path for one horizontal word over the radius multiplier."""
    found = [(i, build(p0, p1, rmin, gmin, gmax, m, word)) for i, m in enumerate(GRID)]
    found = [(i, c) for i, c in found if c]
    if not found:
        return None
    feasible = {i for i, _ in found}
    edges = [(i, c) for i, c in found  # minima often lie on a feasibility limit
             if 0 < i < len(GRID) - 1 and not (i - 1 in feasible and i + 1 in feasible)]
    found.sort(key=lambda ic: ic[1]["length"])
    best = found[0][1]
    for i, c in edges:  # bisect toward the neighboring infeasible grid point
        for j in (i - 1, i + 1):
            if j in feasible:
                continue
            a, b = GRID[i], GRID[j]
            for _ in range(40):
                mid = 0.5 * (a + b)
                d = build(p0, p1, rmin, gmin, gmax, mid, word)
                if d:
                    a = mid
                    if d["length"] < best["length"]:
                        best = d
                else:
                    b = mid
    for i, c in found[:4] + edges:
        step = (GRID[min(i + 1, len(GRID) - 1)] - GRID[max(i - 1, 0)]) / 2
        while abs(step) > 1e-9:
            m = max(1.0 + 1e-9, c["m"] + step)
            d = build(p0, p1, rmin, gmin, gmax, m, word)
            if d and d["length"] < c["length"] - 1e-12:
                c, step = d, step * 2
            else:
                step *= -0.5
        if c["length"] < best["length"]:
            best = c
    return best


def reference_search(p0, p1, rmin, gmin, gmax):
    """Local search of Dubins3D.jl over m with the shortest horizontal word."""
    m = 1.0
    best = None
    while best is None and m < 5000.0:
        m *= 2.0
        best = build(p0, p1, rmin, gmin, gmax, m, None)
    if best is None:
        return None
    step = 0.1
    while abs(step) > 1e-10:
        d = build(p0, p1, rmin, gmin, gmax, max(1.0 + 1e-9, best["m"] + step), None)
        if d and d["length"] < best["length"]:
            best, step = d, step * 2.0
        else:
            step *= -0.1
    return best


def candidates(p0, p1, rmin, gmin, gmax):
    """Best path for each horizontal word, shortest first.

    p0, p1: (x, y, z, heading, pitch); gmin < 0 < gmax.
    """
    out = [optimise(p0, p1, rmin, gmin, gmax, w)
           for w in ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL", "LLL")]
    out = {c["word"]: c for c in out if c}
    ref = reference_search(p0, p1, rmin, gmin, gmax)
    if ref and (ref["word"] not in out or ref["length"] < out[ref["word"]]["length"]):
        out[ref["word"]] = ref
    # Level flight needs no vertical curvature, so the radius can be rmin (m = 1).
    if max(abs(p1[2] - p0[2]), abs(p0[4]), abs(p1[4])) < 1e-9:
        options = horizontal_words(p0, p1, rmin)
        word = min(options, key=lambda w: options[w][1])
        segs, h = options[word]
        if h > 0:
            # A shorter result would be round-off.
            out = {w: c for w, c in out.items() if c["length"] > h}
            out[word] = dict(word=word, vword="S", m=1.0, rh=rmin, rv=math.inf, hsegs=segs,
                             horizontal=h, vsegs=[("S", h, rmin)], length=h)
    return sorted(out.values(), key=lambda c: c["length"])


def shortest(p0, p1, rmin, gmin, gmax):
    out = candidates(p0, p1, rmin, gmin, gmax)
    return out[0] if out else None


def sample(p0, path, step=0.05):
    """Polyline of (x, y, z, heading, pitch), uniform in 3D arc length per segment."""
    ends, pose, s = [], (p0[0], p0[1], p0[3]), 0.0
    for letter, length, r in path["hsegs"]:
        ends.append((s, s + length, pose, letter, r))
        pose, s = advance(pose, letter, length, r), s + length
    vpose = (0.0, p0[2], p0[4])
    pts, i = [tuple(p0)], 0
    for letter, length, r in path["vsegs"]:
        n = max(1, math.ceil(length / step))
        for j in range(1, n + 1):
            sv, z, pitch = advance(vpose, letter, length * j / n, r)
            while i < len(ends) - 1 and sv > ends[i][1]:
                i += 1
            a, _, hpose, hl, hr = ends[i]
            x, y, th = advance(hpose, hl, sv - a, hr)
            pts.append((x, y, z, th, pitch))
        vpose = advance(vpose, letter, length, r)
    return pts


if __name__ == "__main__":
    d = math.radians
    start = (200.0, 500.0, 200.0, d(180), d(-5))
    goal = (500.0, 350.0, 100.0, d(0), d(-5))
    best = shortest(start, goal, 40.0, d(-15), d(20))
    print(best["word"], best["vword"], "length = %.2f" % best["length"])
