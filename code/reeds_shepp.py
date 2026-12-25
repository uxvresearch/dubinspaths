"""
Reeds-Shepp car: shortest paths with forward and reverse motion.

J. A. Reeds and L. A. Shepp, "Optimal paths for a car that goes both forwards
and backwards," Pacific Journal of Mathematics 145(2), 1990, Sec. 8.
https://doi.org/10.2140/pjm.1990.145.367

The base formulas and their symmetry transformations are adapted from
ReedsSheppStateSpace.cpp of the Open Motion Planning Library (OMPL),
Copyright (c) 2010, Rice University, BSD 3-Clause License
(https://ompl.kavrakilab.org/license.html).

This is an unofficial port. The OMPL source file names Mark Moll as its author.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:

* Redistributions of source code must retain the above copyright
  notice, this list of conditions and the following disclaimer.
* Redistributions in binary form must reproduce the above
  copyright notice, this list of conditions and the following
  disclaimer in the documentation and/or other materials provided
  with the distribution.
* Neither the name of the Rice University nor the names of its
  contributors may be used to endorse or promote products derived
  from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.

A configuration is (x, y, heading). A segment is (letter, s), where letter is
L, S, or R and s is the signed arc length divided by the turning radius
(negative s denotes reverse motion).
"""
import math

PI = math.pi
ZERO = 1e-10


def _mod(a):
    a = math.fmod(a, 2 * PI)
    if a < -PI:
        a += 2 * PI
    elif a > PI:
        a -= 2 * PI
    return a


def _polar(x, y):
    return math.hypot(x, y), math.atan2(y, x)


def _tau_omega(u, v, xi, eta, phi):
    d = _mod(u - v)
    a = math.sin(u) - math.sin(d)
    b = math.cos(u) - math.cos(d) - 1
    t1 = math.atan2(eta * a - xi * b, xi * a + eta * b)
    t2 = 2 * (math.cos(d) - math.cos(v) - math.cos(u)) + 3
    tau = _mod(t1 + PI) if t2 < 0 else _mod(t1)
    return tau, _mod(tau - u + v - phi)


# Base formulas. Each returns a list of segments or None.
def _f81(x, y, phi):  # L+ S+ L+
    u, t = _polar(x - math.sin(phi), y - 1 + math.cos(phi))
    v = _mod(phi - t)
    if t >= -ZERO and v >= -ZERO:
        return [("L", t), ("S", u), ("L", v)]


def _f82(x, y, phi):  # L+ S+ R+
    u1, t1 = _polar(x + math.sin(phi), y - 1 - math.cos(phi))
    if u1 * u1 >= 4:
        u = math.sqrt(u1 * u1 - 4)
        t = _mod(t1 + math.atan2(2, u))
        v = _mod(t - phi)
        if t >= -ZERO and v >= -ZERO:
            return [("L", t), ("S", u), ("R", v)]


def _f83(x, y, phi):  # L+ R- L (8.3, 8.4)
    r, th = _polar(x - math.sin(phi), y - 1 + math.cos(phi))
    if r <= 4:
        u = -2 * math.asin(r / 4)
        t = _mod(th + u / 2 + PI)
        v = _mod(phi - t + u)
        if t >= -ZERO and u <= ZERO:
            return [("L", t), ("R", u), ("L", v)]


def _f87(x, y, phi):  # L+ R+ L- R-
    xi, eta = x + math.sin(phi), y - 1 - math.cos(phi)
    rho = (2 + math.hypot(xi, eta)) / 4
    if rho <= 1:
        u = math.acos(rho)
        t, v = _tau_omega(u, -u, xi, eta, phi)
        if t >= -ZERO and v <= ZERO:
            return [("L", t), ("R", u), ("L", -u), ("R", v)]


def _f88(x, y, phi):  # L+ R- L- R+
    xi, eta = x + math.sin(phi), y - 1 - math.cos(phi)
    rho = (20 - xi * xi - eta * eta) / 16
    if 0 <= rho <= 1:
        u = -math.acos(rho)
        if u >= -PI / 2:
            t, v = _tau_omega(u, u, xi, eta, phi)
            if t >= -ZERO and v >= -ZERO:
                return [("L", t), ("R", u), ("L", u), ("R", v)]


def _f89(x, y, phi):  # L+ R-(pi/2) S- L-
    rho, th = _polar(x - math.sin(phi), y - 1 + math.cos(phi))
    if rho >= 2:
        r = math.sqrt(rho * rho - 4)
        u = 2 - r
        t = _mod(th + math.atan2(r, -2))
        v = _mod(phi - PI / 2 - t)
        if t >= -ZERO and u <= ZERO and v <= ZERO:
            return [("L", t), ("R", -PI / 2), ("S", u), ("L", v)]


def _f810(x, y, phi):  # L+ R-(pi/2) S- R-
    xi, eta = x + math.sin(phi), y - 1 - math.cos(phi)
    rho, th = _polar(-eta, xi)
    if rho >= 2:
        t, u = th, 2 - rho
        v = _mod(t + PI / 2 - phi)
        if t >= -ZERO and u <= ZERO and v <= ZERO:
            return [("L", t), ("R", -PI / 2), ("S", u), ("R", v)]


def _f811(x, y, phi):  # L+ R-(pi/2) S- L-(pi/2) R+
    xi, eta = x + math.sin(phi), y - 1 - math.cos(phi)
    rho = math.hypot(xi, eta)
    if rho >= 2:
        u = 4 - math.sqrt(rho * rho - 4)
        if u <= ZERO:
            t = _mod(math.atan2((4 - u) * xi - 2 * eta, -2 * xi + (u - 4) * eta))
            v = _mod(t - phi)
            if t >= -ZERO and v >= -ZERO:
                return [("L", t), ("R", -PI / 2), ("S", u), ("L", -PI / 2), ("R", v)]


_SWAP = {"L": "R", "R": "L", "S": "S"}
# (formula, whether the reversed-order ("backwards") transformation applies)
_FORMULAS = [(_f81, False), (_f82, False), (_f83, True), (_f87, False),
             (_f88, False), (_f89, True), (_f810, True), (_f811, False)]


def _end(segs):
    x = y = th = 0.0
    for letter, s in segs:
        if letter == "S":
            x += s * math.cos(th)
            y += s * math.sin(th)
        else:
            k = 1 if letter == "L" else -1
            x += k * (math.sin(th + k * s) - math.sin(th))
            y -= k * (math.cos(th + k * s) - math.cos(th))
            th += k * s
    return x, y, th


def word_of(segs):
    return " ".join(l + ("+" if s > 0 else "-") for l, s in segs)


def candidates(start, goal, r):
    """All path candidates, sorted by length: [(word, length, segments)]."""
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    x, y = (c * dx + s * dy) / r, (-s * dx + c * dy) / r
    phi = _mod(goal[2] - start[2])
    out, seen = [], set()
    for f, has_back in _FORMULAS:
        for back in ((False, True) if has_back else (False,)):
            bx, by = x, y
            if back:
                bx = x * math.cos(phi) + y * math.sin(phi)
                by = x * math.sin(phi) - y * math.cos(phi)
            for flip in (1, -1):          # timeflip
                for refl in (1, -1):      # reflect
                    segs = f(flip * bx, refl * by, flip * refl * phi)
                    if segs is None:
                        continue
                    segs = [(l if refl > 0 else _SWAP[l], flip * q) for l, q in segs]
                    if back:
                        segs.reverse()
                    segs = [(l, q) for l, q in segs if abs(q) > 1e-9]
                    ex, ey, eth = _end(segs)
                    if math.hypot(ex - x, ey - y) > 1e-6 or abs(_mod(eth - phi)) > 1e-6:
                        continue
                    key = tuple((l, round(q, 7)) for l, q in segs)
                    if key in seen:
                        continue
                    seen.add(key)
                    out.append((word_of(segs), r * sum(abs(q) for _, q in segs), segs))
    out.sort(key=lambda c: c[1])
    return out


def shortest_path(start, goal, r):
    cands = candidates(start, goal, r)
    return cands[0] if cands else None


def sample_path(start, segs, r, step=0.05):
    """Polyline of (x, y, heading) along the path."""
    x, y, th = start
    pts = [(x, y, th)]
    for letter, s in segs:
        n = max(1, math.ceil(abs(s) * r / step))
        d = s / n
        for _ in range(n):
            if letter == "S":
                x += d * r * math.cos(th)
                y += d * r * math.sin(th)
            else:
                k = 1 if letter == "L" else -1
                x += k * r * (math.sin(th + k * d) - math.sin(th))
                y -= k * r * (math.cos(th + k * d) - math.cos(th))
                th += k * d
            pts.append((x, y, th))
    return pts


if __name__ == "__main__":
    best = shortest_path((0, 0, 0), (0, 1, 0), 1.0)
    print(best[0], best[1])
