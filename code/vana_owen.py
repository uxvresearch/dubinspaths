"""
3D Dubins paths for a vehicle with a turn radius and a pitch limit.

Python port of ompl::base::VanaOwenStateSpace from the Open Motion Planning
Library (OMPL), https://github.com/ompl/ompl (commit ac1e5f33), by Mark Moll.

Reference: M. Moll, "3D Dubins Paths for Underwater Vehicles," OCEANS 2024,
Halifax, NS, Canada, 2024. doi: 10.1109/OCEANS55160.2024.10754581.

States are (x, y, z, pitch, yaw) with angles in radians.

Requires dubins_2d.py in the same directory. No third-party dependencies.

License of the ported source (BSD 3-clause):

Copyright (c) 2024, Metron, Inc.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:

 * Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.
 * Redistributions in binary form must reproduce the above
   copyright notice, this list of conditions and the following
   disclaimer in the documentation and/or other materials provided
   with the distribution.
 * Neither the name of the Metron, Inc. nor the names of its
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
"""

import math

from dubins_2d import TWO_PI, _candidates, mod2pi

_WORDS = ("LSL", "RSR", "RSL", "LSR", "RLR", "LRL")
_SIGN = {"L": 1.0, "S": 0.0, "R": -1.0}
_MAX_ITER = 64


def _snap(a):
    """Snap angles just below 2*pi to zero, as the OMPL Dubins solver does."""
    return 0.0 if TWO_PI - a < 5e-7 else a


def dubins(a, b, r):
    """Shortest planar Dubins path (word, (t, p, q)) in units of the radius r."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    d = math.hypot(dx, dy) / r
    th = math.atan2(dy, dx)
    alpha, beta = mod2pi(a[2] - th), mod2pi(b[2] - th)
    if d < 1e-6 and abs(alpha - beta) < 1e-6:
        return "LSL", (0.0, d, 0.0)
    cands = _candidates(alpha, beta, d)
    best = None
    for word in _WORDS:
        if word not in cands:
            continue
        t, p, q = cands[word]
        params = (_snap(t), p if word[1] == "S" else _snap(p), _snap(q))
        if best is None or sum(params) < sum(best[1]):
            best = word, params
    return best


def along(a, path, r, s):
    """Pose (x, y, heading) after a distance s along a three-segment path."""
    x, y, th = a
    for letter, param in zip(*path):
        if s <= 0:
            break
        v = min(s, param * r)
        s -= v
        g = _SIGN[letter]
        if g == 0:
            x += v * math.cos(th)
            y += v * math.sin(th)
        else:
            nxt = th + g * v / r
            x += g * r * (math.sin(nxt) - math.sin(th))
            y -= g * r * (math.cos(nxt) - math.cos(th))
            th = nxt
    return x, y, th


def turn(a, r, angle):
    """Constant-radius turn through the signed angle."""
    th = a[2] + angle
    rs = r if angle > 0 else -r
    return (a[0] + rs * (math.sin(th) - math.sin(a[2])),
            a[1] - rs * (math.cos(th) - math.cos(a[2])), th)


def _bisect(f, a, b, fa):
    for _ in range(100):
        m = 0.5 * (a + b)
        if m == a or m == b:
            break
        fm = f(m)
        if fm == 0:
            return m
        if (fm < 0) == (fa < 0):
            a, fa = m, fm
        else:
            b = m
    return 0.5 * (a + b)


def _bracket_solve(f, guess):
    """Search of boost::math::tools::bracket_and_solve_root, then bisection."""
    a = b = guess
    fa = fb = f(a)
    if fa is None:
        return None
    factor, step, count = 2.0, 32, _MAX_ITER - 1
    outward = (fa < 0) == (guess >= 0)

    def sign(v):
        return (v > 0) - (v < 0)

    while sign(fb) == sign(fa):
        if not outward and abs(a) < 2.3e-308:
            return 0.0
        if count == 0:
            return None
        if (_MAX_ITER - count) % step == 0:
            factor *= 2
            if step > 1:
                step //= 2
        if outward:
            a, fa = b, fb
            b *= factor
            fb = f(b)
            if fb is None:
                return None
        else:
            b, fb = a, fa
            a /= factor
            fa = f(a)
            if fa is None:
                return None
        count -= 1
    if fa == 0:
        return a
    if fb == 0:
        return b
    return _bisect(f, a, b, fa)


def _pitch_ok(sz, pitch0, lo, hi):
    """Turn-straight-turn vertical path within the pitch limits."""
    word, p = sz
    if word[1] != "S":
        return False
    straight = pitch0 + _SIGN[word[0]] * p[0]
    if straight < lo - 1e-9 or straight > hi + 1e-9:
        return False
    return True


def _vertical_radius(rho, radius):
    inv = 1 / (rho * rho) - 1 / (radius * radius)
    return 1 / math.sqrt(inv) if inv > 0 else math.inf


def decoupled(start, goal, radius, rho, lo, hi):
    """Path for a fixed horizontal turn radius; None if none is found."""
    x0, y0, z0, pitch0, yaw0 = start
    x1, y1, z1, pitch1, yaw1 = goal
    q0, q1 = (x0, y0, yaw0), (x1, y1, yaw1)
    dz = z1 - z0
    rv = _vertical_radius(rho, radius)
    xy = dubins(q0, q1, radius)
    length_xy = radius * sum(xy[1])

    def result(sz, radius_v, end_s, h_radius=radius, h_path=None, phi=0.0, turns=0):
        return dict(start=start, goal=goal, radius=h_radius, xy=h_path or xy,
                    phi=phi, turns=turns, rv=radius_v, sz=sz, end_s=end_s,
                    length=radius_v * sum(sz[1]) if radius_v > 0 else end_s)

    if not math.isfinite(rv):
        if abs(dz) < 1e-8 and abs(pitch1 - pitch0) < 1e-8:
            return result(("LSL", (0.0, 0.0, 0.0)), 0.0, length_xy)
        return None

    s0 = (0.0, z0, pitch0)

    def sz_to(s, radius_v=rv):
        return dubins(s0, (s, z1, pitch1), radius_v)

    sz = sz_to(length_xy)
    if _pitch_ok(sz, pitch0, lo, hi):          # low altitude
        return result(sz, rv, length_xy)

    pitch = lo if dz < 0 else hi
    tan_pitch = math.tan(pitch)

    def arcs(radius_v, end_x):
        """Extent of the two vertical arcs that reach the limiting pitch."""
        a = turn(s0, radius_v, pitch - pitch0)
        b = turn((end_x, z1, pitch1 + math.pi), radius_v, pitch - pitch1)
        return a[0] + (end_x - b[0]), (a[1] - z0) + (z1 - b[1])

    ext_s, ext_z = arcs(rv, length_xy)
    high_z = ext_z + (length_xy + TWO_PI * radius - ext_s) * tan_pitch

    if abs(dz) > abs(high_z):                           # high altitude
        turns = math.floor((abs((dz - ext_z) / tan_pitch) - length_xy + ext_s)
                           / (TWO_PI * radius))
        if turns < 0:
            return None

        def mismatch(r):
            radius_v = _vertical_radius(rho, r)
            end_x = (sum(dubins(q0, q1, r)[1]) + TWO_PI * turns) * r
            s, z = arcs(radius_v, end_x)
            return (end_x - s) * tan_pitch + z - dz

        fa, fb = mismatch(radius), mismatch(3 * radius)
        if not fa * fb <= 0:
            return None
        if fa == 0:
            r = radius
        elif fb == 0:
            r = 3 * radius
        else:
            r = _bisect(mismatch, radius, 3 * radius, fa)
        if not abs(mismatch(r)) < 1e-4:
            return None
        radius_v = _vertical_radius(rho, r)
        h_path = dubins(q0, q1, r)
        end_s = (sum(h_path[1]) + TWO_PI * turns) * r
        sz = sz_to(end_s, radius_v)
        return result(sz, radius_v, end_s, r, h_path, turns=turns)

    def f(a):                                           # medium altitude
        if abs(a) > TWO_PI:
            return None
        zi = turn(q0, radius, a)
        return ((abs(a) + sum(dubins(zi, q1, rho)[1])) * radius * abs(tan_pitch)
                - abs(dz))

    phi = _bracket_solve(f, 0.1)
    if phi is None or not abs(f(phi)) <= 0.01:
        phi = _bracket_solve(f, -0.1)
    if phi is None:
        return None
    h_path = dubins(turn(q0, radius, phi), q1, radius)
    end_s = (sum(h_path[1]) + phi) * radius
    sz = sz_to(end_s)
    if not abs(f(phi)) < 0.01 or not _pitch_ok(sz, pitch0, lo, hi):
        return None
    return result(sz, rv, end_s, h_path=h_path, phi=phi)


def solve(start, goal, rho=1.0, max_pitch=math.pi / 6):
    """Local search over the horizontal turn radius. Returns a dict or None."""
    def attempt(mult):
        return decoupled(start, goal, rho * mult, rho, -max_pitch, max_pitch)

    mult, path, iters = 1.5, None, 0
    while not path:
        path = attempt(mult)
        if path:
            break
        if iters >= _MAX_ITER:
            return None
        iters += 1
        mult *= 2
    step = 0.1
    while abs(step) > 1e-8:
        m2 = max(1.0, mult + step)
        p2 = attempt(m2)
        if p2 and p2["length"] < path["length"]:
            mult, path = m2, p2
            step *= 2
        else:
            step *= -0.1
    if path["phi"] != 0:
        path["category"] = "medium"
    else:
        path["category"] = "low" if path["turns"] == 0 else "high"
    path["horizontal_length"] = (abs(path["phi"]) + TWO_PI * path["turns"]
                                 + sum(path["xy"][1])) * path["radius"]
    return path


def sample(path, n=400):
    """List of (x, y, z, pitch, yaw) along the path.

    Both paths advance by the same fraction, as in
    VanaOwenStateSpace::interpolate.
    """
    x0, y0, z0, pitch0, yaw0 = path["start"]
    radius, phi = path["radius"], path["phi"]
    q0 = (x0, y0, yaw0)
    lead = abs(phi) * radius if phi else TWO_PI * path["turns"] * radius
    out = []
    for i in range(n + 1):
        t = i / n
        if path["rv"] > 0:
            v = along((0.0, z0, pitch0), path["sz"], path["rv"],
                      t * path["rv"] * sum(path["sz"][1]))
        else:
            v = (t * path["end_s"], z0, pitch0)
        s = t * path["horizontal_length"]
        if s <= lead:
            h = turn(q0, radius, math.copysign(s / radius, phi if phi else 1.0))
        else:
            h = along(turn(q0, radius, phi), path["xy"], radius, s - lead)
        out.append((h[0], h[1], v[1], math.atan2(math.sin(v[2]), math.cos(v[2])), h[2]))
    return out


if __name__ == "__main__":
    start = (0.0, 0.0, 0.0, 0.0, 0.0)
    for goal in ((6.0, 4.0, 1.0, 0.0, 1.57), (4.0, 3.0, 3.0, 0.0, 3.14), (2.0, 2.0, 9.0, 0.0, 0.0)):
        path = solve(start, goal)
        print(f"goal={goal} category={path['category']} "
              f"length={path['length']:.4f} radius={path['radius']:.4f}")
