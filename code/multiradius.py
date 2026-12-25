"""
Multi-radius Dubins paths: CSC paths in which the two turns have their own
radii, ranked by travel time with bounded forward acceleration.

Method: K. Kucerova, P. Vana, and J. Faigl, "On finding time-efficient
trajectories for fixed-wing aircraft using dubins paths with multiple
radii," Proc. ACM Symposium on Applied Computing, 2020, pp. 829-831.
https://doi.org/10.1145/3341105.3374112
Authors' Julia code (BSD-2-Clause):
https://github.com/comrob/AcceleratedDubins.jl

This file is an independent implementation. Each turn is flown at constant
speed. If the straight segment is too short for the speed change between
the two turns, then the faster turn is flown at a reduced speed (a choice
made here). No third-party dependencies. Source: https://dubinspaths.com
"""

import math

TWO_PI = 2.0 * math.pi
G = 9.80665
BANK = math.radians(60.0)          # maximum bank angle in the paper
R_MIN, R_MAX, V_MAX = 65.7, 264.2, 67.0   # values in the paper (m, m/s)
ACCEL, DECEL = 2.6, 4.0            # m/s^2, from the repository examples
WORDS = ("LSL", "RSR", "LSR", "RSL")


def speed(radius, v_max=V_MAX):
    """Maximum speed in a level turn of the given radius."""
    return min(v_max, math.sqrt(radius * G * math.tan(BANK)))


def csc(start, goal, word, r1, r2):
    """Segment lengths (first arc, straight, second arc), or None."""
    s1 = 1.0 if word[0] == "L" else -1.0
    s3 = 1.0 if word[2] == "L" else -1.0
    x0, y0, th0 = start
    x1, y1, th1 = goal
    dx = (x1 - s3 * r2 * math.sin(th1)) - (x0 - s1 * r1 * math.sin(th0))
    dy = (y1 + s3 * r2 * math.cos(th1)) - (y0 + s1 * r1 * math.cos(th0))
    k = s3 * r2 - s1 * r1
    sq = dx * dx + dy * dy - k * k
    if sq < -1e-10 * max(r1, r2) ** 2:      # allow for round-off
        return None
    sq = max(sq, 0.0)
    straight = math.sqrt(sq)
    if dx * dx + dy * dy < 1e-16 * max(r1, r2) ** 2:    # one circle
        psi = th0
    else:
        psi = math.atan2(dy, dx) - math.atan2(k, straight)

    def wrap(a):
        a %= TWO_PI
        return 0.0 if a > TWO_PI - 1e-9 else a

    return (r1 * wrap(s1 * (psi - th0)), straight, r2 * wrap(s3 * (th1 - psi)))


def travel_time(lengths, r1, r2, v_max=V_MAX, accel=ACCEL, decel=DECEL):
    """Return (time, v1, v_peak, v3)."""
    l1, l2, l3 = lengths
    v1, v3 = speed(r1, v_max), speed(r2, v_max)
    if v3 * v3 - v1 * v1 > 2.0 * accel * l2:
        v3 = math.sqrt(v1 * v1 + 2.0 * accel * l2)
    elif v1 * v1 - v3 * v3 > 2.0 * decel * l2:
        v1 = math.sqrt(v3 * v3 + 2.0 * decel * l2)
    vp = min(v_max, math.sqrt((2.0 * accel * decel * l2 + decel * v1 * v1 + accel * v3 * v3)
                              / (accel + decel)))
    vp = max(vp, v1, v3)
    up = (vp * vp - v1 * v1) / (2.0 * accel)
    down = (vp * vp - v3 * v3) / (2.0 * decel)
    t = (l1 / v1 + (vp - v1) / accel + max(0.0, l2 - up - down) / vp
         + (vp - v3) / decel + l3 / v3)
    return t, v1, vp, v3


def radii_set(n, r_min=R_MIN, r_max=R_MAX):
    return [r_min + (r_max - r_min) * i / (n - 1) for i in range(n)]


def solutions(start, goal, n=10, r_min=R_MIN, r_max=R_MAX, v_max=V_MAX,
              accel=ACCEL, decel=DECEL):
    """Fastest (time, word, r1, r2, lengths) of each word over n x n radii."""
    out = []
    radii = radii_set(n, r_min, r_max)
    for word in WORDS:
        best = None
        for r1 in radii:
            for r2 in radii:
                seg = csc(start, goal, word, r1, r2)
                if seg is None:
                    continue
                t = travel_time(seg, r1, r2, v_max, accel, decel)[0]
                if best is None or t < best[0]:
                    best = (t, word, r1, r2, seg)
        if best:
            out.append(best)
    return sorted(out)


def baseline(start, goal, r_min=R_MIN, v_max=V_MAX, accel=ACCEL, decel=DECEL):
    """Shortest CSC path with both radii at r_min, with its travel time."""
    paths = [(sum(seg), word, seg) for word in WORDS
             for seg in [csc(start, goal, word, r_min, r_min)] if seg]
    _, word, seg = min(paths)
    return travel_time(seg, r_min, r_min, v_max, accel, decel)[0], word, seg


if __name__ == "__main__":
    start, goal = (0.0, 0.0, 0.0), (361.35, 0.0, math.radians(300))
    t0, word, _ = baseline(start, goal)
    print(f"minimum radius {word}: {t0:.3f} s")
    for t, word, r1, r2, _ in solutions(start, goal):
        print(f"{word}: {t:.3f} s with radii {r1:.1f} m and {r2:.1f} m")
