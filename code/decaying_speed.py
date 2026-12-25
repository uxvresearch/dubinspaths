"""
Maximum terminal speed paths for a decaying-speed Dubins vehicle.

Model: x' = v cos(th), y' = v sin(th), th' = u, v' = -(k + delta |u|), |u| <= umax.

Reference: A. Wolek, D. Casbeer, I. E. Weintraub, and A. Von Moll, "Maximum
kinetic energy paths for a decaying-speed Dubins vehicle," AIAA SciTech Forum,
2025. https://doi.org/10.2514/6.2025-1351

This is an independent Python implementation of the method in the paper (it is
not the authors' MATLAB code). Each of the words LSL, LSR, RSL, RSR, LRL, and
RLR is described by three parameters (turn angle, straight length or middle
turn angle, turn angle). The terminal position and heading are solved for with
a multi-start Levenberg-Marquardt method, and the root with the largest
terminal speed is selected. The multi-start method is not guaranteed to find
every root. Only the standard library is required.
"""
import math

WORDS = ("LSL", "LSR", "RSL", "RSR", "LRL", "RLR")
MAX_TURN = 4 * math.pi  # bound on each turn angle, as in the paper


def _segment(q, letter, p, k, delta, umax):
    """Exact state transition for a turn angle p (L, R) or a length p (S)."""
    x, y, th, v = q
    if letter == "S":
        return (x + p * math.cos(th), y + p * math.sin(th), th,
                math.sqrt(max(0.0, v * v - 2 * k * p)))
    u = umax if letter == "L" else -umax
    t = p / umax
    c = k + delta * umax
    h, v1 = th + u * t, v - c * t
    x += (v1 * math.sin(h) - v * math.sin(th)) / u - c * (math.cos(h) - math.cos(th)) / u**2
    y += -(v1 * math.cos(h) - v * math.cos(th)) / u - c * (math.sin(h) - math.sin(th)) / u**2
    return (x, y, h, v1)


def end_state(word, params, v0, k, delta, umax):
    q = (0.0, 0.0, 0.0, v0)
    for letter, p in zip(word, params):
        q = _segment(q, letter, p, k, delta, umax)
    return q


def _clip(word, params, v0, k, delta, umax):
    """Restrict the parameters so that the speed remains nonnegative."""
    v, out = v0, []
    for letter, p in zip(word, params):
        if letter == "S":
            p = min(max(p, 0.0), v * v / (2 * k))
            v = math.sqrt(max(0.0, v * v - 2 * k * p))
        else:
            c = k / umax + delta
            p = min(max(p, 0.0), MAX_TURN, v / c)
            v -= c * p
        out.append(p)
    return out


def _solve3(A, b):
    M = [row + [bi] for row, bi in zip(A, b)]
    for i in range(3):
        j = max(range(i, 3), key=lambda r: abs(M[r][i]))
        M[i], M[j] = M[j], M[i]
        if abs(M[i][i]) < 1e-300:
            return None
        for r in range(i + 1, 3):
            f = M[r][i] / M[i][i]
            M[r] = [a - f * c for a, c in zip(M[r], M[i])]
    x = [0.0, 0.0, 0.0]
    for i in (2, 1, 0):
        x[i] = (M[i][3] - sum(M[i][j] * x[j] for j in range(i + 1, 3))) / M[i][i]
    return x


def _root(word, p, goal, v0, k, delta, umax):
    """Levenberg-Marquardt iteration from the initial guess p."""
    scale = v0 / umax  # initial turn radius

    def residual(p):
        x, y, th, _ = end_state(word, p, v0, k, delta, umax)
        return [(x - goal[0]) / scale, (y - goal[1]) / scale,
                math.remainder(th - goal[2], 2 * math.pi)]

    p = _clip(word, p, v0, k, delta, umax)
    r = residual(p)
    cost, mu = sum(e * e for e in r), 1e-3
    for _ in range(60):
        if cost < 1e-20:
            return p
        J = [[0.0] * 3 for _ in range(3)]
        for j in range(3):
            h = 1e-7 * (scale if word[j] == "S" else 1.0)
            q = list(p)
            q[j] += h
            for i, e in enumerate(residual(q)):
                J[i][j] = math.remainder(e - r[i], 2 * math.pi) / h if i == 2 else (e - r[i]) / h
        g = [sum(J[i][j] * r[i] for i in range(3)) for j in range(3)]
        H = [[sum(J[i][a] * J[i][b] for i in range(3)) for b in range(3)] for a in range(3)]
        for a in range(3):
            H[a][a] += mu * (H[a][a] + 1e-9)
        step = _solve3(H, g)
        if step is None:
            return None
        q = _clip(word, [a - s for a, s in zip(p, step)], v0, k, delta, umax)
        rq = residual(q)
        new = sum(e * e for e in rq)
        if new < cost:
            p, r, cost, mu = q, rq, new, mu / 5
        else:
            mu *= 8
            if mu > 1e8:
                return None
    return p if cost < 1e-16 else None


def solve(goal, v0=50.0, k=1.0, delta=3.0, umax=1.0, starts=5):
    """Paths from (0, 0, 0) with speed v0 to goal = (x, y, heading).

    Returns {word: (terminal speed, parameters)} for every word with a solution.
    """
    dist = math.hypot(goal[0], goal[1])
    angles = [2.5 * math.pi * (i + 0.3) / starts for i in range(starts)]
    lengths = [2 * dist * (i + 0.3) / starts for i in range(starts)]
    best = {}
    for word in WORDS:
        middle = lengths if word[1] == "S" else angles
        for a in angles:
            for m in middle:
                for b in angles:
                    p = _root(word, [a, m, b], goal, v0, k, delta, umax)
                    if p is None:
                        continue
                    vf = end_state(word, p, v0, k, delta, umax)[3]
                    if word not in best or vf > best[word][0]:
                        best[word] = (vf, p)
    return best


def integrate(word, params, v0=50.0, k=1.0, delta=3.0, umax=1.0, n=2000):
    """RK4 integration of the equations of motion (independent check)."""
    q = [0.0, 0.0, 0.0, v0]
    v = v0
    for letter, p in zip(word, params):
        u = {"L": umax, "S": 0.0, "R": -umax}[letter]
        rate = k + delta * abs(u)
        if letter == "S":
            T = (v - math.sqrt(max(0.0, v * v - 2 * k * p))) / k
        else:
            T = p / umax
        v -= rate * T
        h = T / n

        def f(s):
            return [s[3] * math.cos(s[2]), s[3] * math.sin(s[2]), u, -rate]

        for _ in range(n):
            a = f(q)
            b = f([x + h * d / 2 for x, d in zip(q, a)])
            c = f([x + h * d / 2 for x, d in zip(q, b)])
            e = f([x + h * d for x, d in zip(q, c)])
            q = [x + h * (a1 + 2 * b1 + 2 * c1 + e1) / 6 for x, a1, b1, c1, e1 in zip(q, a, b, c, e)]
    return q


if __name__ == "__main__":
    examples = {"a": (0.0, -150.0, math.pi),
                "b": (8.0, -25.0, 3 * math.pi / 4),
                "c": (-600.0, 0.0, math.pi / 2)}
    for name, goal in examples.items():
        print(f"Example ({name}): goal = ({goal[0]:g}, {goal[1]:g}, {goal[2]:.4f})")
        for word, (vf, p) in sorted(solve(goal).items(), key=lambda s: -s[1][0]):
            x, y, th, v = integrate(word, p)
            err = max(math.hypot(x - goal[0], y - goal[1]), abs(math.remainder(th - goal[2], 2 * math.pi)))
            print(f"  {word}  terminal speed {vf:7.3f}  parameters "
                  f"[{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}]  RK4 error {err:.1e}")
