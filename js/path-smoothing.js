// Continuous-curvature smoothing of a waypoint path with cubic Bezier spirals
// (K. Yang and S. Sukkarieh, IEEE T-RO, 2010). Same formulas as
// code/path_smoothing.py.

(function (root) {
  const C2 = 0.58;                            // g / h
  const C3 = (C2 + 4) / (7.2364 + 6);         // h / d
  const CD = (C2 + 4) ** 2 / (54 * C3);       // d * kappaMax * cos(beta)^2 / sin(beta)

  const unit = (x, y) => { const n = Math.hypot(x, y); return n > 1e-12 ? { x: x / n, y: y / n } : { x: 0, y: 0 }; };
  const move = (p, u, s) => ({ x: p.x + s * u.x, y: p.y + s * u.y });

  // Two Bezier spirals that round the corner at w2. The path follows B from
  // B[0] to B[3] and then E from E[3] to E[0].
  function corner(w1, w2, w3, kappaMax, d) {
    const u1 = unit(w1.x - w2.x, w1.y - w2.y), u2 = unit(w3.x - w2.x, w3.y - w2.y);
    const dot = Math.max(-1, Math.min(1, -(u1.x * u2.x + u1.y * u2.y)));
    const beta = Math.min(Math.acos(dot) / 2, Math.PI / 2 - 1e-4);
    const need = CD * Math.sin(beta) / (kappaMax * Math.cos(beta) ** 2);
    if (d === undefined) d = need;
    if (beta < 1e-6 || d <= 0) return { beta, need: 0, d: 0, kappa: 0, B: null, E: null };
    const h = C3 * d, g = C2 * h, k = 6 * h * Math.cos(beta) / (C2 + 4);
    const B0 = move(w2, u1, d), B1 = move(B0, u1, -g), B2 = move(B1, u1, -h);
    const E0 = move(w2, u2, d), E1 = move(E0, u2, -g), E2 = move(E1, u2, -h);
    const v = unit(E2.x - B2.x, E2.y - B2.y);
    return { beta, need, d, kappa: kappaMax * need / d, B: [B0, B1, B2, move(B2, v, k)], E: [E0, E1, E2, move(E2, v, -k)] };
  }

  // Corners at points[1..n-2]. When two corners need more than the segment
  // between them, both are shortened in proportion.
  function smooth(points, kappaMax) {
    const n = points.length;
    const need = points.map((p, i) => (i && i < n - 1 ? corner(points[i - 1], p, points[i + 1], kappaMax).need : 0));
    const scale = points.map(() => 1);
    for (let i = 0; i < n - 1; i++) {
      const total = need[i] + need[i + 1];
      const length = Math.hypot(points[i + 1].x - points[i].x, points[i + 1].y - points[i].y);
      if (total > length) for (const j of [i, i + 1]) scale[j] = Math.min(scale[j], length / total);
    }
    return points.slice(1, -1).map((p, i) => corner(points[i], p, points[i + 2], kappaMax, need[i + 1] * scale[i + 1]));
  }

  function bezier(P, t) {
    const s = 1 - t;
    const f = (c) => ({
      p: s ** 3 * P[0][c] + 3 * s * s * t * P[1][c] + 3 * s * t * t * P[2][c] + t ** 3 * P[3][c],
      v: 3 * (s * s * (P[1][c] - P[0][c]) + 2 * s * t * (P[2][c] - P[1][c]) + t * t * (P[3][c] - P[2][c])),
      a: 6 * (s * (P[2][c] - 2 * P[1][c] + P[0][c]) + t * (P[3][c] - 2 * P[2][c] + P[1][c])),
    });
    const x = f('x'), y = f('y'), speed = Math.hypot(x.v, y.v);
    return { x: x.p, y: y.p, kappa: speed > 1e-9 ? (x.v * y.a - y.v * x.a) / speed ** 3 : 0 };
  }

  // Samples {s, x, y, kappa, corner} along the smoothed path.
  function sample(points, corners, n = 50) {
    const out = [{ s: 0, x: points[0].x, y: points[0].y, kappa: 0, corner: -1 }];
    const add = (p, kappa, index) => {
      const q = out[out.length - 1];
      out.push({ s: q.s + Math.hypot(p.x - q.x, p.y - q.y), x: p.x, y: p.y, kappa, corner: index });
    };
    corners.forEach((c, index) => {
      if (!c.B) return;
      for (const [P, reverse] of [[c.B, false], [c.E, true]]) {
        for (let j = 0; j <= n; j++) {
          const b = bezier(P, reverse ? 1 - j / n : j / n);
          add(b, reverse ? -b.kappa : b.kappa, index);
        }
      }
    });
    add(points[points.length - 1], 0, -1);
    return out;
  }

  const api = { C2, C3, CD, corner, smooth, bezier, sample };
  if (typeof module !== 'undefined') module.exports = api;
  else root.PathSmoothing = api;
})(this);
