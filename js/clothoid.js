// Continuous-curvature (CC) paths for a forward-only vehicle with bounded
// curvature and bounded curvature derivative (sharpness), and the G1 fit of a
// single clothoid between two poses. No DOM access.
//
// CC turns and tangency conditions: T. Fraichard and A. Scheuer, "From Reeds
// and Shepp's to continuous-curvature paths," IEEE Trans. Robotics, 2004.
// G1 fit: E. Bertolazzi and M. Frego, "G1 fitting with clothoids," Math.
// Methods Appl. Sci., 2015. Written for dubinspaths.com.

const Clothoid = (() => {
  const TAU = 2 * Math.PI;
  const mod = (a) => ((a % TAU) + TAU) % TAU;
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

  // Five-point Gauss-Legendre quadrature of f over [0, 1] in n panels.
  const NODES = [-0.906179845938664, -0.5384693101056831, 0, 0.5384693101056831, 0.906179845938664];
  const WEIGHTS = [0.23692688505618908, 0.47862867049936647, 0.5688888888888889, 0.47862867049936647, 0.23692688505618908];
  function quad(f, n) {
    let sum = 0;
    for (let i = 0; i < n; i++)
      for (let j = 0; j < 5; j++) sum += WEIGHTS[j] * f((i + 0.5 + 0.5 * NODES[j]) / n);
    return sum / (2 * n);
  }

  // Pose after arc length s on a segment with initial curvature k and sharpness c.
  function advance(q, k, c, s) {
    const th = (u) => q.th + k * u + 0.5 * c * u * u;
    const turn = Math.abs(k * s) + Math.abs(0.5 * c * s * s);
    const n = 1 + Math.floor(turn / 0.5);
    return {
      x: q.x + s * quad((t) => Math.cos(th(t * s)), n),
      y: q.y + s * quad((t) => Math.sin(th(t * s)), n),
      th: th(s),
    };
  }

  // Geometry of the circle reached by a CC turn (radius r, angle mu).
  function circle(kmax, smax) {
    const l = kmax / smax;
    const e = advance({ x: 0, y: 0, th: 0 }, 0, smax, l);
    const xc = e.x - Math.sin(e.th) / kmax, yc = e.y + Math.cos(e.th) / kmax;
    return { kmax, smax, r: Math.hypot(xc, yc), mu: Math.atan2(xc, yc), dmin: kmax * kmax / smax };
  }

  // Segments {len, k, c} of a CC turn with direction d (+1 left, -1 right) and
  // deflection delta in [0, 2 pi).
  function turn(delta, d, p) {
    if (delta < 1e-9 || delta > TAU - 1e-9) return [{ len: 2 * p.r * Math.sin(p.mu), k: 0, c: 0 }];
    // Elementary path (two symmetric clothoids) for small deflections.
    if (delta < p.dmin && delta < 4.5948) {
      const u = Math.sqrt(delta / Math.PI), h = delta / 2;
      const D = u * quad((t) => Math.cos(h - Math.PI * u * u * t * t / 2), 4);
      const chord = p.r * Math.sin(h + p.mu);
      const sharp = Math.PI * D * D / (chord * chord);
      if (chord > 0 && sharp <= p.smax * (1 + 1e-9)) {
        const len = Math.sqrt(delta / sharp);
        return [{ len, k: 0, c: d * sharp }, { len, k: d * sharp * len, c: -d * sharp }];
      }
    }
    const l = p.kmax / p.smax;
    return [
      { len: l, k: 0, c: d * p.smax },
      { len: mod(delta - p.dmin) / p.kmax, k: d * p.kmax, c: 0 },
      { len: l, k: d * p.kmax, c: -d * p.smax },
    ];
  }

  const lengthOf = (segs) => segs.reduce((a, s) => a + s.len, 0);

  // All CC-Dubins candidates from p0 to p1 (poses {x, y, th}, zero curvature
  // at both ends), sorted by length.
  function candidates(p0, p1, kmax, smax) {
    const p = circle(kmax, smax), { r, mu } = p;
    const sm = Math.sin(mu), cm = Math.cos(mu);
    const centre = (q, ax, ay) => ({
      x: q.x + r * (ax * Math.cos(q.th) - ay * Math.sin(q.th)),
      y: q.y + r * (ax * Math.sin(q.th) + ay * Math.cos(q.th)),
    });
    const out = [];
    const add = (word, parts) => {
      const segments = parts.flat();
      out.push({ word, segments, length: lengthOf(segments) });
    };
    const name = (d) => (d > 0 ? 'L' : 'R');

    // Turn, straight, turn.
    for (const d1 of [1, -1]) for (const d2 of [1, -1]) {
      const a = centre(p0, sm, d1 * cm), b = centre(p1, -sm, d2 * cm);
      const dx = b.x - a.x, dy = b.y - a.y, D = Math.hypot(dx, dy);
      let len, phi = Math.atan2(dy, dx);
      if (d1 === d2) {
        len = D - 2 * r * sm;
      } else {
        if (D < 2 * r) continue;
        len = Math.sqrt(D * D - 4 * r * r * cm * cm) - 2 * r * sm;
        phi += d1 * Math.atan2(2 * r * cm, len + 2 * r * sm);
      }
      if (len < -1e-9) continue;
      add(name(d1) + 'S' + name(d2), [
        turn(mod(d1 * (phi - p0.th)), d1, p),
        [{ len: Math.max(0, len), k: 0, c: 0 }],
        turn(mod(d2 * (p1.th - phi)), d2, p),
      ]);
    }

    // Three turns.
    for (const d of [1, -1]) {
      const a = centre(p0, sm, d * cm), b = centre(p1, -sm, d * cm);
      const dx = b.x - a.x, dy = b.y - a.y, D = Math.hypot(dx, dy);
      if (D > 4 * r || D < 1e-12) continue;
      const h = Math.sqrt(Math.max(0, 4 * r * r - D * D / 4));
      for (const side of [1, -1]) {
        const m = { x: (a.x + b.x) / 2 - side * h * dy / D, y: (a.y + b.y) / 2 + side * h * dx / D };
        const phi1 = Math.atan2(m.y - a.y, m.x - a.x) + d * (Math.PI / 2 - mu);
        const phi2 = Math.atan2(b.y - m.y, b.x - m.x) - d * (Math.PI / 2 - mu);
        add(name(d) + name(-d) + name(d), [
          turn(mod(d * (phi1 - p0.th)), d, p),
          turn(mod(-d * (phi2 - phi1)), -d, p),
          turn(mod(d * (p1.th - phi2)), d, p),
        ]);
      }
    }
    return out.sort((u, v) => u.length - v.length);
  }

  // Poses along a segment list, with arc length s and curvature k.
  function sample(p0, segments, step = 0.05) {
    let q = { x: p0.x, y: p0.y, th: p0.th }, s = 0;
    const pts = [{ ...q, s, k: segments.length ? segments[0].k : 0 }];
    for (const g of segments) {
      if (g.len <= 0) continue;
      const n = Math.max(1, Math.ceil(g.len / step), Math.ceil(Math.abs(g.c) * g.len * g.len));
      const h = g.len / n;
      pts.push({ ...q, s, k: g.k });
      for (let i = 0; i < n; i++) {
        q = advance(q, g.k + g.c * i * h, g.c, h);
        s += h;
        pts.push({ ...q, s, k: g.k + g.c * (i + 1) * h });
      }
    }
    return pts;
  }

  // Single clothoid that matches both end positions and headings. The end
  // curvatures are not prescribed and no bounds are enforced.
  function g1(p0, p1) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, R = Math.hypot(dx, dy);
    if (R < 1e-9) return null;
    const phi = Math.atan2(dy, dx), a0 = wrap(p0.th - phi), a1 = wrap(p1.th - phi), d = a1 - a0;
    let A = 3 * (a0 + a1);
    const ang = (t) => A * t * t + (d - A) * t + a0;
    const panels = () => 4 + Math.ceil((Math.abs(A) + Math.abs(d)) / 0.5);
    let ok = false;
    for (let i = 0; i < 50 && !ok; i++) {
      const n = panels();
      const g = quad((t) => Math.sin(ang(t)), n);
      if (Math.abs(g) < 1e-12) { ok = true; break; }
      const dg = quad((t) => Math.cos(ang(t)) * (t * t - t), n);
      if (Math.abs(dg) < 1e-14) break;
      A -= g / dg;
    }
    const X = quad((t) => Math.cos(ang(t)), panels());
    if (!ok || X <= 1e-9) return null;
    const L = R / X;
    const segments = [{ len: L, k: (d - A) / L, c: 2 * A / (L * L) }];
    return { word: 'G1 clothoid', segments, length: L };
  }

  return { mod, wrap, circle, turn, candidates, sample, g1, advance };
})();

if (typeof module !== 'undefined') module.exports = Clothoid;
