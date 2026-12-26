// Continuous-curvature (CC) paths for a forward-only vehicle with bounded
// curvature and bounded curvature derivative (sharpness), and the G1 fit of a
// single clothoid between two poses. No DOM access.
//
// CC turns and tangency conditions: T. Fraichard and A. Scheuer, "From Reeds
// and Shepp's to continuous-curvature paths," IEEE Trans. Robotics, 2004.
// G1 fit: E. Bertolazzi and M. Frego, "G1 fitting with clothoids," Math.
// Methods Appl. Sci., 2015.
// Turning Dubins Vehicle (TDV) smooth transitions: H. Choi and E. M. Atkins,
// "Smooth transitions for a turning Dubins vehicle," AIAA GNC, 2010
// (doi:10.2514/6.2010-7551). Written for dubinspaths.com.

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

  // Closed-form pose advance along a piecewise-linear radius transition
  // r(s) = rStart + M * s (M != 0) for turning direction d in {+1, -1}
  // (Choi and Atkins, 2010, Eqs. 17-25).
  function tdvTransition(q, rStart, rEnd, M, d) {
    const L = (rEnd - rStart) / M;
    const u1 = (d / M) * Math.log(rEnd / rStart);
    const a = d * M;
    const denom = 1 + a * a;
    const th1 = q.th + u1;
    const dx = d * (rEnd * (a * Math.cos(th1) + Math.sin(th1))
      - rStart * (a * Math.cos(q.th) + Math.sin(q.th))) / denom;
    const dy = d * (rEnd * (a * Math.sin(th1) - Math.cos(th1))
      - rStart * (a * Math.sin(q.th) - Math.cos(q.th))) / denom;
    return { x: q.x + dx, y: q.y + dy, th: th1, len: L };
  }

  // Circular arc advance of radius r, turning direction d, deflection ang >= 0.
  function tdvArc(q, r, d, ang) {
    const th1 = q.th + d * ang;
    return {
      x: q.x + d * r * (Math.sin(th1) - Math.sin(q.th)),
      y: q.y - d * r * (Math.cos(th1) - Math.cos(q.th)),
      th: th1,
      len: r * ang,
    };
  }

  // Turning Dubins Vehicle (TDV) smooth-transition candidates connecting p0 to
  // p1 with turning radius bounded in [rMin, rMax] and linear radius transition
  // rate mRate = M_T21 = -M_T12 > 0 (Choi and Atkins, 2010, Sections II-V).
  function tdvCandidates(p0, p1, rMin, rMax, mRate) {
    const r2 = rMin, r1 = rMax, M = mRate;
    if (!(r2 > 0 && r1 > r2 + 1e-9 && M > 1e-9)) return [];
    const MT12 = -M;
    const ET0 = Math.log(r1 / r2) / M;
    const denom = 1 + MT12 * MT12;
    const ET112 = (r2 / denom) * (Math.sin(ET0) + MT12 * Math.cos(ET0) - MT12 * (r1 / r2));
    const ET212 = (r2 / denom) * (Math.cos(ET0) - MT12 * Math.sin(ET0) - (r1 / r2));
    const stepStraight = 2 * M * ET112;
    if (stepStraight <= 1e-9) return [];
    const out = [];

    for (const d of [1, -1]) {
      const c1 = { x: p0.x - d * r1 * Math.sin(p0.th), y: p0.y + d * r1 * Math.cos(p0.th) };
      const cf = { x: p1.x - d * r1 * Math.sin(p1.th), y: p1.y + d * r1 * Math.cos(p1.th) };
      const dx = cf.x - c1.x, dy = cf.y - c1.y, dist = Math.hypot(dx, dy);
      const dirName = d > 0 ? 'L' : 'R';

      if (dist < 1e-7) {
        const ang = mod(d * (p1.th - p0.th));
        const segments = [{ kind: 'arc', len: r1 * ang, r0: r1, r1, M: 0, d }];
        out.push({
          word: 'TDV ' + dirName + ' (n=0)',
          segments,
          length: r1 * ang,
          n: 0,
          d,
          r1,
          r2,
          r2Eff: r1,
          refCircle: null,
          mode: 'coincident',
        });
        continue;
      }

      // Minimum sequence count n_m from Eq. (54).
      const ratio = dist / stepStraight;
      let nm = Math.ceil(ratio);
      if (Math.abs(ratio - nm) < 1e-12) nm += 1;
      if (nm < 1) nm = 1;

      const stepMax = 2 * M * Math.hypot(ET112, ET212);
      for (const eps of [1, -1]) {
        const sBeta = d * eps;
        const nStart = (-sBeta * ET212 > 0)
          ? Math.max(1, Math.min(nm, Math.floor(dist / stepMax)))
          : nm;
        let sol = null;
        for (let n = nStart; n <= nm + 4 && !sol; n++) {
          for (const mode of ['minor', 'major']) {
            const residual = (rr) => {
              if (2 * rr <= dist) return null;
              const d1f = 2 * Math.asin(Math.min(1, dist / (2 * rr)));
              const totalAng = mode === 'minor' ? d1f : TAU - d1f;
              const d12p = totalAng / (2 * n);
              if (d12p <= 1e-9 || d12p >= Math.PI - 1e-9) return null;
              const actual = 2 * (M * ET112 * Math.cos(d12p / 2)
                - sBeta * M * ET212 * Math.sin(d12p / 2));
              return 2 * rr * Math.sin(d12p) - actual;
            };
            const lo = (dist / 2) * (1 + 1e-9);
            const hi = Math.max(dist * 1e5, 1e6);
            const steps = 320;
            let prevR = null, prevV = null;
            for (let i = 0; i <= steps; i++) {
              const rr = lo * Math.pow(hi / lo, i / steps);
              const v = residual(rr);
              if (v !== null && prevV !== null && v * prevV <= 0) {
                let a = prevR, b = rr, va = prevV;
                for (let it = 0; it < 72; it++) {
                  const mid = 0.5 * (a + b);
                  const vm = residual(mid);
                  if (vm === null) break;
                  if (va * vm <= 0) b = mid; else { a = mid; va = vm; }
                }
                const rSol = 0.5 * (a + b);
                const d1f = 2 * Math.asin(Math.min(1, dist / (2 * rSol)));
                const totalAng = mode === 'minor' ? d1f : TAU - d1f;
                const d12p = totalAng / (2 * n);
                const beta = Math.PI + sBeta * d12p;
                const alpha2 = beta - 2 * ET0;
                if (alpha2 >= -1e-9 && beta > 1e-9) {
                  sol = { n, mode, rr: rSol, d12p, beta, alpha2: Math.max(0, alpha2) };
                  break;
                }
              }
              prevR = rr;
              prevV = v;
            }
            if (sol) break;
          }
        }
        if (!sol) continue;

        const { n, mode, rr, d12p, beta, alpha2 } = sol;
        const mx = 0.5 * (c1.x + cf.x), my = 0.5 * (c1.y + cf.y);
        const h = Math.sqrt(Math.max(0, rr * rr - 0.25 * dist * dist));
        const ocSign = mode === 'minor' ? eps : -eps;
        const Ox = mx + ocSign * h * (-dy / dist);
        const Oy = my + ocSign * h * (dx / dist);
        const angC1 = Math.atan2(c1.y - Oy, c1.x - Ox);
        const angC3 = angC1 + eps * 2 * d12p;
        const c3x = Ox + rr * Math.cos(angC3), c3y = Oy + rr * Math.sin(angC3);
        const phiChord = Math.atan2(c3y - c1.y, c3x - c1.x);
        const psi1Seq0 = phiChord - d * beta / 2 - Math.PI;

        const segments = [];
        const initTurn = mod(d * (psi1Seq0 - p0.th));
        if (initTurn > 1e-9) segments.push({ kind: 'arc', len: r1 * initTurn, r0: r1, r1, M: 0, d });
        let psi = p0.th + d * initTurn;
        const tLen = (r1 - r2) / M;
        for (let seq = 0; seq < n; seq++) {
          segments.push({ kind: 'trans', len: tLen, r0: r1, r1: r2, M: -M, d });
          psi += d * ET0;
          if (alpha2 > 1e-9) {
            segments.push({ kind: 'arc', len: r2 * alpha2, r0: r2, r1: r2, M: 0, d });
            psi += d * alpha2;
          }
          segments.push({ kind: 'trans', len: tLen, r0: r2, r1, M, d });
          psi += d * ET0;
          if (seq < n - 1) {
            const a1Turn = mod(d * (eps * 2 * d12p - d * beta));
            if (a1Turn > 1e-9) {
              segments.push({ kind: 'arc', len: r1 * a1Turn, r0: r1, r1, M: 0, d });
              psi += d * a1Turn;
            }
          }
        }
        const finTurn = mod(d * (p1.th - psi));
        if (finTurn > 1e-9) segments.push({ kind: 'arc', len: r1 * finTurn, r0: r1, r1, M: 0, d });
        const length = lengthOf(segments);
        const r2Eff = r1 - 2 * rr * Math.sin(d12p / 2);
        out.push({
          word: 'TDV ' + dirName + (eps > 0 ? '+' : '-') + ' (n=' + n + ')',
          segments,
          length,
          n,
          d,
          r1,
          r2,
          r2Eff,
          refCircle: { x: Ox, y: Oy, r: rr },
          mode,
        });
      }
    }
    return out.sort((u, v) => u.length - v.length);
  }

  // Poses along a TDV segment list, with arc length s and curvature k = d / r(s).
  function sampleTdv(p0, segments, step = 0.05) {
    let q = { x: p0.x, y: p0.y, th: p0.th }, s = 0;
    const k0 = segments.length ? segments[0].d / segments[0].r0 : 0;
    const pts = [{ ...q, s, k: k0 }];
    for (const g of segments) {
      if (g.len <= 1e-9) continue;
      const n = Math.max(1, Math.ceil(g.len / step));
      const h = g.len / n;
      for (let i = 1; i <= n; i++) {
        if (g.kind === 'arc') {
          q = tdvArc(q, g.r0, g.d, h / g.r0);
          s += h;
          pts.push({ x: q.x, y: q.y, th: q.th, s, k: g.d / g.r0 });
        } else {
          const ra = g.r0 + g.M * (i - 1) * h;
          const rb = g.r0 + g.M * i * h;
          q = tdvTransition(q, ra, rb, g.M, g.d);
          s += h;
          pts.push({ x: q.x, y: q.y, th: q.th, s, k: g.d / rb });
        }
      }
    }
    return pts;
  }

  return {
    mod, wrap, circle, turn, candidates, sample, g1, advance,
    tdvTransition, tdvCandidates, sampleTdv,
  };
})();

if (typeof module !== 'undefined') module.exports = Clothoid;
