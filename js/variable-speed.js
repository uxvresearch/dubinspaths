// Variable-speed Dubins car: minimum-time candidate paths and optional
// DC-motor energy-optimal trajectories (no DOM).
//
// Minimum-time method: A. Wolek, E. M. Cliff, and C. A. Woolsey,
// "Time-Optimal Path Planning for a Kinematic Car with Variable Speed,"
// Journal of Guidance, Control, and Dynamics, 39(10), 2374-2390, 2016,
// doi:10.2514/1.G001317.
// Energy-optimal method: P. Tokekar, N. Karnad, and V. Isler,
// "Energy-optimal trajectory planning for car-like robots," Autonomous Robots,
// vol. 37, no. 3, pp. 279-300, 2014, doi:10.1007/s10514-014-9390-3.
//
// The path types, parameter bounds, and linear constraints follow the author's
// C++ library (https://github.com/robotics-uncc/VariableSpeedDubins),
// Copyright (c) 2019 Artur Wolek, MIT License (notice below). That library uses
// IPOPT. Here
// each four-parameter problem is instead solved by damped Newton iterations
// from several starting points, followed by a descent in cost along the
// one-dimensional set of solutions.
//
// Units: maximum speed 1, turning radius R at maximum speed, and radius
// rho*R at minimum speed, where rho = vmin/vmax. Requires js/dubins-core.js.
//
// Notice for VariableSpeedDubins (MIT License):
//
// Copyright (c) 2019 Artur Wolek
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

(function () {
  const root = typeof window !== 'undefined' ? window : globalThis;
  const PI = Math.PI, TAU = 2 * PI, P = 'P', Z = null;

  // Long parameter layout. TST: a1 b1 g1 L a2 b2 g2. Turn-only families:
  // (a b g) for each turn. Integers index the free parameters p[0..3], P is
  // the constant pi, and Z is an absent segment.
  const TST = 'TST', TT = 'T';
  // name: [family, layout, upper bounds, rows [coefficients, lo, hi]]
  // In the bounds, A is alpha_subopt(pi) and L is the straight-segment bound.
  const r1 = [[1, -1, 0, 0], -1, 0], r2 = [[0, -1, 0, 1], -1, 0];
  const r3 = [[1, 0, -1, 0], -1, 0], r4 = [[0, 0, -1, 1], -1, 0];
  const s1 = [[1, 0, -1, 0], -2, 0], s2 = [[0, -1, 0, 1], -2, 0], s3 = [[0, 0, -1, 1], -2, 0];
  const t1 = [[0, 1, 2, 0], 0, 2], t2 = [[0, 2, 1, 0], 0, 2]; // bounds in units of pi
  const W = 2; // multiples of pi
  const TYPES = {
    'BCB-S-BCB': [TST, [0, P, 1, 2, 1, P, 3], ['A', 0.5, 'L', 'A'], [r1, r2]],
    'BCB-S-BC': [TST, [0, P, 1, 2, 1, 3, Z], ['A', 0.5, 'L', 1], [r1]],
    'BCB-S-B': [TST, [0, P, 1, 2, 3, Z, Z], ['A', 0.5, 'L', 1], [r1, r2]],
    'CB-S-BCB': [TST, [Z, 0, 1, 2, 1, P, 3], [1, 0.5, 'L', 'A'], [r2]],
    'CB-S-BC': [TST, [Z, 0, 1, 2, 1, 3, Z], [1, 1, 'L', 1], [[[1, 2, 0, 1], 0, 2], [[0, 2, 0, 1], 0, 2]]],
    'CB-S-B': [TST, [Z, 0, 1, 2, 3, Z, Z], [1, 1, 'L', 1], [[[1, 2, 0, 1], 0, 2], r2]],
    'B-S-BCB': [TST, [Z, Z, 0, 1, 2, P, 3], [1, 'L', 1, 'A'], [r3, r4]],
    'B-S-BC': [TST, [Z, Z, 0, 1, 2, 3, Z], [1, 'L', 1, 1], [r3, [[0, 0, 2, 1], 0, 2]]],
    'BCB-BCB': [TT, [0, 1, 2, 2, 1, 3], [1, W, 1, 1], [r3, r4, t1]],
    'BCB-BC': [TT, [0, 1, 2, 2, 3, Z], [1, W, 1, W], [r3, s2, t1]],
    'BCB-B': [TT, [0, 1, 2, 3, Z, Z], [1, W, 1, 1], [r3, r4, t1]],
    'CB-BCB': [TT, [Z, 0, 1, 1, 2, 3], [W, 1, W, 1], [s1, r2, t2]],
    'B-BCB': [TT, [Z, Z, 0, 1, 2, 3], [1, 1, 1, 1], [r1, r2, t2]],
    'CB-T-BCB': [TT, [Z, 0, 1, 1, 2, 1, 1, 2, 3], [W, 1, W, 1], [s1, r2, t2]],
    'CB-T-BC': [TT, [Z, 0, 1, 1, 2, 1, 1, 3, Z], [W, 1, W, W], [s1, s3, t2]],
    'CB-T-B': [TT, [Z, 0, 1, 1, 2, 1, 3, Z, Z], [W, 1, W, 1], [s1, r2, t2]],
    'B-T-BCB': [TT, [Z, Z, 0, 1, 2, 1, 1, 2, 3], [1, 1, W, 1], [r1, r2, t2]],
    'B-T-BC': [TT, [Z, Z, 0, 1, 2, 1, 1, 3, Z], [1, 1, W, W], [r1, s3, t2]],
    'B-T-B': [TT, [Z, Z, 0, 1, 2, 1, 3, Z, Z], [1, 1, W, 1], [r1, r2, t2]],
    'BCB-T-BC': [TT, [0, 1, 2, 2, 1, 2, 2, 3, Z], [1, W, 1, W], [r1, s2, t2]],
    'BCB-T-B': [TT, [0, 1, 2, 2, 1, 2, 3, Z, Z], [1, W, 1, 1], [r3, r4, t2]],
    'CB-TT-BC': [TT, [Z, 0, 1, 1, 2, 1, 1, 2, 1, 1, 3, Z], [W, 1, W, W], [s1, s3, t2]],
    'CB-TT-B': [TT, [Z, 0, 1, 1, 2, 1, 1, 2, 1, 3, Z, Z], [W, 1, W, 1], [s1, r2, t2]],
    'B-TT-BC': [TT, [Z, Z, 0, 1, 2, 1, 1, 2, 1, 1, 3, Z], [1, 1, W, W], [r1, s3, t2]],
    'B-TT-B': [TT, [Z, Z, 0, 1, 2, 1, 1, 2, 1, 3, Z, Z], [1, 1, W, 1], [r1, r2, t2]],
  };

  function halton(i, base) {
    let f = 1, v = 0;
    while (i > 0) { f /= base; v += f * (i % base); i = Math.floor(i / base); }
    return v;
  }

  // Build the 76 candidates (path type and turn directions) for a speed ratio.
  const cache = {};
  function candidates(rho) {
    if (cache[rho]) return cache[rho];
    const asub = PI / 2 - Math.asin((1 - rho) / (1 + rho));
    const out = [];
    for (const [name, [family, layout, ub, rows]] of Object.entries(TYPES)) {
      const hi = ub.map(u => u === 'A' ? asub : u === 'L' ? 1 : u * PI);
      const Li = ub.indexOf('L');
      const A = rows.map(([a, lo, up]) => ({ a, lo: lo * PI, hi: up * PI }));
      const starts = [];
      for (let i = 1; starts.length < 120 && i < 6000; i++) {
        const p = [2, 3, 5, 7].map((b, j) => halton(i, b) * hi[j]);
        if (A.every(c => { const v = dot(c.a, p); return v >= c.lo && v <= c.hi; })) starts.push(p);
      }
      const nTurns = family === TST ? 2 : layout.length / 3;
      const senses = family === TST || nTurns === 2 ? [[1, 1], [1, -1], [-1, 1], [-1, -1]]
        : [1, -1].map(k => Array.from({ length: nTurns }, (_, i) => i % 2 ? -k : k));
      for (const k of senses) {
        const segs = [];
        layout.forEach((src, i) => {
          if (src === Z) return;
          const isS = family === TST && i === 3;
          const j = family === TST && i > 3 ? i - 1 : i;
          const type = isS ? 'S' : (j % 3 === 1 ? 'C' : 'B');
          segs.push({ src: src === P ? -1 : src, type, k: isS ? 0 : k[Math.floor(j / 3)], rad: type === 'C' ? rho : 1 });
        });
        const cost = [0, 0, 0, 0];
        let cost0 = 0;
        for (const s of segs) if (s.src < 0) cost0 += PI; else cost[s.src]++;
        out.push({ name, family, segs, hi, A, Li, starts, cost, cost0 });
      }
    }
    return (cache[rho] = out);
  }

  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  const wrap = a => a - TAU * Math.round(a / TAU);

  // Endpoint of a candidate from the origin with zero heading. If J is given,
  // it is filled with the 3 x 4 Jacobian of the endpoint.
  function endpoint(c, p, J) {
    let x = 0, y = 0, th = 0;
    const ends = J ? [] : null;
    for (const s of c.segs) {
      const a = s.src < 0 ? PI : p[s.src];
      if (s.type === 'S') {
        x += a * Math.cos(th); y += a * Math.sin(th);
      } else {
        const th1 = th + s.k * a, q = s.k * s.rad;
        x += q * (Math.sin(th1) - Math.sin(th)); y += q * (Math.cos(th) - Math.cos(th1));
        th = th1;
      }
      if (J && s.src >= 0) ends.push(s, x, y, th);
    }
    if (J) {
      for (const row of J) row.fill(0);
      for (let i = 0; i < ends.length; i += 4) {
        const s = ends[i], j = s.src, xe = ends[i + 1], ye = ends[i + 2], te = ends[i + 3];
        J[0][j] += s.rad * Math.cos(te) - s.k * (y - ye);
        J[1][j] += s.rad * Math.sin(te) + s.k * (x - xe);
        J[2][j] += s.k;
      }
    }
    return [x, y, th];
  }

  function solve4(M, b) {
    for (let i = 0; i < 4; i++) {
      for (let j = i + 1; j < 4; j++) {
        const f = M[j][i] / M[i][i];
        for (let k = i; k < 4; k++) M[j][k] -= f * M[i][k];
        b[j] -= f * b[i];
      }
    }
    for (let i = 3; i >= 0; i--) {
      for (let k = i + 1; k < 4; k++) b[i] -= M[i][k] * b[k];
      b[i] /= M[i][i];
    }
    return b;
  }

  function violation(c, p) {
    let worst = 0;
    for (const q of c.A) { const v = dot(q.a, p); worst = Math.max(worst, v - q.hi, q.lo - v); }
    return worst;
  }

  // Levenberg-Marquardt on the boundary conditions, with violated linear
  // constraints appended as residuals and the box enforced by clipping.
  function newton(c, p0, goal, hi, maxIter) {
    const J = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
    let p = p0.slice(), lambda = 1e-3;
    const residual = (q, jac) => {
      const e = endpoint(c, q, jac);
      const res = [e[0] - goal[0], e[1] - goal[1], wrap(e[2] - goal[2])];
      for (const a of c.A) {
        const v = dot(a.a, q), d = v > a.hi ? v - a.hi : v < a.lo ? v - a.lo : 0;
        if (d !== 0) { res.push(d); if (jac) jac.push(a.a); }
      }
      return res;
    };
    let res = residual(p, J), err = res.reduce((s, v) => s + v * v, 0);
    for (let it = 0; it < maxIter && err > 1e-20; it++) {
      const M = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]], g = [0, 0, 0, 0];
      for (let k = 0; k < J.length; k++) {
        for (let i = 0; i < 4; i++) {
          g[i] -= J[k][i] * res[k];
          for (let j = 0; j < 4; j++) M[i][j] += J[k][i] * J[k][j];
        }
      }
      for (let i = 0; i < 4; i++) M[i][i] += lambda;
      const d = solve4(M, g);
      const q = p.map((v, i) => Math.min(hi[i], Math.max(0, v + d[i])));
      const Jq = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
      const rq = residual(q, Jq), eq = rq.reduce((s, v) => s + v * v, 0);
      if (eq < err) {
        const slow = eq > 0.98 * err && err > 1e-4;
        p = q; res = rq; err = eq; J.length = 0; J.push(...Jq);
        lambda = Math.max(lambda / 5, 1e-10);
        if (slow && it > 8) break;
      } else {
        lambda *= 8;
        if (lambda > 1e6) break;
      }
    }
    return err < 1e-16 && violation(c, p) < 1e-8 ? p : null;
  }

  function det3(a, b, c, i, j, k) {
    return a[i] * (b[j] * c[k] - b[k] * c[j]) - a[j] * (b[i] * c[k] - b[k] * c[i]) + a[k] * (b[i] * c[j] - b[j] * c[i]);
  }

  // Move along the one-dimensional solution set in the direction of lower cost.
  function descend(c, p, goal, hi) {
    const J = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
    let h = 0.3;
    for (let it = 0; it < 80 && h > 1e-6; it++) {
      endpoint(c, p, J);
      const [a, b, d] = J;
      const n = [det3(a, b, d, 1, 2, 3), -det3(a, b, d, 0, 2, 3), det3(a, b, d, 0, 1, 3), -det3(a, b, d, 0, 1, 2)];
      const norm = Math.hypot(...n), slope = dot(c.cost, n) / norm;
      if (!(norm > 1e-12) || Math.abs(slope) < 1e-7) break;
      const step = -Math.sign(slope) * h / norm;
      const q0 = p.map((v, i) => Math.min(hi[i], Math.max(0, v + step * n[i])));
      const q = newton(c, q0, goal, hi, 8);
      if (q && dot(c.cost, q) < dot(c.cost, p) - 1e-10 && Math.hypot(...q.map((v, i) => v - p[i])) < 2 * h) {
        p = q; h = Math.min(2 * h, 0.6);
      } else h /= 2;
    }
    return p;
  }

  // Locally optimal parameters of one candidate, as a list of {p, cost}.
  function solveCandidate(c, goal, D, nStarts) {
    const hi = c.hi.slice();
    if (c.Li >= 0) hi[c.Li] = D + 10;
    const scored = c.starts.map(s => {
      const p = s.slice();
      if (c.Li >= 0) p[c.Li] = s[c.Li] * hi[c.Li];
      const e = endpoint(c, p);
      return { p, e: Math.hypot(e[0] - goal[0], e[1] - goal[1]) + Math.abs(wrap(e[2] - goal[2])) };
    }).sort((a, b) => a.e - b.e);
    const chosen = [];
    for (const s of scored) {
      if (chosen.length >= nStarts) break;
      if (chosen.every(t => Math.hypot(...t.map((v, i) => v - s.p[i])) > 0.8)) chosen.push(s.p);
    }
    const found = [];
    for (const s of chosen) {
      let p = newton(c, s, goal, hi, 30);
      if (!p) continue;
      if (found.some(f => Math.hypot(...f.p.map((v, i) => v - p[i])) < 1e-4)) continue;
      p = descend(c, p, goal, hi);
      found.push({ p, cost: c.cost0 + dot(c.cost, p) });
    }
    return found;
  }

  // Merge zero-length and repeated segments, and name the result.
  function describe(segs) {
    const out = [];
    for (const s of segs) {
      if (s.a < 1e-5) continue;
      const last = out[out.length - 1];
      if (last && last.type === s.type && last.k === s.k) last.a += s.a;
      else out.push({ ...s });
    }
    let turns = '', prev = null;
    for (const s of out) {
      if (s.k !== prev) turns += s.k > 0 ? 'L' : s.k < 0 ? 'R' : 'S';
      prev = s.k;
    }
    return { segs: out, word: out.length ? out.map(s => s.type).join('') + ' ' + turns : 'none' };
  }

  // Every locally optimal path found, in units of R from the origin.
  function solveNormalized(X, Y, H, rho, opts = {}) {
    const nStarts = opts.starts || 6, goal = [X, Y, H], D = Math.hypot(X, Y);
    const best = new Map();
    const add = (segs, cost, maxSpeed) => {
      const d = describe(segs), old = best.get(d.word);
      if (!old || cost < old.cost - 1e-9) best.set(d.word, { word: d.word, segs: d.segs, cost, maxSpeed });
    };
    // Dubins paths: all six words at maximum speed and radius 1, and the two
    // three-turn words at minimum speed and radius rho.
    const th = Math.atan2(Y, X), m = DubinsCore.mod2pi;
    for (const [rad, words] of [[1, ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL']], [rho, ['RLR', 'LRL']]]) {
      const c = DubinsCore.candidates(m(-th), m(H - th), D / rad);
      for (const w of words) {
        if (!c[w]) continue;
        const segs = [...w].map((ch, i) => ({
          type: ch === 'S' ? 'S' : rad === 1 ? 'B' : 'C', k: ch === 'L' ? 1 : ch === 'R' ? -1 : 0,
          a: ch === 'S' ? c[w][i] * rad : c[w][i],
        }));
        add(segs, segs.reduce((s, q) => s + q.a, 0), rad === 1);
      }
    }
    for (const c of candidates(rho)) {
      if (c.family !== TST && D > 14) continue;
      for (const f of solveCandidate(c, goal, D, nStarts)) {
        add(c.segs.map(s => ({ type: s.type, k: s.k, a: s.src < 0 ? PI : f.p[s.src] })), f.cost, false);
      }
    }
    return [...best.values()].sort((a, b) => a.cost - b.cost);
  }

  // World-frame polyline {x, y, th, v} of a segment list.
  function sample(start, segs, R, rho, step = 0.04) {
    let x = start.x, y = start.y, th = start.th;
    const pts = [{ x, y, th, v: 1 }];
    for (const s of segs) {
      const rad = (s.type === 'C' ? rho : 1) * R;
      const len = s.type === 'S' ? s.a * R : s.a * rad;
      const n = Math.max(2, Math.ceil(len / step)), v = s.type === 'C' ? rho : 1;
      pts[pts.length - 1] = { x, y, th, v };
      for (let i = 0; i < n; i++) {
        if (s.type === 'S') {
          x += len / n * Math.cos(th); y += len / n * Math.sin(th);
        } else {
          const th1 = th + s.k * s.a / n;
          x += s.k * rad * (Math.sin(th1) - Math.sin(th)); y += s.k * rad * (Math.cos(th) - Math.cos(th1));
          th = th1;
        }
        pts.push({ x, y, th, v });
      }
    }
    return pts;
  }

  const planner = {
    label: 'Variable-speed Dubins car',
    ratio: 0.3,      // vmin / vmax
    maxSolutions: 8, // number of lowest-cost words returned
    // r is the turning radius at maximum speed. Wind is not covered by the
    // method, and so an empty list is returned for a nonzero wind.
    solutions(start, goal, r, wind) {
      if (wind && Math.hypot(wind.x, wind.y) > 1e-9) return [];
      const dx = goal.x - start.x, dy = goal.y - start.y, c = Math.cos(start.th), s = Math.sin(start.th);
      const all = solveNormalized((c * dx + s * dy) / r, (-s * dx + c * dy) / r, goal.th - start.th, this.ratio);
      const list = all.slice(0, this.maxSolutions);
      const full = all.find(q => q.maxSpeed);
      if (full && !list.includes(full)) list.push(full);
      return list.map(q => ({
        word: q.word, cost: q.cost * r, maxSpeed: q.maxSpeed, segments: q.segs,
        points: sample(start, q.segs, r, this.ratio),
      }));
    },
  };

  // ------------------------------------------------------------------
  // DC-motor energy-optimal trajectories (Tokekar, Karnad, & Isler, 2014)
  // Cost functional (Eq. 5): E = int_0^tf (c1 a^2 + c2 v^2 + c3 v + c4) dt
  // Lateral slip bound (Eq. 6): vm(r) = sqrt(a_lat * r), a_lat = F_max / m
  // ------------------------------------------------------------------
  const Energy = (function () {
    const GL5_X = [-0.906179845938664, -0.5384693101056831, 0, 0.5384693101056831, 0.906179845938664];
    const GL5_W = [0.23692688505618908, 0.47862867049936647, 0.5688888888888889, 0.47862867049936647, 0.23692688505618908];
    const mod2pi = (a) => { const v = ((a % TAU) + TAU) % TAU; return TAU - v < 1e-12 ? 0 : v; };

    function normParams(params) {
      const p = params || {};
      const c1 = p.c1 > 0 ? p.c1 : 1.0;
      const c2 = p.c2 > 0 ? p.c2 : 1.0;
      const c3 = p.c3 >= 0 ? p.c3 : 1.0;
      const c4 = p.c4 > 0 ? p.c4 : 1.0;
      const aLat = p.aLat > 0 ? p.aLat : 0.05;
      return { c1, c2, c3, c4, aLat, k: Math.sqrt(c2 / c1), vc: Math.sqrt(c4 / c2) };
    }

    // Overflow-free Euler-Lagrange arc for fixed duration tf (Eqs. 14, 22).
    // Uses bounded basis v(t) = C0 + alpha*exp(-k*(tf - t)) + beta*exp(-k*t).
    function evalUnconstrainedArc(D, v0, vf, tf, P) {
      const { c1, c2, c3, c4, k } = P;
      const z = k * tf;
      const ezm = Math.exp(-z);
      const om = -Math.expm1(-z);
      let delta;
      if (z < 1e-2) {
        const h = 0.5 * z, h2 = h * h;
        delta = -(1 + ezm) * h * h2 * (1 / 3 - h2 * (2 / 15 - h2 * (17 / 315 - h2 * (62 / 2835))));
      } else {
        delta = om - 0.5 * z * (1 + ezm);
      }
      const vAvg = 0.5 * (v0 + vf);
      const p = (k * (D - vAvg * tf)) / delta;
      const q = (vf - v0) / om;
      const alpha = 0.5 * (p + q);
      const beta = 0.5 * (p - q);
      const C0 = vAvg - 0.5 * (1 + ezm) * p;
      // Cancellation-free constant Hamiltonian H = c4 - c2*(C0^2 - 4*alpha*beta*exp(-z)).
      const up = 0.5 * om * p;
      const H = c4 - c2 * (vAvg * vAvg - vAvg * (1 + ezm) * p + up * up + q * q * ezm);

      let E;
      const smallZ = z < 1e-3;
      if (smallZ) {
        let acc = 0;
        const dv = vf - v0, cQuad = 6 * (D / tf - vAvg);
        for (let i = 0; i < 5; i++) {
          const u = 0.5 * (GL5_X[i] + 1);
          const v = v0 + dv * u + cQuad * u * (1 - u);
          const a = (dv + cQuad * (1 - 2 * u)) / tf;
          acc += GL5_W[i] * (c1 * a * a + c2 * v * v + c3 * v + c4);
        }
        E = 0.5 * tf * acc;
      } else {
        const om2 = -Math.expm1(-2 * z);
        E = c2 * (C0 * (2 * D - C0 * tf) + (alpha * alpha + beta * beta) * (om2 / k)) + c3 * D + c4 * tf;
      }

      let vmin = Math.min(v0, vf), vmax = Math.max(v0, vf);
      if (smallZ) {
        const dv = vf - v0, cQuad = 6 * (D / tf - vAvg);
        if (Math.abs(cQuad) > 1e-15) {
          const uExt = 0.5 + dv / (2 * cQuad);
          if (uExt > 0 && uExt < 1) {
            const vExt = v0 + dv * uExt + cQuad * uExt * (1 - uExt);
            if (vExt < vmin) vmin = vExt;
            if (vExt > vmax) vmax = vExt;
          }
        }
      } else if (alpha * beta > 0) {
        const ratio = beta / alpha;
        if (ratio > ezm && ratio < 1 / ezm) {
          const sgn = alpha > 0 ? 1 : -1;
          const vExt = C0 + sgn * 2 * Math.sqrt(alpha * beta) * Math.exp(-0.5 * z);
          if (vExt < vmin) vmin = vExt;
          if (vExt > vmax) vmax = vExt;
        }
      }
      return { H, E, C0, alpha, beta, vmin, vmax, smallZ, D, v0, vf, tf, k };
    }

    function evalUnconstrainedState(arc, t) {
      const tc = Math.max(0, Math.min(arc.tf, t));
      if (arc.smallZ) {
        const u = tc / arc.tf, vAvg = 0.5 * (arc.v0 + arc.vf);
        const dv = arc.vf - arc.v0, cQuad = 6 * (arc.D / arc.tf - vAvg);
        return { v: arc.v0 + dv * u + cQuad * u * (1 - u), a: (dv + cQuad * (1 - 2 * u)) / arc.tf };
      }
      const e1 = Math.exp(-arc.k * (arc.tf - tc));
      const e2 = Math.exp(-arc.k * tc);
      return {
        v: arc.C0 + arc.alpha * e1 + arc.beta * e2,
        a: arc.k * (arc.alpha * e1 - arc.beta * e2),
      };
    }

    // Fixed-duration Euler-Lagrange velocity profile (Tokekar et al., 2014, Eqs. 14 & 22).
    function solveSegmentFixedTime(D, v0, vf, tf, params) {
      const P = normParams(params);
      if (!(tf > 0) || D < 0) return null;
      const arc = evalUnconstrainedArc(D, v0, vf, tf, P);
      return {
        mode: 'fixed',
        D, v0, vf, tf, E: arc.E, H: arc.H, vmin: arc.vmin, vmax: arc.vmax,
        C0: arc.C0, alpha: arc.alpha, beta: arc.beta, k: P.k,
        evalAt: (t) => evalUnconstrainedState(arc, t),
      };
    }

    // Closed-form corner ramp arc from ve to vm < vc with H = 0 (Eqs. 20, 24, 53).
    function evalCornerArc(ve, vm, P) {
      if (Math.abs(vm - ve) < 1e-13) {
        return { tc: 0, dc: 0, Ec: 0, C0: vm, alpha: 0, beta: 0, k: P.k };
      }
      const { c2, c3, c4, k } = P;
      const denom = c4 - c2 * vm * vm;
      const rad = c2 * vm * (c4 - c2 * ve * vm) * (vm - ve);
      const num = c4 + c2 * vm * vm - 2 * c2 * ve * vm + 2 * Math.sqrt(Math.max(0, rad));
      const tc = Math.log(num / denom) / k;
      const zc = k * tc;
      const ez = Math.exp(-zc);
      const om = -Math.expm1(-zc);
      const om2 = -Math.expm1(-2 * zc);
      const r = (vm - ve) / (om * om);
      const C0 = vm + 2 * r * ez;
      const alpha = -r * ez;
      const beta = -r;
      const dc = C0 * tc - r * (om2 / k);
      const Ec = c2 * (C0 * (2 * dc - C0 * tc) + (alpha * alpha + beta * beta) * (om2 / k)) + c3 * dc + c4 * tc;
      return { tc, dc, Ec, C0, alpha, beta, k };
    }

    // Free-duration Theorem 1 optimal profile on one segment of length D with
    // boundary speeds (v0, vf) and maximum speed bound vm (Eqs. 13-16, 19-24).
    function solveSegment(D, v0, vf, vm, params, fast) {
      const P = normParams(params);
      if (D <= 1e-12) {
        if (Math.abs(v0 - vf) < 1e-12) {
          return { mode: 'zero', D: 0, v0, vf, vm, tf: 0, E: 0, t1: 0, t2: 0, vmin: v0, vmax: v0, evalAt: () => ({ v: v0, a: 0 }) };
        }
        return null;
      }
      if (v0 < -1e-12 || vf < -1e-12 || v0 > vm + 1e-12 || vf > vm + 1e-12) return null;
      const v0c = Math.max(0, Math.min(vm, v0));
      const vfc = Math.max(0, Math.min(vm, vf));

      // Case A: Constrained U-C-U profile when vm < vc and ramp distances fit in D.
      if (vm < P.vc - 1e-12) {
        const ramp1 = evalCornerArc(v0c, vm, P);
        const ramp2 = evalCornerArc(vfc, vm, P);
        if (ramp1.dc + ramp2.dc <= D + 1e-12) {
          const dm = Math.max(0, D - ramp1.dc - ramp2.dc);
          const tm = dm / vm;
          const Em = (P.c2 * vm * vm + P.c3 * vm + P.c4) * tm;
          const tf = ramp1.tc + tm + ramp2.tc;
          const E = ramp1.Ec + Em + ramp2.Ec;
          const t1 = ramp1.tc, t2 = ramp2.tc;
          return {
            mode: 'ucu', D, v0: v0c, vf: vfc, vm, tf, E, t1, t2,
            vmin: Math.min(v0c, vfc, vm), vmax: vm,
            evalAt(t) {
              const tc = Math.max(0, Math.min(tf, t));
              if (t1 > 0 && tc < t1) {
                const e1 = Math.exp(-P.k * (t1 - tc)), e2 = Math.exp(-P.k * tc);
                return { v: ramp1.C0 + ramp1.alpha * e1 + ramp1.beta * e2, a: P.k * (ramp1.alpha * e1 - ramp1.beta * e2) };
              }
              if (t2 > 0 && tc > tf - t2) {
                const u = tf - tc;
                const e1 = Math.exp(-P.k * (t2 - u)), e2 = Math.exp(-P.k * u);
                return { v: ramp2.C0 + ramp2.alpha * e1 + ramp2.beta * e2, a: -P.k * (ramp2.alpha * e1 - ramp2.beta * e2) };
              }
              return { v: vm, a: 0 };
            },
          };
        }
      }

      // Case B: Unconstrained H(tf) = 0 profile (vm >= vc, or D too short to hit vm).
      const vAvg = 0.5 * (v0c + vfc);
      let lo = vAvg > 1e-12 ? Math.min(1e-9, 0.25 * D / vAvg) : 1e-9, hi;
      if (vAvg > 1e-12) {
        const tLin = D / vAvg;
        const aLin = evalUnconstrainedArc(D, v0c, vfc, tLin, P);
        if (aLin.H >= 0) {
          hi = tLin;
        } else {
          lo = tLin;
          hi = tLin * 1.5;
          for (let iter = 0; iter < 80; iter++) {
            const aHi = evalUnconstrainedArc(D, v0c, vfc, hi, P);
            if (aHi.H >= 0 && aHi.vmin >= -1e-12) break;
            if (aHi.vmin < 0) {
              // Locate t_zero where vmin = 0; at t_zero, H = c4 > 0.
              let a = lo, b = hi;
              for (let j = 0; j < 44; j++) {
                const m = 0.5 * (a + b);
                if (evalUnconstrainedArc(D, v0c, vfc, m, P).vmin > 0) a = m; else b = m;
              }
              hi = a;
              break;
            }
            lo = hi;
            hi *= 1.6;
          }
        }
      } else {
        hi = Math.max(1.0, D / P.vc + 2.0 / P.k);
        for (let iter = 0; iter < 60 && evalUnconstrainedArc(D, v0c, vfc, hi, P).H < 0; iter++) {
          lo = hi;
          hi *= 2.0;
        }
      }
      const nBisect = fast ? 34 : 62;
      for (let i = 0; i < nBisect; i++) {
        const mid = 0.5 * (lo + hi);
        if (evalUnconstrainedArc(D, v0c, vfc, mid, P).H < 0) lo = mid; else hi = mid;
      }
      const tf = 0.5 * (lo + hi);
      const arc = evalUnconstrainedArc(D, v0c, vfc, tf, P);
      if (arc.vmin < -1e-6 || arc.vmax > vm + 1e-5) return null;
      return {
        mode: 'unconstrained', D, v0: v0c, vf: vfc, vm, tf, E: arc.E, H: arc.H,
        t1: 0, t2: 0, vmin: arc.vmin, vmax: arc.vmax,
        evalAt: (t) => evalUnconstrainedState(arc, t),
      };
    }

    function maxSpeedForRadius(radius, P) {
      return Number.isFinite(radius) ? Math.sqrt(P.aLat * radius) : Infinity;
    }

    // Multi-segment optimal velocity profile via Section 5.2 Dynamic Programming
    // followed by continuous golden-section refinement of junction speeds.
    function solvePathProfile(segments, params, opts) {
      const P = normParams(params);
      const o = opts || {};
      const M = o.M || 20;
      const refine = o.refine !== false;
      const fast = !!o.fast;
      const segs = segments.filter(s => s.length > 1e-9);
      const N = segs.length;
      if (N === 0) {
        return { E: 0, tf: 0, length: 0, junctionV: [0], segProfiles: [], evalAt: () => ({ v: 0, a: 0, segIdx: 0 }) };
      }
      const vms = segs.map(s => maxSpeedForRadius(s.radius, P));
      if (N === 1) {
        const sp = solveSegment(segs[0].length, 0, 0, vms[0], P, fast);
        if (!sp) return null;
        return {
          E: sp.E, tf: sp.tf, length: segs[0].length, junctionV: [0, 0], segProfiles: [sp],
          evalAt: (t) => ({ ...sp.evalAt(t), segIdx: 0 }),
        };
      }
      // Build junction speed grids bounded by min(vm[i-1], vm[i], vc).
      const grids = [];
      grids.push([0]);
      for (let i = 1; i < N; i++) {
        const vHi = Math.min(vms[i - 1], vms[i], P.vc);
        const g = [];
        for (let k = 0; k <= M; k++) g.push((vHi * k) / M);
        grids.push(g);
      }
      grids.push([0]);

      let dp = [0];
      const parent = [];
      for (let i = 0; i < N; i++) {
        const prevG = grids[i], curG = grids[i + 1];
        const ndp = new Array(curG.length).fill(Infinity);
        const par = new Int32Array(curG.length).fill(-1);
        const L = segs[i].length, vm = vms[i];
        for (let j = 0; j < prevG.length; j++) {
          if (!Number.isFinite(dp[j])) continue;
          for (let kk = 0; kk < curG.length; kk++) {
            const sp = solveSegment(L, prevG[j], curG[kk], vm, P, true);
            if (!sp) continue;
            const cost = dp[j] + sp.E;
            if (cost < ndp[kk]) { ndp[kk] = cost; par[kk] = j; }
          }
        }
        dp = ndp;
        parent.push(par);
      }
      if (!Number.isFinite(dp[0])) return null;

      // Backtrack optimal junction velocities.
      const jV = new Array(N + 1).fill(0);
      let idx = 0;
      for (let i = N; i >= 1; i--) {
        jV[i] = grids[i][idx];
        idx = parent[i - 1][idx];
      }

      // Continuous coordinate golden-section refinement of interior junction velocities.
      if (refine) {
        const gr = (Math.sqrt(5) - 1) / 2;
        for (let pass = 0; pass < 3; pass++) {
          for (let i = 1; i < N; i++) {
            const vHi = Math.min(vms[i - 1], vms[i], P.vc);
            if (vHi <= 1e-12) continue;
            const step = vHi / Math.max(4, M);
            let a = Math.max(0, jV[i] - step * 1.5);
            let b = Math.min(vHi, jV[i] + step * 1.5);
            const evalPair = (v) => {
              const s1 = solveSegment(segs[i - 1].length, jV[i - 1], v, vms[i - 1], P, false);
              if (!s1) return Infinity;
              const s2 = solveSegment(segs[i].length, v, jV[i + 1], vms[i], P, false);
              return s2 ? s1.E + s2.E : Infinity;
            };
            let c = b - gr * (b - a), d = a + gr * (b - a);
            let fc = evalPair(c), fd = evalPair(d);
            for (let it = 0; it < 20; it++) {
              if (fc < fd) { b = d; d = c; fd = fc; c = b - gr * (b - a); fc = evalPair(c); }
              else { a = c; c = d; fc = fd; d = a + gr * (b - a); fd = evalPair(d); }
            }
            const vBest = 0.5 * (a + b);
            const fCur = evalPair(jV[i]), fBest = evalPair(vBest);
            const fHi = evalPair(vHi), fLo = evalPair(0);
            let pick = jV[i], bestVal = fCur;
            if (fBest < bestVal) { pick = vBest; bestVal = fBest; }
            if (fHi < bestVal) { pick = vHi; bestVal = fHi; }
            if (fLo < bestVal) { pick = 0; bestVal = fLo; }
            jV[i] = pick;
          }
        }
      }

      // Final exact segment profiles at converged junction velocities.
      const segProfiles = [];
      const tStarts = [0];
      let totalE = 0, totalT = 0, totalL = 0;
      for (let i = 0; i < N; i++) {
        const sp = solveSegment(segs[i].length, jV[i], jV[i + 1], vms[i], P, fast);
        if (!sp) return null;
        segProfiles.push(sp);
        totalE += sp.E;
        totalT += sp.tf;
        totalL += segs[i].length;
        tStarts.push(totalT);
      }
      return {
        E: totalE, tf: totalT, length: totalL, junctionV: jV, segProfiles, tStarts,
        evalAt(t) {
          const tc = Math.max(0, Math.min(totalT, t));
          for (let i = 0; i < N; i++) {
            if (tc <= tStarts[i + 1] || i === N - 1) {
              return { ...segProfiles[i].evalAt(tc - tStarts[i]), segIdx: i };
            }
          }
          return { v: 0, a: 0, segIdx: N - 1 };
        },
      };
    }

    // Exact asymmetric-radius CSC path (LSL, RSR, LSR, RSL) with r1, r2 >= rMin.
    function cscAsym(a, b, r1, r2, s1, s2) {
      const c1x = a.x - s1 * r1 * Math.sin(a.th), c1y = a.y + s1 * r1 * Math.cos(a.th);
      const c2x = b.x - s2 * r2 * Math.sin(b.th), c2y = b.y + s2 * r2 * Math.cos(b.th);
      const dx = c2x - c1x, dy = c2y - c1y, d = Math.hypot(dx, dy);
      if (d < 1e-12) {
        if (s1 === s2 && Math.abs(r1 - r2) < 1e-12) {
          const ang = mod2pi(s1 * (b.th - a.th));
          return ang * r1 > 1e-9 ? [{ type: s1 > 0 ? 'L' : 'R', k: s1, length: ang * r1, radius: r1 }] : [];
        }
        return null;
      }
      const phi = Math.atan2(dy, dx);
      let L, psi;
      if (s1 === s2) {
        const val = (s1 * (r2 - r1)) / d;
        if (Math.abs(val) > 1 + 1e-12) return null;
        L = Math.sqrt(Math.max(0, d * d - (r2 - r1) * (r2 - r1)));
        psi = phi - Math.asin(Math.max(-1, Math.min(1, val)));
      } else {
        const val = (s1 * (r1 + r2)) / d;
        if (Math.abs(val) > 1 + 1e-12) return null;
        L = Math.sqrt(Math.max(0, d * d - (r1 + r2) * (r1 + r2)));
        psi = phi + Math.asin(Math.max(-1, Math.min(1, val)));
      }
      const a1 = mod2pi(s1 * (psi - a.th));
      const a2 = mod2pi(s2 * (b.th - psi));
      const segs = [];
      if (a1 * r1 > 1e-9) segs.push({ type: s1 > 0 ? 'L' : 'R', k: s1, length: a1 * r1, radius: r1 });
      if (L > 1e-9) segs.push({ type: 'S', k: 0, length: L, radius: Infinity });
      if (a2 * r2 > 1e-9) segs.push({ type: s2 > 0 ? 'L' : 'R', k: s2, length: a2 * r2, radius: r2 });
      return segs;
    }

    // Exact asymmetric-radius CCC path (LRL, RLR) with r1, rm, r2 >= rMin.
    function cccAsym(a, b, r1, rm, r2, s1) {
      const s2 = s1, sm = -s1;
      const c1x = a.x - s1 * r1 * Math.sin(a.th), c1y = a.y + s1 * r1 * Math.cos(a.th);
      const c2x = b.x - s2 * r2 * Math.sin(b.th), c2y = b.y + s2 * r2 * Math.cos(b.th);
      const dx = c2x - c1x, dy = c2y - c1y, d = Math.hypot(dx, dy);
      const R1 = r1 + rm, R2 = r2 + rm;
      if (d < 1e-12 || d > R1 + R2 + 1e-12 || d < Math.abs(R1 - R2) - 1e-12) return null;
      const cosA = (R1 * R1 + d * d - R2 * R2) / (2 * R1 * d);
      if (Math.abs(cosA) > 1 + 1e-12) return null;
      const angA = Math.acos(Math.max(-1, Math.min(1, cosA)));
      const phi = Math.atan2(dy, dx);
      let best = null, bestL = Infinity;
      for (const side of [1, -1]) {
        const th1m = phi + side * angA;
        const cmx = c1x + R1 * Math.cos(th1m), cmy = c1y + R1 * Math.sin(th1m);
        const psi1 = th1m + s1 * (PI / 2);
        const th2m = Math.atan2(cmy - c2y, cmx - c2x);
        const psi2 = th2m + s2 * (PI / 2);
        const a1 = mod2pi(s1 * (psi1 - a.th));
        const am = mod2pi(sm * (psi2 - psi1));
        const a2 = mod2pi(s2 * (b.th - psi2));
        const segs = [];
        if (a1 * r1 > 1e-9) segs.push({ type: s1 > 0 ? 'L' : 'R', k: s1, length: a1 * r1, radius: r1 });
        if (am * rm > 1e-9) segs.push({ type: sm > 0 ? 'L' : 'R', k: sm, length: am * rm, radius: rm });
        if (a2 * r2 > 1e-9) segs.push({ type: s2 > 0 ? 'L' : 'R', k: s2, length: a2 * r2, radius: r2 });
        const L = a1 * r1 + am * rm + a2 * r2;
        if (L < bestL) { bestL = L; best = segs; }
      }
      return best;
    }

    function stepStraight(pose, dist) {
      return { x: pose.x + dist * Math.cos(pose.th), y: pose.y + dist * Math.sin(pose.th), th: pose.th };
    }

    function mergeSegs(segs) {
      const out = [];
      for (const s of segs) {
        if (!(s.length > 1e-9)) continue;
        const last = out[out.length - 1];
        if (last && last.type === s.type && last.k === s.k &&
            ((!Number.isFinite(last.radius) && !Number.isFinite(s.radius)) || Math.abs(last.radius - s.radius) < 1e-9)) {
          last.length += s.length;
        } else {
          out.push({ type: s.type, k: s.k, length: s.length, radius: s.radius });
        }
      }
      return out;
    }

    function wordOf(segs) {
      return segs.length ? segs.map(s => s.type).join('') : 'none';
    }

    function pathEndpoint(start, segs) {
      let x = start.x, y = start.y, th = start.th;
      for (const s of segs) {
        if (s.type === 'S') {
          x += s.length * Math.cos(th);
          y += s.length * Math.sin(th);
        } else {
          const ang = s.length / s.radius;
          const th1 = th + s.k * ang;
          x += s.k * s.radius * (Math.sin(th1) - Math.sin(th));
          y += s.k * s.radius * (Math.cos(th) - Math.cos(th1));
          th = th1;
        }
      }
      return { x, y, th };
    }

    // Sample world-frame polyline with exact instantaneous speed v(t) and time t.
    function sampleTrajectory(start, segs, profile, step = 0.05) {
      let x = start.x, y = start.y, th = start.th, tBase = 0;
      const pts = [];
      if (!segs.length || !profile) return [{ x, y, th, v: 0, a: 0, t: 0, radius: Infinity }];
      for (let si = 0; si < segs.length; si++) {
        const s = segs[si], sp = profile.segProfiles[si];
        const n = Math.max(4, Math.ceil(s.length / step));
        // Integrate arc distance x(t) along segment via small time substeps to align (x, y) with v(t).
        const dt = sp.tf / n;
        let distAcc = 0;
        const dists = [0], states = [sp.evalAt(0)];
        for (let i = 1; i <= n; i++) {
          const tm = (i - 0.5) * dt, t1 = i * dt;
          const s0 = states[i - 1], sm = sp.evalAt(tm), s1 = sp.evalAt(t1);
          distAcc += (dt / 6) * (s0.v + 4 * sm.v + s1.v);
          dists.push(distAcc);
          states.push(s1);
        }
        const scale = distAcc > 1e-12 ? s.length / distAcc : 1;
        const x0 = x, y0 = y, th0 = th;
        for (let i = (si === 0 ? 0 : 1); i <= n; i++) {
          const ds = Math.min(s.length, dists[i] * scale);
          let px, py, pth;
          if (s.type === 'S') {
            px = x0 + ds * Math.cos(th0);
            py = y0 + ds * Math.sin(th0);
            pth = th0;
          } else {
            const ang = ds / s.radius;
            pth = th0 + s.k * ang;
            px = x0 + s.k * s.radius * (Math.sin(pth) - Math.sin(th0));
            py = y0 + s.k * s.radius * (Math.cos(th0) - Math.cos(pth));
          }
          pts.push({ x: px, y: py, th: pth, v: states[i].v, a: states[i].a, t: tBase + i * dt, radius: s.radius });
        }
        if (s.type === 'S') {
          x = x0 + s.length * Math.cos(th0); y = y0 + s.length * Math.sin(th0);
        } else {
          const ang = s.length / s.radius;
          th = th0 + s.k * ang;
          x = x0 + s.k * s.radius * (Math.sin(th) - Math.sin(th0));
          y = y0 + s.k * s.radius * (Math.cos(th0) - Math.cos(th));
        }
        tBase += sp.tf;
      }
      return pts;
    }

    function summarize(start, segs, profile, step) {
      const turnRadii = segs.filter(s => Number.isFinite(s.radius)).map(s => s.radius);
      return {
        word: wordOf(segs),
        segments: segs,
        profile,
        E: profile.E,
        tf: profile.tf,
        length: profile.length,
        turnRadii,
        minTurnRadius: turnRadii.length ? Math.min(...turnRadii) : Infinity,
        maxTurnRadius: turnRadii.length ? Math.max(...turnRadii) : Infinity,
        points: sampleTrajectory(start, segs, profile, step || 0.05),
      };
    }

    // Joint path + speed optimization over minimum-radius Dubins, wider-radius CSC/CCC,
    // straight-extended CSC (S-CSC / CSC-S), and wider-middle same-sense arcs.
    function solvePath(start, goal, rMin, params) {
      const P = normParams(params);
      const distSG = Math.hypot(goal.x - start.x, goal.y - start.y);
      const dTh = Math.abs(wrap(goal.th - start.th));
      if (distSG < 1e-11 && dTh < 1e-11) {
        const empty = summarize(start, [], solvePathProfile([], P), 0.05);
        return { optimal: empty, dubins: empty, params: P, rMin };
      }

      // 1. Baseline minimum-length Dubins path at r = rMin (all 6 words).
      let dubSegs = null, dubLen = Infinity;
      const baseCandidates = [];
      for (const [s1, s2] of [[1, 1], [-1, -1], [1, -1], [-1, 1]]) {
        const segs = cscAsym(start, goal, rMin, rMin, s1, s2);
        if (!segs) continue;
        const L = segs.reduce((a, s) => a + s.length, 0);
        baseCandidates.push({ kind: 'csc', s1, s2, r1: rMin, r2: rMin, segs, L });
        if (L < dubLen) { dubLen = L; dubSegs = segs; }
      }
      for (const s1 of [1, -1]) {
        const segs = cccAsym(start, goal, rMin, rMin, rMin, s1);
        if (!segs) continue;
        const L = segs.reduce((a, s) => a + s.length, 0);
        baseCandidates.push({ kind: 'ccc', s1, r1: rMin, rm: rMin, r2: rMin, segs, L });
        if (L < dubLen) { dubLen = L; dubSegs = segs; }
      }
      const dubProf = solvePathProfile(dubSegs, P, { M: 20, refine: true });
      const dubins = summarize(start, dubSegs, dubProf, 0.05);

      // If vm(rMin) >= vc, turning never slows the robot below cruise speed vc,
      // so the minimum-length Dubins path is already energy-optimal (Sec. 6).
      const vmMin = maxSpeedForRadius(rMin, P);
      if (vmMin >= P.vc - 1e-9) {
        return { optimal: dubins, dubins, params: P, rMin };
      }

      // Upper bound on useful turning radius: r_cap = vc^2 / aLat.
      const rCap = Math.min(rMin * 16, (P.vc * P.vc) / P.aLat);
      const maxLen = dubLen * 2.2 + 4 * rMin;
      const evalFast = (segs) => solvePathProfile(segs, P, { M: 5, refine: false, fast: true });

      // Track best coarse candidate per family for continuous refinement.
      const top = [];
      const pushTop = (entry) => {
        top.push(entry);
        top.sort((a, b) => a.E - b.E);
        if (top.length > 6) top.length = 6;
      };
      pushTop({ kind: 'base', segs: dubSegs, E: dubProf.E });

      // 2. Wider-radius CSC search (r1, r2 >= rMin).
      const radii = [rMin];
      const ratioCap = rCap / rMin;
      const nGrid = 7;
      for (let i = 1; i <= nGrid; i++) {
        radii.push(rMin * Math.pow(ratioCap, i / nGrid));
      }
      for (const [s1, s2] of [[1, 1], [-1, -1], [1, -1], [-1, 1]]) {
        let bestWord = null;
        for (let i = 0; i < radii.length; i++) {
          for (let j = 0; j < radii.length; j++) {
            const segs = cscAsym(start, goal, radii[i], radii[j], s1, s2);
            if (!segs) continue;
            const L = segs.reduce((a, s) => a + s.length, 0);
            if (L > maxLen) continue;
            const pr = evalFast(segs);
            if (pr && (!bestWord || pr.E < bestWord.E)) {
              bestWord = { kind: 'csc', s1, s2, r1: radii[i], r2: radii[j], segs, E: pr.E };
            }
          }
        }
        if (bestWord) pushTop(bestWord);
      }

      // 3. Wider-radius CCC search (uniform and asymmetric r1, rm, r2 >= rMin).
      const rCcc = [rMin, rMin * Math.pow(ratioCap, 0.25), rMin * Math.pow(ratioCap, 0.55), rCap];
      for (const s1 of [1, -1]) {
        let bestWord = null;
        for (let i = 0; i < rCcc.length; i++) {
          for (let j = 0; j < rCcc.length; j++) {
            for (let m = 0; m < rCcc.length; m++) {
              const segs = cccAsym(start, goal, rCcc[i], rCcc[j], rCcc[m], s1);
              if (!segs) continue;
              const L = segs.reduce((a, s) => a + s.length, 0);
              if (L > maxLen) continue;
              const pr = evalFast(segs);
              if (pr && (!bestWord || pr.E < bestWord.E)) {
                bestWord = { kind: 'ccc', s1, r1: rCcc[i], rm: rCcc[j], r2: rCcc[m], segs, E: pr.E };
              }
            }
          }
        }
        if (bestWord) pushTop(bestWord);
      }

      // 4. Straight-extended CSC (S-CSC / CSC-S, capturing Tokekar Fig. 13(a)-style loops).
      const dSteps = [0.4 * rMin, 0.9 * rMin, 1.5 * rMin, 2.4 * rMin];
      const rExt = [rMin, Math.min(rCap, rMin * 1.6)];
      let bestExt = null;
      for (const mode of ['pre', 'post']) {
        for (const ds of dSteps) {
          const a2 = mode === 'pre' ? stepStraight(start, ds) : start;
          const b2 = mode === 'post' ? stepStraight(goal, -ds) : goal;
          for (const [s1, s2] of [[1, -1], [-1, 1], [1, 1], [-1, -1]]) {
            for (const r1 of rExt) {
              for (const r2 of rExt) {
                const core = cscAsym(a2, b2, r1, r2, s1, s2);
                if (!core) continue;
                const segs = mergeSegs(mode === 'pre'
                  ? [{ type: 'S', k: 0, length: ds, radius: Infinity }, ...core]
                  : [...core, { type: 'S', k: 0, length: ds, radius: Infinity }]);
                const L = segs.reduce((a, s) => a + s.length, 0);
                if (L > maxLen) continue;
                const pr = evalFast(segs);
                if (pr && (!bestExt || pr.E < bestExt.E)) {
                  bestExt = { kind: 'ext', mode, ds, s1, s2, r1, r2, segs, E: pr.E };
                }
              }
            }
          }
        }
      }
      if (bestExt) pushTop(bestExt);

      // 5. Same-sense wider-middle 3-arc replacement on LSL / RSR (Tokekar Fig. 13(b)-style).
      for (const bc of baseCandidates) {
        if (bc.kind !== 'csc' || bc.s1 !== bc.s2 || bc.segs.length !== 3) continue;
        const [seg1, segS, seg2] = bc.segs;
        if (segS.type !== 'S' || !(segS.length > 1e-6)) continue;
        const aMax = Math.min(seg1.length / rMin, seg2.length / rMin, PI / 2 - 1e-4);
        if (!(aMax > 0.05)) continue;
        let bestMid = null;
        for (let k = 1; k <= 8; k++) {
          const delta = (aMax * k) / 8;
          const rm = rMin + segS.length / (2 * Math.sin(delta));
          const segs = mergeSegs([
            { type: seg1.type, k: seg1.k, length: seg1.length - delta * rMin, radius: rMin },
            { type: seg1.type, k: seg1.k, length: 2 * delta * rm, radius: rm },
            { type: seg2.type, k: seg2.k, length: seg2.length - delta * rMin, radius: rMin },
          ]);
          const pr = evalFast(segs);
          if (pr && (!bestMid || pr.E < bestMid.E)) {
            bestMid = { kind: 'mid', bc, delta, aMax, segs, E: pr.E };
          }
        }
        if (bestMid) pushTop(bestMid);
      }

      // 6. Local continuous coordinate refinement on top candidates, then exact DP + refinement.
      let bestSegs = dubSegs, bestProf = dubProf;
      const consider = (segs) => {
        if (!segs || !segs.length) return;
        const pr = solvePathProfile(segs, P, { M: 20, refine: true });
        if (pr && pr.E < bestProf.E - 1e-9) { bestSegs = segs; bestProf = pr; }
      };

      for (let ti = 0; ti < Math.min(4, top.length); ti++) {
        const cand = top[ti];
        if (cand.kind === 'csc') {
          let r1 = cand.r1, r2 = cand.r2, curE = cand.E, curSegs = cand.segs;
          let fac = 0.25;
          for (let it = 0; it < 5; it++) {
            for (const [dr1, dr2] of [[1 + fac, 1], [1 / (1 + fac), 1], [1, 1 + fac], [1, 1 / (1 + fac)], [1 + fac, 1 + fac], [1 / (1 + fac), 1 / (1 + fac)]]) {
              const nr1 = Math.max(rMin, Math.min(rCap * 1.2, r1 * dr1));
              const nr2 = Math.max(rMin, Math.min(rCap * 1.2, r2 * dr2));
              const segs = cscAsym(start, goal, nr1, nr2, cand.s1, cand.s2);
              if (!segs) continue;
              const pr = evalFast(segs);
              if (pr && pr.E < curE - 1e-7) { r1 = nr1; r2 = nr2; curE = pr.E; curSegs = segs; }
            }
            fac *= 0.5;
          }
          consider(curSegs);
        } else if (cand.kind === 'ccc') {
          let r1 = cand.r1, rm = cand.rm, r2 = cand.r2, curE = cand.E, curSegs = cand.segs;
          let fac = 0.25;
          for (let it = 0; it < 4; it++) {
            for (const d of [[1 + fac, 1, 1], [1 / (1 + fac), 1, 1], [1, 1 + fac, 1], [1, 1 / (1 + fac), 1], [1, 1, 1 + fac], [1, 1, 1 / (1 + fac)]]) {
              const nr1 = Math.max(rMin, Math.min(rCap * 1.2, r1 * d[0]));
              const nrm = Math.max(rMin, Math.min(rCap * 1.2, rm * d[1]));
              const nr2 = Math.max(rMin, Math.min(rCap * 1.2, r2 * d[2]));
              const segs = cccAsym(start, goal, nr1, nrm, nr2, cand.s1);
              if (!segs) continue;
              const pr = evalFast(segs);
              if (pr && pr.E < curE - 1e-7) { r1 = nr1; rm = nrm; r2 = nr2; curE = pr.E; curSegs = segs; }
            }
            fac *= 0.5;
          }
          consider(curSegs);
        } else if (cand.kind === 'ext') {
          let ds = cand.ds, r1 = cand.r1, r2 = cand.r2, curE = cand.E, curSegs = cand.segs;
          let stepD = 0.35 * rMin, fac = 0.2;
          for (let it = 0; it < 4; it++) {
            for (const [dd, dr1, dr2] of [[stepD, 1, 1], [-stepD, 1, 1], [0, 1 + fac, 1], [0, 1 / (1 + fac), 1], [0, 1, 1 + fac], [0, 1, 1 / (1 + fac)]]) {
              const nds = Math.max(0.05 * rMin, ds + dd);
              const nr1 = Math.max(rMin, Math.min(rCap * 1.2, r1 * dr1));
              const nr2 = Math.max(rMin, Math.min(rCap * 1.2, r2 * dr2));
              const a2 = cand.mode === 'pre' ? stepStraight(start, nds) : start;
              const b2 = cand.mode === 'post' ? stepStraight(goal, -nds) : goal;
              const core = cscAsym(a2, b2, nr1, nr2, cand.s1, cand.s2);
              if (!core) continue;
              const segs = mergeSegs(cand.mode === 'pre'
                ? [{ type: 'S', k: 0, length: nds, radius: Infinity }, ...core]
                : [...core, { type: 'S', k: 0, length: nds, radius: Infinity }]);
              const pr = evalFast(segs);
              if (pr && pr.E < curE - 1e-7) { ds = nds; r1 = nr1; r2 = nr2; curE = pr.E; curSegs = segs; }
            }
            stepD *= 0.5;
            fac *= 0.5;
          }
          consider(curSegs);
        } else if (cand.kind === 'mid') {
          const [seg1, segS, seg2] = cand.bc.segs;
          let delta = cand.delta, curE = cand.E, curSegs = cand.segs;
          let stepA = cand.aMax / 10;
          for (let it = 0; it < 5; it++) {
            for (const sgn of [1, -1]) {
              const nd = Math.max(1e-3, Math.min(cand.aMax, delta + sgn * stepA));
              const rm = rMin + segS.length / (2 * Math.sin(nd));
              const segs = mergeSegs([
                { type: seg1.type, k: seg1.k, length: seg1.length - nd * rMin, radius: rMin },
                { type: seg1.type, k: seg1.k, length: 2 * nd * rm, radius: rm },
                { type: seg2.type, k: seg2.k, length: seg2.length - nd * rMin, radius: rMin },
              ]);
              const pr = evalFast(segs);
              if (pr && pr.E < curE - 1e-7) { delta = nd; curE = pr.E; curSegs = segs; }
            }
            stepA *= 0.5;
          }
          consider(curSegs);
        } else {
          consider(cand.segs);
        }
      }

      const optimal = bestSegs === dubSegs ? dubins : summarize(start, bestSegs, bestProf, 0.05);
      return { optimal, dubins, params: P, rMin };
    }

    return {
      normParams,
      solveSegmentFixedTime,
      solveSegment,
      solvePathProfile,
      solvePath,
      cscAsym,
      cccAsym,
      pathEndpoint,
      sampleTrajectory,
    };
  })();

  root.Planners = root.Planners || {};
  root.Planners.variable = planner;
  root.VariableSpeed = { candidates, endpoint, solveNormalized, solveCandidate, sample, violation, energy: Energy };
})();
