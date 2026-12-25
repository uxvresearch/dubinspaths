// Variable-speed Dubins car: minimum-time candidate paths (no DOM).
//
// Method: A. Wolek, E. M. Cliff, and C. A. Woolsey, "Time-Optimal Path Planning
// for a Kinematic Car with Variable Speed," Journal of Guidance, Control, and
// Dynamics, 39(10), 2016, doi:10.2514/1.G001317.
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

  root.Planners = root.Planners || {};
  root.Planners.variable = planner;
  root.VariableSpeed = { candidates, endpoint, solveNormalized, solveCandidate, sample, violation };
})();
