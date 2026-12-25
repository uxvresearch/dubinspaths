// Decaying-speed Dubins vehicle (Wolek, Casbeer, Weintraub, and Von Moll,
// AIAA 2025-1351). This module does not use the DOM.
//
// Model:  x' = v cos(th),  y' = v sin(th),  th' = u,  v' = -(k + d |u|),
// with |u| <= u_max. The terminal speed is maximized.
//
// Normalized units are used: initial turn radius R0 = v0/u_max = 1, v0 = 1,
// and u_max = 1. Then k = k_paper/(u_max v0) and d = delta_paper/v0. The speed
// decreases at the rate k + d on a turn and at the rate k on a straight segment.
//
// The candidate words are turn-straight-turn and turn-turn-turn sequences.
// Each word has three parameters and there are three terminal conditions, and
// so the candidates are found as roots of the terminal conditions.
var window = typeof window !== 'undefined' ? window : globalThis;
window.Planners = window.Planners || {};
window.DecayingSpeed = (function () {
  const TAU = 2 * Math.PI;
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'LRL', 'RLR'];
  const DEFAULTS = { k: 0.02, d: 0.06 };
  const MAX_TURN = 2 * TAU;   // bound on each turn angle, as in the paper
  const TOL = 1e-8;
  const sgn = (c) => (c === 'L' ? 1 : -1);

  // Exact state transition along a maximum-rate turn through the angle a >= 0.
  function turn(q, s, a, k, d) {
    const c = k + d, h = q.th + s * a, v = q.v - c * a;
    return {
      x: q.x + s * (v * Math.sin(h) - q.v * Math.sin(q.th)) - c * (Math.cos(h) - Math.cos(q.th)),
      y: q.y - s * (v * Math.cos(h) - q.v * Math.cos(q.th)) - c * (Math.sin(h) - Math.sin(q.th)),
      th: h, v,
    };
  }
  // Exact state transition along a straight segment of length L.
  function straight(q, L, k) {
    return { x: q.x + L * Math.cos(q.th), y: q.y + L * Math.sin(q.th), th: q.th, v: Math.sqrt(Math.max(0, q.v * q.v - 2 * k * L)) };
  }

  function endState(word, p, k, d) {
    let q = { x: 0, y: 0, th: 0, v: 1 };
    for (let i = 0; i < 3; i++) q = word[i] === 'S' ? straight(q, p[i], k) : turn(q, sgn(word[i]), p[i], k, d);
    return q;
  }

  // Returns the candidate if p satisfies the bounds and reaches the goal.
  function check(word, p, goal, k, d) {
    let v = 1;
    for (let i = 0; i < 3; i++) {
      if (!(p[i] >= -TOL)) return null;
      if (word[i] === 'S') {
        const w = v * v - 2 * k * p[i];
        if (w < -TOL) return null;
        v = Math.sqrt(Math.max(0, w));
      } else {
        if (p[i] > MAX_TURN + TOL) return null;
        v -= (k + d) * p[i];
        if (v < -TOL) return null;
      }
    }
    const q = endState(word, p, k, d), e = q.th - goal.th;
    if (Math.hypot(q.x - goal.x, q.y - goal.y) > 1e-6 || Math.abs(e - TAU * Math.round(e / TAU)) > 1e-6) return null;
    return { word, params: p.map((x) => Math.max(0, x)), vf: Math.min(1, Math.max(0, q.v)) };
  }

  // Turn-straight-turn: the first turn angle a is the only free unknown.
  function solveBSB(word, goal, k, d, out) {
    const s1 = sgn(word[0]), s3 = sgn(word[2]), c = k + d;
    const amax = Math.min(MAX_TURN, 1 / c);
    // Data of the last two segments for a given first turn a and last turn b.
    function geom(a, b) {
      const q = turn({ x: 0, y: 0, th: 0, v: 1 }, s1, a, k, d);
      const h = q.th, hf = h + s3 * b, ex = Math.cos(h), ey = Math.sin(h);
      // The last turn displaces the vehicle by v2*A + B, with v2 its entry speed.
      const Ax = s3 * (Math.sin(hf) - Math.sin(h)), Ay = -s3 * (Math.cos(hf) - Math.cos(h));
      const Bx = -s3 * c * b * Math.sin(hf) - c * (Math.cos(hf) - Math.cos(h));
      const By = s3 * c * b * Math.cos(hf) - c * (Math.sin(hf) - Math.sin(h));
      const rx = goal.x - q.x - Bx, ry = goal.y - q.y - By;
      return { v1: q.v, n: ex * ry - ey * rx, m: ex * Ay - ey * Ax, along: ex * rx + ey * ry, eA: ex * Ax + ey * Ay };
    }
    // With e the straight direction, the position condition is r = L e + v2 A.
    // Eliminating L = (v1^2 - v2^2)/(2 k) gives a quadratic in v2. The residual
    // of the cross-track component is evaluated on each of its two branches.
    // Both branches remain bounded at last-turn angles near 2 pi.
    function g(a, n, branch) {
      const b = s3 * (goal.th - s1 * a) + TAU * n, G = geom(a, b);
      const disc = k * k * G.eA * G.eA + G.v1 * G.v1 - 2 * k * G.along;
      const v2 = k * G.eA + branch * Math.sqrt(Math.max(0, disc));
      return { b, L: G.along - v2 * G.eA, f: G.n - G.m * v2 };
    }
    const N = 300, h = amax / N;
    for (let n = -4; n <= 5; n++) {
      for (const branch of [1, -1]) {
        let prev = null;
        for (let i = 0; i <= N; i++) {
          const a = i * h, e = g(a, n, branch);
          const ok = e.b >= -h && e.b <= MAX_TURN + h;
          if (ok && prev && (e.f > 0) !== (prev.f > 0)) {
            let lo = a - h, hi = a;
            for (let j = 0; j < 55; j++) {
              const mid = (lo + hi) / 2;
              if ((g(mid, n, branch).f > 0) !== (prev.f > 0)) hi = mid; else lo = mid;
            }
            const r = g(hi, n, branch), s = check(word, [hi, r.L, r.b], goal, k, d);
            if (s) out.push(s);
          }
          prev = ok ? e : null;
        }
      }
    }
    // A last turn of 0 or 2 pi leaves the straight segment to set the position.
    const a0 = ((s1 * goal.th) % TAU + TAU) % TAU;
    for (let a = a0; a <= amax + TOL; a += TAU) {
      for (let b = 0; b <= MAX_TURN; b += TAU) {
        const s = check(word, [a, geom(a, b).along, b], goal, k, d);
        if (s) out.push(s);
      }
    }
  }

  // Turn-turn-turn: two unknowns (first and middle turn angles), Newton method.
  function solveBBB(word, goal, k, d, out) {
    const s1 = sgn(word[0]), c = k + d, amax = Math.min(MAX_TURN, 1 / c);
    const M = 60, h = amax / M;
    const last = (a, b, n) => s1 * goal.th - a + b + TAU * n;
    function res(a, b, n) {
      const q = endState(word, [a, b, last(a, b, n)], k, d);
      return [q.x - goal.x, q.y - goal.y];
    }
    for (let n = -6; n <= 6; n++) {
      const grid = [];
      for (let i = 0; i <= M; i++) {
        grid.push([]);
        for (let j = 0; j <= M; j++) grid[i].push(res(i * h, j * h, n));
      }
      for (let i = 0; i < M; i++) {
        for (let j = 0; j < M; j++) {
          const cell = [grid[i][j], grid[i + 1][j], grid[i][j + 1], grid[i + 1][j + 1]];
          const crosses = (m) => cell.some((q) => q[m] >= 0) && cell.some((q) => q[m] <= 0);
          const t = last((i + 0.5) * h, (j + 0.5) * h, n);
          if (!crosses(0) || !crosses(1) || t < -2 * h || t > MAX_TURN + 2 * h) continue;
          let a = (i + 0.5) * h, b = (j + 0.5) * h;
          for (let it = 0; it < 25; it++) {
            const F = res(a, b, n);
            if (Math.hypot(F[0], F[1]) < 1e-11) break;
            const Fa = res(a + 1e-7, b, n), Fb = res(a, b + 1e-7, n);
            const J11 = (Fa[0] - F[0]) / 1e-7, J21 = (Fa[1] - F[1]) / 1e-7;
            const J12 = (Fb[0] - F[0]) / 1e-7, J22 = (Fb[1] - F[1]) / 1e-7;
            const det = J11 * J22 - J12 * J21;
            if (!det) break;
            let da = (F[0] * J22 - F[1] * J12) / det, db = (J11 * F[1] - J21 * F[0]) / det;
            const step = Math.hypot(da, db);
            if (step > 0.5) { da *= 0.5 / step; db *= 0.5 / step; }
            a -= da; b -= db;
          }
          const s = check(word, [a, b, last(a, b, n)], goal, k, d);
          if (s && !out.some((o) => o.word === word && Math.abs(o.params[0] - s.params[0]) + Math.abs(o.params[1] - s.params[1]) < 1e-5)) out.push(s);
        }
      }
    }
  }

  // Goal pose expressed in the start frame, in units of R0.
  function relative(start, goal, r) {
    const dx = goal.x - start.x, dy = goal.y - start.y, c = Math.cos(start.th), s = Math.sin(start.th);
    return { x: (c * dx + s * dy) / r, y: (-s * dx + c * dy) / r, th: goal.th - start.th };
  }
  const toWorld = (start, r) => (q) => {
    const c = Math.cos(start.th), s = Math.sin(start.th);
    return { x: start.x + r * (c * q.x - s * q.y), y: start.y + r * (s * q.x + c * q.y), th: start.th + q.th, v: q.v };
  };

  function sample(start, r, word, p, k, d) {
    const map = toWorld(start, r);
    let q = { x: 0, y: 0, th: 0, v: 1 };
    const pts = [map(q)];
    for (let i = 0; i < 3; i++) {
      const n = Math.max(1, Math.ceil(p[i] / 0.04));
      let next = q;
      for (let j = 1; j <= n; j++) {
        const a = p[i] * j / n;
        next = word[i] === 'S' ? straight(q, a, k) : turn(q, sgn(word[i]), a, k, d);
        pts.push(map(next));
      }
      q = next;
    }
    return pts;
  }

  // Best candidate of each word, sorted by decreasing terminal speed.
  // Each entry: {word, cost, vf, params, points}; cost = 1 - vf/v0.
  function solve(start, goal, r, opts) {
    const k = opts && opts.k !== undefined ? opts.k : DEFAULTS.k;
    const d = opts && opts.d !== undefined ? opts.d : DEFAULTS.d;
    const g = relative(start, goal, r), found = [];
    WORDS.forEach((word) => (word[1] === 'S' ? solveBSB : solveBBB)(word, g, k, d, found));
    const best = {};
    found.forEach((s) => { if (!best[s.word] || s.vf > best[s.word].vf) best[s.word] = s; });
    return Object.values(best).sort((a, b) => b.vf - a.vf).map((s) => ({
      word: s.word, cost: 1 - s.vf, vf: s.vf, params: s.params, points: sample(start, r, s.word, s.params, k, d),
    }));
  }

  // Constant-radius Dubins words (radius R0) followed at decaying speed. The
  // turn rate is v/R0, and w = v^2 satisfies dw/ds = -2 (k + d v) on a turn and
  // dw/ds = -2 k on a straight segment. The points end where the speed is zero.
  function followDubins(start, r, word, p, k, d) {
    const map = toWorld(start, r);
    let q = { x: 0, y: 0, th: 0, v: 1 }, w = 1, stopped = false;
    const pts = [map(q)], rest = [];
    let length = 0;
    for (let i = 0; i < 3; i++) {
      length += p[i];
      const n = Math.max(1, Math.ceil(p[i] / 0.02)), ds = p[i] / n, s = word[i] === 'S' ? 0 : sgn(word[i]);
      for (let j = 0; j < n; j++) {
        if (s) {
          const h = q.th + s * ds;
          q = { x: q.x + s * (Math.sin(h) - Math.sin(q.th)), y: q.y - s * (Math.cos(h) - Math.cos(q.th)), th: h };
        } else {
          q = { x: q.x + ds * Math.cos(q.th), y: q.y + ds * Math.sin(q.th), th: q.th };
        }
        const f = (x) => -2 * (k + (s ? d * Math.sqrt(Math.max(0, x)) : 0));
        const a = f(w), b = f(w + ds * a / 2), c = f(w + ds * b / 2), e = f(w + ds * c);
        w += ds * (a + 2 * b + 2 * c + e) / 6;
        if (w <= 0 && !stopped) { stopped = true; rest.push(pts[pts.length - 1]); }
        q.v = Math.sqrt(Math.max(0, w));
        (stopped ? rest : pts).push(map(q));
      }
    }
    return { word, length, feasible: !stopped, vf: Math.sqrt(Math.max(0, w)), points: pts, rest };
  }

  // Shortest Dubins path of radius R0, followed at decaying speed.
  // Requires DubinsCore (dubins-core.js).
  function reference(start, goal, r, opts) {
    const k = opts.k, d = opts.d, g = relative(start, goal, r), core = DubinsCore;
    const th = Math.atan2(g.y, g.x);
    const c = core.candidates(core.mod2pi(-th), core.mod2pi(g.th - th), Math.hypot(g.x, g.y));
    const all = Object.entries(c).map(([word, tpq]) => followDubins(start, r, word, tpq, k, d));
    return all.sort((a, b) => a.length - b.length)[0];
  }

  return { WORDS, DEFAULTS, solve, reference, followDubins, endState, turn, straight };
})();

window.Planners.decaying = {
  label: 'Decaying-speed Dubins',
  bestLabel: 'least speed lost',
  // r is the initial turn radius v0/u_max. The wind argument is not used.
  solutions(start, goal, r) {
    return window.DecayingSpeed.solve(start, goal, r)
      .map((s) => ({ word: s.word, cost: s.cost, points: s.points.map((q) => ({ x: q.x, y: q.y, th: q.th })) }));
  },
};
