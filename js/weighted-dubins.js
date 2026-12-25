// Weighted Markov-Dubins problem: unit speed, left turning radius rl, right
// turning radius rr, cost = length + mul * (left turn angle) + mur * (right
// turn angle). No DOM access.
//
// The candidate path types follow D. P. Kumar, S. Darbha, S. G. Manyam, and
// D. Casbeer, "The weighted Markov-Dubins problem", IEEE Robotics and
// Automation Letters, 2023, doi:10.1109/LRA.2023.3239316. This is a port of
// code/weighted_dubins.py and is not the code of the authors.

const WeightedDubins = (() => {
  const TAU = 2 * Math.PI, EPS = 1e-7, GRID = 1500;
  const SIGN = { L: 1, R: -1 };
  const mod2pi = (a) => { a = ((a % TAU) + TAU) % TAU; return a > TAU - EPS ? 0 : a; };

  // Move along one segment [kind, value]: an angle for L, R, a length for S.
  function advance(p, kind, v, rl, rr) {
    if (kind === 'S') return { x: p.x + v * Math.cos(p.th), y: p.y + v * Math.sin(p.th), th: p.th };
    const sg = SIGN[kind], r = kind === 'L' ? rl : rr, end = p.th + sg * v;
    return {
      x: p.x + sg * r * (Math.sin(end) - Math.sin(p.th)),
      y: p.y - sg * r * (Math.cos(end) - Math.cos(p.th)), th: end,
    };
  }
  const follow = (p, segs, rl, rr) => segs.reduce((q, s) => advance(q, s[0], s[1], rl, rr), p);

  function center(p, turn, rl, rr) {
    const k = SIGN[turn] * (turn === 'L' ? rl : rr);
    return { x: p.x - k * Math.sin(p.th), y: p.y + k * Math.cos(p.th) };
  }

  // CSC types. Zero lengths give the C, S, CC, CS and SC types.
  function csc(p0, p1, rl, rr, out) {
    for (const a of 'LR') for (const b of 'LR') {
      const c0 = center(p0, a, rl, rr), c1 = center(p1, b, rl, rr);
      const dx = c1.x - c0.x, dy = c1.y - c0.y;
      const k = SIGN[b] * (b === 'L' ? rl : rr) - SIGN[a] * (a === 'L' ? rl : rr);
      const d2 = dx * dx + dy * dy;
      if (d2 - k * k < -1e-9) continue;
      const len = Math.sqrt(Math.max(d2 - k * k, 0));
      const h = d2 < 1e-18 ? p0.th : Math.atan2(dy, dx) - Math.atan2(k, len);
      out.push([[a, mod2pi(SIGN[a] * (h - p0.th))], ['S', len], [b, mod2pi(SIGN[b] * (p1.th - h))]]);
    }
  }

  function scs(p0, p1, rl, rr, out) {
    const det = Math.sin(p1.th - p0.th);
    if (Math.abs(det) < 1e-9) return;  // covered by the CS and SC types
    for (const c of 'LR') {
      const angle = mod2pi(SIGN[c] * (p1.th - p0.th));
      const arc = advance({ x: 0, y: 0, th: p0.th }, c, angle, rl, rr);
      const dx = p1.x - p0.x - arc.x, dy = p1.y - p0.y - arc.y;
      const s0 = (dx * Math.sin(p1.th) - dy * Math.cos(p1.th)) / det;
      const s1 = (dy * Math.cos(p0.th) - dx * Math.sin(p0.th)) / det;
      if (s0 > -EPS && s1 > -EPS) out.push([['S', Math.max(s0, 0)], [c, angle], ['S', Math.max(s1, 0)]]);
    }
  }

  // Roots of f on (0, pi/2), including tangential roots.
  const TS = [1e-7, 1e-5, 1e-4];
  for (let i = 1; i < GRID; i++) TS.push(Math.PI / 2 * i / GRID);
  TS.push(Math.PI / 2 - 1e-5, Math.PI / 2 - 1e-9);

  function roots(f) {
    const v = TS.map(f), found = [];
    for (let i = 0; i < TS.length - 1; i++) {
      if (v[i] === 0 || v[i] * v[i + 1] < 0) {
        let lo = TS[i], hi = TS[i + 1], flo = v[i];
        for (let j = 0; j < 60; j++) {
          const mid = (lo + hi) / 2, fm = f(mid);
          if (fm * flo > 0) { lo = mid; flo = fm; } else hi = mid;
        }
        found.push((lo + hi) / 2);
      }
    }
    for (let i = 1; i < TS.length - 1; i++) {
      const same = v[i - 1] * v[i] > 0 && v[i] * v[i + 1] > 0;
      if (same && Math.abs(v[i]) < Math.abs(v[i - 1]) && Math.abs(v[i]) <= Math.abs(v[i + 1]) && Math.abs(v[i]) < 1e-2) {
        let lo = TS[i - 1], hi = TS[i + 1];
        for (let j = 0; j < 70; j++) {
          const m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3;
          if (Math.abs(f(m1)) < Math.abs(f(m2))) hi = m2; else lo = m1;
        }
        if (Math.abs(f(lo)) < 1e-8) found.push(lo);
      }
    }
    return found;
  }

  // Four- and five-segment types. theta = acos(1/lambda) in the paper. A
  // middle turn has the angle 2 pi - 2 theta and a straight segment between a
  // left and a right turn has the length (mul + mur) / tan(theta).
  function long(p0, p1, rl, rr, mul, mur, out) {
    const mu = mul + mur;
    const shape = (t) => [mu / Math.tan(t), TAU - 2 * t];
    for (const [a, b] of [['L', 'R'], ['R', 'L']]) {
      // A S B S
      const first = (t) => {
        const [ls, full] = shape(t);
        const segs = [[a, mod2pi(SIGN[a] * (p1.th - p0.th) + full)], ['S', ls], [b, full]];
        const q = follow(p0, segs, rl, rr), dx = p1.x - q.x, dy = p1.y - q.y;
        return [segs, Math.cos(p1.th) * dy - Math.sin(p1.th) * dx, dx * Math.cos(p1.th) + dy * Math.sin(p1.th)];
      };
      for (const t of roots((u) => first(u)[1])) {
        const [segs, , s] = first(t);
        if (s > -EPS) out.push([...segs, ['S', Math.max(s, 0)]]);
      }

      // S A S B
      const last = (t) => {
        const [ls, full] = shape(t);
        const segs = [[a, full], ['S', ls], [b, mod2pi(SIGN[a] * (p0.th - p1.th) + full)]];
        const q = follow(p0, segs, rl, rr), dx = p1.x - q.x, dy = p1.y - q.y;
        return [segs, Math.cos(p0.th) * dy - Math.sin(p0.th) * dx, dx * Math.cos(p0.th) + dy * Math.sin(p0.th)];
      };
      for (const t of roots((u) => last(u)[1])) {
        const [segs, , s] = last(t);
        if (s > -EPS) out.push([['S', Math.max(s, 0)], ...segs]);
      }

      // A S B S A: the distance between the two outer circle centers depends
      // on theta only.
      const c0 = center(p0, a, rl, rr), c1 = center(p1, a, rl, rr);
      const gap = Math.hypot(c1.x - c0.x, c1.y - c0.y);
      const between = (t) => {
        const [ls, full] = shape(t);
        const start = { x: 0, y: 0, th: 0 };
        const end = follow(start, [['S', ls], [b, full], ['S', ls]], rl, rr);
        const u = center(start, a, rl, rr), w = center(end, a, rl, rr);
        return [w.x - u.x, w.y - u.y, ls, full];
      };
      for (const t of roots((u) => { const v = between(u); return Math.hypot(v[0], v[1]) - gap; })) {
        const [vx, vy, ls, full] = between(t);
        const h = Math.atan2(c1.y - c0.y, c1.x - c0.x) - Math.atan2(vy, vx);
        out.push([[a, mod2pi(SIGN[a] * (h - p0.th))], ['S', ls], [b, full],
          ['S', ls], [a, mod2pi(SIGN[a] * (p1.th - h) + full)]]);
      }
    }
  }

  // p0, p1: {x, y, th}. Returns {cost, length, word, segs} or null.
  function solve(p0, p1, rl = 1, rr = 1, mul = 0, mur = 0) {
    const all = [];
    csc(p0, p1, rl, rr, all);
    scs(p0, p1, rl, rr, all);
    long(p0, p1, rl, rr, mul, mur, all);
    let best = null;
    for (const cand of all) {
      const q = follow(p0, cand, rl, rr);
      const turn = (((q.th - p1.th + Math.PI) % TAU) + TAU) % TAU - Math.PI;
      if (Math.hypot(q.x - p1.x, q.y - p1.y) > 1e-6 || Math.abs(turn) > 1e-6) continue;
      const segs = cand.filter((s) => s[1] > EPS);
      let cost = 0, length = 0;
      for (const [k, v] of segs) {
        const r = k === 'L' ? rl : k === 'R' ? rr : 1;
        length += r * v;
        cost += (r + (k === 'L' ? mul : k === 'R' ? mur : 0)) * v;
      }
      if (!best || cost < best.cost) best = { cost, length, word: segs.map((s) => s[0]).join(''), segs };
    }
    return best;
  }

  return { advance, follow, solve };
})();
