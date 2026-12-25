// Shortest Dubins path to a circle that moves on a straight line, with the
// final heading free. No DOM access. Needs dubins-core.js.
//
// Problem: S. G. Manyam, D. W. Casbeer, A. Von Moll, and I. Weintraub,
// "Shortest Dubins path to a moving circle with free final heading," American
// Control Conference, 2025. Written for dubinspaths.com.

const MovingCircle = (() => {
  const TAU = 2 * Math.PI, SNAP = 1e-7, GRID = 72, ITERATIONS = 40;
  const wrap = (a) => { const b = ((a % TAU) + TAU) % TAU; return b > TAU - SNAP ? 0 : b; };
  const turnCenter = (p, s, r) => ({ x: p.x - s * r * Math.sin(p.th), y: p.y + s * r * Math.cos(p.th) });

  // Pose after turning through the angle a. s: +1 left, -1 right.
  function turn(p, s, a, r) {
    const o = turnCenter(p, s, r), th = p.th + s * a;
    return { x: o.x + s * r * Math.sin(th), y: o.y - s * r * Math.cos(th), th };
  }

  // Smallest turn angle at which the arc meets the circle, or Infinity.
  function arcHit(p, s, c, R, r) {
    const o = turnCenter(p, s, r), dx = c.x - o.x, dy = c.y - o.y, d = Math.hypot(dx, dy);
    if (d < 1e-12) return Math.abs(r - R) < 1e-9 ? 0 : Infinity;
    const q = (r * r + d * d - R * R) / (2 * r * d);
    if (Math.abs(q) > 1 + 1e-12) return Infinity;
    const mid = Math.atan2(dy, dx), half = Math.acos(Math.max(-1, Math.min(1, q)));
    const at = (b) => wrap(s * (b - p.th + s * Math.PI / 2));
    return Math.min(at(mid + half), at(mid - half));
  }

  // Arc followed by a straight segment along a radius of the circle, either
  // toward the center (from outside) or away from it (from inside).
  function radial(p, s, c, R, r) {
    const o = turnCenter(p, s, r), dx = c.x - o.x, dy = c.y - o.y, d = Math.hypot(dx, dy);
    if (d < r) return [];
    const T = Math.sqrt(d * d - r * r), mid = Math.atan2(dy, dx), out = [];
    if (T >= R) out.push({ a: wrap(s * (mid + Math.atan2(s * r, T) - p.th)), line: T - R });
    if (T <= R) out.push({ a: wrap(s * (mid - Math.atan2(-s * r, -T) - p.th)), line: R - T });
    return out;
  }

  // Two arcs of opposite direction. The first angle is found numerically.
  function twoArcs(p, s, c, R, r) {
    const f = (a) => a + arcHit(turn(p, s, a, r), -s, c, R, r);
    const step = TAU / GRID, values = Array.from({ length: GRID }, (_, i) => f(i * step));
    let best = null;
    const keep = (a) => { const v = f(a); if (v < Infinity && (!best || v < best.v)) best = { a, v }; };
    const g = (Math.sqrt(5) - 1) / 2;
    for (let i = 0; i < GRID; i++) {
      const v = values[i];
      if (v === Infinity || v > values[(i + GRID - 1) % GRID] || v > values[(i + 1) % GRID]) continue;
      keep(i * step);
      let lo = Math.max(0, (i - 1) * step), hi = (i + 1) * step;
      let x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = f(x1), f2 = f(x2);
      for (let k = 0; k < ITERATIONS; k++) {
        if (f1 <= f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - g * (hi - lo); f1 = f(x1); }
        else { lo = x1; x1 = x2; f1 = f2; x2 = lo + g * (hi - lo); f2 = f(x2); }
      }
      keep(f1 <= f2 ? x1 : x2);
    }
    return best;
  }

  // Shortest path from p to the circle of center c and radius R:
  // {word, length, a, b, line}, with turn angles a, b and straight length line.
  function shortest(p, c, R, r) {
    if (Math.abs(Math.hypot(p.x - c.x, p.y - c.y) - R) < 1e-9) return { word: '', length: 0, a: 0, b: 0, line: 0 };
    let best = null;
    const keep = (word, a, b, line) => {
      const length = r * (a + b) + line;
      if (length < (best ? best.length - 1e-9 : Infinity)) best = { word, length, a, b, line };
    };
    for (const s of [1, -1]) {
      const name = s > 0 ? 'L' : 'R', a = arcHit(p, s, c, R, r);
      if (a < Infinity) keep(name, a, 0, 0);
      for (const q of radial(p, s, c, R, r)) keep(q.line > SNAP ? (q.a > SNAP ? name + 'S' : 'S') : name, q.a, 0, q.line);
    }
    for (const s of [1, -1]) {
      const two = twoArcs(p, s, c, R, r);
      if (!two) continue;
      const b = arcHit(turn(p, s, two.a, r), -s, c, R, r);
      keep(s > 0 ? 'LR' : 'RL', two.a, b, 0);
    }
    return best;
  }

  const center = (m, t) => ({ x: m.x + m.v * t * Math.cos(m.course), y: m.y + m.v * t * Math.sin(m.course) });

  // Earliest time t at which the shortest path to the circle at time t has
  // length t. m: {x, y, v, course, R}. swept is true if the circle passes over
  // the start before t, and jump is true if the lengths do not agree at t.
  function solve(start, m, r, tMax = 80, step = 0.05) {
    const gap = (t) => shortest(start, center(m, t), m.R, r).length - t;
    let hi = null, lo = 0;
    if (gap(0) <= 0) hi = 0;
    else {
      for (let i = 1; i * step <= tMax; i++) {
        const t = i * step;
        if (gap(t) <= 0) { hi = t; break; }
        lo = t;
      }
    }
    if (hi === null) return null;
    for (let i = 0; i < 40 && hi > 0; i++) {
      const mid = (lo + hi) / 2;
      if (gap(mid) > 0) lo = mid; else hi = mid;
    }
    const end = center(m, hi), path = shortest(start, end, m.R, r);
    const ux = end.x - m.x, uy = end.y - m.y, uu = ux * ux + uy * uy;
    const u = uu ? Math.max(0, Math.min(1, ((start.x - m.x) * ux + (start.y - m.y) * uy) / uu)) : 0;
    const near = Math.hypot(start.x - m.x - u * ux, start.y - m.y - u * uy);
    const far = Math.max(Math.hypot(start.x - m.x, start.y - m.y), Math.hypot(start.x - end.x, start.y - end.y));
    return { t: hi, center: end, path, swept: near <= m.R && m.R <= far, jump: Math.abs(path.length - hi) > 1e-3 };
  }

  // Polyline of a path returned by shortest().
  function sample(p, path, r, step = 0.05) {
    const pts = [{ x: p.x, y: p.y, th: p.th }];
    let q = pts[0];
    const first = path.word[0] === 'R' ? -1 : 1;
    const arc = (s, a) => {
      const n = Math.ceil(a * r / step), from = q;
      for (let i = 1; i <= n; i++) pts.push(turn(from, s, a * i / n, r));
      q = pts[pts.length - 1];
    };
    if (path.a > 0) arc(first, path.a);
    if (path.b > 0) arc(-first, path.b);
    if (path.line > 0) {
      const n = Math.ceil(path.line / step), from = q;
      for (let i = 1; i <= n; i++) {
        const d = path.line * i / n;
        pts.push({ x: from.x + d * Math.cos(from.th), y: from.y + d * Math.sin(from.th), th: from.th });
      }
    }
    return pts;
  }

  return { turn, arcHit, shortest, center, solve, sample };
})();
