// Cooperative timing of several Dubins vehicles (no DOM). JavaScript version
// of this site's code/cooperative_timing.py, which lists the sources of each
// method. No code from DubinsFleetPlanner (GPL-3.0) is used.
// Requires DubinsCore (js/dubins-core.js). Poses are {x, y, th}, a path is
// a list of segments [kind, length, radius], and speeds lie in [vmin, 1].

const CoopTiming = (() => {
  const Core = typeof DubinsCore !== 'undefined' ? DubinsCore : require('./dubins-core.js');
  const TWO_PI = 2 * Math.PI;
  const SIGN = { L: 1, S: 0, R: -1 };
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  const mod2pi = (a) => ((a % TWO_PI) + TWO_PI) % TWO_PI;

  // angle in [0, 2 pi), with values within round-off of 2 pi set to 0
  const wrap = (a) => { const w = mod2pi(a); return w > TWO_PI - 1e-9 ? 0 : w; };
  const pathLength = (segs) => segs.reduce((s, q) => s + q[1], 0);

  function advance(p, [kind, length, rho]) {
    const s = SIGN[kind];
    if (s === 0) return { x: p.x + length * Math.cos(p.th), y: p.y + length * Math.sin(p.th), th: p.th };
    const th = p.th + s * length / rho;
    return {
      x: p.x + s * rho * (Math.sin(th) - Math.sin(p.th)),
      y: p.y - s * rho * (Math.cos(th) - Math.cos(p.th)),
      th,
    };
  }

  const endPose = (p0, segs) => segs.reduce(advance, p0);

  // pose after traveling a distance s along the path
  function poseAt(p0, segs, s) {
    for (const [kind, length, rho] of segs) {
      if (s <= length) return advance(p0, [kind, Math.max(0, s), rho]);
      p0 = advance(p0, [kind, length, rho]);
      s -= length;
    }
    return p0;
  }

  function dubinsWords(p0, p1, rho) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, th = Math.atan2(dy, dx);
    const cands = Core.candidates(mod2pi(p0.th - th), mod2pi(p1.th - th), Math.hypot(dx, dy) / rho);
    const out = {};
    for (const word of Object.keys(cands)) {
      out[word] = cands[word].map((v, i) => [word[i], (word[i] === 'S' ? v : wrap(v)) * rho, rho]);
    }
    return out;
  }

  function shortest(p0, p1, r) {
    let best = null;
    for (const [word, segs] of Object.entries(dubinsWords(p0, p1, r))) {
      const length = pathLength(segs);
      if (!best || length < best.length) best = { word, segs, length };
    }
    return best;
  }

  // center of the turning circle (sigma = +1 left, -1 right)
  const center = (p, sigma, r) => ({ x: p.x - sigma * r * Math.sin(p.th), y: p.y + sigma * r * Math.cos(p.th) });

  // CCC path with a middle arc shorter than pi, or null
  function shortCCC(p0, p1, r, sigma) {
    const c1 = center(p0, sigma, r), c2 = center(p1, sigma, r);
    const vx = c2.x - c1.x, vy = c2.y - c1.y, d = Math.hypot(vx, vy);
    if (d > 4 * r || d < 1e-12) return null;
    const h = Math.sqrt(Math.max(0, 4 * r * r - d * d / 4));
    let best = null;
    for (const side of [1, -1]) {
      const cm = { x: (c1.x + c2.x) / 2 - side * h * vy / d, y: (c1.y + c2.y) / 2 + side * h * vx / d };
      const h1 = Math.atan2(cm.y - c1.y, cm.x - c1.x) + sigma * Math.PI / 2;
      const h2 = Math.atan2(c2.y - cm.y, c2.x - cm.x) - sigma * Math.PI / 2;
      const arcs = [wrap(sigma * (h1 - p0.th)), wrap(-sigma * (h2 - h1)), wrap(sigma * (p1.th - h2))];
      if (arcs[1] > Math.PI) continue;
      const [o, i] = sigma > 0 ? ['L', 'R'] : ['R', 'L'];
      const segs = [[o, arcs[0] * r, r], [i, arcs[1] * r, r], [o, arcs[2] * r, r]];
      if (!best || pathLength(segs) < pathLength(best)) best = segs;
    }
    return best;
  }

  // two distances along the path with opposite headings, or null
  function spanPoints(segs) {
    let th = 0, s = 0;
    const knots = [[0, 0]];                       // [distance, heading change]
    for (const [kind, length, rho] of segs) {
      s += length;
      th += SIGN[kind] * length / rho;
      knots.push([s, th]);
    }
    let lo = knots[0], hi = knots[0];
    for (const k of knots) { if (k[1] < lo[1]) lo = k; if (k[1] > hi[1]) hi = k; }
    if (hi[1] - lo[1] < Math.PI - 1e-9) return null;
    const [a, b] = lo[0] < hi[0] ? [lo, hi] : [hi, lo];
    const target = a[1] + Math.sign(b[1] - a[1]) * Math.min(Math.PI, Math.abs(b[1] - a[1]));
    for (let i = 1; i < knots.length; i++) {
      const [s0, t0] = knots[i - 1], [s1, t1] = knots[i];
      if (s1 <= a[0] || t1 === t0) continue;
      const u = (target - t0) / (t1 - t0);
      if (u >= -1e-9 && u <= 1 + 1e-9) return [a[0], s0 + Math.min(1, Math.max(0, u)) * (s1 - s0)];
    }
    return null;
  }

  const TIE = 1e-6;      // word lengths closer than this are treated as equal
  const turnDiff = (a) => a - TWO_PI * Math.round(a / TWO_PI);
  const samePose = (p0, p1) => Math.hypot(p1.x - p0.x, p1.y - p0.y) < 1e-9 && Math.abs(turnDiff(p1.th - p0.th)) < 1e-9;

  // Dubins words, including the degenerate cases. The general formulas are
  // ill-conditioned if a turning circle of the goal coincides with the circle
  // of the same direction at the start (one arc) or touches the circle of the
  // opposite direction (two arcs). These two words are set from the geometry.
  function wordsAll(p0, p1, r) {
    const words = dubinsWords(p0, p1, r);
    for (const [s, turn, other] of [[1, 'L', 'R'], [-1, 'R', 'L']]) {
      const c1 = center(p0, s, r), same = center(p1, s, r), opp = center(p1, -s, r);
      if (Math.hypot(same.x - c1.x, same.y - c1.y) < 1e-9 * r) {
        const angle = mod2pi(s * (p1.th - p0.th));
        words[turn + 'S' + turn] = [[turn, angle * r, r], ['S', 0, r], [turn, 0, r]];
      }
      if (Math.abs(Math.hypot(opp.x - c1.x, opp.y - c1.y) - 2 * r) < 1e-9 * r) {
        // heading at the point where the two circles touch
        const h = Math.atan2(opp.y - c1.y, opp.x - c1.x) + s * Math.PI / 2;
        const [a, b] = [mod2pi(s * (h - p0.th)), mod2pi(-s * (p1.th - h))].map((v) => (v > TWO_PI - TIE ? 0 : v));
        words[turn + 'S' + other] = [[turn, a * r, r], ['S', 0, r], [other, b * r, r]];
      }
    }
    return words;
  }

  // {lm, word, reason, l1, l2}. reason is "gap" if lengths in (l1, l2) are
  // missing. Otherwise l1 and l2 are null and reason names the condition of
  // Theorem 1 (Chen, Wang, and Shi) that applies.
  function classify(p0, p1, r) {
    if (samePose(p0, p1)) return { lm: 0, word: '', reason: 'gap', l1: 0, l2: TWO_PI * r };
    const words = wordsAll(p0, p1, r);
    let word = '', lm = Infinity;
    for (const [w, segs] of Object.entries(words)) {
      if (pathLength(segs) < lm) { word = w; lm = pathLength(segs); }
    }
    const every = (reason) => ({ lm, word, reason, l1: null, l2: null });

    // Several words can have the shortest length. Each of them is tested.
    for (const [name, segs] of Object.entries(words)) {
      if (pathLength(segs) > lm + TIE) continue;
      const a = segs[0][1], m = segs[1][1], b = segs[2][1];
      if (Math.max(a, b) >= Math.PI * r - 1e-9) return every('turn');
      if (name[1] !== 'S' && m >= Math.PI * r - 1e-9) return every('ccc');
      if (name[1] === 'S' && m >= 4 * r - 1e-9) return every('straight');
    }
    for (const s of [1, -1]) {
      const c1 = center(p0, s, r), c2 = center(p1, s, r);
      if (Math.hypot(c2.x - c1.x, c2.y - c1.y) >= 4 * r - 1e-9) return every('circles');
    }

    const l1 = Math.max(...[1, -1].map((s) => shortCCC(p0, p1, r, s)).filter(Boolean).map(pathLength));
    const longer = Object.values(words).map(pathLength).filter((v) => v > lm + TIE);
    const l2 = Math.min(lm + TWO_PI * r, ...longer);
    if (l2 <= l1 + 1e-9) return every('order');
    return { lm, word, reason: 'gap', l1, l2 };
  }

  // Lengths in [lm, l1] or [l2, inf) are reachable (Chen, Wang, and Shi,
  // Theorem 1). l1 and l2 are null when every length >= lm is reachable.
  function reachableLengths(p0, p1, r) {
    const { lm, l1, l2 } = classify(p0, p1, r);
    return { lm, l1, l2 };
  }

  // insert the segments `add` at distance `at` along the path
  function insert(segs, at, add) {
    const out = [];
    let s = 0, done = false;
    for (const [kind, length, rho] of segs) {
      if (!done && at <= s + length + 1e-12) {
        const cut = Math.min(length, Math.max(0, at - s));
        out.push([kind, cut, rho], ...add, [kind, length - cut, rho]);
        done = true;
      } else out.push([kind, length, rho]);
      s += length;
    }
    return out;
  }

  // equal straight segments at two points with opposite headings (Lemma 1)
  function stretchParallel(segs, target) {
    const pts = spanPoints(segs), len = pathLength(segs);
    if (!pts || len > target + 1e-9) return null;
    const h = Math.max(0, target - len) / 2;
    // later point first, so the earlier distance is unchanged
    return insert(insert(segs, pts[1], [['S', h, 1]]), pts[0], [['S', h, 1]]);
  }

  // bend a straight segment of length >= 4r into a bump (Lemma 2)
  function stretchStraight(segs, r, target) {
    const extra = target - pathLength(segs);
    const i = segs.findIndex((q) => q[0] === 'S' && q[1] >= 4 * r);
    if (i < 0 || extra < 0) return null;
    const length = segs[i][1], full = (TWO_PI - 4) * r;
    let a, h;
    if (extra <= full) {
      let lo = 0, hi = Math.PI / 2;
      for (let k = 0; k < 60; k++) {
        a = (lo + hi) / 2;
        if (4 * r * (a - Math.sin(a)) < extra) lo = a; else hi = a;
      }
      a = hi; h = 0;
    } else { a = Math.PI / 2; h = (extra - full) / 2; }
    const bump = [['L', a * r, r], ['S', h, 1], ['R', 2 * a * r, r], ['S', h, 1],
      ['L', a * r, r], ['S', length - 4 * r * Math.sin(a), 1]];
    return [...segs.slice(0, i), ...bump, ...segs.slice(i + 1)];
  }

  // sigma-arc, straight, opposite arc on a circle at cm, straight, sigma-arc
  function viaCircle(p0, p1, r, sigma, cm) {
    const c1 = center(p0, sigma, r), c2 = center(p1, sigma, r);
    const legs = [];
    for (const [ca, cb, sa] of [[c1, cm, sigma], [cm, c2, -sigma]]) {
      const vx = cb.x - ca.x, vy = cb.y - ca.y, d2 = vx * vx + vy * vy - 4 * r * r;
      if (d2 < -1e-9) return null;
      const d = d2 > 1e-12 * r * r ? Math.sqrt(d2) : 0;
      legs.push([Math.atan2(vy, vx) + sa * Math.atan2(2 * r, d), d]);
    }
    const [[h1, d1], [h2, d2]] = legs;
    const [o, i] = sigma > 0 ? ['L', 'R'] : ['R', 'L'];
    return [[o, wrap(sigma * (h1 - p0.th)) * r, r], ['S', d1, 1],
      [i, wrap(-sigma * (h2 - h1)) * r, r], ['S', d2, 1],
      [o, wrap(sigma * (p1.th - h2)) * r, r]];
  }

  // Smallest t in [lo, hi] with res(t) = 0 (res may be null or jump).
  function firstRoot(res, lo, hi, n, tol) {
    const bisect = (a, fa, b) => {
      for (let i = 0; i < 50; i++) {
        const m = (a + b) / 2, fm = res(m);
        if (fm === null || (fm > 0) !== (fa > 0)) b = m; else a = m;
      }
      const fb = res(b);
      return fb !== null && Math.abs(fb) < tol ? b : null;
    };
    let prevT = lo, prev = res(lo);
    if (prev !== null && Math.abs(prev) < 1e-7) return lo;
    for (let k = 1; k <= n; k++) {
      const t = lo + (hi - lo) * k / n, f = res(t);
      if (f !== null && Math.abs(f) < 1e-7) return t;
      let a = prevT, fa = prev, b = t, fb = f;
      if ((fa === null) !== (fb === null)) {
        // only one end is defined, so locate the edge of the domain
        let good = fb === null ? a : b, bad = fb === null ? b : a;
        for (let i = 0; i < 50; i++) {
          const m = (good + bad) / 2;
          if (res(m) === null) bad = m; else good = m;
        }
        const fg = res(good);
        if (Math.abs(fg) < 1e-7) return good;
        if (fb === null) { b = good; fb = fg; } else { a = good; fa = fg; }
      }
      if (fa !== null && fb !== null && (fa > 0) !== (fb > 0)) {
        const root = bisect(a, fa, b);
        if (root !== null) return root;
      }
      prevT = t; prev = f;
    }
    return null;
  }

  // move a turning circle into the path until the length is `target`
  function stretchCircle(p0, p1, r, target) {
    for (const sigma of [-1, 1]) {
      const c1 = center(p0, sigma, r), c2 = center(p1, sigma, r);
      const mx = (c1.x + c2.x) / 2, my = (c1.y + c2.y) / 2;
      const d = Math.hypot(c2.x - c1.x, c2.y - c1.y);
      const nx = d > 1e-9 ? (c1.y - c2.y) / d : 0, ny = d > 1e-9 ? (c2.x - c1.x) / d : 1;
      const h = Math.sqrt(Math.max(0, 4 * r * r - d * d / 4)), reach = 2 * r + target;
      const bisector = (y) => ({ x: mx + y * nx, y: my + y * ny });
      const around = (c) => (a) => ({ x: c.x + 2 * r * Math.cos(a), y: c.y + 2 * r * Math.sin(a) });
      const curves = [[-reach, -h, bisector], [h, reach, bisector], [0, TWO_PI, around(c2)], [0, TWO_PI, around(c1)]];
      for (const [lo, hi, curve] of curves) {
        const res = (t) => {
          const q = viaCircle(p0, p1, r, sigma, curve(t));
          return q ? pathLength(q) - target : null;
        };
        const t = firstRoot(res, lo, hi, 240, 1e-7);
        if (t !== null) return viaCircle(p0, p1, r, sigma, curve(t));
      }
    }
    return null;
  }

  // an extra arc at one end, followed or preceded by a Dubins word
  function stretchFirstTurn(p0, p1, r, target) {
    for (const turn of ['L', 'R']) {
      for (const atStart of [true, false]) {
        for (const word of [...WORDS, 1, -1]) {     // +-1: CCC with a short middle arc
          const build = (a) => {
            const extra = [turn, a * r, r];
            const s = atStart ? advance(p0, extra) : p0;
            const g = atStart ? p1 : advance(p1, [turn, -a * r, r]);
            const q = typeof word === 'string' ? dubinsWords(s, g, r)[word] : shortCCC(s, g, r, word);
            if (!q) return null;
            return atStart ? [extra, ...q] : [...q, extra];
          };
          const res = (a) => { const q = build(a); return q ? pathLength(q) - target : null; };
          const a = firstRoot(res, 0, TWO_PI, 180, 1e-6);
          if (a !== null) return build(a);
        }
      }
    }
    return null;
  }

  function elongateExact(p0, p1, r, target) {
    if (samePose(p0, p1)) {                  // one circle of circumference `target`
      if (target < 1e-9) return [];
      return target >= TWO_PI * r - 1e-9 ? [['L', target, target / TWO_PI]] : null;
    }
    const base = shortest(p0, p1, r);
    if (target < base.length - 1e-9) return null;
    if (target < base.length + 1e-9) return base.segs;
    const bases = [...Object.values(dubinsWords(p0, p1, r)), shortCCC(p0, p1, r, 1), shortCCC(p0, p1, r, -1)]
      .filter(Boolean).sort((a, b) => pathLength(a) - pathLength(b));
    for (const q of bases) { const out = stretchParallel(q, target); if (out) return out; }
    for (const q of bases) { const out = stretchStraight(q, r, target); if (out) return out; }
    for (const build of [stretchCircle, stretchFirstTurn, elongateRadius, elongateStraight]) {
      const out = build(p0, p1, r, target);
      if (out) return out;
    }
    // one full turn at the start, then lengthen as above
    return stretchParallel([['L', TWO_PI * r, r], ...base.segs], target);
  }

  // increase the turning radius until the length is `target`
  function elongateRadius(p0, p1, r, target) {
    const base = shortest(p0, p1, r);
    if (target < base.length - 1e-9) return null;
    if (target < base.length + 1e-9) return base.segs;
    let best = null;
    for (const word of WORDS) {
      const res = (u) => {
        const q = dubinsWords(p0, p1, r * Math.exp(u))[word];
        return q ? pathLength(q) - target : null;
      };
      const u = firstRoot(res, 0, Math.log(Math.max(2, target / r)), 160, 1e-6);
      if (u !== null && (!best || u < best.u)) best = { u, segs: dubinsWords(p0, p1, r * Math.exp(u))[word] };
    }
    return best ? best.segs : null;
  }

  // add straight segments before and/or after the Dubins path
  function elongateStraight(p0, p1, r, target) {
    const base = shortest(p0, p1, r);
    if (target < base.length - 1e-9) return null;
    if (target < base.length + 1e-9) return base.segs;
    let best = null;
    for (const share of [1, 0, 0.5]) {            // fraction placed at the start
      for (const word of WORDS) {
        const build = (l) => {
          const a = l * share, b = l * (1 - share);
          const s = advance(p0, ['S', a, 1]);
          const g = { x: p1.x - b * Math.cos(p1.th), y: p1.y - b * Math.sin(p1.th), th: p1.th };
          const q = dubinsWords(s, g, r)[word];
          return q ? [['S', a, 1], ...q, ['S', b, 1]] : null;
        };
        const res = (l) => { const q = build(l); return q ? pathLength(q) - target : null; };
        const l = firstRoot(res, 0, target, 120, 1e-6);
        if (l !== null && (!best || l < best.l)) best = { l, segs: build(l) };
      }
    }
    return best ? best.segs : null;
  }

  const ELONGATE = { exact: elongateExact, radius: elongateRadius, straight: elongateStraight };

  // path for one vehicle that takes time T at a speed in [vmin, 1]
  function fit(v, r, vmin, T, method, info) {
    let target = Math.max(info.lm, vmin * T);
    if (target > T + 1e-9) return null;
    if (method === 'exact') {
      if (info.l1 !== null && target > info.l1 + 1e-9 && target < info.l2 - 1e-9) target = info.l2;
      if (target > T + 1e-9) return null;
      return elongateExact(v.start, v.goal, r, target);
    }
    for (let k = 0; k < 5; k++) {                 // try longer paths (higher speeds)
      const q = ELONGATE[method](v.start, v.goal, r, target + (T - target) * k / 4);
      if (q) return q;
    }
    return null;
  }

  // Common arrival time and one {segs, speed, length} per vehicle, or null.
  function plan(vehicles, r, vmin = 1, method = 'exact') {
    const info = vehicles.map((v) => reachableLengths(v.start, v.goal, r));
    const first = Math.max(...info.map((i) => i.lm));
    const order = vehicles.map((_, i) => i);
    const attempt = (T) => {
      const paths = [];
      for (let k = 0; k < order.length; k++) {
        const i = order[k];
        const segs = fit(vehicles[i], r, vmin, T, method, info[i]);
        if (!segs) {                              // test this vehicle first next time
          order.splice(k, 1); order.unshift(i);
          return null;
        }
        paths[i] = { segs, length: pathLength(segs), speed: pathLength(segs) / T };
      }
      return { T, paths, info };
    };
    if (method === 'exact') {
      // earliest time in the intersection of the reachable time sets
      const times = [first, ...info.map((i) => i.l2).filter((t) => t !== null && t > first)];
      for (const T of times.sort((a, b) => a - b)) { const out = attempt(T); if (out) return out; }
      return null;
    }
    const step = Math.max(0.05, 0.01 * first);
    for (let T = first; T <= 3 * first + 8 * Math.PI * r; T += step) {
      const out = attempt(T);
      if (out) return out;
    }
    return null;
  }

  return { plan, classify, wordsAll, samePose, reachableLengths, shortest, dubinsWords, shortCCC, pathLength, advance, endPose, poseAt, ELONGATE };
})();

if (typeof module !== 'undefined') module.exports = CoopTiming;
