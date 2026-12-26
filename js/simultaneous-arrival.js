// Simultaneous arrival of several vehicles with continuous-curvature paths of
// equal length. No DOM access. Needs clothoid.js. Poses are {x, y, th}.
//
// Problem and three phases (flyable clothoid paths, safety, equal lengths):
// M. Shanmugavel, A. Tsourdos, B. White, and R. Zbikowski, "Co-operative path
// planning of multiple UAVs using Dubins paths with clothoid arcs," Control
// Engineering Practice, 2010, doi:10.1016/j.conengprac.2009.02.010.
// The constructions below are this site's simplifications and were written
// for dubinspaths.com.

const SimArrival = (() => {
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  const TOL = 1e-6;      // length error of an accepted path

  // Shortest continuous-curvature path of each word at curvature limit kmax.
  function words(p0, p1, kmax, smax) {
    const out = {};
    for (const c of Clothoid.candidates(p0, p1, kmax, smax)) if (!out[c.word]) out[c.word] = c;
    return out;
  }

  const shortest = (p0, p1, kmax, smax) => Clothoid.candidates(p0, p1, kmax, smax)[0];

  // First t in [lo, hi] at which the path build(t) has the target length.
  // The length may jump, so each sign change is checked after bisection.
  function solveLength(build, target, lo, hi, n) {
    const res = (t) => { const p = build(t); return p ? p.length - target : null; };
    let a = lo, fa = res(lo);
    if (fa !== null && Math.abs(fa) < TOL) return build(lo);
    for (let i = 1; i <= n; i++) {
      const b = lo + (hi - lo) * i / n, fb = res(b);
      if (fa !== null && fb !== null && (fa > 0) !== (fb > 0)) {
        let l = a, r = b;
        for (let j = 0; j < 50; j++) {
          const m = (l + r) / 2, fm = res(m);
          if (fm === null || (fm > 0) !== (fa > 0)) r = m; else l = m;
        }
        const fr = res(r);
        if (fr !== null && Math.abs(fr) < TOL) return build(r);
      }
      a = b; fa = fb;
    }
    return null;
  }

  // Paths from p0 to p1 with the given length: first those with a larger
  // turning radius, then, if there are none, those through a side point.
  function candidates(p0, p1, kmax, smax, length) {
    const found = [];
    const base = shortest(p0, p1, kmax, smax);
    if (base.length > length + TOL) return found;
    if (base.length > length - TOL) found.push({ ...base, scale: 1, side: 0 });
    for (const word of WORDS) {
      // The radius is exp(u) times the minimum turning radius.
      const build = (u) => words(p0, p1, kmax * Math.exp(-u), smax)[word] || null;
      const path = solveLength(build, length, 0, Math.log(8), 24);
      if (path && !found.some((q) => q.word === path.word && Math.abs(q.scale - 1) < TOL)) {
        const used = Math.max(...path.segments.map((g) => Math.abs(g.k)));
        found.push({ ...path, scale: used > 0 ? Math.max(1, kmax / used) : 1, side: 0 });
      }
    }
    if (found.length) return found.sort((a, b) => a.scale - b.scale);
    const dx = p1.x - p0.x, dy = p1.y - p0.y, d = Math.hypot(dx, dy), th = Math.atan2(dy, dx);
    for (const side of [1, -1]) {
      const build = (h) => {
        const via = { x: (p0.x + p1.x) / 2 - side * h * Math.sin(th), y: (p0.y + p1.y) / 2 + side * h * Math.cos(th), th };
        const a = shortest(p0, via, kmax, smax), b = shortest(via, p1, kmax, smax);
        return { word: a.word + ' ' + b.word, segments: [...a.segments, ...b.segments], length: a.length + b.length };
      };
      const path = solveLength(build, length, 0, Math.max(length / 2, d), 80);
      if (path) found.push({ ...path, scale: 1, side });
    }
    return found;
  }

  // Positions along a path at equal arc length steps (the last point is kept
  // once the end is reached).
  function positions(p0, segments, total, n) {
    const out = [];
    let q = { x: p0.x, y: p0.y, th: p0.th }, done = 0, i = 0;
    for (let k = 0; k <= n; k++) {
      const s = total * k / n;
      while (i < segments.length && s > done + segments[i].len) {
        const g = segments[i];
        q = Clothoid.advance(q, g.k, g.c, g.len);
        done += g.len; i++;
      }
      const g = segments[i];
      out.push(g ? Clothoid.advance(q, g.k, g.c, s - done) : q);
    }
    return out;
  }

  function separation(a, b) {
    let min = Infinity;
    for (let k = 0; k < a.length; k++) min = Math.min(min, Math.hypot(a[k].x - b[k].x, a[k].y - b[k].y));
    return min;
  }

  // Common length and one path per vehicle. vehicles are {start, goal}.
  // Returns {length, paths, separation, shortest} or {reason, shortest}.
  function plan(vehicles, rho = 1, smax = 1, sep = 0.8) {
    const kmax = 1 / rho;
    const base = vehicles.map((v) => shortest(v.start, v.goal, kmax, smax));
    for (let i = 0; i < vehicles.length; i++)
      for (let j = 0; j < i; j++) {
        const a = vehicles[i], b = vehicles[j];
        if (Math.hypot(a.start.x - b.start.x, a.start.y - b.start.y) < sep
          || Math.hypot(a.goal.x - b.goal.x, a.goal.y - b.goal.y) < sep)
          return { reason: `vehicles ${j + 1} and ${i + 1} start or end closer than the separation`, shortest: base };
      }
    const longest = Math.max(...base.map((p) => p.length));
    for (let step = 0; step <= 40; step++) {
      const length = longest + 0.25 * step * rho;
      const sets = [];
      for (const v of vehicles) {
        const c = candidates(v.start, v.goal, kmax, smax, length);
        if (!c.length) break;
        const n = Math.ceil(length / 0.1);
        sets.push(c.map((p) => ({ ...p, pts: positions(v.start, p.segments, length, n) })));
      }
      if (sets.length < vehicles.length) continue;
      const chosen = [];
      let min = Infinity;
      // Depth-first choice of one candidate per vehicle.
      const choose = (i, current) => {
        if (i === sets.length) { min = current; return true; }
        for (const p of sets[i]) {
          let d = current;
          for (const q of chosen) d = Math.min(d, separation(p.pts, q.pts));
          if (d < sep) continue;
          chosen.push(p);
          if (choose(i + 1, d)) return true;
          chosen.pop();
        }
        return false;
      };
      if (choose(0, Infinity)) return { length, paths: chosen, separation: min, shortest: base };
    }
    return { reason: 'no set of equal-length paths with this separation was found', shortest: base };
  }

  return { plan, candidates, shortest, positions, separation };
})();

if (typeof module !== 'undefined') module.exports = SimArrival;
