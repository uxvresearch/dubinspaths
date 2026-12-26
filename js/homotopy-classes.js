// Shortest path in each homotopy class of bounded-curvature paths between two
// dubins-core.js. References:
// J. Ayala and J. H. Rubinstein, Israel J. Math. 213, 2016,
// doi:10.1007/s11856-016-1321-x (classification of the classes);
// J. Ayala, Topology and its Applications 193, 2015,
// doi:10.1016/j.topol.2015.06.008 (shortest paths in the classes).

const HomotopyClasses = (() => {
  const TAU = 2 * Math.PI, EPS = 1e-6;
  const SIGN = { L: 1, S: 0, R: -1 };

  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
  const turning = (segs) => segs.reduce((s, [k, v]) => s + SIGN[k] * v, 0);
  const lengthOf = (segs) => segs.reduce((s, [, v]) => s + v, 0);

  // Points of a path with unit turning radius, segments given as [type, length].
  function sample(p0, segs, step = 0.02) {
    let { x, y, th } = p0;
    const pts = [{ x, y, th }];
    for (const [kind, len] of segs) {
      if (len <= 0) continue;
      const n = Math.max(1, Math.ceil(len / step)), ds = len / n, s = SIGN[kind];
      for (let i = 0; i < n; i++) {
        if (!s) { x += ds * Math.cos(th); y += ds * Math.sin(th); }
        else {
          x += s * (Math.sin(th + s * ds) - Math.sin(th));
          y += s * (Math.cos(th) - Math.cos(th + s * ds));
          th += s * ds;
        }
        pts.push({ x, y, th });
      }
    }
    return pts;
  }

  // Center of the unit circle tangent to pose p, on the left (s = 1) or right.
  const center = (p, s) => ({ x: p.x - s * Math.sin(p.th), y: p.y + s * Math.cos(p.th) });

  // The six Dubins words. For CCC words the middle arc is the one longer than pi.
  function basePaths(p0, p1) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, base = Math.atan2(dy, dx);
    const all = DubinsCore.candidates(DubinsCore.mod2pi(p0.th - base), DubinsCore.mod2pi(p1.th - base), Math.hypot(dx, dy));
    return Object.entries(all).map(([word, tpq]) => ({ word, segs: [...word].map((k, i) => [k, tpq[i]]) }));
  }

  // CCC path with outer turn direction s whose middle arc is shorter than pi.
  function shortMiddle(p0, p1, s) {
    const a = center(p0, s), b = center(p1, s), d = Math.hypot(b.x - a.x, b.y - a.y);
    if (d < EPS || d >= 4) return null;
    const h = Math.sqrt(4 - d * d / 4), nx = -(b.y - a.y) / d, ny = (b.x - a.x) / d;
    for (const side of [1, -1]) {
      const m = { x: (a.x + b.x) / 2 + side * h * nx, y: (a.y + b.y) / 2 + side * h * ny };
      const u1 = Math.atan2(m.y - a.y, m.x - a.x), u3 = Math.atan2(m.y - b.y, m.x - b.x);
      const t = DubinsCore.mod2pi(s * (u1 - Math.atan2(p0.y - a.y, p0.x - a.x)));
      const p = DubinsCore.mod2pi(s * (u1 - u3));
      const q = DubinsCore.mod2pi(s * (Math.atan2(p1.y - b.y, p1.x - b.x) - u3));
      if (p > Math.PI) continue;
      const o = s > 0 ? 'L' : 'R', i = s > 0 ? 'R' : 'L';
      return { word: o + i + o, segs: [[o, t], [i, p], [o, q]] };
    }
    return null;
  }

  function cross(a, b, c, d) {
    const side = (p, q, r) => (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    return side(a, b, c) * side(a, b, d) < 0 && side(c, d, a) * side(c, d, b) < 0;
  }

  // The region Omega, bounded by the LRL and RLR paths with short middle arcs.
  // Returns its boundary polygon, or null.
  function region(p0, p1) {
    const upper = shortMiddle(p0, p1, 1), lower = shortMiddle(p0, p1, -1);
    if (!upper || !lower) return null;
    if ([upper, lower].some((w) => w.segs[0][1] >= Math.PI || w.segs[2][1] >= Math.PI)) return null;
    const a = sample(p0, upper.segs, 0.05), b = sample(p0, lower.segs, 0.05);
    const poly = [...a, ...b.slice(1, -1).reverse()];
    let area = 0;
    poly.forEach((p, i) => { const q = poly[(i + 1) % poly.length]; area += p.x * q.y - q.x * p.y; });
    if (area >= 0) return null;
    for (let i = 1; i < a.length - 2; i++) {
      for (let j = 1; j < b.length - 2; j++) if (cross(a[i], a[i + 1], b[j], b[j + 1])) return null;
    }
    return poly;
  }

  // 'arc' or 'arcs' if the shortest path is an isolated point of the space.
  function isolated(segs) {
    if (segs.some(([k, v]) => k === 'S' && v > EPS)) return null;
    // Zero segments are dropped and arcs of the same direction are joined.
    const arcs = [];
    for (const [k, v] of segs) {
      if (k === 'S' || v <= EPS) continue;
      const last = arcs[arcs.length - 1];
      if (last && last[0] === k) last[1] += v; else arcs.push([k, v]);
    }
    if (arcs.some(([, v]) => v >= Math.PI - EPS)) return null;
    if (arcs.length === 1) return 'arc';
    return arcs.length === 2 && arcs[0][0] !== arcs[1][0] ? 'arcs' : null;
  }

  // The path with `loops` full circles of direction s added at the start.
  function withLoops(path, n) {
    const extra = n - path.m, loops = Math.abs(extra), k = extra > 0 ? 'L' : 'R';
    const segs = loops ? [[k, TAU * loops], ...path.segs] : path.segs;
    return { word: path.word, loops, loopTurn: loops ? k : '', segs, length: lengthOf(segs) };
  }

  const shortest = (list) => list.reduce((a, b) => (b.length < a.length - 1e-9 ? b : a));

  // Poses {x, y, th} in units of the turning radius r. span: classes n in
  // [-span, span] are returned, plus the class of the global shortest path.
  function analyze(start, goal, r = 1, span = 2) {
    const p0 = { x: start.x / r, y: start.y / r, th: start.th };
    const p1 = { x: goal.x / r, y: goal.y / r, th: goal.th };
    const delta = wrap(goal.th - start.th);
    const paths = basePaths(p0, p1).map((c) => ({ ...c, m: Math.round((turning(c.segs) - delta) / TAU), length: lengthOf(c.segs) }));
    const best = shortest(paths);

    const gap = (s) => { const a = center(p0, s), b = center(p1, s); return Math.hypot(a.x - b.x, a.y - b.y); };
    const nearL = gap(1) < 4, nearR = gap(-1) < 4;
    let condition = nearL && nearR ? 'C' : nearL || nearR ? 'B' : 'A';
    let kind = null, omega = null;
    if (condition === 'C' && best.length > EPS) {
      kind = isolated(best.segs);
      if (!kind) { omega = region(p0, p1); if (omega) kind = 'region'; }
      if (kind) condition = 'D';
    }

    const half = (path) => {  // point at half the arc length
      let left = path.length / 2;
      const segs = [];
      for (const [type, len] of path.segs) {
        if (left <= EPS) break;
        if (len <= EPS) continue;
        segs.push([type, Math.min(len, left)]);
        left -= len;
      }
      const pts = sample(p0, segs, path.length || 1);
      return pts[pts.length - 1];
    };
    const same = (a, b) => Math.abs(a.length - b.length) < 1e-5 && Math.hypot(half(a).x - half(b).x, half(a).y - half(b).y) < 1e-4;

    const numbers = [];
    for (let n = -span; n <= span; n++) numbers.push(n);
    if (!numbers.includes(best.m)) { numbers.push(best.m); numbers.sort((a, b) => a - b); }

    const classes = [];
    for (const n of numbers) {
      const options = paths.map((c) => withLoops(c, n));
      if (n === best.m && kind) {
        classes.push({ n, part: 'first', ...withLoops(best, n) });
        const rest = options.filter((c, i) => !(paths[i].m === n && same(paths[i], best)));
        // Two opposite full circles added to the shortest path are the fallback.
        const spare = [['L', TAU], ['R', TAU], ...best.segs];
        rest.push({ word: best.word, loops: 2, loopTurn: 'LR', segs: spare, length: lengthOf(spare) });
        classes.push({ n, part: 'second', ...shortest(rest) });
      } else classes.push({ n, part: 'only', ...shortest(options) });
    }
    classes.forEach((c) => {
      c.points = sample(p0, c.segs).map((p) => ({ x: p.x * r, y: p.y * r, th: p.th }));
      c.length *= r;
    });
    return {
      condition, kind, n0: best.m, classes,
      omega: omega && omega.map((p) => ({ x: p.x * r, y: p.y * r })),
    };
  }

  return { analyze, sample, basePaths, center };
})();

if (typeof module !== 'undefined') module.exports = HomotopyClasses;
