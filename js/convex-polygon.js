// Shortest path of bounded curvature between two poses inside a convex polygon.
// No DOM access.
//
// Method: P. K. Agarwal, T. Biedl, S. Lazard, S. Robbins, S. Suri, and
// S. Whitesides, "Curvature-constrained shortest paths in a convex polygon,"
// SIAM J. Computing, 2002. Candidate paths follow Theorem 3.1 and the simple
// algorithm of Section 4. Written for dubinspaths.com.
//
// Lengths are scaled by the turning radius, so that every circle has radius 1.
// A circle is {x, y, s}, with s = +1 for a left turn and -1 for a right turn.

const ConvexPolygon = (() => {
  const TAU = 2 * Math.PI, EPS = 1e-8, SAMPLES = 24;

  // Angle in [0, 2 pi). Values within 1e-7 of a full turn are set to zero.
  function turn(a) {
    const v = ((a % TAU) + TAU) % TAU;
    return v > TAU - 1e-7 ? 0 : v;
  }

  // Edges as half-planes n . x <= d, for vertices in counterclockwise order.
  function edges(poly) {
    return poly.map((a, i) => {
      const b = poly[(i + 1) % poly.length];
      const len = Math.hypot(b.x - a.x, b.y - a.y);
      const ux = (b.x - a.x) / len, uy = (b.y - a.y) / len;
      return { ax: a.x, ay: a.y, ux, uy, len, nx: uy, ny: -ux, d: uy * a.x - ux * a.y };
    });
  }

  function isConvex(poly) {
    let total = 0;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length], c = poly[(i + 2) % poly.length];
      const cross = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
      if (cross <= 1e-9) return false;
      total += Math.atan2(cross, (b.x - a.x) * (c.x - b.x) + (b.y - a.y) * (c.y - b.y));
    }
    return Math.abs(total - TAU) < 1e-6;
  }

  const inside = (poly, p) => edges(poly).every(e => e.nx * p.x + e.ny * p.y <= e.d + EPS);

  const circleAt = (p, s) => ({ x: p.x - s * Math.sin(p.th), y: p.y + s * Math.cos(p.th), s });

  // Is the arc of circle c, from heading h through the angle delta, inside?
  function arcInside(E, c, h, delta) {
    const a0 = h - c.s * Math.PI / 2, a1 = a0 + c.s * delta;
    const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
    for (const e of E) {
      const room = e.d + EPS - e.nx * c.x - e.ny * c.y;
      if (room >= 1) continue;
      if (e.nx * c0 + e.ny * s0 > room || e.nx * c1 + e.ny * s1 > room) return false;
      let off = (c.s * (Math.atan2(e.ny, e.nx) - a0)) % TAU;
      if (off < 0) off += TAU;
      if (off <= delta) return false;
    }
    return true;
  }

  // Common tangent from circle a to circle b: heading and straight length. Two
  // tangent circles of opposite turns give a segment of zero length.
  function connect(E, a, b) {
    const dx = b.x - a.x, dy = b.y - a.y, d = Math.hypot(dx, dy), k = b.s - a.s;
    if (d < 1e-7 || d < Math.abs(k) - 1e-7) return null;
    let len = Math.sqrt(Math.max(0, d * d - k * k));
    if (len < 1e-6) len = 0;
    const h = Math.atan2(dy, dx) - Math.atan2(k, len);
    // The straight segment is inside if both of its ends are inside.
    const px = a.x + a.s * Math.sin(h), py = a.y - a.s * Math.cos(h);
    const qx = px + len * Math.cos(h), qy = py + len * Math.sin(h);
    for (const e of E) {
      if (e.nx * px + e.ny * py > e.d + EPS || e.nx * qx + e.ny * qy > e.d + EPS) return null;
    }
    return { h, len };
  }

  // Unit-circle centres at distance 1 inside edge e and distance 2 from p.
  function touching(e, p) {
    const x0 = e.ax - e.nx, y0 = e.ay - e.ny;
    const t = (p.x - x0) * e.ux + (p.y - y0) * e.uy;
    const off = (p.x - x0) * e.nx + (p.y - y0) * e.ny;
    const q = 4 - off * off;
    if (q < -1e-9) return [];
    const w = Math.sqrt(Math.max(0, q));
    return (w < 1e-7 ? [t] : [t - w, t + w])
      .filter(v => v >= -EPS && v <= e.len + EPS)
      .map(v => ({ x: x0 + v * e.ux, y: y0 + v * e.uy }));
  }

  // Unit-circle centres tangent to two circles of the same turn.
  function between(a, b) {
    const dx = b.x - a.x, dy = b.y - a.y, d = Math.hypot(dx, dy);
    if (d < 1e-7 || d > 4 + 1e-9) return [];
    const w = Math.sqrt(Math.max(0, 4 - d * d / 4)), mx = (a.x + b.x) / 2, my = (a.y + b.y) / 2;
    return (w < 1e-7 ? [0] : [-w, w]).map(v => ({ x: mx - v * dy / d, y: my + v * dx / d }));
  }

  // The finite set of supporting circles, and which circle may follow which.
  function circles(E, I, F) {
    const list = [], next = [];
    const add = c => { list.push(c); next.push([]); return list.length - 1; };
    const starts = [add(circleAt(I, 1)), add(circleAt(I, -1))];
    const goals = [add(circleAt(F, 1)), add(circleAt(F, -1))];
    const core = [...starts, ...goals];
    const pcStart = [], pcGoal = [];
    // Circles tangent to two edges.
    for (let i = 0; i < E.length; i++) {
      for (let j = i + 1; j < E.length; j++) {
        const a = E[i], b = E[j], det = a.nx * b.ny - a.ny * b.nx;
        if (Math.abs(det) < 1e-9) continue;
        const x = ((a.d - 1) * b.ny - (b.d - 1) * a.ny) / det;
        const y = (a.nx * (b.d - 1) - b.nx * (a.d - 1)) / det;
        const onEdge = e => {
          const t = (x + e.nx - e.ax) * e.ux + (y + e.ny - e.ay) * e.uy;
          return t >= -EPS && t <= e.len + EPS;
        };
        if (onEdge(a) && onEdge(b)) core.push(add({ x, y, s: 1 }), add({ x, y, s: -1 }));
      }
    }
    // Circles tangent to one edge and to a circle at the start or the goal.
    for (const t of [...starts, ...goals]) {
      for (const e of E) {
        for (const p of touching(e, list[t])) {
          for (const s of [1, -1]) {
            const i = add({ x: p.x, y: p.y, s });
            core.push(i);
            if (s !== list[t].s) (starts.includes(t) ? pcStart : pcGoal).push({ i, t });
          }
        }
      }
    }
    for (const i of core) next[i] = core.slice();
    // Circles joined by two turns: tangent to a start or goal circle and to one
    // other circle of the core set.
    for (const t of [...starts, ...goals]) {
      const isStart = starts.includes(t);
      for (const m of core) {
        if (list[m].s !== list[t].s || m === t) continue;
        for (const p of between(list[t], list[m])) {
          const i = add({ x: p.x, y: p.y, s: -list[t].s });
          if (isStart) { next[t].push(i); next[i].push(m); }
          else { next[m].push(i); next[i].push(t); }
        }
      }
    }
    // Two turns that both touch the boundary, next to a start or goal turn.
    const startSide = [...starts, ...pcStart.map(p => p.i)], goalSide = [...goals, ...pcGoal.map(p => p.i)];
    for (const [pcs, isStart] of [[pcStart, true], [pcGoal, false]]) {
      for (const { i: m } of pcs) {
        for (const e of E) {
          for (const p of touching(e, list[m])) {
            const i = add({ x: p.x, y: p.y, s: -list[m].s });
            if (isStart) { next[m].push(i); next[i].push(...goalSide); }
            else { next[i].push(m); for (const a of startSide) next[a].push(i); }
          }
        }
      }
    }
    return { list, next, starts, goals, pcStart, pcGoal };
  }

  function heap() {
    const a = [];
    return {
      size: () => a.length,
      push(item) {
        let i = a.push(item) - 1;
        while (i > 0) {
          const p = (i - 1) >> 1;
          if (a[p].cost <= item.cost) break;
          a[i] = a[p]; i = p;
        }
        a[i] = item;
      },
      pop() {
        const top = a[0], last = a.pop();
        if (a.length) {
          let i = 0;
          for (;;) {
            let c = 2 * i + 1;
            if (c >= a.length) break;
            if (c + 1 < a.length && a[c + 1].cost < a[c].cost) c++;
            if (a[c].cost >= last.cost) break;
            a[i] = a[c]; i = c;
          }
          a[i] = last;
        }
        return top;
      },
    };
  }

  // Dijkstra search over ordered pairs of circles.
  function search(E, I, F, set) {
    const { list, next, starts, goals } = set;
    const n = list.length, open = heap(), done = new Set();
    const finish = (node) => {
      const c = list[node.i];
      for (const g of goals) {
        const f = list[g];
        if (f.s !== c.s || Math.hypot(f.x - c.x, f.y - c.y) > 1e-7) continue;
        const d = turn(c.s * (F.th - node.h));
        if (arcInside(E, c, node.h, d)) open.push({ cost: node.cost + d, goal: true, prev: node, d });
      }
    };
    for (const i of starts) {
      const node = { i, h: I.th, cost: 0, prev: null };
      open.push(node);
    }
    while (open.size()) {
      const node = open.pop();
      if (node.goal) return node;
      const key = node.prev ? node.prev.i * n + node.i : -1 - node.i;
      if (done.has(key)) continue;
      done.add(key);
      finish(node);
      const a = list[node.i];
      for (const j of next[node.i]) {
        if (done.has(node.i * n + j)) continue;
        const b = list[j], link = connect(E, a, b);
        if (!link) continue;
        const d = turn(a.s * (link.h - node.h));
        if (!arcInside(E, a, node.h, d)) continue;
        open.push({ i: j, h: link.h, cost: node.cost + d + link.len, prev: node, d, len: link.len });
      }
    }
    return null;
  }

  function trace(set, goal) {
    const segs = [];
    let out = goal.d;
    for (let node = goal.prev; node; node = node.prev) {
      segs.push({ type: set.list[node.i].s > 0 ? 'L' : 'R', len: out });
      if (node.prev) segs.push({ type: 'S', len: node.len });
      out = node.d;
    }
    return { length: goal.cost, segs: segs.reverse() };
  }

  // Paths of type (B.iii): two turns, each touching an edge, with straight
  // segments on both sides. The position of the first turn along its edge is a
  // free parameter, which is searched numerically.
  function doubleTurn(E, I, F, set, best) {
    const { list, starts, goals, pcStart, pcGoal } = set;
    const heads = [], tails = [];
    for (const i of starts) heads.push({ c: list[i], h: I.th, cost: 0, segs: [] });
    for (const { i, t } of pcStart) {
      const a = list[t], link = connect(E, a, list[i]);
      if (!link) continue;
      const d = turn(a.s * (link.h - I.th));
      if (arcInside(E, a, I.th, d)) {
        heads.push({ c: list[i], h: link.h, cost: d, segs: [{ type: a.s > 0 ? 'L' : 'R', len: d }] });
      }
    }
    for (const i of goals) tails.push({ c: list[i], h: F.th, cost: 0, segs: [] });
    for (const { i, t } of pcGoal) {
      const b = list[t], link = connect(E, list[i], b);
      if (!link) continue;
      const d = turn(b.s * (F.th - link.h));
      if (arcInside(E, b, link.h, d)) {
        tails.push({ c: list[i], h: link.h, cost: d, segs: [{ type: b.s > 0 ? 'L' : 'R', len: d }] });
      }
    }

    const centre = (e, t, s) => ({ x: e.ax - e.nx + t * e.ux, y: e.ay - e.ny + t * e.uy, s });
    // From the head circle to a turn c2.
    function enter(head, c2) {
      const link = connect(E, head.c, c2);
      if (!link) return null;
      const d = turn(head.c.s * (link.h - head.h));
      if (!arcInside(E, head.c, head.h, d)) return null;
      return { d, len: link.len, h: link.h, cost: head.cost + d + link.len };
    }
    // From a turn c3 to the tail circle.
    function leave(tail, c3) {
      const link = connect(E, c3, tail.c);
      if (!link) return null;
      const d = turn(tail.c.s * (tail.h - link.h));
      if (!arcInside(E, tail.c, link.h, d)) return null;
      return { d, len: link.len, h: link.h, cost: tail.cost + d + link.len };
    }
    function reaches(part, e, s) {
      for (let m = 0; m <= SAMPLES; m++) if (part(centre(e, e.len * m / SAMPLES, s))) return true;
      return false;
    }

    let found = null;
    for (const s2 of [1, -1]) {
      const inOK = heads.map(head => E.map(e => reaches(c => enter(head, c), e, s2)));
      const outOK = tails.map(tail => E.map(e => reaches(c => leave(tail, c), e, -s2)));
      heads.forEach((head, hi) => tails.forEach((tail, ti) => {
        const apart = Math.max(0, Math.hypot(head.c.x - tail.c.x, head.c.y - tail.c.y) - 2);
        if (head.cost + tail.cost + apart >= best) return;
        E.forEach((e, i) => {
          if (!inOK[hi][i]) return;
          E.forEach((e3, j) => {
            if (!outOK[ti][j]) return;
            for (const branch of [-1, 1]) {
              const value = t => {
                const c2 = centre(e, t, s2);
                const x0 = e3.ax - e3.nx, y0 = e3.ay - e3.ny;
                const off = (c2.x - x0) * e3.nx + (c2.y - y0) * e3.ny;
                if (off * off > 4) return null;
                const u = (c2.x - x0) * e3.ux + (c2.y - y0) * e3.uy + branch * Math.sqrt(4 - off * off);
                if (u < -EPS || u > e3.len + EPS) return null;
                const c3 = centre(e3, u, -s2);
                const p = enter(head, c2);
                if (!p || p.cost >= best) return null;
                const q = leave(tail, c3);
                if (!q) return null;
                const mid = connect(E, c2, c3);
                if (!mid) return null;
                const d2 = turn(s2 * (mid.h - p.h)), d3 = turn(-s2 * (q.h - mid.h));
                if (!arcInside(E, c2, p.h, d2) || !arcInside(E, c3, mid.h, d3)) return null;
                return { cost: p.cost + d2 + d3 + q.cost, p, q, d2, d3 };
              };
              const step = e.len / SAMPLES;
              const vals = Array.from({ length: SAMPLES + 1 }, (_, m) => value(m * step));
              const cost = v => (v ? v.cost : Infinity);
              vals.forEach((v, m) => {
                if (!v || cost(vals[m - 1]) < v.cost || cost(vals[m + 1]) < v.cost) return;
                // Refine around each sampled local minimum.
                let t = m * step, top = v;
                for (let w = step / 2; w > 1e-7; w /= 2) {
                  for (const tt of [t - w, t + w]) {
                    if (tt < 0 || tt > e.len) continue;
                    const r = value(tt);
                    if (r && r.cost < top.cost) { top = r; t = tt; }
                  }
                }
                if (top.cost >= best - 1e-6) return;
                best = top.cost;
                const word = s => (s > 0 ? 'L' : 'R');
                found = {
                  length: top.cost,
                  segs: [...head.segs, { type: word(head.c.s), len: top.p.d }, { type: 'S', len: top.p.len },
                    { type: word(s2), len: top.d2 }, { type: word(-s2), len: top.d3 },
                    { type: 'S', len: top.q.len }, { type: word(tail.c.s), len: top.q.d }, ...tail.segs],
                };
              });
            }
          });
        });
      }));
    }
    return found;
  }

  // Shortest Dubins path with no walls.
  function unbounded(I, F, R) {
    const far = [{ x: -1e6, y: -1e6 }, { x: 1e6, y: -1e6 }, { x: 1e6, y: 1e6 }, { x: -1e6, y: 1e6 }];
    return solve(far, I, F, R, { quick: true });
  }

  // Returns {length, segments: [{type, length}]} or null if no candidate path
  // fits inside the polygon. With opts.quick, type (B.iii) is left out.
  function solve(poly, I, F, R, opts = {}) {
    const scale = p => ({ x: p.x / R, y: p.y / R, th: p.th });
    const E = edges(poly.map(scale)), a = scale(I), b = scale(F);
    for (const p of [a, b]) if (E.some(e => e.nx * p.x + e.ny * p.y > e.d + EPS)) return null;
    const set = circles(E, a, b);
    const goal = search(E, a, b, set);
    let path = goal && trace(set, goal);
    // Type (B.iii) is searched only if the walls make the path longer than the
    // shortest path with no walls.
    if (!opts.quick && !(path && path.length <= unbounded(a, b, 1).length + 1e-9)) {
      path = doubleTurn(E, a, b, set, path ? path.length : Infinity) || path;
    }
    if (!path) return null;
    const segments = [];
    for (const s of path.segs) {
      if (s.len < 1e-6) continue;
      const last = segments[segments.length - 1];
      if (last && last.type === s.type) last.length += s.len * R;
      else segments.push({ type: s.type, length: s.len * R });
    }
    return { length: path.length * R, segments };
  }

  // Poses along a path returned by solve.
  function sample(I, segments, R, step = 0.05) {
    let { x, y, th } = I;
    const pts = [{ x, y, th }];
    for (const s of segments) {
      const n = Math.max(1, Math.ceil(s.length / step)), x0 = x, y0 = y, h0 = th;
      const sign = s.type === 'L' ? 1 : -1;
      for (let i = 1; i <= n; i++) {
        const l = s.length * i / n;
        if (s.type === 'S') {
          x = x0 + l * Math.cos(h0); y = y0 + l * Math.sin(h0);
        } else {
          th = h0 + sign * l / R;
          x = x0 + sign * R * (Math.sin(th) - Math.sin(h0));
          y = y0 - sign * R * (Math.cos(th) - Math.cos(h0));
        }
        pts.push({ x, y, th });
      }
    }
    return pts;
  }

  return { solve, unbounded, sample, edges, isConvex, inside };
})();

if (typeof module !== 'undefined') module.exports = ConvexPolygon;
