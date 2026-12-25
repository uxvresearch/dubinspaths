// A* search on a state lattice with bounded-curvature motion primitives (no DOM access).
// State lattice planning is due to Pivtoraiko, Knepper, and Kelly (2009). The primitives
// here are shortest Dubins paths between lattice states, which is simpler than the paper.
// Written for dubinspaths.com. Requires DubinsCore (dubins-core.js) and Obstacles (obstacles.js).
const StateLattice = (() => {
  const TWO_PI = 2 * Math.PI;
  const mod2pi = (a) => ((a % TWO_PI) + TWO_PI) % TWO_PI;

  // Lattice directions in grid cells, counterclockwise. A straight motion along
  // any of them ends on a grid point. For 16 headings they are not equally spaced.
  function directions(count) {
    const first = count === 16 ? [[1, 0], [2, 1], [1, 1], [1, 2]] : [[1, 0], [1, 1]];
    let quad = first;
    const out = [];
    for (let q = 0; q < 4; q++) {
      out.push(...quad);
      quad = quad.map(([i, j]) => [-j, i]);
    }
    return out;
  }
  const headings = (count) => directions(count).map(([i, j]) => Math.atan2(j, i));

  function primitive(th, i, j, h, w, r, dk) {
    const p0 = { x: 0, y: 0, th };
    return { di: i, dj: j, dk, len: w.len, segs: Obstacles.segments(p0, w.word, w.tpq, r) };
  }

  // Total turning angle (rad) of a Dubins word.
  const turning = (w) => [0, 1, 2].reduce((a, n) => a + (w.word[n] === 'S' || w.tpq[n] > TWO_PI - 1e-9 ? 0 : w.tpq[n]), 0);

  // The shortest Dubins path from heading th at the origin to any grid offset (i, j)
  // that passes `accept`.
  function shortestTo(th, th1, h, r, accept) {
    const n = Math.ceil(3 * r / h) + 4, p0 = { x: 0, y: 0, th };
    let best = null;
    for (let i = -n; i <= n; i++) {
      for (let j = -n; j <= n; j++) {
        if (!i && !j) continue;
        const d = Math.hypot(i, j) * h;
        if (best && d >= best.w.len) continue; // a path is no shorter than its chord
        const w = Obstacles.words(p0, { x: i * h, y: j * h, th: th1 }, r)[0];
        if ((best && w.len >= best.w.len - 1e-9) || !accept(i, j, w)) continue;
        best = { i, j, w };
      }
    }
    return best;
  }

  // For each heading: a short and a long straight motion, turns of one and two
  // heading steps to each side, and a shift to each side that keeps the heading.
  // opts: {r, h, headings}
  function primitives(opts) {
    const { r, h } = opts, count = opts.headings;
    const dirs = directions(count), ths = headings(count);
    return dirs.map(([a, b], k) => {
      const th = ths[k], out = [];
      for (const m of [1, 4]) {
        const len = m * Math.hypot(a, b) * h;
        out.push({ di: m * a, dj: m * b, dk: 0, len, segs: [{ type: 'S', x: 0, y: 0, th, len }] });
      }
      for (const dk of [-2, -1, 1, 2]) {
        const th1 = ths[(k + dk + count) % count];
        const angle = mod2pi(Math.sign(dk) * (th1 - th)); // only turns toward the side of dk
        const best = shortestTo(th, th1, h, r, (i, j, w) => Math.abs(turning(w) - angle) < 1e-6);
        if (best) out.push(primitive(th, best.i, best.j, h, best.w, r, dk));
      }
      for (const side of [-1, 1]) {
        const best = shortestTo(th, th, h, r,
          (i, j, w) => Math.sign(a * j - b * i) === side && a * i + b * j > 0 && turning(w) <= Math.PI / 2 + 1e-9);
        if (best) out.push(primitive(th, best.i, best.j, h, best.w, r, 0));
      }
      return out;
    });
  }

  // Nearest lattice state to a pose, as {i, j, k}.
  function snap(p, opts, half) {
    const n = Math.floor(half / opts.h + 1e-9), ths = headings(opts.headings);
    const clamp = (v) => Math.max(-n, Math.min(n, Math.round(v / opts.h)));
    let k = 0;
    ths.forEach((t, q) => { if (Math.cos(t - p.th) > Math.cos(ths[k] - p.th)) k = q; });
    return { i: clamp(p.x), j: clamp(p.y), k };
  }
  const pose = (s, opts) => ({ x: s.i * opts.h, y: s.j * opts.h, th: headings(opts.headings)[s.k] });

  // The segments of a primitive placed at the pose p.
  const place = (prim, p) => prim.segs.map((g) => ({ type: g.type, x: g.x + p.x, y: g.y + p.y, th: g.th, len: g.len }));

  function heap() {
    const a = [];
    return {
      get size() { return a.length; },
      push(f, v) {
        let i = a.length;
        a.push(null);
        while (i > 0) {
          const j = (i - 1) >> 1;
          if (a[j].f <= f) break;
          a[i] = a[j]; i = j;
        }
        a[i] = { f, v };
      },
      pop() {
        const top = a[0], last = a.pop();
        if (a.length) {
          let i = 0;
          for (;;) {
            let j = 2 * i + 1;
            if (j >= a.length) break;
            if (j + 1 < a.length && a[j + 1].f < a[j].f) j++;
            if (a[j].f >= last.f) break;
            a[i] = a[j]; i = j;
          }
          a[i] = last;
        }
        return top.v;
      },
    };
  }

  // A* from the start state to the goal state. The heuristic is the obstacle-free
  // Dubins length, which never exceeds the length of a path through the lattice.
  // world = {obstacles: [{x, y, rad}], clearance, half}; prims from primitives(opts).
  // opts.heuristic = false gives Dijkstra's algorithm (used for checking).
  function plan(start, goal, world, prims, opts) {
    const r = opts.r, ths = headings(opts.headings), count = opts.headings;
    const s = snap(start, opts, world.half), t = snap(goal, opts, world.half);
    const sp = pose(s, opts), tp = pose(t, opts);
    const edges = [], result = { start: sp, goal: tp, edges, expansions: 0, solution: null };
    if (!Obstacles.pointFree(sp, world) || !Obstacles.pointFree(tp, world)) return result;
    const key = (n) => `${n.i},${n.j},${n.k}`, target = key(t);
    const h = (p) => (opts.heuristic === false ? 0 : Obstacles.words(p, tp, r)[0].len);
    const open = heap(), bestCost = new Map(), closed = new Set();
    const root = { i: s.i, j: s.j, k: s.k, cost: 0, parent: null, segs: null };
    open.push(h(sp), root);
    bestCost.set(key(s), 0);
    while (open.size) {
      const node = open.pop(), kn = key(node);
      if (closed.has(kn)) continue;
      closed.add(kn);
      if (node.segs) edges.push(node.segs);
      if (kn === target) {
        let segs = [];
        const states = [node];
        for (let n = node; n.parent; n = n.parent) { segs = n.segs.concat(segs); states.unshift(n.parent); }
        result.solution = { segs, cost: node.cost, states: states.map((n) => pose(n, opts)) };
        break;
      }
      result.expansions++;
      const p = { x: node.i * opts.h, y: node.j * opts.h, th: ths[node.k] };
      for (const m of prims[node.k]) {
        const next = { i: node.i + m.di, j: node.j + m.dj, k: (node.k + m.dk + count) % count };
        const kc = key(next), cost = node.cost + m.len;
        if (closed.has(kc) || cost >= (bestCost.get(kc) ?? Infinity) - 1e-9) continue;
        const q = { x: next.i * opts.h, y: next.j * opts.h, th: ths[next.k] };
        if (Math.abs(q.x) > world.half + 1e-9 || Math.abs(q.y) > world.half + 1e-9) continue;
        const segs = place(m, p);
        if (!Obstacles.free(segs, world, r)) continue;
        bestCost.set(kc, cost);
        open.push(cost + h(q), Object.assign(next, { cost, parent: node, segs }));
      }
    }
    return result;
  }

  return { directions, headings, primitives, snap, pose, place, plan };
})();
if (typeof module !== 'undefined') module.exports = StateLattice;
