// RRTX replanning for a Dubins vehicle among circular obstacles (no DOM access).
// Written for dubinspaths.com from the pseudocode (Algorithms 1-14) of M. Otte
// and E. Frazzoli, "RRTX: Asymptotically optimal single-query sampling-based
// motion planning with quick replanning", IJRR, 2016. It contains no code from
// the authors. Requires DubinsCore (dubins-core.js) and Obstacles (obstacles.js).
//
// The graph is directed (an edge v -> u is a Dubins path from v to u) and the
// shortest-path tree is rooted at the goal. lmc is the one-step lookahead cost
// to the goal, and g is the cost that was last propagated to the neighbors.
const RRTX = (() => {
  const TWO_PI = 2 * Math.PI;

  // Binary heap on the key (min(g, lmc), g). Outdated entries are skipped.
  function queue() {
    let a = [];
    const less = (x, y) => x.k < y.k || (x.k === y.k && x.g < y.g);
    function push(v) {
      const e = { k: Math.min(v.g, v.lmc), g: v.g, v, stamp: ++v.stamp };
      v.queued = true;
      let i = a.length;
      a.push(e);
      while (i > 0) {
        const j = (i - 1) >> 1;
        if (!less(e, a[j])) break;
        a[i] = a[j]; i = j;
      }
      a[i] = e;
    }
    function pop() {
      while (a.length) {
        const top = a[0], last = a.pop();
        if (a.length) {
          let i = 0;
          for (;;) {
            let j = 2 * i + 1;
            if (j >= a.length) break;
            if (j + 1 < a.length && less(a[j + 1], a[j])) j++;
            if (!less(a[j], last)) break;
            a[i] = a[j]; i = j;
          }
          a[i] = last;
        }
        if (top.v.queued && top.stamp === top.v.stamp) { top.v.queued = false; return top.v; }
      }
      return null;
    }
    return { push, pop };
  }

  // opts: {r, delta, gamma, epsilon, maxNodes, seed, half, goalBias, obstacles}
  function planner(start, goal, opts) {
    const r = opts.r, delta = opts.delta ?? 3, gamma = opts.gamma ?? 16, eps = opts.epsilon ?? 0.01;
    const maxNodes = opts.maxNodes ?? 3000, half = opts.half ?? 6, bias = opts.goalBias ?? 0.05;
    const rand = Obstacles.rng(opts.seed ?? 1);
    let obstacles = (opts.obstacles ?? []).map((o) => ({ x: o.x, y: o.y, rad: o.rad }));
    const world = () => ({ obstacles, clearance: 0, half });
    let startPose = { ...start };
    const Q = queue();
    let samples = 0, orphans = new Set();

    const node = (p) => ({
      p, g: Infinity, lmc: Infinity, parent: null, children: new Set(), queued: false, stamp: 0,
      // Original neighbors are never removed. Running neighbors are culled.
      outOrig: new Set(), outRun: new Set(), inOrig: new Set(), inRun: new Set(),
    });
    const root = node({ ...goal });
    root.g = 0; root.lmc = 0;
    const nodes = [root], edges = [];

    const radius = () => Math.min(delta, gamma * Math.cbrt(Math.log(nodes.length + 1) / (nodes.length + 1)));

    // Shortest Dubins word from p to q (independent of the obstacles).
    function steer(p, q) {
      const w = Obstacles.words(p, q, r)[0];
      return { segs: Obstacles.segments(p, w.word, w.tpq, r), len: w.len };
    }
    const isFree = (segs) => Obstacles.free(segs, world(), r);

    function setParent(v, edge) {
      if (v.parent) v.parent.to.children.delete(v);
      v.parent = edge;
      if (edge) edge.to.children.add(v);
    }

    function verifyQueue(v) { Q.push(v); }
    function removeFromQueue(v) { v.queued = false; v.stamp++; }

    function cullNeighbors(v, rad) {
      for (const e of v.outRun) {
        if (rad < e.len && v.parent !== e) { v.outRun.delete(e); e.to.inRun.delete(e); }
      }
    }

    function rewireNeighbors(v) {
      if (!(v.g - v.lmc > eps)) return;
      cullNeighbors(v, radius());
      for (const set of [v.inOrig, v.inRun]) {
        for (const e of set) {
          const u = e.from;
          if (e.blocked || u === root || (v.parent && v.parent.to === u)) continue;
          if (u.lmc > e.len + v.lmc) {
            u.lmc = e.len + v.lmc;
            setParent(u, e);
            if (u.g - u.lmc > eps) verifyQueue(u);
          }
        }
      }
    }

    function updateLMC(v) {
      if (v === root) return;
      cullNeighbors(v, radius());
      let best = null;
      for (const set of [v.outOrig, v.outRun]) {
        for (const e of set) {
          const u = e.to;
          if (e.blocked || orphans.has(u) || (u.parent && u.parent.to === v)) continue;
          if (v.lmc > e.len + u.lmc) { v.lmc = e.len + u.lmc; best = e; }
        }
      }
      if (best) setParent(v, best);
    }

    // The cascade is run until the queue is empty.
    function reduceInconsistency() {
      for (let v = Q.pop(); v; v = Q.pop()) {
        if (v.g - v.lmc > eps) {
          updateLMC(v);
          rewireNeighbors(v);
        }
        v.g = v.lmc;
      }
    }

    function propagateDescendants() {
      for (const v of orphans) for (const c of v.children) orphans.add(c);
      for (const v of orphans) {
        const mark = (u) => { if (!orphans.has(u)) { u.g = Infinity; verifyQueue(u); } };
        v.outOrig.forEach((e) => mark(e.to));
        v.outRun.forEach((e) => mark(e.to));
        if (v.parent) mark(v.parent.to);
      }
      for (const v of orphans) {
        removeFromQueue(v);
        v.g = Infinity; v.lmc = Infinity;
        setParent(v, null);
      }
      orphans = new Set();
    }

    // Add and remove obstacles. Edges are checked again near any change.
    function setObstacles(list) {
      const key = (o) => `${o.x},${o.y},${o.rad}`;
      const before = new Set(obstacles.map(key)), after = new Set(list.map(key));
      const changed = obstacles.filter((o) => !after.has(key(o))).concat(list.filter((o) => !before.has(key(o))));
      obstacles = list.map((o) => ({ x: o.x, y: o.y, rad: o.rad }));
      if (!changed.length) return;
      const freed = new Set();
      for (const e of edges) {
        const p = e.from.p;
        if (!changed.some((o) => Math.hypot(p.x - o.x, p.y - o.y) <= e.len + o.rad)) continue;
        const blocked = !isFree(e.segs);
        if (blocked === e.blocked) continue;
        e.blocked = blocked;
        if (!blocked) freed.add(e.from);
        else if (e.from.parent === e) orphans.add(e.from);
      }
      propagateDescendants();
      for (const v of freed) {
        updateLMC(v);
        if (v.lmc !== v.g) verifyQueue(v);
      }
      reduceInconsistency();
    }

    function addEdge(from, to, path, blocked, newNode) {
      const e = { from, to, segs: path.segs, len: path.len, blocked };
      edges.push(e);
      if (from === newNode) { from.outOrig.add(e); to.inRun.add(e); } else { from.outRun.add(e); to.inOrig.add(e); }
      return e;
    }

    // One iteration of the main loop: sample, saturate, extend, and rewire.
    function sample() {
      if (nodes.length >= maxNodes) return;
      samples++;
      const rad = radius();
      let p = rand() < bias ? { ...startPose }
        : { x: half * (2 * rand() - 1), y: half * (2 * rand() - 1), th: TWO_PI * rand() - Math.PI };

      // Nearest node in Dubins length from the sample (Euclidean distance is a lower bound).
      let near = null, path = null;
      for (const n of nodes) {
        if (n.lmc === Infinity) continue;
        if (path && Math.hypot(n.p.x - p.x, n.p.y - p.y) >= path.len) continue;
        const w = steer(p, n.p);
        if (!path || w.len < path.len) { path = w; near = n; }
      }
      if (!near || path.len < 1e-6) return;
      if (path.len > delta) {
        // Keep the last part of the path, of length delta, which ends at the nearest node.
        let skip = path.len - delta * 0.999;
        for (const s of path.segs) {
          if (skip <= s.len) { p = Obstacles.poseAt(s, skip, r); break; }
          skip -= s.len;
        }
      }
      if (!Obstacles.pointFree(p, world())) return;

      const v = node(p), out = [], into = [];
      for (const u of nodes) {
        if (Math.hypot(u.p.x - p.x, u.p.y - p.y) > rad) continue;
        const a = steer(p, u.p), b = steer(u.p, p);
        if (a.len <= rad || u === near) out.push({ u, path: a, blocked: !isFree(a.segs) });
        if (b.len <= rad) into.push({ u, path: b, blocked: !isFree(b.segs) });
      }
      // The nearest node can be farther than the radius.
      if (!out.some((c) => c.u === near)) {
        const a = steer(p, near.p);
        if (a.len <= delta) out.push({ u: near, path: a, blocked: !isFree(a.segs) });
      }
      // findParent
      let parent = null;
      for (const c of out) {
        if (!c.blocked && c.path.len + c.u.lmc < v.lmc) { v.lmc = c.path.len + c.u.lmc; parent = c; }
      }
      if (!parent) return;
      nodes.push(v);
      for (const c of out) {
        const e = addEdge(v, c.u, c.path, c.blocked, v);
        if (c === parent) setParent(v, e);
      }
      for (const c of into) addEdge(c.u, v, c.path, c.blocked, v);
      rewireNeighbors(v);
      reduceInconsistency();
    }

    // Edges of the tree path from node n to the goal.
    function chain(n) {
      const list = [];
      for (let v = n; v.parent; v = v.parent.to) list.push(v.parent);
      return list;
    }

    // Path from the start pose: a connection to a tree node followed by the tree.
    function solution() {
      if (!Obstacles.pointFree(startPose, world())) return null;
      let best = Infinity, first = null, via = null;
      for (const n of nodes) {
        const d = Math.hypot(n.p.x - startPose.x, n.p.y - startPose.y);
        if (n.lmc === Infinity || d + n.lmc >= best || d > delta) continue;
        const c = Obstacles.connect(startPose, n.p, world(), r, Math.min(delta, best - n.lmc));
        if (c) { best = c.len + n.lmc; first = c; via = n; }
      }
      if (!via) return null;
      const list = chain(via);
      return {
        segs: list.reduce((s, e) => s.concat(e.segs), first.segs.slice()),
        cost: list.reduce((s, e) => s + e.len, first.len),
      };
    }

    return {
      nodes,
      edges,
      setObstacles,
      setStart(p) { startPose = { ...p }; },
      step(count) { for (let i = 0; i < count; i++) sample(); },
      get samples() { return samples; },
      get full() { return nodes.length >= maxNodes; },
      get radius() { return radius(); },
      solution,
      chain,
    };
  }

  return { planner };
})();
if (typeof module !== 'undefined') module.exports = RRTX;
