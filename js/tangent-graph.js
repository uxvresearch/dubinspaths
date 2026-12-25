// Tangent graph for a forward-only vehicle with minimum turning radius r among
// disks of radius at least r (no DOM access). The edges are tangent segments
// and arcs on the disk boundaries, and the start and goal are joined to them by
// arcs of radius r. Written for dubinspaths.com. Requires DubinsCore
// (dubins-core.js).
const TangentGraph = (() => {
  const TWO_PI = 2 * Math.PI, TOL = 1e-7;
  const mod2pi = (a) => ((a % TWO_PI) + TWO_PI) % TWO_PI;
  // Round-off can give an arc of 2*pi where the arc length is zero.
  const turn = (a) => { const b = mod2pi(a); return TWO_PI - b < 1e-6 ? 0 : b; };

  // A segment is {type, x, y, th, len, r} with the start pose and arc length.
  function poseAt(g, s) {
    if (g.type === 'S') return { x: g.x + s * Math.cos(g.th), y: g.y + s * Math.sin(g.th), th: g.th };
    const k = g.type === 'L' ? 1 : -1, th = g.th + k * s / g.r;
    return { x: g.x + k * g.r * (Math.sin(th) - Math.sin(g.th)), y: g.y - k * g.r * (Math.cos(th) - Math.cos(g.th)), th };
  }

  // Exact distance from the point (px, py) to a line or arc segment.
  function distance(g, px, py) {
    if (g.type === 'S') {
      const ux = Math.cos(g.th), uy = Math.sin(g.th);
      const s = Math.max(0, Math.min(g.len, (px - g.x) * ux + (py - g.y) * uy));
      return Math.hypot(px - g.x - s * ux, py - g.y - s * uy);
    }
    const k = g.type === 'L' ? 1 : -1;
    const cx = g.x - k * g.r * Math.sin(g.th), cy = g.y + k * g.r * Math.cos(g.th);
    const a0 = Math.atan2(g.y - cy, g.x - cx), a = Math.atan2(py - cy, px - cx);
    if (mod2pi(k * (a - a0)) <= g.len / g.r) return Math.abs(Math.hypot(px - cx, py - cy) - g.r);
    const e = poseAt(g, g.len);
    return Math.min(Math.hypot(px - g.x, py - g.y), Math.hypot(px - e.x, py - e.y));
  }

  // Exact test that a segment stays inside the square |x|, |y| <= half.
  function inside(g, half) {
    const e = poseAt(g, g.len), pts = [[g.x, g.y], [e.x, e.y]];
    if (g.type !== 'S') {
      const k = g.type === 'L' ? 1 : -1;
      const cx = g.x - k * g.r * Math.sin(g.th), cy = g.y + k * g.r * Math.cos(g.th);
      const a0 = Math.atan2(g.y - cy, g.x - cx);
      for (let i = 0; i < 4; i++) {
        const a = i * Math.PI / 2;
        if (mod2pi(k * (a - a0)) <= g.len / g.r) pts.push([cx + g.r * Math.cos(a), cy + g.r * Math.sin(a)]);
      }
    }
    return pts.every(([x, y]) => Math.abs(x) <= half + TOL && Math.abs(y) <= half + TOL);
  }

  // world = {obstacles: [{x, y, rad}], half}. Contact with a disk is allowed.
  const free = (segs, world) => segs.every((g) => g.len <= 1e-9 || (inside(g, world.half)
    && world.obstacles.every((o) => distance(g, o.x, o.y) >= o.rad - TOL)));

  const lengthOf = (segs) => segs.reduce((a, g) => a + g.len, 0);

  // A circle traveled counterclockwise (s = 1, left turn) or clockwise (s = -1).
  const turnCircle = (p, s, r) => ({ x: p.x - s * r * Math.sin(p.th), y: p.y + s * r * Math.cos(p.th), R: r, s });
  const pointOn = (c, th) => ({ x: c.x + c.s * c.R * Math.sin(th), y: c.y - c.s * c.R * Math.cos(th), th });
  const arc = (c, from, to) => {
    const p = pointOn(c, from);
    return { type: c.s > 0 ? 'L' : 'R', x: p.x, y: p.y, th: from, len: c.R * turn(c.s * (to - from)), r: c.R };
  };

  // The segment that leaves circle a and joins circle b with matching heading.
  // Returns {th1: heading, seg} or null.
  function tangent(a, b) {
    const dx = b.x - a.x, dy = b.y - a.y, D2 = dx * dx + dy * dy;
    const h = b.s * b.R - a.s * a.R, L2 = D2 - h * h;
    if (D2 < 1e-12 || L2 < -1e-9) return null;
    const L = Math.sqrt(Math.max(0, L2)), th = Math.atan2(dy, dx) - Math.atan2(h, L);
    const p = pointOn(a, th);
    return { th, seg: { type: 'S', x: p.x, y: p.y, th, len: L, r: 0 } };
  }

  // Shortest collision-free Dubins word from start to goal, or null.
  function direct(start, goal, world, r) {
    const dx = goal.x - start.x, dy = goal.y - start.y, th = Math.atan2(dy, dx);
    const c = DubinsCore.candidates(DubinsCore.mod2pi(start.th - th), DubinsCore.mod2pi(goal.th - th), Math.hypot(dx, dy) / r);
    let best = null;
    for (const word of Object.keys(c)) {
      let p = start;
      const segs = [];
      for (let i = 0; i < 3; i++) {
        const q = word[i] !== 'S' && c[word][i] > TWO_PI - 1e-6 ? 0 : c[word][i];
        const g = { type: word[i], x: p.x, y: p.y, th: p.th, len: q * r, r };
        segs.push(g);
        p = poseAt(g, g.len);
      }
      const len = lengthOf(segs);
      if ((!best || len < best.len) && free(segs, world)) best = { segs, len };
    }
    return best;
  }

  const pointFree = (p, world) => Math.abs(p.x) <= world.half && Math.abs(p.y) <= world.half
    && world.obstacles.every((o) => Math.hypot(p.x - o.x, p.y - o.y) >= o.rad - TOL);

  // Builds the graph and runs Dijkstra's algorithm. Every obstacle radius must
  // be at least r. Returns {edges, path: {segs, len} or null, nodes}.
  function plan(start, goal, world, r) {
    const edges = [];
    if (!pointFree(start, world) || !pointFree(goal, world)) return { edges, path: null, nodes: 0 };
    // Node 0 is the start and node 1 is the goal.
    const adj = [[], []];
    const addNode = () => adj.push([]) - 1;
    const addEdge = (u, v, segs) => {
      if (!free(segs, world)) return;
      const e = { u, v, segs, len: lengthOf(segs) };
      adj[u].push(e); edges.push(e);
    };
    // Two disks per obstacle, one for each direction of travel.
    const disks = [];
    world.obstacles.forEach((o) => [1, -1].forEach((s) => disks.push({ x: o.x, y: o.y, R: o.rad, s, obstacle: o, on: [] })));
    const starts = [1, -1].map((s) => turnCircle(start, s, r));
    const goals = [1, -1].map((s) => turnCircle(goal, s, r));
    const nodeOn = (disk, th) => { const id = addNode(); disk.on.push({ id, th }); return id; };

    const d = direct(start, goal, world, r);
    if (d) addEdge(0, 1, d.segs);
    for (const a of starts) {
      for (const b of goals) {
        const t = tangent(a, b);
        if (t) addEdge(0, 1, [arc(a, start.th, t.th), t.seg, arc(b, t.th, goal.th)]);
      }
      for (const b of disks) {
        const t = tangent(a, b);
        if (!t) continue;
        const segs = [arc(a, start.th, t.th), t.seg];
        if (free(segs, world)) addEdge(0, nodeOn(b, t.th), segs);
      }
    }
    for (const a of disks) {
      for (const b of disks) {
        if (a.obstacle === b.obstacle) continue;
        const t = tangent(a, b);
        if (t && free([t.seg], world)) addEdge(nodeOn(a, t.th), nodeOn(b, t.th), [t.seg]);
      }
      for (const b of goals) {
        const t = tangent(a, b);
        if (!t) continue;
        const segs = [t.seg, arc(b, t.th, goal.th)];
        if (free(segs, world)) addEdge(nodeOn(a, t.th), 1, segs);
      }
    }
    // Arcs between consecutive points on each disk, in the direction of travel.
    for (const c of disks) {
      c.on.sort((p, q) => mod2pi(c.s * p.th) - mod2pi(c.s * q.th));
      for (let i = 0; i < c.on.length && c.on.length > 1; i++) {
        const p = c.on[i], q = c.on[(i + 1) % c.on.length];
        addEdge(p.id, q.id, [arc(c, p.th, q.th)]);
      }
    }

    const dist = adj.map(() => Infinity), prev = adj.map(() => null), done = adj.map(() => false);
    dist[0] = 0;
    for (;;) {
      let u = -1;
      for (let i = 0; i < adj.length; i++) if (!done[i] && dist[i] < Infinity && (u < 0 || dist[i] < dist[u])) u = i;
      if (u < 0 || u === 1) break;
      done[u] = true;
      for (const e of adj[u]) if (dist[u] + e.len < dist[e.v]) { dist[e.v] = dist[u] + e.len; prev[e.v] = e; }
    }
    let path = null;
    if (prev[1]) {
      const segs = [];
      for (let e = prev[1]; e; e = prev[e.u]) segs.unshift(...e.segs);
      path = { segs: segs.filter((g) => g.len > 1e-9), len: dist[1] };
    }
    return { edges, path, nodes: adj.length };
  }

  function samplePath(segs, step) {
    const pts = [];
    for (const g of segs) {
      const n = Math.max(1, Math.ceil(g.len / step));
      for (let k = 0; k <= n; k++) pts.push(poseAt(g, g.len * k / n));
    }
    return pts;
  }

  return { plan, poseAt, samplePath, pointFree, turnCircle };
})();
