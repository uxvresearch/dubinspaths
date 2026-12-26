// Path search for a Dubins car with a limit on an integral along the path. No
// DOM access. Needs dubins-core.js.
//
// Problem and algorithm: S. G. Manyam, D. W. Casbeer, and C. Taylor, "Hybrid
// Theta*: Motion planning for Dubins vehicles with integral constraints," IEEE
// Robotics and Automation Letters, 2025. This is a simplified version written
// for dubinspaths.com. The authors' code is at
// https://github.com/manyamgupta/HybridThetaStar

const HybridTheta = (() => {
  const TAU = 2 * Math.PI, HALF = 6, SNAP = 1e-7;
  const STEP = 0.5, CELL = 0.4, HEADINGS = 24, DS = 0.1, FOCAL = 1.1, LIMIT = 15000;

  // Rate of exposure at (x, y). sources: [{x, y, sigma}].
  function rate(x, y, sources) {
    let q = 0;
    for (const s of sources) q += Math.exp(-((x - s.x) ** 2 + (y - s.y) ** 2) / (2 * s.sigma ** 2));
    return q;
  }

  // All Dubins paths from p to q, shortest first.
  function paths(p, q, r) {
    const dx = q.x - p.x, dy = q.y - p.y, base = Math.atan2(dy, dx);
    const raw = DubinsCore.candidates(DubinsCore.mod2pi(p.th - base), DubinsCore.mod2pi(q.th - base), Math.hypot(dx, dy) / r);
    return Object.keys(raw).map((word) => {
      // Arcs within SNAP of a full turn are set to zero.
      const tpq = raw[word].map((v, i) => (word[i] !== 'S' && v > TAU - SNAP ? 0 : v));
      return { word, tpq, length: (tpq[0] + tpq[1] + tpq[2]) * r };
    }).sort((a, b) => a.length - b.length);
  }

  // Integral of the rate along a path of three segments, by the trapezoidal
  // rule with steps of at most ds. Infinity if the path leaves the square.
  function exposure(p, path, r, sources, ds = DS) {
    let { x, y, th } = p, total = 0, prev = rate(x, y, sources);
    if (Math.abs(x) > HALF || Math.abs(y) > HALF) return Infinity;
    for (let i = 0; i < path.word.length; i++) {
      const length = path.tpq[i] * r;
      if (length <= 0) continue;
      const n = Math.ceil(length / ds), h = length / n;
      const s = path.word[i] === 'L' ? 1 : path.word[i] === 'R' ? -1 : 0;
      const x0 = x, y0 = y, th0 = th;
      for (let j = 1; j <= n; j++) {
        const d = j * h;
        if (s) {
          th = th0 + s * d / r;
          x = x0 + s * r * (Math.sin(th) - Math.sin(th0));
          y = y0 - s * r * (Math.cos(th) - Math.cos(th0));
        } else {
          x = x0 + d * Math.cos(th0);
          y = y0 + d * Math.sin(th0);
        }
        if (Math.abs(x) > HALF || Math.abs(y) > HALF) return Infinity;
        const next = rate(x, y, sources);
        total += h * (prev + next) / 2;
        prev = next;
      }
    }
    return total;
  }

  function advance(p, letter, r) {
    const s = letter === 'L' ? 1 : letter === 'R' ? -1 : 0;
    if (!s) return { x: p.x + STEP * Math.cos(p.th), y: p.y + STEP * Math.sin(p.th), th: p.th };
    const th = p.th + s * STEP / r;
    return { x: p.x + s * r * (Math.sin(th) - Math.sin(p.th)), y: p.y - s * r * (Math.cos(th) - Math.cos(p.th)), th };
  }

  // Binary heap ordered by f.
  function push(heap, node) {
    let i = heap.length;
    heap.push(node);
    while (i > 0) {
      const up = (i - 1) >> 1;
      if (heap[up].f <= node.f) break;
      heap[i] = heap[up]; i = up;
    }
    heap[i] = node;
  }
  function removeAt(heap, i) {
    const out = heap[i], node = heap.pop();
    if (i === heap.length) return out;
    while (i > 0 && heap[(i - 1) >> 1].f > node.f) { heap[i] = heap[(i - 1) >> 1]; i = (i - 1) >> 1; }
    for (;;) {
      let c = 2 * i + 1;
      if (c >= heap.length) break;
      if (c + 1 < heap.length && heap[c + 1].f < heap[c].f) c++;
      if (heap[c].f >= node.f) break;
      heap[i] = heap[c]; i = c;
    }
    heap[i] = node;
    return out;
  }

  // Focal selection: among labels with f at most FOCAL times the smallest f,
  // the one with the smallest exposure.
  function focal(heap) {
    const bound = FOCAL * heap[0].f, stack = [0];
    let best = 0;
    while (stack.length) {
      const i = stack.pop();
      if (i >= heap.length || heap[i].f > bound) continue;
      if (heap[i].e < heap[best].e) best = i;
      stack.push(2 * i + 1, 2 * i + 2);
    }
    return removeAt(heap, best);
  }

  // Returns {found, segments: [{from, word, tpq}], length, exposure, expanded}.
  function search(start, goal, r, sources, budget, select = 'label') {
    if (Math.abs(start.x) > HALF || Math.abs(start.y) > HALF || Math.abs(goal.x) > HALF || Math.abs(goal.y) > HALF) {
      return { found: false, segments: [], expanded: 0, exhausted: true };
    }
    const cells = new Map(), heap = [];
    const key = (p) => Math.floor((p.x + HALF) / CELL) + ',' + Math.floor((p.y + HALF) / CELL) + ','
      + Math.floor(DubinsCore.mod2pi(p.th) / (TAU / HEADINGS));

    // A label is kept unless another label in the same cell has both a
    // length and an exposure that are no larger.
    function insert(node) {
      const id = key(node.pose), labels = cells.get(id) || [];
      if (labels.some((n) => n.g <= node.g + 1e-9 && n.e <= node.e + 1e-9)) return;
      const rest = labels.filter((n) => !(node.g <= n.g && node.e <= n.e && (n.dead = true)));
      rest.push(node);
      cells.set(id, rest);
      node.f = node.g + paths(node.pose, goal, r)[0].length;
      push(heap, node);
    }

    insert({ pose: start, g: 0, e: 0, parent: null });
    let expanded = 0;
    while (heap.length && expanded < LIMIT) {
      const node = select === 'focal' ? focal(heap) : removeAt(heap, 0);
      if (node.dead) continue;
      expanded++;

      // Try to reach the goal directly with the shortest Dubins path.
      const last = paths(node.pose, goal, r)[0];
      const rest = exposure(node.pose, last, r, sources);
      if (node.e + rest <= budget) {
        const segments = [{ from: node.pose, word: last.word, tpq: last.tpq }];
        for (let n = node; n.parent; n = n.parent) segments.unshift({ from: n.parent.pose, ...n.edge });
        return { found: true, segments, length: node.g + last.length, exposure: node.e + rest, expanded };
      }

      for (const letter of 'LSR') {
        const pose = advance(node.pose, letter, r);
        const edge = { word: letter + 'SS', tpq: [STEP / r, 0, 0] };
        const e = node.e + exposure(node.pose, edge, r, sources);
        if (e === Infinity) continue;
        let child = { pose, g: node.g + STEP, e, parent: node, edge };
        // Theta* step: connect to the grandparent if that does not increase
        // the exposure.
        if (node.parent) {
          const short = paths(node.parent.pose, pose, r)[0];
          const eShort = node.parent.e + exposure(node.parent.pose, short, r, sources);
          if (eShort <= e && node.parent.g + short.length <= child.g) {
            child = { pose, g: node.parent.g + short.length, e: eShort, parent: node.parent, edge: { word: short.word, tpq: short.tpq } };
          }
        }
        if (child.e <= budget) insert(child);
      }
    }
    return { found: false, segments: [], expanded, exhausted: !heap.length };
  }

  return { STEP, CELL, HEADINGS, FOCAL, LIMIT, rate, paths, exposure, advance, search };
})();
