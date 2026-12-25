// Heuristics for the Dubins traveling salesman problem (no DOM code).
// Requires DubinsCore (js/dubins-core.js). A target is {x, y}, a
// configuration is {x, y, th}, and a tour is closed.
// Alternating Algorithm: Savla, Frazzoli, and Bullo, ACC 2005.
// Nearest neighbor and heading discretization: Le Ny, Feron, and Frazzoli,
// IEEE TAC 2012.

const DubinsTSP = (() => {
  const TAU = 2 * Math.PI;
  const wrap = (a) => ((a % TAU) + TAU) % TAU;
  // A turn that differs from a full circle only by round-off is zero.
  const snap = (a) => (a > TAU - 1e-7 ? 0 : a);

  // Shortest Dubins path between two configurations.
  function path(a, b, r) {
    const dx = b.x - a.x, dy = b.y - a.y;
    const d = Math.hypot(dx, dy) / r;
    const line = d > 0 ? Math.atan2(dy, dx) : 0;
    const c = DubinsCore.candidates(wrap(a.th - line), wrap(b.th - line), d);
    let best = null;
    for (const word in c) {
      const s = c[word];
      const tpq = [snap(s[0]), word[1] === 'S' ? s[1] : snap(s[1]), snap(s[2])];
      const length = (tpq[0] + tpq[1] + tpq[2]) * r;
      if (!best || length < best.length) best = { word, tpq, length };
    }
    return best;
  }

  const dist = (p, q) => Math.hypot(p.x - q.x, p.y - q.y);
  const heading = (p, q) => Math.atan2(q.y - p.y, q.x - p.x);

  function cycleLength(pts, order) {
    let s = 0;
    for (let i = 0; i < order.length; i++) s += dist(pts[order[i]], pts[order[(i + 1) % order.length]]);
    return s;
  }

  // Exact Euclidean tour by the Held-Karp dynamic program.
  function heldKarp(pts) {
    const n = pts.length, m = n - 1, full = 1 << m;
    const cost = new Float64Array(full * m).fill(Infinity);
    const prev = new Int8Array(full * m).fill(-1);
    for (let j = 0; j < m; j++) cost[(1 << j) * m + j] = dist(pts[0], pts[j + 1]);
    for (let set = 1; set < full; set++) {
      for (let j = 0; j < m; j++) {
        const c = cost[set * m + j];
        if (c === Infinity) continue;
        for (let k = 0; k < m; k++) {
          if (set & (1 << k)) continue;
          const id = (set | (1 << k)) * m + k, v = c + dist(pts[j + 1], pts[k + 1]);
          if (v < cost[id]) { cost[id] = v; prev[id] = j; }
        }
      }
    }
    let end = 0, best = Infinity;
    for (let j = 0; j < m; j++) {
      const v = cost[(full - 1) * m + j] + dist(pts[j + 1], pts[0]);
      if (v < best) { best = v; end = j; }
    }
    const order = [];
    for (let set = full - 1, j = end; j >= 0;) {
      order.push(j + 1);
      const p = prev[set * m + j];
      set ^= 1 << j;
      j = p;
    }
    order.push(0);
    return order.reverse();
  }

  // All orders obtained by moving a segment of up to three entries (possibly
  // reversed) or by reversing a longer segment. Entry 0 stays first.
  function neighbors(order) {
    const n = order.length, out = [];
    for (let len = 1; len <= 3; len++) {
      for (let i = 1; i + len <= n; i++) {
        const seg = order.slice(i, i + len);
        const rest = order.slice(0, i).concat(order.slice(i + len));
        for (let k = 1; k <= rest.length; k++) {
          if (k !== i) out.push(rest.slice(0, k).concat(seg, rest.slice(k)));
          if (len > 1) out.push(rest.slice(0, k).concat(seg.slice().reverse(), rest.slice(k)));
        }
      }
    }
    for (let i = 1; i < n; i++) {
      for (let j = i + 4; j <= n; j++) {
        out.push(order.slice(0, i).concat(order.slice(i, j).reverse(), order.slice(j)));
      }
    }
    return out;
  }

  // Exact for up to 12 targets, and a local search from several
  // nearest-neighbor starts otherwise.
  function etsp(pts) {
    const n = pts.length;
    if (n <= 12) {
      const order = heldKarp(pts);
      return { order, length: cycleLength(pts, order), exact: true };
    }
    let best = null, bestL = Infinity;
    for (let s = 0; s < n; s += 4) {
      const order = [s], left = new Set(pts.keys());
      left.delete(s);
      while (left.size) {
        let pick = -1;
        for (const j of left) if (pick < 0 || dist(pts[order[order.length - 1]], pts[j]) < dist(pts[order[order.length - 1]], pts[pick])) pick = j;
        order.push(pick);
        left.delete(pick);
      }
      let cur = order.slice(order.indexOf(0)).concat(order.slice(0, order.indexOf(0)));
      let curL = cycleLength(pts, cur), improved = true;
      while (improved) {
        improved = false;
        for (const cand of neighbors(cur)) {
          const L = cycleLength(pts, cand);
          if (L < curL - 1e-9) { cur = cand; curL = L; improved = true; break; }
        }
      }
      if (curL < bestL) { best = cur; bestL = curL; }
    }
    return { order: best, length: bestL, exact: false };
  }

  function tourLength(configs, r) {
    let s = 0;
    for (let i = 0; i < configs.length; i++) s += path(configs[i], configs[(i + 1) % configs.length], r).length;
    return s;
  }

  // Heading at each target (indexed by target) from the Alternating
  // Algorithm: every other edge of the Euclidean tour is kept straight.
  function alternatingHeadings(pts, order) {
    const n = order.length, th = new Array(n);
    for (let i = 0; i < n; i += 2) {
      const a = order[i], b = order[(i + 1) % n];
      th[a] = heading(pts[a], pts[b]);
      if (i + 1 < n) th[b] = th[a];
    }
    return th;
  }

  function alternating(pts, order, r) {
    const th = alternatingHeadings(pts, order);
    const configs = order.map((i) => ({ x: pts[i].x, y: pts[i].y, th: th[i] }));
    return { order: order.slice(), configs, length: tourLength(configs, r) };
  }

  // Visit the closest unvisited target in the Dubins metric, with the arrival
  // heading chosen among m uniformly spaced values. The initial heading points
  // from the first target toward its closest Euclidean neighbor.
  function nearestNeighbor(pts, r, m = 90) {
    let first = 1;
    for (let j = 2; j < pts.length; j++) if (dist(pts[0], pts[j]) < dist(pts[0], pts[first])) first = j;
    const order = [0];
    const configs = [{ x: pts[0].x, y: pts[0].y, th: heading(pts[0], pts[first]) }];
    const left = new Set(pts.keys());
    left.delete(0);
    while (left.size) {
      const here = configs[configs.length - 1];
      let best = Infinity, pick = null, idx = -1;
      for (const j of left) {
        for (let k = 0; k < m; k++) {
          const q = { x: pts[j].x, y: pts[j].y, th: (TAU * k) / m };
          const L = path(here, q, r).length;
          if (L < best) { best = L; pick = q; idx = j; }
        }
      }
      order.push(idx);
      configs.push(pick);
      left.delete(idx);
    }
    return { order, configs, length: tourLength(configs, r) };
  }

  // Sampled configurations for every target: k uniform headings plus the
  // Alternating Algorithm heading, at the target and, when delta > 0, at m
  // points on the circle of radius delta around it.
  function samples(pts, k, extra, delta = 0, m = 8) {
    return pts.map((p, i) => {
      const where = [{ x: p.x, y: p.y }];
      if (delta > 0) for (let j = 0; j < m; j++) where.push({ x: p.x + delta * Math.cos((TAU * j) / m), y: p.y + delta * Math.sin((TAU * j) / m) });
      const ths = [];
      for (let h = 0; h < k; h++) ths.push((TAU * h) / k);
      if (extra) ths.push(extra[i]);
      const set = [];
      for (const w of where) for (const th of ths) set.push({ x: w.x, y: w.y, th });
      return set;
    });
  }

  // Pairwise Dubins lengths between sample sets, computed when first needed.
  function lengthTable(sets, r) {
    const cache = new Map(), n = sets.length;
    return (i, j) => {
      let d = cache.get(i * n + j);
      if (!d) {
        const A = sets[i], B = sets[j];
        d = new Float64Array(A.length * B.length);
        for (let a = 0; a < A.length; a++) for (let b = 0; b < B.length; b++) d[a * B.length + b] = path(A[a], B[b], r).length;
        cache.set(i * n + j, d);
      }
      return d;
    };
  }

  // Shortest closed tour through one sample per target in the given order
  // (dynamic program, repeated for every sample of the first target). Returns
  // null if no tour is shorter than bound.
  function bestHeadings(sets, table, order, bound = Infinity) {
    const n = order.length, S = sets[0].length;
    let best = bound, choice = null;
    let cost = new Float64Array(S), next = new Float64Array(S);
    const back = [];
    for (let i = 0; i < n; i++) back.push(new Int32Array(S));
    for (let s = 0; s < S; s++) {
      cost.fill(Infinity);
      cost[s] = 0;
      let alive = true;
      for (let i = 1; i < n && alive; i++) {
        const d = table(order[i - 1], order[i]);
        next.fill(Infinity);
        for (let a = 0; a < S; a++) {
          const c = cost[a];
          if (c >= best) continue;
          for (let b = 0; b < S; b++) {
            const v = c + d[a * S + b];
            if (v < next[b]) { next[b] = v; back[i][b] = a; }
          }
        }
        [cost, next] = [next, cost];
        alive = cost.some((v) => v < best);
      }
      if (!alive) continue;
      const d = table(order[n - 1], order[0]);
      let end = -1;
      for (let a = 0; a < S; a++) {
        const v = cost[a] + d[a * S + s];
        if (v < best - 1e-12) { best = v; end = a; }
      }
      if (end >= 0) {
        choice = new Array(n);
        for (let i = n - 1, a = end; i >= 0; a = back[i][a], i--) choice[i] = i ? a : s;
      }
    }
    if (!choice) return null;
    return { order: order.slice(), configs: order.map((t, i) => sets[t][choice[i]]), length: best };
  }

  // Local search over the visiting order, with the headings re-optimized by
  // the dynamic program for every candidate order.
  function searchOrder(sets, table, starts) {
    let cur = null;
    for (const o of starts) cur = bestHeadings(sets, table, o, cur ? cur.length : Infinity) || cur;
    let improved = true;
    while (improved) {
      improved = false;
      for (const cand of neighbors(cur.order)) {
        const res = bestHeadings(sets, table, cand, cur.length - 1e-9);
        if (res) { cur = res; improved = true; break; }
      }
    }
    return cur;
  }

  // Polyline of a closed tour.
  function sampleTour(configs, r, step = 0.04) {
    let pts = [];
    configs.forEach((c, i) => {
      const p = path(c, configs[(i + 1) % configs.length], r);
      pts = pts.concat(DubinsCore.samplePath(c, p.word, p.tpq, r, step));
    });
    return pts;
  }

  return { path, etsp, heldKarp, cycleLength, neighbors, tourLength, alternatingHeadings, alternating, nearestNeighbor, samples, lengthTable, bestHeadings, searchOrder, sampleTour };
})();
