// Dubins orienteering with sampled headings: the closed tour from a depot that
// collects the largest score within a length budget. No DOM access.
// Requires dubins-core.js, path-to-circle.js, and dtspn.js.

const Orienteering = (() => {
  const TAU = 2 * Math.PI, H = 8;

  // Exact over the sampled headings (dynamic program over visited subsets).
  function solve(depot, targets, budget, r) {
    const n = targets.length;
    const pose = (i, h) => ({ x: targets[i].x, y: targets[i].y, th: h * TAU / H });
    const node = [];
    for (let i = 0; i < n; i++) for (let h = 0; h < H; h++) node.push(pose(i, h));
    const len = node.map((a) => node.map((b) => DTSPN.leg(a, b, r).length));
    const out = node.map((a) => DTSPN.leg(depot, a, r).length), home = node.map((a) => DTSPN.leg(a, depot, r).length);
    const size = 1 << n, cost = new Float64Array(size * n * H).fill(Infinity), from = new Int32Array(size * n * H).fill(-1);
    for (let i = 0; i < n * H; i++) cost[(1 << (i / H | 0)) * n * H + i] = out[i];
    let best = { score: 0, length: 0, end: -1, mask: 0 };
    for (let mask = 1; mask < size; mask++) {
      let score = 0;
      for (let i = 0; i < n; i++) if (mask >> i & 1) score += targets[i].score;
      for (let a = 0; a < n * H; a++) {
        const c = cost[mask * n * H + a];
        if (c > budget) continue;
        const total = c + home[a];
        if (total <= budget && (score > best.score || (score === best.score && total < best.length))) best = { score, length: total, end: a, mask };
        for (let j = 0; j < n; j++) {
          if (mask >> j & 1) continue;
          for (let h = 0; h < H; h++) {
            const b = j * H + h, key = (mask | 1 << j) * n * H + b, v = c + len[a][b];
            if (v < cost[key]) { cost[key] = v; from[key] = a; }
          }
        }
      }
    }
    const poses = [], order = [];
    for (let a = best.end, mask = best.mask; a >= 0;) {
      poses.unshift(node[a]); order.unshift(a / H | 0);
      const prev = from[mask * n * H + a]; mask ^= 1 << (a / H | 0); a = prev;
    }
    const tour = best.end < 0 ? [] : [depot, ...poses, depot];
    const legs = tour.slice(1).map((b, i) => ({ start: tour[i], ...DTSPN.leg(tour[i], b, r) }));
    return { score: best.score, length: best.length, order, legs };
  }

  return { solve };
})();
