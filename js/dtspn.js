// Closed Dubins tour through disks (Dubins TSP with neighborhoods), sampled.
// No DOM access. Requires dubins-core.js and path-to-circle.js.

const DTSPN = (() => {
  const TAU = 2 * Math.PI, POINTS = 8, HEADINGS = 8;

  // Shortest closed order of the disk centers (all permutations).
  function order(c) {
    let best = null;
    const d = (a, b) => Math.hypot(c[a].x - c[b].x, c[a].y - c[b].y);
    (function visit(seq, rest) {
      if (!rest.length) {
        const len = seq.reduce((s, a, i) => s + d(a, seq[(i + 1) % seq.length]), 0);
        if (!best || len < best.len) best = { seq, len };
        return;
      }
      rest.forEach((x) => visit(seq.concat(x), rest.filter((y) => y !== x)));
    })([0], c.map((_, i) => i).slice(1));
    return best.seq;
  }

  // Sampled configurations of one disk: the center and boundary points.
  function samples(c, rho) {
    const pts = [{ x: c.x, y: c.y }];
    if (rho > 0) for (let i = 0; i < POINTS; i++) pts.push({ x: c.x + rho * Math.cos(i * TAU / POINTS), y: c.y + rho * Math.sin(i * TAU / POINTS) });
    return pts.flatMap((p) => Array.from({ length: HEADINGS }, (_, h) => ({ x: p.x, y: p.y, th: h * TAU / HEADINGS })));
  }

  const leg = (a, b, r) => {
    let best = null;
    const all = PathToCircle.words(a, b, r);
    for (const word in all) if (!best || all[word].length < best.length) best = { word, ...all[word] };
    return best;
  };

  // Shortest closed tour over the samples in the given order (dynamic program).
  function solve(centers, rho, r) {
    const seq = order(centers), sets = seq.map((i) => samples(centers[i], rho)), n = sets.length;
    const tables = sets.map((set, i) => set.map((a) => sets[(i + 1) % n].map((b) => leg(a, b, r).length)));
    let best = null;
    for (let s = 0; s < sets[0].length; s++) {
      let cost = sets[0].map((_, j) => (j === s ? 0 : Infinity));
      const back = [];
      for (let i = 0; i < n; i++) {
        const next = new Array(sets[(i + 1) % n].length).fill(Infinity), from = [];
        cost.forEach((v, j) => {
          if (v === Infinity) return;
          tables[i][j].forEach((len, k) => { if (v + len < next[k]) { next[k] = v + len; from[k] = j; } });
        });
        cost = next; back.push(from);
      }
      if (!best || cost[s] < best.length) {
        const idx = [];
        let k = s;
        for (let i = n - 1; i >= 0; i--) { k = back[i][k]; idx[i] = k; }
        best = { length: cost[s], poses: idx.map((j, i) => sets[i][j]) };
      }
    }
    best.legs = best.poses.map((a, i) => ({ start: a, ...leg(a, best.poses[(i + 1) % n], r) }));
    best.order = seq;
    return best;
  }

  return { order, samples, leg, solve };
})();
