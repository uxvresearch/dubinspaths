// Shortest Dubins path ending with a point of interest inside a range interval
// and a camera field of view. No DOM access. Requires dubins-core.js.
// JavaScript version of code/range_fov.py.

const RangeFov = (() => {
  const TAU = 2 * Math.PI;
  const SIGN = { L: 1, S: 0, R: -1 };

  function move(p, letter, length, r) {
    const s = SIGN[letter];
    if (!s) return { x: p.x + length * Math.cos(p.th), y: p.y + length * Math.sin(p.th), th: p.th };
    const th = p.th + s * length / r;
    return { x: p.x + s * r * (Math.sin(th) - Math.sin(p.th)), y: p.y - s * r * (Math.cos(th) - Math.cos(p.th)), th };
  }

  // c: {dmin, dmax, fov, mount}, angles in radians.
  function feasible(q, goal, c) {
    const dx = goal.x - q.x, dy = goal.y - q.y, d = Math.hypot(dx, dy);
    if (d < c.dmin - 1e-9 || d > c.dmax + 1e-9) return false;
    const off = Math.atan2(dy, dx) - q.th - c.mount;
    return Math.abs(Math.atan2(Math.sin(off), Math.cos(off))) <= c.fov / 2 + 1e-9;
  }

  // Paths of at most two segments.
  function twoSegments(p0, goal, r, c, step = 0.02) {
    const straight = Math.hypot(goal.x - p0.x, goal.y - p0.y) + c.dmax + 4 * r;
    const longest = { L: TAU * r, R: TAU * r, S: straight };
    let best = { length: Infinity };
    function tryFirst(word, a) {
      if (a >= best.length) return;
      const mid = move(p0, word[0], a, r), top = Math.min(longest[word[1]], best.length - a);
      let hi = -1;
      for (let i = 0; i * step <= top + step; i++) {
        if (feasible(move(mid, word[1], i * step, r), goal, c)) { hi = i * step; break; }
      }
      if (hi < 0) return;
      let lo = Math.max(hi - step, 0);
      for (let n = 0; n < 30; n++) {
        const m = (lo + hi) / 2;
        if (feasible(move(mid, word[1], m, r), goal, c)) hi = m; else lo = m;
      }
      if (a + hi < best.length) best = { length: a + hi, word, a, b: hi };
    }
    for (const word of ['LS', 'RS', 'SL', 'SR', 'LR', 'RL']) {
      for (let i = 0; i * step <= longest[word[0]] + step; i++) tryFirst(word, i * step);
    }
    if (!best.word) return best;
    for (const half of [step, step / 20]) {
      const { word, a } = best;
      for (let i = -20; i <= 20; i++) tryFirst(word, Math.max(a + i * half / 20, 0));
    }
    best.end = move(move(p0, best.word[0], best.a, r), best.word[1], best.b, r);
    return best;
  }

  // Dubins paths to sampled final poses z = [range, bearing, offset].
  function poseSearch(p0, goal, r, c, seeds = 40) {
    const low = [c.dmin, -Infinity, -c.fov / 2], high = [c.dmax, Infinity, c.fov / 2];
    const pose = (z) => ({ x: goal.x + z[0] * Math.cos(z[1]), y: goal.y + z[0] * Math.sin(z[1]), th: z[1] + Math.PI - c.mount + z[2] });
    const cost = (z) => DubinsCore.shortestPath(p0, pose(z), r).length;
    const grid = [];
    for (let i = 0; i < 7; i++) for (let j = 0; j < 96; j++) for (let m = 0; m < 7; m++) {
      const z = [c.dmin + (c.dmax - c.dmin) * i / 6, TAU * j / 96, c.fov * (m / 6 - 0.5)];
      grid.push({ value: cost(z), z });
    }
    grid.sort((a, b) => a.value - b.value);
    const moves = [];
    for (let i = -1; i <= 1; i++) for (let j = -1; j <= 1; j++) for (let m = -1; m <= 1; m++) if (i || j || m) moves.push([i, j, m]);
    let best = grid[0];
    for (let { value, z } of grid.slice(0, seeds)) {
      const h = [(c.dmax - c.dmin) / 6, TAU / 96, c.fov / 6];
      for (let n = 0; n < 200 && Math.max(...h) >= 1e-6; n++) {
        let next = null;
        for (const m of moves) {
          const trial = z.map((q, i) => Math.min(Math.max(q + m[i] * h[i], low[i]), high[i]));
          const v = cost(trial);
          if (!next || v < next.value) next = { value: v, z: trial };
        }
        if (next.value < value - 1e-10) ({ value, z } = next);
        else h.forEach((q, i) => { h[i] = q / 2; });
      }
      if (value < best.value) best = { value, z };
    }
    const end = pose(best.z), found = DubinsCore.shortestPath(p0, end, r);
    return { length: found.length, path: found.word, tpq: found.tpq, end };
  }

  // Returns {length, word, path, tpq, end}. path and tpq are for samplePath,
  // and word lists the segments of nonzero length.
  function solve(p0, goal, r, c) {
    if (feasible(p0, goal, c)) return { length: 0, word: '', path: 'SSS', tpq: [0, 0, 0], end: p0 };
    const short = twoSegments(p0, goal, r, c), full = poseSearch(p0, goal, r, c);
    const out = short.length <= full.length + 1e-6
      ? { length: short.length, path: short.word + 'S', tpq: [short.a / r, short.b / r, 0], end: short.end }
      : full;
    out.word = [...out.path].filter((_, i) => out.tpq[i] > 1e-4).join('');
    return out;
  }

  return { move, feasible, twoSegments, poseSearch, solve };
})();
