// Shortest Dubins path from a point on one circular arc to a point on another
// arc, tangent to both arcs. No DOM access. Needs dubins-core.js and
// path-to-circle.js.
//
// Problem: S. G. Manyam and D. W. Casbeer, "On shortest arc-to-arc Dubins
// path," IEEE ICRA, 2023. The analytical solution of the paper is not used
// here. The two arc angles are found numerically. Written for dubinspaths.com.
//
// An arc is {x, y, radius, from, span}, with angles in radians measured
// counterclockwise. A direction is +1 (counterclockwise) or -1 (clockwise).

const ArcToArc = (() => {
  const TAU = 2 * Math.PI;
  const GRID = 180, DRAG_GRID = 60, SEEDS = 3, ITERATIONS = 30;
  const WORDS = ['LRL', 'LSL', 'LSR', 'RLR', 'RSL', 'RSR'];

  const pose = (arc, dir, a) => PathToCircle.endPose(arc, arc.radius, dir, a);

  // Minimum of f on [a, b]: samples, then golden section at the two best.
  function search(f, a, b, samples) {
    if (b - a < 1e-12) return [a, f(a)];
    const step = (b - a) / samples;
    const values = Array.from({ length: samples + 1 }, (_, i) => f(a + i * step));
    let best = 0;
    values.forEach((v, i) => { if (v < values[best]) best = i; });
    let x = a + best * step, fx = values[best];
    const local = values.map((v, i) => i).filter((i) => values[i] < Infinity
      && values[i] <= values[Math.max(i - 1, 0)] && values[i] <= values[Math.min(i + 1, samples)]);
    local.sort((i, j) => values[i] - values[j]);
    const g = (Math.sqrt(5) - 1) / 2;
    for (const i of local.slice(0, 2)) {
      let lo = a + Math.max(i - 1, 0) * step, hi = a + Math.min(i + 1, samples) * step;
      let x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = f(x1), f2 = f(x2);
      for (let n = 0; n < ITERATIONS; n++) {
        if (f1 <= f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - g * (hi - lo); f1 = f(x1); }
        else { lo = x1; x1 = x2; f1 = f2; x2 = lo + g * (hi - lo); f2 = f(x2); }
      }
      const [y, fy] = f1 <= f2 ? [x1, f1] : [x2, f2];
      if (fy < fx) { x = y; fx = fy; }
    }
    return [x, fx];
  }

  // The best path found for each word, sorted by length.
  function candidates(arc1, dir1, arc2, dir2, r, grid = GRID) {
    const angles = [arc1, arc2].map((arc) => Array.from({ length: grid + 1 }, (_, i) => arc.from + arc.span * i / grid));
    const starts = angles[0].map((a) => pose(arc1, dir1, a)), goals = angles[1].map((a) => pose(arc2, dir2, a));
    const table = starts.map((p0) => goals.map((p1) => PathToCircle.words(p0, p1, r)));
    // Angle interval around grid index i, kept on the arc.
    const around = (arc, i) => {
      const step = arc.span / grid;
      let lo = arc.from + (i - 1.5) * step, hi = arc.from + (i + 1.5) * step;
      if (arc.span < TAU - 1e-9) { lo = Math.max(lo, arc.from); hi = Math.min(hi, arc.from + arc.span); }
      return [lo, hi];
    };

    const out = [];
    for (const word of WORDS) {
      const values = table.map((row) => row.map((w) => (w[word] ? w[word].length : Infinity)));
      const minima = [];
      for (let i = 0; i <= grid; i++) {
        for (let j = 0; j <= grid; j++) {
          const v = values[i][j];
          if (v === Infinity) continue;
          let low = true;
          for (let m = Math.max(i - 1, 0); low && m <= Math.min(i + 1, grid); m++) {
            for (let n = Math.max(j - 1, 0); n <= Math.min(j + 1, grid); n++) if (values[m][n] < v) { low = false; break; }
          }
          if (low) minima.push([v, i, j]);
        }
      }
      minima.sort((a, b) => a[0] - b[0]);
      let best = null;
      for (const [v, i, j] of minima.slice(0, SEEDS)) {
        const length = (a, b) => {
          const w = PathToCircle.words(pose(arc1, dir1, a), pose(arc2, dir2, b), r)[word];
          return w ? w.length : Infinity;
        };
        const inner = (a) => search((b) => length(a, b), ...around(arc2, j), 8);
        let [a, value] = search((x) => inner(x)[1], ...around(arc1, i), 12);
        let b = inner(a)[0];
        if (v < value) { a = angles[0][i]; b = angles[1][j]; value = v; }
        if (!best || value < best.value) best = { value, a, b };
      }
      if (!best) continue;
      const start = pose(arc1, dir1, best.a), end = pose(arc2, dir2, best.b);
      out.push({ word, length: best.value, angles: [best.a, best.b], tpq: PathToCircle.words(start, end, r)[word].tpq, start, end });
    }
    return out.sort((a, b) => a.length - b.length);
  }

  return { GRID, DRAG_GRID, WORDS, pose, candidates };
})();
