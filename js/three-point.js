// Shortest Dubins path through three points, with given headings at the first
// and last points and a free heading at the middle point. No DOM access.
//
// Problem: Z. Chen and T. Shima, "Shortest Dubins paths through three points,"
// Automatica, 105, 2019. The middle heading is found here by a one-dimensional
// numerical search, separately for each pair of Dubins words. Requires
// dubins-core.js and path-to-circle.js.

const ThreePoint = (() => {
  const TAU = 2 * Math.PI;
  const { GRID, WORDS, words, minimize } = PathToCircle;

  // Headings at mid if it lies on a turning circle of the start or goal.
  function arcHeadings(p0, mid, p1, r) {
    const out = [];
    for (const { x, y, th } of [p0, p1]) {
      for (const s of [1, -1]) {
        const cx = x - s * r * Math.sin(th), cy = y + s * r * Math.cos(th);
        if (Math.abs(Math.hypot(mid.x - cx, mid.y - cy) - r) < 1e-9 * r) {
          out.push(Math.atan2(mid.y - cy, mid.x - cx) + s * Math.PI / 2);
        }
      }
    }
    return out;
  }

  // The best path of each pair of words, sorted by length. p0, p1: {x, y, th};
  // mid: {x, y}.
  function candidates(p0, mid, p1, r) {
    const pose = (th) => ({ x: mid.x, y: mid.y, th });
    const first = [], second = [], out = [];
    for (let i = 0; i < GRID; i++) {
      first.push(words(p0, pose(i * TAU / GRID), r));
      second.push(words(pose(i * TAU / GRID), p1, r));
    }
    for (const w1 of WORDS) {
      for (const w2 of WORDS) {
        const values = first.map((a, i) => (a[w1] && second[i][w2] ? a[w1].length + second[i][w2].length : Infinity));
        const f = (th) => {
          const a = words(p0, pose(th), r)[w1], b = words(pose(th), p1, r)[w2];
          return a && b ? a.length + b.length : Infinity;
        };
        let best = minimize(values, f);
        // An isolated minimum at these headings is missed by the sampling.
        for (const th of arcHeadings(p0, mid, p1, r)) {
          const value = f(th);
          if (value < Infinity && (!best || value < best.value - 1e-9)) best = { x: th, value };
        }
        if (!best) continue;
        const m = pose(best.x);
        out.push({
          words: [w1, w2], heading: DubinsCore.mod2pi(best.x), length: best.value,
          tpq: [words(p0, m, r)[w1].tpq, words(m, p1, r)[w2].tpq],
        });
      }
    }
    return out.sort((a, b) => a.length - b.length);
  }

  return { candidates };
})();
