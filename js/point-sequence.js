// Bounds on the shortest Dubins path through an ordered sequence of points with
// free headings. No DOM access. Needs dubins-core.js, free-heading.js,
// dubins-interval.js, and path-to-circle.js.
//
// Problem and lower bound: S. G. Manyam, S. Rathinam, D. Casbeer, and
// E. Garcia, "Tightly bounding the shortest Dubins paths through a sequence of
// points," J. Intelligent & Robotic Systems, 2017. Written for dubinspaths.com.

const PointSequence = (() => {
  const TAU = 2 * Math.PI;

  // Shortest Dubins path between two configurations: {word, length, tpq}.
  function leg(p, q, a, b, r) {
    const all = PathToCircle.words({ x: p.x, y: p.y, th: a }, { x: q.x, y: q.y, th: b }, r);
    let best = null;
    for (const word in all) if (!best || all[word].length < best.length) best = { word, ...all[word] };
    return best;
  }

  // Dynamic program. costs[i][a][b] is the cost of leg i from choice a to b.
  function chain(costs, n) {
    let total = new Array(n).fill(0);
    const back = [];
    for (const cost of costs) {
      const next = new Array(n).fill(Infinity), choice = new Array(n).fill(0);
      for (let b = 0; b < n; b++) {
        for (let a = 0; a < n; a++) {
          const v = total[a] + cost[a][b];
          if (v < next[b]) { next[b] = v; choice[b] = a; }
        }
      }
      total = next;
      back.push(choice);
    }
    let last = 0;
    for (let b = 1; b < n; b++) if (total[b] < total[last]) last = b;
    const path = [last];
    for (let i = back.length - 1; i >= 0; i--) path.unshift(back[i][path[0]]);
    return { value: total[last], path };
  }

  // Lower bound with k heading intervals. Returns the bound, the interval at
  // each point, and the interval path of each leg.
  function lowerBound(points, r, k) {
    const width = TAU / k;
    const solve = (i, a, b) => DubinsInterval.candidates(points[i], points[i + 1],
      { lo: a * width, width }, { lo: b * width, width }, r)[0];
    const costs = points.slice(1).map((_, i) => Array.from({ length: k }, (_, a) =>
      Array.from({ length: k }, (_, b) => solve(i, a, b).length)));
    const { value, path } = chain(costs, k);
    return { value, cells: path, legs: points.slice(1).map((_, i) => solve(i, path[i], path[i + 1])) };
  }

  const pathLength = (points, headings, r) => points.slice(1)
    .reduce((sum, q, i) => sum + leg(points[i], q, headings[i], headings[i + 1], r).length, 0);

  // Improve one heading at a time.
  function refine(points, start, r, sweeps = 20) {
    const headings = start.slice(), n = points.length;
    for (let sweep = 0; sweep < sweeps; sweep++) {
      let gain = 0;
      for (let i = 0; i < n; i++) {
        const f = (th) => (i > 0 ? leg(points[i - 1], points[i], headings[i - 1], th, r).length : 0)
          + (i < n - 1 ? leg(points[i], points[i + 1], th, headings[i + 1], r).length : 0);
        const old = f(headings[i]);
        let bestX = headings[i], bestF = old;
        for (const half of [Math.PI / 16, Math.PI / 256]) {
          const step = half / 4, center = bestX;
          for (let j = -4; j <= 4; j++) {
            const [x, v] = PathToCircle.golden(f, center + (j - 1) * step, center + (j + 1) * step);
            if (v < bestF) { bestX = x; bestF = v; }
          }
        }
        headings[i] = bestX;
        gain += old - bestF;
      }
      if (gain < 1e-9) break;
    }
    return headings;
  }

  // Feasible path: {value, headings}. extra holds further starting headings.
  function upperBound(points, r, k, extra = []) {
    const samples = Array.from({ length: k }, (_, a) => a * TAU / k);
    const costs = points.slice(1).map((q, i) => samples.map((a) => samples.map((b) => leg(points[i], q, a, b, r).length)));
    const seeds = [chain(costs, k).path.map((a) => samples[a]), ...extra];
    let best = null;
    for (const seed of seeds) {
      const headings = refine(points, seed, r), value = pathLength(points, headings, r);
      if (!best || value < best.value) best = { value, headings };
    }
    return best;
  }

  function bounds(points, r, k) {
    const lower = lowerBound(points, r, k);
    const middle = lower.cells.map((a) => TAU * (a + 0.5) / k);
    return { lower, upper: upperBound(points, r, k, [middle]) };
  }

  return { leg, chain, lowerBound, pathLength, refine, upperBound, bounds };
})();
