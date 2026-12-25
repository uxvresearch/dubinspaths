// Shortest Dubins path from a configuration to a target circle, arriving
// tangent to the circle. No DOM access.
//
// Problem: S. G. Manyam, D. Casbeer, A. L. Von Moll, and Z. Fuchs, "Shortest
// Dubins path to a circle," AIAA Scitech 2019 Forum. The final position on the
// circle is found here by a one-dimensional numerical search over its angle,
// separately for each Dubins word. Requires dubins-core.js.

const PathToCircle = (() => {
  const TAU = 2 * Math.PI;
  const GRID = 720, ITERATIONS = 50, SNAP = 1e-7;
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];

  // All feasible words from p0 to p1: {word: {length, tpq}}.
  function words(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, base = Math.atan2(dy, dx), out = {};
    const raw = DubinsCore.candidates(DubinsCore.mod2pi(p0.th - base), DubinsCore.mod2pi(p1.th - base), Math.hypot(dx, dy) / r);
    for (const w in raw) {
      // Arcs within SNAP of a full turn are set to zero.
      const tpq = raw[w].map((v, i) => (w[i] !== 'S' && v > TAU - SNAP ? 0 : v));
      out[w] = { length: (tpq[0] + tpq[1] + tpq[2]) * r, tpq };
    }
    return out;
  }

  // Configuration on the circle at the given angle. dir: +1 counterclockwise,
  // -1 clockwise.
  const endPose = (c, rho, dir, a) => ({ x: c.x + rho * Math.cos(a), y: c.y + rho * Math.sin(a), th: a + dir * Math.PI / 2 });

  // Golden-section search for a minimum of f on [a, b]; returns [x, f(x)].
  function golden(f, a, b) {
    const g = (Math.sqrt(5) - 1) / 2;
    let x1 = b - g * (b - a), x2 = a + g * (b - a), f1 = f(x1), f2 = f(x2);
    for (let i = 0; i < ITERATIONS; i++) {
      if (f1 <= f2) { b = x2; x2 = x1; f2 = f1; x1 = b - g * (b - a); f1 = f(x1); }
      else { a = x1; x1 = x2; f1 = f2; x2 = a + g * (b - a); f2 = f(x2); }
    }
    return f1 <= f2 ? [x1, f1] : [x2, f2];
  }

  // Minimum of a periodic function, given samples on the grid.
  function minimize(values, f) {
    const step = TAU / GRID;
    let best = null;
    for (let i = 0; i < GRID; i++) {
      const v = values[i];
      if (v === Infinity || v > values[(i + GRID - 1) % GRID] || v > values[(i + 1) % GRID]) continue;
      let [x, fx] = golden(f, (i - 1) * step, (i + 1) * step);
      if (v < fx) { x = i * step; fx = v; }
      if (!best || fx < best.value) best = { x, value: fx };
    }
    return best;
  }

  // The best path of each word and circle direction, sorted by length.
  function candidates(p0, center, rho, r, dirs = [1, -1]) {
    const out = [];
    for (const dir of dirs) {
      const table = Array.from({ length: GRID }, (_, i) => words(p0, endPose(center, rho, dir, i * TAU / GRID), r));
      for (const word of WORDS) {
        const f = (a) => { const w = words(p0, endPose(center, rho, dir, a), r)[word]; return w ? w.length : Infinity; };
        const best = minimize(table.map((row) => (row[word] ? row[word].length : Infinity)), f);
        if (!best) continue;
        const end = endPose(center, rho, dir, best.x);
        out.push({ word, dir, angle: DubinsCore.mod2pi(best.x), length: best.value, tpq: words(p0, end, r)[word].tpq, end });
      }
    }
    return out.sort((a, b) => a.length - b.length);
  }

  return { GRID, WORDS, words, endPose, golden, minimize, candidates };
})();
