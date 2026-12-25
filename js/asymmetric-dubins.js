// Shortest paths with different minimum turning radii for left and right
// turns. No DOM access.
//
// Problem and candidate family: E. Bakolas and P. Tsiotras, "Optimal synthesis
// of the asymmetric sinistral/dextral Markov-Dubins problem," J. Optim. Theory
// Appl., 2011. The closed-form durations use signed radii, as in the
// formulation of Wilson, Gupta, and Wettergren (IEEE Trans. Robotics, 2025).
// Written for dubinspaths.com.

const AsymmetricDubins = (() => {
  const TAU = 2 * Math.PI;
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];

  // Turn angle in [0, 2 pi) in direction d (+1 left, -1 right).
  function sweep(d, from, to) {
    const a = (((d * (to - from)) % TAU) + TAU) % TAU;
    return a > TAU - 1e-9 ? 0 : a;
  }

  // Segment lengths of every path with the given word. A three-arc word has up
  // to two solutions, one on each side of the line between the outer circles.
  function solveWord(p0, p1, word, rL, rR) {
    const radius = { L: rL, R: -rR, S: 0 }, dir = { L: 1, R: -1 };
    const [r1, r2, r3] = [...word].map((c) => radius[c]);
    const a = p1.x - p0.x + r1 * Math.sin(p0.th) - r3 * Math.sin(p1.th);
    const b = p1.y - p0.y - r1 * Math.cos(p0.th) + r3 * Math.cos(p1.th);
    const d = Math.hypot(a, b), base = -Math.atan2(-b, a);
    const d1 = dir[word[0]], d3 = dir[word[2]];

    if (word[1] === 'S') {
      const r31 = r3 - r1, sq = d * d - r31 * r31;
      if (sq < -1e-12) return [];
      const th1 = d > 1e-12 ? base + Math.asin(Math.max(-1, Math.min(1, -r31 / d))) : p0.th;
      return [[Math.abs(r1) * sweep(d1, p0.th, th1), Math.sqrt(Math.max(0, sq)),
        Math.abs(r3) * sweep(d3, th1, p1.th)]];
    }

    const r12 = r1 - r2, r23 = r2 - r3;
    if (d < 1e-12) return [];
    let q1 = (d * d + r12 * r12 - r23 * r23) / (2 * r12 * d);
    let q2 = (d * d + r23 * r23 - r12 * r12) / (2 * r23 * d);
    if (Math.abs(q1) > 1 + 1e-12 || Math.abs(q2) > 1 + 1e-12) return [];
    q1 = Math.max(-1, Math.min(1, q1)); q2 = Math.max(-1, Math.min(1, q2));
    return [1, -1].map((side) => {
      const angle = (q) => base + (side > 0 ? Math.PI - Math.asin(q) : Math.asin(q));
      const th1 = angle(q1), th2 = angle(q2);
      return [Math.abs(r1) * sweep(d1, p0.th, th1), Math.abs(r2) * sweep(-d1, th1, th2),
        Math.abs(r3) * sweep(d3, th2, p1.th)];
    });
  }

  // All candidates from p0 to p1 (poses {x, y, th}), sorted by length.
  function candidates(p0, p1, rL, rR) {
    const out = [];
    for (const word of WORDS)
      for (const seg of solveWord(p0, p1, word, rL, rR))
        out.push({ word, seg, length: seg[0] + seg[1] + seg[2] });
    return out.sort((u, v) => u.length - v.length);
  }

  // Poses along a path, roughly `step` apart.
  function sample(p0, word, seg, rL, rR, step = 0.04) {
    let { x, y, th } = p0;
    const pts = [{ x, y, th }];
    [...word].forEach((c, i) => {
      const n = Math.ceil(seg[i] / step), h = seg[i] / n;
      for (let j = 0; j < n; j++) {
        if (c === 'S') {
          x += h * Math.cos(th); y += h * Math.sin(th);
        } else {
          const R = c === 'L' ? rL : -rR, next = th + h / R;
          x += R * (Math.sin(next) - Math.sin(th));
          y -= R * (Math.cos(next) - Math.cos(th));
          th = next;
        }
        pts.push({ x, y, th });
      }
    });
    return pts;
  }

  return { solveWord, candidates, sample };
})();

// Front-page planner. The right-turn radius is fixed at twice the left-turn radius.
if (typeof window !== 'undefined') {
  window.Planners = window.Planners || {};
  window.Planners.asymmetric = {
    label: 'Asymmetric turns',
    solutions(start, goal, r) {
      return AsymmetricDubins.candidates(start, goal, r, 2 * r).map((c) => ({
        word: c.word, cost: c.length,
        points: AsymmetricDubins.sample(start, c.word, c.seg, r, 2 * r),
      }));
    },
  };
}

if (typeof module !== 'undefined') module.exports = AsymmetricDubins;
