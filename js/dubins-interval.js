// Dubins interval problem: shortest forward path with bounded curvature
// between two points when the start and goal headings are each restricted to
// an interval. No DOM access. Needs dubins-core.js and free-heading.js.
//
// Candidate types: S. G. Manyam et al., J. Intelligent & Robotic Systems, 2017,
// and P. Vana and J. Faigl, "Optimal solution of the generalized Dubins
// interval problem," RSS 2018, here with fixed points in place of disk
// regions. Written for dubinspaths.com.

const DubinsInterval = (() => {
  const TAU = 2 * Math.PI;

  // An interval is {lo, width} in radians, counterclockwise from lo.
  function inside(th, iv) {
    const a = (((th - iv.lo) % TAU) + TAU) % TAU;
    return a <= iv.width + 1e-9 || a >= TAU - 1e-9;
  }
  const bounds = (iv) => (iv.width < 1e-12 ? [iv.lo] : [iv.lo, iv.lo + iv.width]);

  // All candidates from point p to point q, shortest first, as
  // {word, length, segments: [[letter, length]], startHeading, goalHeading}.
  function candidates(p, q, first, second, r) {
    const out = [];
    const dx = q.x - p.x, dy = q.y - p.y, l = Math.hypot(dx, dy), line = Math.atan2(dy, dx);

    function add(word, segments, th0, th1) {
      if (!inside(th0, first) || !inside(th1, second)) return;
      const length = segments.reduce((sum, s) => sum + s[1], 0);
      out.push({ word, length, segments, startHeading: FreeHeading.mod(th0), goalHeading: FreeHeading.mod(th1) });
    }

    // Straight line.
    add('S', [['S', l]], line, line);

    // Both headings at interval bounds: the six Dubins words.
    for (const th0 of bounds(first)) {
      for (const th1 of bounds(second)) {
        const all = DubinsCore.candidates(FreeHeading.mod(th0 - line), FreeHeading.mod(th1 - line), l / r);
        for (const word of Object.keys(all)) {
          // A turn of 2 pi from round-off is set to zero.
          add(word, all[word].map((v, i) => [word[i], (word[i] === 'S' ? v : FreeHeading.mod(v)) * r]), th0, th1);
        }
      }
    }

    // Start heading at a bound, goal heading free.
    for (const th0 of bounds(first)) {
      for (const c of FreeHeading.candidates({ x: p.x, y: p.y, th: th0 }, q, r)) add(c.word, c.segments, th0, c.heading);
    }

    // Goal heading at a bound, start heading free: solve the reversed problem
    // from q to p, then reverse the order of the segments and swap L and R.
    const swap = { L: 'R', R: 'L', S: 'S' };
    for (const th1 of bounds(second)) {
      for (const c of FreeHeading.candidates({ x: q.x, y: q.y, th: th1 + Math.PI }, p, r)) {
        const segments = c.segments.slice().reverse().map(([k, v]) => [swap[k], v]);
        add(segments.map((s) => s[0]).join(''), segments, c.heading + Math.PI, th1);
      }
    }

    // A single arc longer than half a circle, with both headings free.
    if (l > 1e-12 && l < 2 * r) {
      const h = Math.sqrt(r * r - 0.25 * l * l);
      for (const side of [1, -1]) {
        const cx = 0.5 * (p.x + q.x) - side * h * dy / l, cy = 0.5 * (p.y + q.y) + side * h * dx / l;
        const a0 = Math.atan2(p.y - cy, p.x - cx), a1 = Math.atan2(q.y - cy, q.x - cx);
        for (const [d, letter] of [[1, 'L'], [-1, 'R']]) {
          const turn = FreeHeading.mod(d * (a1 - a0));
          if (turn > Math.PI) add(letter, [[letter, r * turn]], a0 + d * Math.PI / 2, a1 + d * Math.PI / 2);
        }
      }
    }

    out.sort((a, b) => a.length - b.length);
    // Several construction cases can give the same path.
    return out.filter((c, i) => !out.slice(0, i).some((o) => o.word === c.word
      && Math.abs(o.length - c.length) < 1e-7 && Math.abs(Math.sin((o.startHeading - c.startHeading) / 2)) < 1e-7));
  }

  return { inside, candidates };
})();
