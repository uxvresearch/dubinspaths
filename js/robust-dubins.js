// Feasible Dubins paths under a bounded velocity disturbance.
// A. Wolek and C. Woolsey, "Feasible Dubins paths in presence of unknown,
// unsteady velocity disturbances," Journal of Guidance, Control, and Dynamics,
// 38(4), 2015. https://doi.org/10.2514/1.G000629
// The airspeed is one, so the disturbance bound eps equals the maximum
// disturbance speed. Requires dubins-core.js.
const RobustDubins = (() => {
  // Eq. (4): R0' = R0 (1 + eps)^2.
  const radius = (r, eps) => r * (1 + eps) ** 2;

  // All six Dubins words planned with radius R, sorted by length.
  function candidates(start, goal, R) {
    const dx = goal.x - start.x, dy = goal.y - start.y, th = Math.atan2(dy, dx);
    const c = DubinsCore.candidates(DubinsCore.mod2pi(start.th - th), DubinsCore.mod2pi(goal.th - th), Math.hypot(dx, dy) / R);
    return Object.entries(c)
      .map(([word, tpq]) => ({ word, tpq, R, length: (tpq[0] + tpq[1] + tpq[2]) * R }))
      .sort((a, b) => a.length - b.length);
  }

  // Turn rate needed to stay on a path segment in a constant disturbance w,
  // divided by the turn rate limit 1/r. chi is the ground course and kappa the
  // signed curvature of the path. With c = t.w, q = sqrt(c^2 + 1 - |w|^2), and
  // ground speed s = c + q, the required turn rate is kappa s^2 / q.
  function turnRatio(chi, kappa, w, r) {
    const c = w.x * Math.cos(chi) + w.y * Math.sin(chi);
    const q = Math.sqrt(c * c + 1 - w.x * w.x - w.y * w.y);
    return r * Math.abs(kappa) * (c + q) ** 2 / q;
  }

  // [{s, ratio}] along a candidate path, where s is the distance traveled.
  function turnProfile(start, cand, w, r, n = 120) {
    let chi = start.th, s0 = 0;
    const out = [];
    for (let i = 0; i < 3; i++) {
      const letter = cand.word[i], len = cand.tpq[i] * cand.R;
      const sgn = letter === 'L' ? 1 : letter === 'R' ? -1 : 0;
      for (let k = 0; k <= n; k++) {
        const d = len * k / n;
        out.push({ s: s0 + d, ratio: turnRatio(chi + sgn * d / cand.R, sgn / cand.R, w, r) });
      }
      chi += sgn * len / cand.R;
      s0 += len;
    }
    return out;
  }

  return { radius, candidates, turnRatio, turnProfile };
})();

window.Planners = window.Planners || {};
window.Planners['robust-dubins'] = {
  label: 'Robust Dubins (disturbance bound)',
  usesWind: true,
  noField: true, // the disturbance direction is unknown
  // wind is treated as an unknown disturbance; only its magnitude is used.
  solutions(start, goal, r, wind) {
    const eps = wind ? Math.hypot(wind.x, wind.y) : 0;
    if (eps >= 1) return [];
    return RobustDubins.candidates(start, goal, RobustDubins.radius(r, eps)).map((c) => ({
      word: c.word, cost: c.length, points: DubinsCore.samplePath(start, c.word, c.tpq, c.R, 0.04),
    }));
  },
};
