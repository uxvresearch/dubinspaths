// Front-page planner modules: every candidate solution, sorted by cost.
window.Planners = window.Planners || {};
(function () {
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  function res(s, g, r, w, T, k) {
    const dx = g.x - w.x * T - s.x, dy = g.y - w.y * T - s.y, th = Math.atan2(dy, dx);
    const tpq = DubinsCore.candidates(DubinsCore.mod2pi(s.th - th), DubinsCore.mod2pi(g.th - th), Math.hypot(dx, dy) / r)[k];
    return tpq ? { f: (tpq[0] + tpq[1] + tpq[2]) * r - T, tpq } : null;
  }
  // Smallest T with L_word(goal - w T) = T (scan, then bisection).
  function root(s, g, r, w, k) {
    const step = 0.05;
    const Tmax = (Math.hypot(g.x - s.x, g.y - s.y) + 8 * Math.PI * r) / (1 - Math.hypot(w.x, w.y));
    let c = res(s, g, r, w, 0, k), a = c ? c.f : null;
    for (let T = step; T < Tmax; T += step) {
      c = res(s, g, r, w, T, k);
      if (c && a !== null && (c.f > 0) !== (a > 0)) {
        let lo = T - step, hi = T;
        for (let i = 0; i < 40; i++) {
          const mid = (lo + hi) / 2, m = res(s, g, r, w, mid, k);
          if (!m || (m.f > 0) !== (a > 0)) hi = mid; else lo = mid;
        }
        const e = res(s, g, r, w, hi, k);
        if (e && Math.abs(e.f) < 1e-6) return { T: hi, tpq: e.tpq };
      }
      a = c ? c.f : null;
    }
    return null;
  }
  function drift(pts, r, w) {
    let t = 0;
    return pts.map((p, i) => {
      if (i) {
        const q = pts[i - 1], a = Math.abs(p.th - q.th);
        t += a > 1e-12 ? r * a : Math.hypot(p.x - q.x, p.y - q.y);
      }
      return { x: p.x + w.x * t, y: p.y + w.y * t, th: p.th };
    });
  }
  window.Planners.dubins = {
    label: 'Dubins car',
    solutions(s, g, r) {
      const dx = g.x - s.x, dy = g.y - s.y, th = Math.atan2(dy, dx);
      const c = DubinsCore.candidates(DubinsCore.mod2pi(s.th - th), DubinsCore.mod2pi(g.th - th), Math.hypot(dx, dy) / r);
      return Object.entries(c).map(([word, tpq]) => ({ word, cost: (tpq[0] + tpq[1] + tpq[2]) * r, points: DubinsCore.samplePath(s, word, tpq, r, 0.04) }))
        .sort((a, b) => a.cost - b.cost);
    },
  };
  window.Planners.wind = {
    label: 'Convected Dubins (wind)',
    usesWind: true,
    solutions(s, g, r, w) {
      return WORDS.map(word => {
        const e = root(s, g, r, w, word);
        return e && { word, cost: e.T, points: drift(DubinsCore.samplePath(s, word, e.tpq, r, 0.04), r, w) };
      }).filter(Boolean).sort((a, b) => a.cost - b.cost);
    },
  };
})();
