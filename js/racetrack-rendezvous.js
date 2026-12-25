// Earliest rendezvous of a Dubins car (unit speed) with a point moving on a
// racetrack, matching its heading. No DOM access. Requires dubins-core.js.
// JavaScript version of code/racetrack_rendezvous.py.

const Racetrack = (() => {
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  const PI = Math.PI;
  const lap = (s) => 2 * s.ell + 2 * PI * s.rho;

  // Pose at arc length d along the track, traveled counterclockwise.
  function pose(s, d) {
    const total = lap(s), ell = s.ell, rho = s.rho;
    d = ((d % total) + total) % total;
    let x, y, th;
    if (d < ell) { x = -ell / 2 + d; y = -rho; th = 0; }
    else if (d < ell + PI * rho) {
      const a = -PI / 2 + (d - ell) / rho;
      x = ell / 2 + rho * Math.cos(a); y = rho * Math.sin(a); th = a + PI / 2;
    } else if (d < 2 * ell + PI * rho) { x = ell / 2 - (d - ell - PI * rho); y = rho; th = PI; }
    else {
      const a = PI / 2 + (d - 2 * ell - PI * rho) / rho;
      x = -ell / 2 + rho * Math.cos(a); y = rho * Math.sin(a); th = a + PI / 2;
    }
    const c = Math.cos(s.rot), n = Math.sin(s.rot);
    return { x: s.center.x + c * x - n * y, y: s.center.y + n * x + c * y, th: th + s.rot };
  }

  function pointPose(s, t) {
    const q = pose(s, s.s0 + s.dir * s.v * t);
    if (s.dir < 0) q.th += PI;
    return q;
  }

  function words(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, a = Math.atan2(dy, dx);
    return DubinsCore.candidates(DubinsCore.mod2pi(p0.th - a), DubinsCore.mod2pi(p1.th - a), Math.hypot(dx, dy) / r);
  }

  // For each word, scan t for roots of length(t) = t. Jumps are rejected.
  function solve(p0, s, r, tMax = 80, dt = 0.02) {
    const lags = (t) => {
      const row = words(p0, pointPose(s, t), r);
      return WORDS.map((w) => (row[w] ? (row[w][0] + row[w][1] + row[w][2]) * r - t : Infinity));
    };
    let previous = lags(0);
    for (let i = 1; i * dt <= tMax; i++) {
      const t = i * dt, current = lags(t);
      let best = null;
      WORDS.forEach((word, j) => {
        const positive = previous[j] > 0;
        if (positive === (current[j] > 0)) return;
        let lo = t - dt, hi = t;
        for (let n = 0; n < 50; n++) { const mid = (lo + hi) / 2; if ((lags(mid)[j] > 0) === positive) lo = mid; else hi = mid; }
        if (Math.abs(lags(hi)[j]) < 1e-6 && (!best || hi < best.t)) {
          const end = pointPose(s, hi);
          best = { t: hi, word, tpq: words(p0, end, r)[word], end };
        }
      });
      if (best) return best;
      previous = current;
    }
    return null;
  }

  return { lap, pose, pointPose, solve };
})();
