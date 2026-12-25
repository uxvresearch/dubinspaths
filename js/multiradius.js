// Multi-radius Dubins paths (Kucerova, Vana, and Faigl, ACM SAC 2020,
// doi:10.1145/3341105.3374112). CSC paths with independent turn radii,
// ranked by travel time. Independent implementation; see code/multiradius.py.

(function () {
  const root = typeof window !== 'undefined' ? window : globalThis;
  const TWO_PI = 2 * Math.PI;
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL'];
  // Radii (m) and maximum speed (m/s) from the paper; accelerations (m/s^2)
  // from the examples in the authors' repository.
  const PAPER = { rMin: 65.7, rMax: 264.2, vMax: 67, accel: 2.6, decel: 4, bank: Math.PI / 3, n: 10 };
  const G = 9.80665;

  const speed = (r, p) => Math.min(p.vMax, Math.sqrt(r * G * Math.tan(p.bank)));
  const wrap = a => {
    a = ((a % TWO_PI) + TWO_PI) % TWO_PI;
    return a > TWO_PI - 1e-9 ? 0 : a;
  };

  // Segment lengths [first arc, straight, second arc], or null.
  function csc(s, g, word, r1, r2) {
    const s1 = word[0] === 'L' ? 1 : -1, s3 = word[2] === 'L' ? 1 : -1;
    const dx = (g.x - s3 * r2 * Math.sin(g.th)) - (s.x - s1 * r1 * Math.sin(s.th));
    const dy = (g.y + s3 * r2 * Math.cos(g.th)) - (s.y + s1 * r1 * Math.cos(s.th));
    const k = s3 * r2 - s1 * r1, sq = dx * dx + dy * dy - k * k;
    const scale = Math.max(r1, r2) ** 2;
    if (sq < -1e-10 * scale) return null;      // allow for round-off
    const l = Math.sqrt(Math.max(sq, 0));
    // dx = dy = 0 means that both turns are on one circle
    const psi = dx * dx + dy * dy < 1e-16 * scale ? s.th : Math.atan2(dy, dx) - Math.atan2(k, l);
    return [r1 * wrap(s1 * (psi - s.th)), l, r2 * wrap(s3 * (g.th - psi))];
  }

  // Each turn has constant speed; the straight segment accelerates and brakes.
  function travelTime(seg, r1, r2, p) {
    const [l1, l2, l3] = seg;
    let v1 = speed(r1, p), v3 = speed(r2, p);
    if (v3 * v3 - v1 * v1 > 2 * p.accel * l2) v3 = Math.sqrt(v1 * v1 + 2 * p.accel * l2);
    else if (v1 * v1 - v3 * v3 > 2 * p.decel * l2) v1 = Math.sqrt(v3 * v3 + 2 * p.decel * l2);
    let vp = Math.min(p.vMax, Math.sqrt((2 * p.accel * p.decel * l2 + p.decel * v1 * v1 + p.accel * v3 * v3) / (p.accel + p.decel)));
    vp = Math.max(vp, v1, v3);
    const up = (vp * vp - v1 * v1) / (2 * p.accel), down = (vp * vp - v3 * v3) / (2 * p.decel);
    const time = l1 / v1 + (vp - v1) / p.accel + Math.max(0, l2 - up - down) / vp + (vp - v3) / p.decel + l3 / v3;
    return { time, v1, vp, v3 };
  }

  const radiiSet = p => Array.from({ length: p.n }, (_, i) => p.rMin + (p.rMax - p.rMin) * i / (p.n - 1));

  // Fastest radius pair of each word, sorted by travel time.
  function solve(s, g, params) {
    const p = Object.assign({}, PAPER, params), radii = radiiSet(p), out = [];
    for (const word of WORDS) {
      let best = null;
      for (const r1 of radii) for (const r2 of radii) {
        const seg = csc(s, g, word, r1, r2);
        if (!seg) continue;
        const t = travelTime(seg, r1, r2, p);
        if (!best || t.time < best.time) best = { word, r1, r2, seg, time: t.time, v1: t.v1, vp: t.vp, v3: t.v3 };
      }
      if (best) out.push(best);
    }
    return out.sort((a, b) => a.time - b.time);
  }

  // Shortest CSC path with both radii at the minimum.
  function baseline(s, g, params) {
    const p = Object.assign({}, PAPER, params);
    let best = null;
    for (const word of WORDS) {
      const seg = csc(s, g, word, p.rMin, p.rMin);
      if (!seg) continue;
      const len = seg[0] + seg[1] + seg[2];
      if (!best || len < best.len) best = { word, len, seg, r1: p.rMin, r2: p.rMin };
    }
    if (best) Object.assign(best, travelTime(best.seg, p.rMin, p.rMin, p));
    return best;
  }

  function sample(s, word, seg, r1, r2, step) {
    let x = s.x, y = s.y, th = s.th;
    const pts = [{ x, y, th }];
    const radius = [r1, 0, r2];
    for (let i = 0; i < 3; i++) {
      const n = Math.max(1, Math.ceil(seg[i] / step)), ds = seg[i] / n;
      const sg = word[i] === 'L' ? 1 : word[i] === 'R' ? -1 : 0;
      for (let k = 0; k < n; k++) {
        if (sg === 0) {
          x += ds * Math.cos(th);
          y += ds * Math.sin(th);
        } else {
          const nth = th + sg * ds / radius[i];
          x += sg * radius[i] * (Math.sin(nth) - Math.sin(th));
          y -= sg * radius[i] * (Math.cos(nth) - Math.cos(th));
          th = nth;
        }
        pts.push({ x, y, th });
      }
    }
    return pts;
  }

  // Page coordinates: r is the minimum radius in page units, and the page
  // is scaled so that r corresponds to R_min in meters.
  function pageSolve(start, goal, r, options) {
    const m = PAPER.rMin / r;
    const conv = c => ({ x: c.x * m, y: c.y * m, th: c.th });
    const s = conv(start), g = conv(goal);
    const toPage = q => {
      q.points = sample(s, q.word, q.seg, q.r1, q.r2, 0.04 * m).map(a => ({ x: a.x / m, y: a.y / m, th: a.th }));
      return q;
    };
    const base = baseline(s, g, options);
    return { solutions: solve(s, g, options).map(toPage), baseline: base && toPage(base) };
  }

  root.MultiRadius = { PAPER, WORDS, speed, csc, travelTime, radiiSet, solve, baseline, sample, pageSolve };
  root.Planners = root.Planners || {};
  root.Planners.multiradius = {
    label: 'Multi-radius Dubins',
    solutions(start, goal, r) {
      return pageSolve(start, goal, r).solutions.map(q => ({ word: q.word, cost: q.time, points: q.points }));
    },
  };
})();
