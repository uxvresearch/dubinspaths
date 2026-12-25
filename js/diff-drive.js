// Time-optimal trajectories for a differential drive with bounded wheel speeds
// (Balkcom and Mason). Same method as code/diff_drive.py. The file does not access the DOM.

const DiffDrive = (() => {
  const PI = Math.PI, TAU = 2 * Math.PI;
  const wrap = (a) => ((a + PI) % TAU + TAU) % TAU - PI;

  // Turn, straight, turn, straight (b = 1). The middle straight segment has the
  // length 2 tan(alpha / 2), where alpha is the angle of the second turn.
  function four(p0, p1) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, th1 = p1.th;
    const c = dx * Math.sin(th1) - dy * Math.cos(th1);
    if (!(1e-12 < Math.abs(c) && Math.abs(c) < 4 - 1e-9)) return [];
    const alpha = Math.acos(1 - Math.abs(c) / 2);
    return [1, -1].map((sigma) => {
      const gamma = sigma * alpha;                   // signed angle of the second turn
      const d = Math.sign(c) * sigma;                // forward (+1) or backward (-1) middle segment
      const mid = d * 2 * Math.tan(alpha / 2);
      const beta = wrap(th1 - p0.th - gamma), h = th1 - gamma;
      const last = (dx - mid * Math.cos(h)) * Math.cos(th1) + (dy - mid * Math.sin(h)) * Math.sin(th1);
      return [['T', beta], ['S', mid], ['T', gamma], ['S', last]];
    });
  }

  // Extremal trajectories from p0 to p1, for b = 1.
  function candidates(p0, p1) {
    const out = [], dx = p1.x - p0.x, dy = p1.y - p0.y;
    const dist = Math.hypot(dx, dy), dth = wrap(p1.th - p0.th);
    // turn, straight, turn
    if (dist < 1e-12) out.push([['T', dth]]);
    else {
      const bearing = Math.atan2(dy, dx);
      for (const sense of [1, -1]) {
        const heading = sense > 0 ? bearing : bearing + PI;
        out.push([['T', wrap(heading - p0.th)], ['S', sense * dist], ['T', wrap(p1.th - heading)]]);
      }
    }
    // straight, turn, straight
    const det = Math.sin(p1.th - p0.th);
    if (Math.abs(det) > 1e-9) {
      const s1 = (dx * Math.sin(p1.th) - dy * Math.cos(p1.th)) / det;
      const s2 = (dy * Math.cos(p0.th) - dx * Math.sin(p0.th)) / det;
      out.push([['S', s1], ['T', dth], ['S', s2]]);
    }
    // four segments, and the same family traversed in reverse order
    out.push(...four(p0, p1));
    for (const segs of four(p1, p0)) out.push(segs.reverse().map(([k, v]) => [k, -v]));
    return out;
  }

  // Returns { time, segments } for the half width b.
  function solve(start, goal, b = 1) {
    const scale = (p) => ({ x: p.x / b, y: p.y / b, th: p.th });
    let time = Infinity, segs = null;
    for (const c of candidates(scale(start), scale(goal))) {
      const t = c.reduce((sum, [, v]) => sum + Math.abs(v), 0);
      if (t < time - 1e-12) { time = t; segs = c; }
    }
    return {
      time: b * time,
      segments: segs.filter(([, v]) => Math.abs(v) > 1e-9).map(([k, v]) => [k, k === 'S' ? v * b : v]),
    };
  }

  // Configuration after the time t along the trajectory.
  function at(start, segments, b, t) {
    let { x, y, th } = start;
    for (const [kind, v] of segments) {
      const dur = Math.abs(v) * (kind === 'T' ? b : 1);
      const f = dur > 0 ? Math.max(0, Math.min(1, t / dur)) : 1;
      if (kind === 'T') th += f * v;
      else { x += f * v * Math.cos(th); y += f * v * Math.sin(th); }
      t -= dur;
      if (t <= 0) break;
    }
    return { x, y, th };
  }

  return { solve, at };
})();
