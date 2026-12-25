// Time-optimal Dubins airplane paths (Chitsaz and LaValle, 2007).
// A JavaScript version of code/chitsaz.py; see that file for the model and
// the regime definitions. Requires js/dubins-core.js. No DOM access.

const Chitsaz = (() => {
  const TWO_PI = 2 * Math.PI;
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  const SIGN = { L: 1, R: -1, S: 0 };
  const TOL = 1e-8;
  const mod2pi = DubinsCore.mod2pi;

  // A path is a list of segments [type, radius, length].
  function advance(p, seg, length) {
    const sg = SIGN[seg[0]], rad = seg[1];
    if (sg === 0) return { x: p.x + length * Math.cos(p.th), y: p.y + length * Math.sin(p.th), th: p.th };
    const th = p.th + sg * length / rad;
    return {
      x: p.x + sg * rad * (Math.sin(th) - Math.sin(p.th)),
      y: p.y - sg * rad * (Math.cos(th) - Math.cos(p.th)),
      th,
    };
  }
  const endPose = (p0, segs) => segs.reduce((p, s) => advance(p, s, s[2]), p0);
  const pathLength = (segs) => segs.reduce((a, s) => a + s[2], 0);

  // Pose at arc length s along the path.
  function poseAt(p0, segs, s) {
    let p = p0, left = s;
    for (const seg of segs) {
      if (left <= seg[2]) return advance(p, seg, Math.max(0, left));
      p = advance(p, seg, seg[2]);
      left -= seg[2];
    }
    return p;
  }

  // All six Dubins words with turn radius rad, as segment lists.
  function words(p0, p1, rad) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, line = Math.atan2(dy, dx);
    const c = DubinsCore.candidates(mod2pi(p0.th - line), mod2pi(p1.th - line), Math.hypot(dx, dy) / rad);
    const out = {};
    for (const w of Object.keys(c)) {
      out[w] = c[w].map((q, i) => {
        // A turn within round-off of 2 pi is a zero turn.
        const v = w[i] !== 'S' && TWO_PI - q < 1e-9 ? 0 : q;
        return [w[i], rad, v * rad];
      });
    }
    return out;
  }

  function shortest(p0, p1, r) {
    let best = null;
    for (const s of Object.values(words(p0, p1, r))) {
      if (!best || pathLength(s) < pathLength(best)) best = s;
    }
    return best;
  }

  // Parameter values in [lo, hi] at which build(u) has the target length.
  // pool.segs keeps the shortest evaluated path that is at least that long.
  function roots(build, lo, hi, n, target, pool) {
    const out = [];
    let pu = null, pf = null;
    for (let i = 0; i <= n; i++) {
      const u = lo + (hi - lo) * i / n;
      const segs = build(u);
      if (!segs) { pf = null; continue; }
      const f = pathLength(segs) - target;
      if (f >= -TOL && f < pool.excess) { pool.excess = f; pool.segs = segs; }
      if (Math.abs(f) < TOL) out.push(segs);
      else if (pf !== null && Math.abs(pf) >= TOL && f * pf < 0) {
        let a = pu, b = u, fa = pf;
        for (let k = 0; k < 60; k++) {
          const m = 0.5 * (a + b), sm = build(m);
          if (!sm) break;
          const fm = pathLength(sm) - target;
          if (fm * fa <= 0) b = m; else { a = m; fa = fm; }
        }
        const sm = build(0.5 * (a + b));
        // A sign change across a jump in length is not a root.
        if (sm && Math.abs(pathLength(sm) - target) < TOL) out.push(sm);
      }
      pu = u; pf = f;
    }
    return out;
  }

  // Paths of horizontal length h, one entry for each distinct path found.
  function mediumPaths(p0, p1, r, h) {
    const found = [], pool = { excess: Infinity, segs: null };
    function add(family, sols) {
      for (const segs of sols) {
        const total = pathLength(segs), sig = [];
        for (const f of [0.25, 0.5, 0.75]) {
          const p = poseAt(p0, segs, f * total);
          sig.push(p.x, p.y);
        }
        if (found.every((o) => Math.max(...sig.map((v, i) => Math.abs(v - o.sig[i]))) > 0.05 * r)) {
          found.push({ family, segs, sig });
        }
      }
    }
    // One Dubins word between fixed first and last segments.
    function withExtra(head, tail, w) {
      const back = tail.slice().reverse().map((s) => [s[0], s[1], -s[2]]);
      const mid = words(endPose(p0, head), endPose(p1, back), r)[w];
      return mid ? head.concat(mid, tail) : null;
    }
    const turn = (side, phi) => [[side, r, r * phi]];
    const line = (s) => [['S', r, s]];

    // Family 1: one Dubins word with an enlarged turn radius.
    for (const w of WORDS) {
      add('larger radius', roots((rho) => words(p0, p1, rho)[w] || null, r, Math.max(h, 2 * r), 300, h, pool));
    }
    // Families 2 and 3: a turn or straight segment before or after one word.
    for (const w of WORDS) {
      for (const side of ['L', 'R']) {
        add('initial turn', roots((u) => withExtra(turn(side, u), [], w), 0, TWO_PI, 180, h, pool));
        add('final turn', roots((u) => withExtra([], turn(side, u), w), 0, TWO_PI, 180, h, pool));
      }
      add('initial straight', roots((u) => withExtra(line(u), [], w), 0, h, 200, h, pool));
      add('final straight', roots((u) => withExtra([], line(u), w), 0, h, 200, h, pool));
    }
    // Family 4: a turn and a straight segment, searched only if needed.
    for (let i = 1; i < 36 && found.length < 4; i++) {
      const phi = TWO_PI * i / 36;
      for (const side of ['L', 'R']) {
        for (const w of WORDS) {
          add('turn and straight', roots((u) => withExtra(turn(side, phi).concat(line(u)), [], w), 0, h, 100, h, pool));
        }
      }
    }
    return { found, longer: pool.segs };
  }

  // start, goal: {x, y, z, th}. climb = maximum vertical / horizontal speed.
  function solve(start, goal, r, climb) {
    const p0 = { x: start.x, y: start.y, th: start.th }, p1 = { x: goal.x, y: goal.y, th: goal.th };
    const h = Math.abs(goal.z - start.z) / climb;
    const base = shortest(p0, p1, r);
    const D = pathLength(base);
    const out = { D, h, base, status: 'optimal' };
    if (h <= D + TOL) {
      out.regime = 'low';
      out.solutions = [{ label: 'shortest Dubins path', segs: base }];
    } else if (h >= D + TWO_PI * r - TOL) {
      out.regime = 'high';
      out.solutions = [];
      const turns = Math.max(1, Math.floor((h - D) / (TWO_PI * r) + 1e-9));
      for (let n = 1; n <= turns; n++) {
        const rad = Math.max(r, (h - D) / (TWO_PI * n));
        for (const side of ['L', 'R']) {
          const loop = [side, rad, TWO_PI * n * rad];
          for (const where of ['end', 'start']) {
            out.solutions.push({
              label: `${n} circle${n > 1 ? 's' : ''} ${side} at ${where}`,
              segs: where === 'end' ? base.concat([loop]) : [loop].concat(base),
            });
          }
        }
      }
    } else {
      out.regime = 'medium';
      const m = mediumPaths(p0, p1, r, h);
      out.solutions = m.found.map((o) => ({ label: o.family, segs: o.segs }));
      if (!out.solutions.length) {
        out.status = 'bound';
        out.solutions = [{ label: 'feasible path', segs: m.longer }];
      }
    }
    out.length = pathLength(out.solutions[0].segs);
    return out;
  }

  return { TWO_PI, solve, poseAt, endPose, pathLength, shortest };
})();
