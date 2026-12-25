// Unpowered (engine-out) glide paths to a runway. No DOM access.
// Requires asymmetric-dubins.js (planar paths with unequal turn radii).
//
// The runway threshold is at the origin, at altitude zero, with landing
// heading along +x. The airspeed is constant and there is no wind. The
// altitude lost on a segment is its horizontal length divided by the glide
// ratio of that segment: E in straight flight, kL*E in a left turn, and kR*E
// in a right turn. The rule for losing excess height is that of
// dubinspaths.com and is not taken from a publication.

const GlidingDubins = (() => {
  const Planar = typeof AsymmetricDubins !== 'undefined'
    ? AsymmetricDubins : require('./asymmetric-dubins.js');
  const TAU = 2 * Math.PI;
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  const GRID = 400, TOL = 1e-6;

  // Altitude lost on the three segments of a planar path.
  function pathLoss(word, seg, p) {
    const k = { L: p.kL, R: p.kR, S: 1 };
    return seg.reduce((sum, len, i) => sum + len / (p.E * k[word[i]]), 0);
  }

  // For each word, the solution with the least altitude loss to the point a
  // distance d short of the threshold, followed by the final straight.
  function toThreshold(start, d, p) {
    const best = {};
    for (const c of Planar.candidates(start, { x: -d, y: 0, th: 0 }, p.rL, p.rR)) {
      const loss = pathLoss(c.word, c.seg, p) + d / p.E;
      if (!best[c.word] || loss < best[c.word].loss) best[c.word] = { seg: c.seg, loss, d };
    }
    return best;
  }

  // Smallest final-approach length at which the word loses exactly `target`.
  // A jump of the loss function also changes its sign, and so each bisection
  // result is accepted only if the residual is small.
  function findFinal(start, word, target, table, p) {
    for (let i = 0; i < table.length; i++) {
      const b = table[i][word];
      if (!b) continue;
      if (Math.abs(b.loss - target) < TOL) return b;
      const a = i > 0 ? table[i - 1][word] : null;
      if (!a || (a.loss - target) * (b.loss - target) > 0) continue;
      let lo = a, hi = b;
      for (let j = 0; j < 60; j++) {
        const mid = toThreshold(start, (lo.d + hi.d) / 2, p)[word];
        if (!mid) break;
        if (Math.abs(mid.loss - target) < TOL) return mid;
        if ((mid.loss - target) * (lo.loss - target) > 0) lo = mid; else hi = mid;
      }
    }
    return null;
  }

  // start: {x, y, th, h}. p: {rL, rR, E, kL, kR, dmin, dmax}.
  // Returns {minLoss, candidates}, with candidates sorted by horizontal length.
  function plan(start, p) {
    const n = p.dmax > 0 ? GRID : 0;
    const table = [];
    for (let i = 0; i <= n; i++)
      table.push(toThreshold(start, p.dmin + (n ? p.dmax * i / n : 0), p));
    let minLoss = Infinity;
    for (const row of table)
      for (const w in row) minLoss = Math.min(minLoss, row[w].loss);

    const out = [];
    if (start.h < minLoss - TOL) return { minLoss, candidates: out };
    for (const word of WORDS) {
      const turn = word[0];
      const R = turn === 'L' ? p.rL : p.rR;
      const k = turn === 'L' ? p.kL : p.kR;
      const perTurn = TAU * R / (k * p.E);  // altitude lost in one full circle
      let found = null, turns = 0, radius = R;
      for (; turns * perTurn <= start.h && !found; turns++)
        found = findFinal(start, word, start.h - turns * perTurn, table, p);
      turns -= 1;
      if (!found) {
        // Circles of a larger radius at the start, with the shortest final.
        const b = table[0][word];
        if (!b) continue;
        const excess = start.h - b.loss;
        turns = Math.floor(excess / perTurn);
        if (turns < 1) continue;
        radius = excess * k * p.E / (TAU * turns);
        found = b;
      }
      const segments = [];
      if (turns > 0) segments.push({ c: turn, len: TAU * radius * turns, R: radius });
      [...word].forEach((c, i) => segments.push({
        c, len: found.seg[i], R: c === 'L' ? p.rL : c === 'R' ? p.rR : 0,
      }));
      segments.push({ c: 'S', len: found.d, R: 0 });
      const length = segments.reduce((sum, s) => sum + s.len, 0);
      const loss = segments.reduce((sum, s) => sum + s.len / (p.E * (s.c === 'L' ? p.kL : s.c === 'R' ? p.kR : 1)), 0);
      out.push({ word, turns, radius, final: found.d, segments, length, loss });
    }
    out.sort((a, b) => a.length - b.length);
    return { minLoss, candidates: out };
  }

  // Points {x, y, z, th, pitch, s} along a candidate, about `step` apart.
  function sample(start, cand, p, step) {
    let { x, y, th } = start, z = start.h, s = 0;
    const k = { L: p.kL, R: p.kR, S: 1 };
    const pts = [];
    for (const g of cand.segments) {
      if (g.len <= 1e-9) continue;
      const slope = 1 / (p.E * k[g.c]), pitch = -Math.atan(slope);
      const n = Math.ceil(g.len / step), h = g.len / n;
      pts.push({ x, y, z, th, pitch, s });
      for (let j = 0; j < n; j++) {
        if (g.c === 'S') {
          x += h * Math.cos(th); y += h * Math.sin(th);
        } else {
          const R = g.c === 'L' ? g.R : -g.R, next = th + h / R;
          x += R * (Math.sin(next) - Math.sin(th));
          y -= R * (Math.cos(next) - Math.cos(th));
          th = next;
        }
        z -= h * slope; s += h;
        pts.push({ x, y, z, th, pitch, s });
      }
    }
    return pts;
  }

  return { plan, sample, pathLoss };
})();

if (typeof module !== 'undefined') module.exports = GlidingDubins;
