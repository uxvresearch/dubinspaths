// Dubins path core math (2D). Ported 1:1 from a Python reference
// implementation verified against closed-form test cases (straight runs,
// pure turns, oblique configurations) to < 1e-12 integration error.
// Formulas follow the classic Shkel & Lumelsky (2001) parametrization,
// as used in Andrew Walker's dubins-curves and LaValle's Planning
// Algorithms (section 15.3).

const DubinsCore = (() => {
  const TWO_PI = 2 * Math.PI;
  const mod2pi = (theta) => ((theta % TWO_PI) + TWO_PI) % TWO_PI;

  function candidates(alpha, beta, D) {
    const sa = Math.sin(alpha), ca = Math.cos(alpha);
    const sb = Math.sin(beta), cb = Math.cos(beta);
    const cab = Math.cos(alpha - beta);
    const out = {};

    // LSL
    {
      const tmp0 = D + sa - sb;
      const pSq = 2 + D * D - 2 * cab + 2 * D * (sa - sb);
      if (pSq >= 0) {
        const p = Math.sqrt(pSq);
        const tmp1 = Math.atan2(cb - ca, tmp0);
        const t = mod2pi(-alpha + tmp1);
        const q = mod2pi(beta - tmp1);
        out.LSL = [t, p, q];
      }
    }
    // RSR
    {
      const tmp0 = D - sa + sb;
      const pSq = 2 + D * D - 2 * cab + 2 * D * (sb - sa);
      if (pSq >= 0) {
        const p = Math.sqrt(pSq);
        const tmp1 = Math.atan2(ca - cb, tmp0);
        const t = mod2pi(alpha - tmp1);
        const q = mod2pi(-beta + tmp1);
        out.RSR = [t, p, q];
      }
    }
    // LSR
    {
      const pSq = -2 + D * D + 2 * cab + 2 * D * (sa + sb);
      if (pSq >= 0) {
        const p = Math.sqrt(pSq);
        const tmp2 = Math.atan2(-ca - cb, D + sa + sb) - Math.atan2(-2, p);
        const t = mod2pi(-alpha + tmp2);
        const q = mod2pi(-mod2pi(beta) + tmp2);
        out.LSR = [t, p, q];
      }
    }
    // RSL
    {
      const pSq = D * D - 2 + 2 * cab - 2 * D * (sa + sb);
      if (pSq >= 0) {
        const p = Math.sqrt(pSq);
        const tmp2 = Math.atan2(ca + cb, D - sa - sb) - Math.atan2(2, p);
        const t = mod2pi(alpha - tmp2);
        const q = mod2pi(beta - tmp2);
        out.RSL = [t, p, q];
      }
    }
    // RLR
    {
      const tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
      if (Math.abs(tmp) <= 1) {
        const p = mod2pi(TWO_PI - Math.acos(tmp));
        const t = mod2pi(alpha - Math.atan2(ca - cb, D - sa + sb) + p / 2);
        const q = mod2pi(alpha - beta - t + p);
        out.RLR = [t, p, q];
      }
    }
    // LRL
    {
      const tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
      if (Math.abs(tmp) <= 1) {
        const p = mod2pi(TWO_PI - Math.acos(tmp));
        const t = mod2pi(-alpha - Math.atan2(ca - cb, D + sa - sb) + p / 2);
        const q = mod2pi(mod2pi(beta) - alpha - t + p);
        out.LRL = [t, p, q];
      }
    }
    return out;
  }

  // p0, p1: {x,y,th}. r: turning radius. Returns {word, length, tpq} or null.
  function shortestPath(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const D = Math.hypot(dx, dy) / r;
    const theta = Math.atan2(dy, dx);
    const alpha = mod2pi(p0.th - theta);
    const beta = mod2pi(p1.th - theta);
    const cands = candidates(alpha, beta, D);

    let best = null;
    for (const word of Object.keys(cands)) {
      const tpq = cands[word];
      const L = (tpq[0] + tpq[1] + tpq[2]) * r;
      if (!best || L < best.length) best = { word, length: L, tpq };
    }
    return best;
  }

  // Sample the path into a polyline of {x,y,th}, roughly `step` apart.
  function samplePath(p0, word, tpq, r, step = 0.05) {
    const types = { L: 1, S: 0, R: -1 };
    let x = p0.x, y = p0.y, th = p0.th;
    const pts = [{ x, y, th }];
    for (let i = 0; i < 3; i++) {
      const letter = word[i];
      const length = tpq[i] * r;
      const n = Math.max(1, Math.round(length / step));
      const ds = length / n;
      const sgn = types[letter];
      for (let k = 0; k < n; k++) {
        if (letter === 'S') {
          x += ds * Math.cos(th);
          y += ds * Math.sin(th);
        } else {
          const dth = (sgn / r) * ds;
          x += r * (Math.sin(th + dth) - Math.sin(th)) * sgn;
          y += r * (-Math.cos(th + dth) + Math.cos(th)) * sgn;
          th += dth;
        }
        pts.push({ x, y, th });
      }
    }
    return pts;
  }

  return { mod2pi, candidates, shortestPath, samplePath };
})();
