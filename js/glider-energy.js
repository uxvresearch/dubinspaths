// Energy-optimal glider paths with speed and load factor controls. Model and
// extremal controls: A. Wolek, E. M. Cliff, and C. A. Woolsey, JGCD, 2016,
// doi:10.2514/1.G001345. Equation numbers below refer to that paper. The
// numerical solution of the boundary value problem was written for this site.
// JavaScript version of code/glider_energy.py.
//
// Units are those of the paper: speed is divided by the best-glide speed and
// length by (best-glide speed)^2 / g.

const GliderEnergy = (() => {
  const TAU = 2 * Math.PI, EPS = 0.02;
  const wrap = (a) => a - TAU * Math.round(a / TAU);
  const mod = (a) => ((a % TAU) + TAU) % TAU;

  // q = { ld, nmax, vmin }
  function model(q) {
    const p2 = 1 / (q.vmin * q.vmin), nmax = q.nmax;
    const klim = Math.sqrt((p2 * p2 - 1) / (p2 * p2 + 1));
    if (nmax * nmax < 1 + klim * klim) throw new Error('nmax is too small for this stall speed');
    const corner = (1 + 1 / (p2 * p2)) * nmax * nmax * Math.sqrt(nmax * nmax - 1) / 2;
    return { p2, nmax, klim, corner, ld: q.ld };
  }

  // Extremal load factor and speed for k = |eta_psi| / (2 eta_0 p1),
  // Eqs. (34), (35), (45), and the corner condition.
  function controls(m, k) {
    if (k <= m.klim) return { n: Math.sqrt(1 + k * k), v: Math.sqrt(Math.sqrt(1 - k * k)) };
    let n = m.nmax;
    if (k < m.corner) {
      // n^2 sqrt(n^2 - 1) = c, solved by Newton's method in w = n^2
      const c = 2 * k * m.p2 * m.p2 / (1 + m.p2 * m.p2);
      let w = m.nmax * m.nmax;
      for (let i = 0; i < 30; i++) {
        const d = (w * w * (w - 1) - c * c) / (3 * w * w - 2 * w);
        w -= d;
        if (Math.abs(d) < 1e-12) break;
      }
      n = Math.sqrt(w);
    }
    return { n, v: Math.sqrt(n / m.p2) };
  }

  const cost = (c) => (c.v * c.v + c.n * c.n / (c.v * c.v)) / 2; // sink rate times L/D, Eq. (20)
  const turnRate = (c) => Math.sqrt(Math.max(0, c.n * c.n - 1)) / (c.v * c.v); // Eq. (15)

  // Control-dependent part of the Hamiltonian divided by 2 eta_0 p1.
  function hmin(m, k) {
    const c = controls(m, Math.abs(k));
    return cost(c) - Math.abs(k) * turnRate(c);
  }

  // State [x, y, psi, k, J], with k' = a sin(psi) - b cos(psi), Eq. (24).
  function rate(m, s, a, b) {
    const k = s[3], c = controls(m, Math.abs(k)), cp = Math.cos(s[2]), sp = Math.sin(s[2]);
    return [cp, sp, -Math.sign(k) * turnRate(c), a * sp - b * cp, cost(c)];
  }

  function rk4(m, s, a, b, h) {
    const add = (u, f, t) => u.map((x, i) => x + t * f[i]);
    const f1 = rate(m, s, a, b), f2 = rate(m, add(s, f1, h / 2), a, b);
    const f3 = rate(m, add(s, f2, h / 2), a, b), f4 = rate(m, add(s, f3, h), a, b);
    return s.map((x, i) => x + h * (f1[i] + 2 * f2[i] + 2 * f3[i] + f4[i]) / 6);
  }

  // Extremal from the origin with zero heading. H = 0 at s = 0 gives a.
  function extremal(m, k0, b, s1, step, keep) {
    const a = -hmin(m, k0), n = Math.max(1, Math.ceil(s1 / step)), h = s1 / n;
    let s = [0, 0, 0, k0, 0];
    const out = keep ? [s] : null;
    for (let i = 0; i < n; i++) { s = rk4(m, s, a, b, h); if (keep) out.push(s); }
    return keep ? out : s;
  }

  // k >= 0 such that hmin(k) = h, for h <= 1.
  function inverse(m, h) {
    let lo = 0, hi = 2;
    while (hmin(m, hi) > h) hi *= 2;
    for (let i = 0; i < 40; i++) {
      const mid = (lo + hi) / 2;
      if (hmin(m, mid) > h) lo = mid; else hi = mid;
    }
    return (lo + hi) / 2;
  }

  // A table of extremals that is used to find starting guesses. It is indexed
  // by p3 (dense near 1, where the paths have long shallow parts), theta, and
  // the sense of the first turn.
  function family(m, sMax) {
    const step = 0.1, len = Math.ceil(sMax / step), table = [];
    const levels = [0.05, 0.3, 0.6, 0.8, 0.9, 0.97, 0.99, 0.997, 0.999,
      1.0001, 1.0003, 1.001, 1.003, 1.01, 1.03, 1.1, 1.3, 1.6, 2, 2.8, 4, 6, 9, 13];
    for (const p3 of levels) {
      for (let j = 0; j < 72; j++) {
        const theta = TAU * (j + 0.5) / 72, a = p3 * Math.cos(theta), b = p3 * Math.sin(theta);
        if (-a > 1) continue;
        const k = inverse(m, -a);
        for (const k0 of [k, -k]) {
          const pts = new Float32Array(3 * len);
          let s = [0, 0, 0, k0, 0];
          for (let t = 0; t < len; t++) {
            s = rk4(m, s, a, b, step);
            pts[3 * t] = s[0]; pts[3 * t + 1] = s[1]; pts[3 * t + 2] = s[2];
          }
          table.push({ k0, b, pts });
        }
      }
    }
    return { m, step, table };
  }

  function solve3(A, r) {
    const M = A.map((row, i) => [...row, r[i]]);
    for (let c = 0; c < 3; c++) {
      let p = c;
      for (let i = c + 1; i < 3; i++) if (Math.abs(M[i][c]) > Math.abs(M[p][c])) p = i;
      [M[c], M[p]] = [M[p], M[c]];
      if (Math.abs(M[c][c]) < 1e-14) return null;
      for (let i = 0; i < 3; i++) {
        if (i === c) continue;
        const f = M[i][c] / M[c][c];
        for (let j = c; j < 4; j++) M[i][j] -= f * M[c][j];
      }
    }
    return M.map((row, i) => row[3] / row[i]);
  }

  // Levenberg-Marquardt iteration on (k0, b, s1).
  function refine(m, z, goal, sMax) {
    const res = (u) => {
      const s = extremal(m, u[0], u[1], u[2], 0.02);
      return [s[0] - goal.x, s[1] - goal.y, wrap(s[2] - goal.th)];
    };
    const norm = (r) => Math.hypot(...r);
    let r = res(z), mu = 1e-3;
    for (let it = 0; it < 30 && norm(r) > 2e-4; it++) {
      const J = [0, 1, 2].map((j) => {
        const d = 1e-5, u = z.slice(); u[j] += d;
        return res(u).map((x, i) => (i === 2 ? wrap(x - r[i]) : x - r[i]) / d);
      });
      const JTJ = J.map((c, i) => J.map((e, j) => c[0] * e[0] + c[1] * e[1] + c[2] * e[2] + (i === j ? mu : 0)));
      const d = solve3(JTJ, J.map((c) => -(c[0] * r[0] + c[1] * r[1] + c[2] * r[2])));
      if (!d) break;
      const u = z.map((x, i) => x + Math.max(-1, Math.min(1, d[i])));
      u[2] = Math.max(0.02, Math.min(sMax, u[2]));
      const rn = res(u);
      if (norm(rn) < norm(r)) { z = u; r = rn; mu /= 4; } else { mu *= 8; if (mu > 1e6) break; }
    }
    return { z, error: norm(r) };
  }

  function shoot(fam, goal) {
    const { m, step, table } = fam;
    const seeds = table.map((e) => {
      let best = Infinity, at = 0;
      const p = e.pts;
      for (let t = 0; t < p.length; t += 3) {
        const dx = p[t] - goal.x, dy = p[t + 1] - goal.y;
        const d = dx * dx + dy * dy;
        if (d >= best) continue;
        const total = d + 2 * (1 - Math.cos(p[t + 2] - goal.th));
        if (total < best) { best = total; at = t / 3; }
      }
      const s1 = (at + 1) * step;
      return { d: best, z: [e.k0, e.b, s1] };
    }).filter((c) => c.d < 1);
    // shortest of the near misses first, so that short paths are not missed
    const byMiss = [...seeds].sort((p, q) => p.d - q.d).slice(0, 40);
    const byLength = seeds.filter((c) => c.d < 0.25).sort((p, q) => p.z[2] - q.z[2]).slice(0, 30);
    const found = [], sMax = step * table[0].pts.length / 3;
    for (const c of [...byMiss, ...byLength]) {
      if (found.some((f) => c.z[2] > 1.3 * f.loss * m.ld + 0.5)) continue;
      const sol = refine(m, c.z, goal, sMax);
      if (sol.error > 2e-3) continue;
      const end = extremal(m, sol.z[0], sol.z[1], sol.z[2], 0.02);
      found.push({ type: 'extremal', k0: sol.z[0], b: sol.z[1], length: sol.z[2], loss: end[4] / m.ld, error: sol.error });
    }
    return found;
  }

  // Limit p3 = 1: a turn, a straight segment at the best-glide speed, and a
  // turn. Along a turn, H = 0 gives hmin(k) = cos(delta), where delta is the
  // heading change that remains before the straight segment.
  function turnControls(m, delta) {
    const c = Math.cos(delta), p2 = m.p2;
    if (c >= Math.sqrt(1 - m.klim * m.klim)) return { n: Math.sqrt(2 - c * c), v: Math.sqrt(c) };
    // stall boundary, Eq. (48): n^3 - 2 n + 2 p2 c / (1 + p2^2) = 0
    const q = 2 * p2 * c / (1 + p2 * p2);
    let n = m.nmax;
    if (m.nmax ** 3 - 2 * m.nmax + q > 0) {
      for (let i = 0; i < 30; i++) {
        const d = (n * n * n - 2 * n + q) / (3 * n * n - 2);
        n -= d;
        if (Math.abs(d) < 1e-12) break;
      }
    }
    return { n, v: Math.sqrt(n / p2) };
  }

  // Turn of angle delta0 toward heading 0, run in the direction dir until
  // EPS radians remain. Returns points from the far end, in the frame where
  // the straight segment has heading 0: [x, y, psi, s, J, n, v].
  function turnArc(m, delta0, dir, fine) {
    const pts = [];
    let x = 0, y = 0, s = 0, J = 0, delta = delta0;
    const put = () => {
      const c = turnControls(m, Math.max(delta, EPS));
      pts.push([x, y, -dir * delta, s, J, c.n, c.v]);
    };
    put();
    const big = fine ? 0.02 : 0.05, ratio = fine ? 0.03 : 0.08;
    while (delta > EPS) {
      const d = Math.min(delta - EPS, big, ratio * delta);
      const mid = delta - d / 2, c = turnControls(m, mid), ds = d / turnRate(c);
      x += ds * Math.cos(-dir * mid); y += ds * Math.sin(-dir * mid);
      s += ds; J += ds * cost(c); delta -= d;
      put();
    }
    return pts;
  }

  // chi is the heading of the straight segment.
  function cscParts(m, goal, chi, d1, d2, fine) {
    const A = turnArc(m, mod(d1 * chi), d1, fine);
    // the second turn is the first kind traversed from its near end
    const B = turnArc(m, mod(d2 * (goal.th - chi)), -d2, fine);
    const a = A[A.length - 1], b = B[B.length - 1];
    const c = Math.cos(chi), s = Math.sin(chi);
    const ex = c * (a[0] + b[0]) - s * (a[1] + b[1]), ey = s * (a[0] + b[0]) + c * (a[1] + b[1]);
    const rx = goal.x - ex, ry = goal.y - ey;
    return { A, B, L: c * rx + s * ry, miss: c * ry - s * rx };
  }

  function csc(m, goal) {
    const found = [], N = 72;
    for (const d1 of [1, -1]) {
      for (const d2 of [1, -1]) {
        let prev = cscParts(m, goal, 1e-6, d1, d2), pc = 1e-6;
        for (let i = 1; i <= N; i++) {
          const chi = i === N ? TAU - 1e-6 : i * TAU / N;
          const cur = cscParts(m, goal, chi, d1, d2);
          if (prev.miss * cur.miss <= 0 && Math.max(prev.L, cur.L) > 0) {
            let lo = pc, hi = chi, mlo = prev.miss;
            for (let it = 0; it < 35; it++) {
              const mid = (lo + hi) / 2, r = cscParts(m, goal, mid, d1, d2);
              if (r.miss * mlo <= 0) hi = mid; else { lo = mid; mlo = r.miss; }
            }
            const sol = cscParts(m, goal, lo, d1, d2, true);
            if (Math.abs(sol.miss) < 0.02 && sol.L >= 0) {
              const a = sol.A[sol.A.length - 1], b = sol.B[sol.B.length - 1];
              found.push({ type: 'turn-straight-turn', chi: lo, d1, d2, L: sol.L,
                length: a[3] + sol.L + b[3], loss: (a[4] + sol.L + b[4]) / m.ld, error: Math.abs(sol.miss) });
            }
          }
          prev = cur; pc = chi;
        }
      }
    }
    return found;
  }

  // Least altitude loss over both families. Returns null if nothing is found.
  function plan(fam, goal) {
    const all = [...shoot(fam, goal), ...csc(fam.m, goal)];
    all.sort((p, q) => p.loss - q.loss);
    return all[0] || null;
  }

  // Samples {x, y, th, s, J, n, v} of a solution.
  function sample(m, sol, goal) {
    const make = (x, y, th, s, J, n, v) => ({ x, y, th, s, J: J / m.ld, n, v });
    if (sol.type === 'extremal') {
      return extremal(m, sol.k0, sol.b, sol.length, 0.02, true).map((u, i, all) => {
        const c = controls(m, Math.abs(u[3]));
        return make(u[0], u[1], u[2], sol.length * i / (all.length - 1), u[4], c.n, c.v);
      });
    }
    const p = cscParts(m, goal, sol.chi, sol.d1, sol.d2, true);
    const c = Math.cos(sol.chi), s = Math.sin(sol.chi);
    const turn = (u) => ({ x: c * u[0] - s * u[1], y: s * u[0] + c * u[1] });
    const out = p.A.map((u) => { const r = turn(u); return make(r.x, r.y, sol.chi + u[2], u[3], u[4], u[5], u[6]); });
    const a = out[out.length - 1], J1 = p.A[p.A.length - 1][4];
    const n = Math.max(2, Math.ceil(sol.L / 0.05));
    for (let i = 1; i <= n; i++) {
      const d = sol.L * i / n;
      out.push(make(a.x + d * c, a.y + d * s, sol.chi, a.s + d, J1 + d, 1, 1));
    }
    const b = out[out.length - 1], end = p.B[p.B.length - 1];
    for (let i = p.B.length - 1; i >= 0; i--) {
      const u = p.B[i], r = turn([end[0] - u[0], end[1] - u[1]]);
      out.push(make(b.x + r.x, b.y + r.y, sol.chi + u[2], b.s + end[3] - u[3], J1 + sol.L + end[4] - u[4], u[5], u[6]));
    }
    return out;
  }

  // Comparison: Dubins paths flown at one load factor n on the stall boundary
  // in the turns and at the best-glide speed on the straight segment.
  function dubins(m, goal) {
    let best = null;
    const nlim = Math.sqrt(1 + m.klim * m.klim);
    for (let i = 0; i <= 40; i++) {
      const n = nlim + (m.nmax - nlim) * i / 40, c = { n, v: Math.sqrt(n / m.p2) };
      const radius = 1 / turnRate(c), f = cost(c);
      const d = Math.hypot(goal.x, goal.y) / radius, base = Math.atan2(goal.y, goal.x);
      const words = DubinsCore.candidates(mod(-base), mod(goal.th - base), d);
      for (const [word, tpq] of Object.entries(words)) {
        let loss = 0;
        [...word].forEach((w, j) => { loss += radius * tpq[j] * (w === 'S' ? 1 : f); });
        loss /= m.ld;
        if (!best || loss < best.loss) best = { loss, word, tpq, radius, n };
      }
    }
    return best;
  }

  return { model, controls, hmin, extremal, family, shoot, csc, plan, sample, dubins };
})();

if (typeof module !== 'undefined') module.exports = GliderEnergy;
