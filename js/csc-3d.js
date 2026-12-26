// All curve-straight-curve paths in 3D. Method: V. M. Baez, N. Navkar, and
// A. T. Becker, "An analytic solution to the 3D CSC Dubins path problem,"
// ICRA 2024, arXiv:2405.08710. Authors' code: github.com/aabecker/dubins3D
// Please cite the authors. This file was written for dubinspaths.com and is a
// port of code/csc_3d.py, which lists the differences from the paper.

const CSC3D = (() => {
  const TAU = 2 * Math.PI, GRID = [0, 1, 2, 3].map(k => k * Math.PI / 2);
  const dot = (a, b) => a.reduce((s, v, i) => s + v * b[i], 0);
  const norm = a => Math.sqrt(dot(a, a));
  const sub = (a, b) => a.map((v, i) => v - b[i]);
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const transpose = A => A[0].map((_, j) => A.map(row => row[j]));

  // Householder factorization of a tall matrix (array of rows).
  function qr(A) {
    const m = A.length, n = A[0].length, R = A.map(r => r.slice()), V = [];
    for (let k = 0; k < n; k++) {
      const x = [];
      for (let i = k; i < m; i++) x.push(R[i][k]);
      x[0] += (x[0] < 0 ? -1 : 1) * norm(x);
      const size = norm(x), v = x.map(a => size > 1e-300 ? a / size : 0);
      V.push(v);
      for (let j = k; j < n; j++) {
        let t = 0;
        for (let i = k; i < m; i++) t += v[i - k] * R[i][j];
        for (let i = k; i < m; i++) R[i][j] -= 2 * t * v[i - k];
      }
    }
    const qt = b => {
      const y = b.slice();
      V.forEach((v, k) => {
        let t = 0;
        for (let i = 0; i < v.length; i++) t += v[i] * y[k + i];
        for (let i = 0; i < v.length; i++) y[k + i] -= 2 * t * v[i];
      });
      return y;
    };
    const lstsq = b => {
      const y = qt(b), x = new Array(n).fill(0);
      for (let i = n - 1; i >= 0; i--) {
        let rest = 0;
        for (let j = i + 1; j < n; j++) rest += R[i][j] * x[j];
        x[i] = R[i][i] ? (y[i] - rest) / R[i][i] : 0;
      }
      return x;
    };
    return { qt, lstsq };
  }

  // Gaussian elimination with full pivoting.
  function eliminate(M) {
    const A = M.map(r => r.slice()), n = A.length, order = A.map((_, i) => i);
    let det = 1;
    for (let k = 0; k < n; k++) {
      let p = k, q = k;
      for (let i = k; i < n; i++)
        for (let j = k; j < n; j++) if (Math.abs(A[i][j]) > Math.abs(A[p][q])) { p = i; q = j; }
      if (A[p][q] === 0) return { U: A, order, det: 0 };
      if (p !== k) { [A[p], A[k]] = [A[k], A[p]]; det = -det; }
      if (q !== k) {
        for (const row of A) [row[q], row[k]] = [row[k], row[q]];
        [order[q], order[k]] = [order[k], order[q]];
        det = -det;
      }
      det *= A[k][k];
      for (let r = k + 1; r < n; r++) {
        const f = A[r][k] / A[k][k];
        for (let c = k; c < n; c++) A[r][c] -= f * A[k][c];
      }
    }
    return { U: A, order, det };
  }

  // Approximate null vector of a nearly singular square matrix.
  function nullVector(M) {
    const { U, order } = eliminate(M), n = U.length;
    const y = new Array(n).fill(0), x = new Array(n).fill(0);
    y[n - 1] = 1;
    for (let i = n - 2; i >= 0; i--) {
      if (!U[i][i]) continue;
      let s = 0;
      for (let j = i + 1; j < n; j++) s += U[i][j] * y[j];
      y[i] = -s / U[i][i];
    }
    order.forEach((j, k) => { x[j] = y[k]; });
    return x;
  }

  // Complex arithmetic on [re, im] pairs.
  const cadd = (a, b) => [a[0] + b[0], a[1] + b[1]];
  const csub = (a, b) => [a[0] - b[0], a[1] - b[1]];
  const cmul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
  const cdiv = (a, b) => {
    const d = b[0] * b[0] + b[1] * b[1];
    return [(a[0] * b[0] + a[1] * b[1]) / d, (a[1] * b[0] - a[0] * b[1]) / d];
  };
  const zero = a => a[0] === 0 && a[1] === 0;

  // Roots of a complex polynomial (highest degree first) by Aberth iterations.
  function roots(coef) {
    const c0 = coef.slice();
    while (c0.length && zero(c0[0])) c0.shift();
    while (c0.length && zero(c0[c0.length - 1])) c0.pop();
    const n = c0.length - 1;
    if (n < 1) return [];
    const c = c0.map(a => cdiv(a, c0[0]));
    const z = Array.from({ length: n }, (_, k) => [Math.cos(TAU * k / n + 0.4), Math.sin(TAU * k / n + 0.4)]);
    for (let it = 0; it < 100; it++) {
      let largest = 0;
      for (let k = 0; k < n; k++) {
        let p = c[0], dp = [0, 0];
        for (let i = 1; i <= n; i++) {
          dp = cadd(cmul(dp, z[k]), p);
          p = cadd(cmul(p, z[k]), c[i]);
        }
        if (zero(p)) continue;
        let ratio = cdiv(dp, p);
        for (let j = 0; j < n; j++) {
          const gap = csub(z[k], z[j]);
          if (j !== k && !zero(gap)) ratio = csub(ratio, cdiv([1, 0], gap));
        }
        if (zero(ratio)) continue;
        const step = cdiv([1, 0], ratio);
        z[k] = csub(z[k], step);
        largest = Math.max(largest, Math.hypot(step[0], step[1]));
      }
      if (largest < 1e-13) break;
    }
    return z;
  }

  // The 14 expressions formed from the position p and the direction q.
  function equations(p, q) {
    const pp = dot(p, p), pq = dot(p, q);
    return [...p, ...q, pp, pq, ...cross(p, q), ...q.map((v, i) => pp * v - 2 * pq * p[i])];
  }

  function left(d, t4, t5) {
    const s4 = Math.sin(t4), c4 = Math.cos(t4), s5 = Math.sin(t5), c5 = Math.cos(t5);
    return equations([c4 * (1 + c5) + 1, s4 * (1 + c5), s5 + d], [c4 * s5, s4 * s5, -c5]);
  }

  function right(t1, t2, x, v) {
    const s1 = Math.sin(t1), c1 = Math.cos(t1), s2 = Math.sin(t2), c2 = Math.cos(t2);
    const a = x[0] * c1 + x[1] * s1 - 1, b = v[0] * c1 + v[1] * s1;
    return equations([a * c2 + x[2] * s2, x[0] * s1 - x[1] * c1, a * s2 - x[2] * c2],
                     [b * c2 + v[2] * s2, v[0] * s1 - v[1] * c1, b * s2 - v[2] * c2]);
  }

  // Coefficients of s1s2, s1c2, c1s2, c1c2, s1, c1, s2, c2 (14 x 8), and constants.
  function rightMatrix(x, v) {
    const basis = [], values = [];
    for (const t1 of GRID) for (const t2 of GRID) {
      const s1 = Math.sin(t1), c1 = Math.cos(t1), s2 = Math.sin(t2), c2 = Math.cos(t2);
      basis.push([s1 * s2, s1 * c2, c1 * s2, c1 * c2, s1, c1, s2, c2, 1]);
      values.push(right(t1, t2, x, v));
    }
    const rows = transpose(values);
    // The basis functions are orthogonal on the grid.
    const coef = transpose(basis).map(col => rows.map(row => dot(col, row) / dot(col, col)));
    return { Q: transpose(coef.slice(0, 8)), constant: coef[8] };
  }

  // Coefficients of d2s5, d2c5, d2, ds5, dc5, d, s5, c5, 1 (14 x 9).
  function leftMatrix(t4) {
    const byD = [-1, 0, 1].map(d => {
      const v = GRID.map(t5 => left(d, t4, t5));
      return v[0].map((_, i) => [(v[1][i] - v[3][i]) / 2, (v[0][i] - v[2][i]) / 2,
                                 (v[0][i] + v[1][i] + v[2][i] + v[3][i]) / 4]);
    });
    const [low, mid, high] = byD;
    return mid.map((m, i) => [
      ...m.map((v, k) => (high[i][k] + low[i][k]) / 2 - v),
      ...m.map((_, k) => (high[i][k] - low[i][k]) / 2),
      ...m]);
  }

  function sigma(t4, nul, constant) {
    const L = leftMatrix(t4);
    L.forEach((row, i) => { row[8] -= constant[i]; });
    const cols = transpose(L);
    return { S: nul.map(w => cols.map(c => dot(w, c))), L };
  }

  // The 12 x 12 matrix of the paper, Eq. (11).
  function dialytic(t4, nul, constant) {
    const { S } = sigma(t4, nul, constant);
    return [...S.map(r => [0, 0, 0, ...r]), ...S.map(r => [...r, 0, 0, 0])];
  }

  // Frame of a path: initial bending direction, direction of the straight
  // part, and bending direction of the second arc.
  function frame(psi, phi) {
    const n1 = [Math.cos(phi[0]), Math.sin(phi[0]), 0], s = Math.sin(psi[0]), c = Math.cos(psi[0]);
    const h = [s * n1[0], s * n1[1], c];
    const m = [c * n1[0], c * n1[1], -s];
    const side = cross(h, m);
    const n2 = m.map((v, i) => Math.cos(phi[1]) * v + Math.sin(phi[1]) * side[i]);
    return { n1, h, n2 };
  }

  // Position and direction at arc length t, with r = 1.
  function state(psi, d, f, t) {
    const a = Math.min(t, psi[0]), line = Math.min(Math.max(t - psi[0], 0), d), e = Math.max(t - psi[0] - d, 0);
    const x = [0, 1, 2].map(i => (1 - Math.cos(a)) * f.n1[i] + Math.sin(a) * (i === 2) + line * f.h[i]
                              + (1 - Math.cos(e)) * f.n2[i] + Math.sin(e) * f.h[i]);
    const v = e > 0 ? f.h.map((h, i) => Math.sin(e) * f.n2[i] + Math.cos(e) * h)
                    : [Math.sin(a) * f.n1[0], Math.sin(a) * f.n1[1], Math.cos(a)];
    return { x, v };
  }

  const angles = u => ({ psi: [Math.PI - u[1], Math.PI - u[4]], d: u[2], phi: [u[0], u[3] - Math.PI] });

  function pose(u) {
    const { psi, phi, d } = angles(u), f = frame(psi, phi);
    const s = Math.sin(psi[0]), c = Math.cos(psi[0]);
    const x = [0, 1, 2].map(i => (1 - c) * f.n1[i] + s * (i === 2) + d * f.h[i]
                              + (1 - Math.cos(psi[1])) * f.n2[i] + Math.sin(psi[1]) * f.h[i]);
    return [...x, ...f.h.map((h, i) => Math.sin(psi[1]) * f.n2[i] + Math.cos(psi[1]) * h)];
  }

  // Damped Gauss-Newton iterations.
  function refine(start, goal) {
    let u = start.slice(), e = sub(pose(u), goal), damping = 1e-6;
    for (let it = 0; it < 40 && norm(e) >= 1e-12; it++) {
      const J = [0, 1, 2, 3, 4].map(k => {
        const up = u.slice(), down = u.slice();
        up[k] += 1e-6;
        down[k] -= 1e-6;
        return sub(pose(up), pose(down)).map(v => v / 2e-6);
      });
      const A = J.map((a, i) => J.map((b, j) => dot(a, b) + (i === j ? damping : 0)));
      const step = qr(A).lstsq(J.map(col => -dot(col, e)));
      const next = u.map((v, i) => v + step[i]), err = sub(pose(next), goal);
      if (norm(err) < norm(e)) {
        u = next;
        e = err;
        damping = Math.max(damping / 10, 1e-12);
      } else {
        damping *= 100;
        if (damping > 1e6) break;
      }
    }
    return { u, error: norm(e) };
  }

  // Approximate solutions (t1, t2, d, t4, t5) from the elimination.
  function candidates(x, v) {
    const { Q, constant } = rightMatrix(x, v), f = qr(Q);
    const identity = Array.from({ length: 14 }, (_, j) => Array.from({ length: 14 }, (_, i) => +(i === j)));
    const nul = transpose(identity.map(f.qt)).slice(8);   // left null space of Q
    const n = 32, samples = [];
    for (let k = 0; k < n; k++) samples.push(eliminate(dialytic(TAU * k / n, nul, constant)).det);
    // det = sum F_k e^{ik t4}, |k| <= 6, a polynomial of degree 12 in e^{i t4}.
    const coef = [];
    for (let k = 6; k >= -6; k--) {
      let re = 0, im = 0;
      samples.forEach((s, j) => { re += s * Math.cos(TAU * j * k / n); im -= s * Math.sin(TAU * j * k / n); });
      coef.push([re / n, im / n]);
    }
    const scale = Math.max(...coef.map(a => Math.hypot(...a)));
    if (!(scale > 0)) return [];
    const out = [];
    for (const z of roots(coef.map(a => Math.hypot(...a) >= 1e-11 * scale ? a : [0, 0]))) {
      if (!(Math.abs(Math.hypot(...z) - 1) <= 1e-3)) continue;
      const t4 = Math.atan2(z[1], z[0]);
      const w = nullVector(dialytic(t4, nul, constant));
      if (Math.abs(w[11]) < 1e-12 * Math.max(...w.map(Math.abs))) continue;
      const d = w[8] / w[11], t5 = Math.atan2(w[9] / w[11], w[10] / w[11]);
      const { L } = sigma(t4, nul, constant), s5 = Math.sin(t5), c5 = Math.cos(t5);
      const terms = [d * d * s5, d * d * c5, d * d, d * s5, d * c5, d, s5, c5, 1];
      const m = f.lstsq(L.map(row => dot(row, terms)));
      out.push([Math.atan2(m[4], m[5]), Math.atan2(m[6], m[7]), d, t4, t5]);
    }
    return out;
  }

  // Repeatable normal samples.
  function normals(seed) {
    const uniform = () => (seed = (seed * 48271) % 2147483647) / 2147483647;
    return () => Math.sqrt(-2 * Math.log(uniform())) * Math.cos(TAU * uniform());
  }

  const mod = a => ((a % TAU) + TAU) % TAU;

  // goal = [x, y, z], direction = [vx, vy, vz]; start at the origin along +z.
  // Returns {paths (sorted by length), degenerate, infinite}.
  function solve(position, direction, r) {
    const x = position.map(a => a / r), size = norm(direction), v = direction.map(a => a / size);
    const goal = [...x, ...v], paths = [];
    const add = u0 => {
      const { u, error } = refine(u0, goal);
      if (!(error <= 1e-8) || u[2] < -1e-8) return;
      const a = angles(u);
      const psi = a.psi.map(mod).map(p => Math.min(p, TAU - p) < 2e-6 ? 0 : p);
      const phi = a.phi.map(p => mod(p + Math.PI) - Math.PI);
      const d = Math.max(a.d, 0), total = psi[0] + d + psi[1], f = frame(psi, phi);
      // Paths are compared by their points, since the bending plane of an arc
      // of zero angle has no effect.
      const points = [];
      for (let k = 0; k <= 12; k++) points.push(...state(psi, d, f, total * k / 12).x);
      if (paths.some(p => p.points.every((q, i) => Math.abs(q - points[i]) < 2e-4))) return;
      paths.push({ psi, phi, d: d * r, length: total * r, points });
    };
    candidates(x, v).forEach(add);
    const degenerate = Math.abs(x[0] * v[1] - x[1] * v[0]) < 1e-3 || paths.length < 2;
    if (degenerate) {
      const gauss = normals(12345);
      for (const spread of [1e-2, 1e-3, 1e-5]) {
        for (let k = 0; k < 3; k++) {
          const xp = x.map(a => a + spread * gauss()), w = v.map(a => a + spread * gauss()), s = norm(w);
          candidates(xp, w.map(a => a / s)).forEach(add);
        }
      }
    }
    paths.sort((a, b) => a.length - b.length);
    const infinite = Math.hypot(x[0], x[1]) < 1e-9 && Math.hypot(v[0], v[1]) < 1e-9;
    // For infinitely many paths, keep at most four of each length.
    const kept = infinite ? paths.filter((p, i) =>
      paths.slice(0, i).filter(q => Math.abs(q.length - p.length) < 1e-4 * r).length < 4) : paths;
    return { paths: kept, degenerate, infinite };
  }

  // n + 1 points along a path, as {x, v}, in length units.
  function sample(path, r, n = 300) {
    const f = frame(path.psi, path.phi), d = path.d / r, total = path.length / r;
    return Array.from({ length: n + 1 }, (_, k) => {
      const q = state(path.psi, d, f, total * k / n);
      return { x: q.x.map(a => a * r), v: q.v };
    });
  }

  return { solve, sample };
})();

if (typeof module !== 'undefined') module.exports = CSC3D;
