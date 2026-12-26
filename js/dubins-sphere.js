// Dubins paths on the unit sphere. Fixed final heading: candidate types CGC and
// CCC for r <= 1/2 (Darbha et al., doi:10.1007/s10957-023-02206-3), with CCCC
// added for r > 1/2 and CCCCC added for r > 1/sqrt(2), up to r = sqrt(3)/2
// (Kumar et al., arXiv:2504.01215). Free final heading: candidate types CG and
// CC for r <= 1/2 (Kumar, Darbha, Manyam, Tran, and Casbeer, IEEE ICC 2023,
// doi:10.1109/ICC61519.2023.10441900, arXiv:2409.10363). A configuration is
// R = [X T N] with N = X x T.

(function () {
  const root = typeof window !== 'undefined' ? window : globalThis;
  const TWO_PI = 2 * Math.PI;
  const WORDS = ['LGL', 'RGR', 'LGR', 'RGL', 'LRL', 'RLR', 'LRLR', 'RLRL', 'LRLRL', 'RLRLR'];
  const FREE_WORDS = ['LG', 'RG', 'LR', 'RL'];
  const R_MAX = Math.sqrt(3) / 2;
  const FREE_R_MAX = 0.5;
  // A word with four (five) turns belongs to the candidate set above this radius.
  const minRadius = word => word.length === 4 ? 0.5 : word.length === 5 ? Math.SQRT1_2 : 0;

  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const apply = (A, v) => [dot(A[0], v), dot(A[1], v), dot(A[2], v)];
  const transpose = A => [0, 1, 2].map(i => [A[0][i], A[1][i], A[2][i]]);
  const mul = (A, B) => { const C = transpose(B); return A.map(row => [dot(row, C[0]), dot(row, C[1]), dot(row, C[2])]); };

  // Unit rotation axis of a segment, in the body frame.
  function axis(letter, r) {
    if (letter === 'G') return [0, 0, 1];
    const c = Math.sqrt(1 - r * r);
    return [letter === 'L' ? c : -c, 0, r];
  }

  // Rodrigues rotation formula.
  function rot(a, phi) {
    const c = Math.cos(phi), s = Math.sin(phi), k = 1 - c, [x, y, z] = a;
    return [[c + k * x * x, k * x * y - s * z, k * x * z + s * y],
      [k * x * y + s * z, c + k * y * y, k * y * z - s * x],
      [k * x * z - s * y, k * y * z + s * x, c + k * z * z]];
  }

  // Latitude, longitude, and heading (counterclockwise from east), radians.
  function frame(lat, lon, heading) {
    const X = [Math.cos(lat) * Math.cos(lon), Math.cos(lat) * Math.sin(lon), Math.sin(lat)];
    const E = [-Math.sin(lon), Math.cos(lon), 0], north = cross(X, E);
    const T = E.map((e, i) => Math.cos(heading) * e + Math.sin(heading) * north[i]);
    return transpose([X, T, cross(X, T)]);
  }

  const wrap = a => {
    a = ((a % TWO_PI) + TWO_PI) % TWO_PI;
    return a > TWO_PI - 1e-11 ? 0 : a;
  };

  // Angle about the unit vector a that carries v onto w.
  function angle(a, v, w) {
    const av = dot(a, v), aw = dot(a, w);
    const vp = v.map((x, i) => x - av * a[i]), wp = w.map((x, i) => x - aw * a[i]);
    if (dot(vp, vp) < 1e-18) return 0;
    return wrap(Math.atan2(dot(a, cross(vp, wp)), dot(vp, wp)));
  }

  const length = (word, angles, r) => angles.reduce((s, phi, i) => s + phi * (word[i] === 'G' ? 1 : r), 0);

  function solveWord(word, Rf, r) {
    const a1 = axis(word[0], r), a2 = axis(word[1], r), a3 = axis(word[2], r), w = apply(Rf, a3);
    let cm;
    if (word[1] === 'G') cm = (dot(a1, w) - a1[2] * a3[2]) / (a1[0] * a3[0]);
    else { const c = dot(a1, a2); cm = (dot(a1, w) - c * c) / (1 - c * c); }
    if (Math.abs(cm) > 1 + 1e-9) return [];
    const phi = Math.acos(Math.max(-1, Math.min(1, cm))), out = [];
    for (const m of [phi, -phi]) {
      const mid = wrap(m), M2 = rot(a2, mid);
      const first = angle(a1, apply(M2, a3), w);
      const M = mul(transpose(mul(rot(a1, first), M2)), Rf);
      const p = [0, 1, 0], q = apply(M, p); // p is perpendicular to every axis
      const last = wrap(Math.atan2(dot(a3, cross(p, q)), dot(p, q)));
      const E = mul(mul(rot(a1, first), M2), rot(a3, last));
      const err = Math.max(...[0, 1, 2].flatMap(i => [0, 1, 2].map(j => Math.abs(E[i][j] - Rf[i][j]))));
      if (err < 1e-6) out.push([first, mid, last]);
    }
    return out;
  }

  // Roots on [lo, hi] of a trigonometric polynomial of degree three or less.
  function trigRoots(g, lo, hi) {
    const v = Array.from({ length: 7 }, (_, j) => g(TWO_PI * j / 7));
    const coef = [1, 2, 3].map(k => [2 / 7 * v.reduce((s, x, j) => s + x * Math.cos(TWO_PI * j * k / 7), 0),
      2 / 7 * v.reduce((s, x, j) => s + x * Math.sin(TWO_PI * j * k / 7), 0)]);
    const c0 = v.reduce((s, x) => s + x, 0) / 7;
    if (coef.every(c => Math.hypot(c[0], c[1]) < 1e-12)) return Math.abs(c0) < 1e-9 ? [(lo + hi) / 2] : [];
    const f = t => coef.reduce((s, c, i) => s + c[0] * Math.cos((i + 1) * t) + c[1] * Math.sin((i + 1) * t), c0);
    const df = t => coef.reduce((s, c, i) => s + (i + 1) * (c[1] * Math.cos((i + 1) * t) - c[0] * Math.sin((i + 1) * t)), 0);
    const bisect = (h, a, b) => {
      const s = h(a) > 0;
      for (let k = 0; k < 50; k++) { const m = (a + b) / 2; if ((h(m) > 0) === s) a = m; else b = m; }
      return (a + b) / 2;
    };
    // The critical points split [lo, hi] into intervals on which f is monotonic.
    const N = 48, grid = Array.from({ length: N + 1 }, (_, i) => lo + (hi - lo) * i / N), knots = [lo];
    for (let i = 0; i < N; i++) if ((df(grid[i]) > 0) !== (df(grid[i + 1]) > 0)) knots.push(bisect(df, grid[i], grid[i + 1]));
    knots.push(hi);
    const out = knots.filter(t => Math.abs(f(t)) < 1e-9);
    for (let i = 1; i < knots.length; i++) {
      if (f(knots[i - 1]) * f(knots[i]) < 0) out.push(bisect(f, knots[i - 1], knots[i]));
    }
    return out;
  }

  // CCCC and CCCCC paths. The middle arcs share one angle theta in [pi, 2 pi].
  function solveTurns(word, Rf, r) {
    const n = word.length, a = axis(word[0], r), e = axis(word[n - 1], r), w = apply(Rf, e);
    const middle = t => {
      let K = rot(axis(word[1], r), t);
      for (let i = 2; i < n - 1; i++) K = mul(K, rot(axis(word[i], r), t));
      return K;
    };
    const out = [];
    for (const t of trigRoots(t => dot(a, w) - dot(a, apply(middle(t), e)), Math.PI, TWO_PI)) {
      const K = middle(t), first = angle(a, apply(K, e), w);
      const M = mul(transpose(mul(rot(a, first), K)), Rf);
      const p = [0, 1, 0], q = apply(M, p);
      const last = wrap(Math.atan2(dot(e, cross(p, q)), dot(p, q)));
      const E = mul(mul(rot(a, first), K), rot(e, last));
      const err = Math.max(...[0, 1, 2].flatMap(i => [0, 1, 2].map(j => Math.abs(E[i][j] - Rf[i][j]))));
      if (err < 1e-6) out.push([first, ...Array(n - 2).fill(t), last]);
    }
    return out;
  }

  // Shortest solution of each word, sorted by length.
  function candidates(R0, R1, r) {
    const Rf = mul(transpose(R0), R1), out = [];
    for (const word of WORDS) {
      if (word.length > 3 && !(r > minRadius(word) + 1e-9)) continue;
      let best = null;
      for (const angles of (word.length === 3 ? solveWord : solveTurns)(word, Rf, r)) {
        const cost = length(word, angles, r);
        if (!best || cost < best.cost) best = { word, angles, cost };
      }
      if (best) out.push(best);
    }
    return out.sort((a, b) => a.cost - b.cost);
  }

  // Heading (counterclockwise from east, radians) of frame R at (lat, lon).
  function headingAt(R, lat, lon) {
    const X = [Math.cos(lat) * Math.cos(lon), Math.cos(lat) * Math.sin(lon), Math.sin(lat)];
    const E = [-Math.sin(lon), Math.cos(lon), 0], north = cross(X, E);
    const T = [R[0][1], R[1][1], R[2][1]];
    return Math.atan2(dot(T, north), dot(T, E));
  }

  // Two-segment paths to a target position xf (in the start body frame) with
  // free final heading, for r <= 1/2 (Kumar et al., ICC 2023, arXiv:2409.10363).
  function solveFreeWord(word, xf, r) {
    const a1 = axis(word[0], r), a2 = axis(word[1], r);
    const s1 = word[0] === 'L' ? 1 : -1, cr = Math.sqrt(1 - r * r);
    const d = dot(a1, xf) / (s1 * cr);
    const c2 = word[1] === 'G' ? d : (d - (1 - 2 * r * r)) / (2 * r * r);
    if (Math.abs(c2) > 1 + 1e-9) return [];
    const phi = Math.acos(Math.max(-1, Math.min(1, c2)));
    // CG has two branches; for CC, Theorem 2 requires the second angle >= pi
    // (or 0 for a degenerate single turn).
    const branches = word[1] === 'G' ? [phi, -phi] : [-phi];
    const out = [];
    for (const m of branches) {
      const p2 = wrap(m), M2 = rot(a2, p2), v = [M2[0][0], M2[1][0], M2[2][0]];
      const p1 = angle(a1, v, xf);
      const E = mul(rot(a1, p1), M2);
      const err = Math.hypot(E[0][0] - xf[0], E[1][0] - xf[1], E[2][0] - xf[2]);
      if (err < 1e-6) out.push({ angles: [p1, p2], E });
    }
    return out;
  }

  // Shortest free-final-heading solution of each word in {LG, RG, LR, RL},
  // sorted by length. Xf is the unit goal position in the world frame.
  function candidatesFree(R0, Xf, r) {
    const xf = apply(transpose(R0), Xf), out = [];
    for (const word of FREE_WORDS) {
      let best = null;
      for (const { angles, E } of solveFreeWord(word, xf, r)) {
        const cost = length(word, angles, r);
        if (!best || cost < best.cost) best = { word, angles, cost, Rf: mul(R0, E) };
      }
      if (best) out.push(best);
    }
    return out.sort((a, b) => a.cost - b.cost);
  }

  // Positions X along the path.
  function sample(R0, word, angles, r, step) {
    let R = R0;
    const pts = [[R[0][0], R[1][0], R[2][0]]];
    angles.forEach((phi, i) => {
      const n = Math.max(1, Math.ceil(phi * (word[i] === 'G' ? 1 : r) / (step || 0.02)));
      const D = rot(axis(word[i], r), phi / n);
      for (let k = 0; k < n; k++) {
        R = mul(R, D);
        pts.push([R[0][0], R[1][0], R[2][0]]);
      }
    });
    return pts;
  }

  root.DubinsSphere = {
    WORDS, FREE_WORDS, R_MAX, FREE_R_MAX,
    axis, rot, mul, transpose, frame, headingAt, length, candidates, candidatesFree, sample,
  };
})();
