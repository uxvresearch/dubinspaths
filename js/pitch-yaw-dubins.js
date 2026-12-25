// 3D paths for a vehicle with separate pitch and yaw rate limits, following
// Kumar, Darbha, Manyam, and Casbeer (arXiv:2509.24143). A path joins a sphere
// tangent to the start to a sphere tangent to the goal through a cylinder, a
// cross-tangent plane, or a third sphere, and the parameters of that surface
// are discretized. The surface geometry follows the paper and the authors'
// code (github.com/DeepakPrakashKumar/3D-Motion-Planning-for-Generalized-
// Dubins-with-Pitch-Yaw-constraints, Apache-2.0). This file was written for
// dubinspaths.com and does not copy that code. It requires dubins-core.js and
// dubins-sphere.js.

(function () {
  const root = typeof window !== 'undefined' ? window : globalThis;
  const Planar = typeof DubinsCore !== 'undefined' ? DubinsCore : root.DubinsCore;
  const Sphere = root.DubinsSphere;
  const PI = Math.PI, TWO_PI = 2 * PI;

  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = a => Math.hypot(a[0], a[1], a[2]);
  const unit = a => mul(a, 1 / norm(a));
  const comb = (a, s, b, t) => [a[0] * s + b[0] * t, a[1] * s + b[1] * t, a[2] * s + b[2] * t];

  // Position and frame from heading, pitch, and roll (radians). T is forward,
  // Y is to the left, and U = T x Y.
  function config(x, y, z, heading, pitch, roll) {
    const T = [Math.cos(heading) * Math.cos(pitch), Math.sin(heading) * Math.cos(pitch), Math.sin(pitch)];
    const Y0 = [-Math.sin(heading), Math.cos(heading), 0];
    const Y = comb(Y0, Math.cos(roll), cross(T, Y0), Math.sin(roll));
    return { p: [x, y, z], T, Y, U: cross(T, Y) };
  }

  // The four sphere types. kind 'p' is a pitch sphere (centre along U) and
  // kind 'y' is a yaw sphere (centre along Y).
  const TYPES = [
    { name: 'inner', kind: 'p', sign: 1 }, { name: 'outer', kind: 'p', sign: -1 },
    { name: 'left', kind: 'y', sign: 1 }, { name: 'right', kind: 'y', sign: -1 }];
  const OPPOSITE = [1, 0, 3, 2];

  const radius = (type, lim) => type.kind === 'p' ? lim.Rp : lim.Ry;   // sphere radius
  const turn = (type, lim) => type.kind === 'p' ? lim.Ry : lim.Rp;     // the other limit
  const rhat = (type, lim) => turn(type, lim) / Math.hypot(lim.Rp, lim.Ry);
  const centre = (cfg, type, lim) => comb(cfg.p, 1, type.kind === 'p' ? cfg.U : cfg.Y, type.sign * radius(type, lim));

  // Shortest path on a sphere of centre c between two positions and tangents.
  function onSphere(c, type, lim, p0, T0, p1, T1) {
    const frame = (p, T) => {
      const x = unit(sub(p, c)), N = cross(x, T);
      return [0, 1, 2].map(i => [x[i], T[i], N[i]]);
    };
    const R = radius(type, lim), r = rhat(type, lim), R0 = frame(p0, T0);
    const best = Sphere.candidates(R0, frame(p1, T1), r)[0];
    return best ? { length: best.cost * R, word: best.word, angles: best.angles, R0, c, R, r, type } : null;
  }

  // Unit vector normal to the axis k, taken from the global x axis if possible.
  function normalTo(k) {
    for (const v of [[1, 0, 0], [0, 1, 0], [0, 0, 1]]) {
      const w = comb(v, 1, k, -dot(v, k));
      if (norm(w) > 0.01) return unit(w);
    }
  }

  const planar = (x, y, th0, th1, r) => Planar.shortestPath({ x: 0, y: 0, th: th0 }, { x, y, th: th1 }, r);
  const grid = (n, lo, hi, closed) => Array.from({ length: n }, (_, i) => lo + (hi - lo) * i / (closed ? n - 1 : n));
  const table = (a, b, f) => a.map(x => b.map(y => f(x, y)));
  const len = s => s ? s.length : Infinity;

  // Class 1: a cylinder that joins two spheres of the same type.
  function cylinderPath(start, goal, type, lim, n, m) {
    const R = radius(type, lim), ci = centre(start, type, lim), cf = centre(goal, type, lim);
    const h = norm(sub(cf, ci));
    if (h < 1e-6) return null;
    const k = unit(sub(cf, ci)), x = normalTo(k), y = cross(k, x);
    const radial = a => comb(x, Math.cos(a), y, Math.sin(a));
    const around = a => comb(x, -Math.sin(a), y, Math.cos(a));
    const tangent = (a, f) => comb(around(a), Math.cos(f), k, Math.sin(f));
    const thetas = grid(n, 0, TWO_PI), phis = grid(m, 0, PI, true);
    const point = (c, a) => comb(c, 1, radial(a), R);
    const first = table(thetas, phis, (a, f) => onSphere(ci, type, lim, start.p, start.T, point(ci, a), tangent(a, f)));
    const last = table(thetas, phis, (a, f) => onSphere(cf, type, lim, point(cf, a), tangent(a, f), goal.p, goal.T));
    // Unwrapped cylinder: two images of the exit point for each angle difference.
    const middle = phis.map(f0 => phis.map(f1 => thetas.map((_, d) => {
      let best = null;
      for (const da of [TWO_PI * d / n, TWO_PI * d / n - TWO_PI]) {
        const q = planar(R * da, h, f0, f1, turn(type, lim));
        if (q && (!best || q.length < best.length)) best = q;
      }
      return best;
    })));
    let best = { length: Infinity };
    for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) {
      const a = len(first[i][j]);
      if (a >= best.length) continue;
      for (let o = 0; o < n; o++) for (let l = 0; l < m; l++) {
        const total = a + len(middle[j][l][(o - i + n) % n]) + len(last[o][l]);
        if (total < best.length) best = { length: total, i, j, o, l };
      }
    }
    if (best.i === undefined) return null;
    const { i, j, o, l } = best, mid = middle[j][l][(o - i + n) % n];
    return {
      cls: 'cylinder', label: `${type.name} sphere, cylinder, ${type.name} sphere`, length: best.length,
      pieces: [first[i][j],
        { surface: 'cylinder', length: mid.length, q: mid, c: ci, k, x, y, R, a0: thetas[i], th: phis[j], r: turn(type, lim), type },
        last[o][l]]
    };
  }

  // Class 2: a cross-tangent plane that joins two spheres of opposite types.
  function planePath(start, goal, type, other, lim, n, m) {
    const R = radius(type, lim), ci = centre(start, type, lim), cf = centre(goal, other, lim);
    const d = norm(sub(cf, ci));
    if (d < 2 * R) return null;
    const k = unit(sub(cf, ci)), x = normalTo(k), y = cross(k, x);
    const ca = 2 * R / d, sa = Math.sqrt(1 - ca * ca), run = Math.sqrt(d * d - 4 * R * R);
    const thetas = grid(n, 0, TWO_PI), phis = grid(m, -PI / 2, PI / 2, true);
    const places = thetas.map(a => {
      const e = comb(k, ca, comb(x, Math.cos(a), y, Math.sin(a)), sa); // plane normal
      const A = comb(ci, 1, e, R), B = comb(cf, 1, e, -R);
      const t = unit(sub(B, A));
      return { e, A, B, t, s: cross(e, t) };
    });
    const tangent = (g, f) => comb(g.t, Math.cos(f), g.s, Math.sin(f));
    const first = table(places, phis, (g, f) => onSphere(ci, type, lim, start.p, start.T, g.A, tangent(g, f)));
    const last = table(places, phis, (g, f) => onSphere(cf, other, lim, g.B, tangent(g, f), goal.p, goal.T));
    const middle = table(phis, phis, (f0, f1) => planar(run, 0, f0, f1, turn(type, lim)));
    let best = { length: Infinity };
    for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) for (let l = 0; l < m; l++) {
      const total = len(first[i][j]) + len(middle[j][l]) + len(last[i][l]);
      if (total < best.length) best = { length: total, i, j, l };
    }
    if (best.i === undefined) return null;
    const { i, j, l } = best, g = places[i];
    return {
      cls: 'plane', label: `${type.name} sphere, plane, ${other.name} sphere`, length: best.length,
      pieces: [first[i][j],
        { surface: 'plane', length: middle[j][l].length, q: middle[j][l], o: g.A, e1: g.t, e2: g.s, e: g.e, th: phis[j], r: turn(type, lim), type },
        last[i][l]]
    };
  }

  // Class 3: a third sphere that touches two spheres of the same type.
  function spherePath(start, goal, type, lim, n, m) {
    const R = radius(type, lim), ci = centre(start, type, lim), cf = centre(goal, type, lim);
    const d = norm(sub(cf, ci));
    if (d > 4 * R || d < 1e-6) return null;
    const k = unit(sub(cf, ci)), x = normalTo(k), y = cross(k, x);
    const ca = d / (4 * R), sa = Math.sqrt(Math.max(0, 1 - ca * ca));
    if (sa < 1e-6) return null;
    const thetas = grid(n, 0, TWO_PI), phis = grid(m, 0, TWO_PI);
    const middleType = { ...type, sign: -type.sign };
    const places = thetas.map(a => {
      const c = comb(comb(ci, 0.5, cf, 0.5), 1, comb(x, Math.cos(a), y, Math.sin(a)), 2 * R * sa);
      const end = (cs, axis) => {
        const p = comb(cs, 0.5, c, 0.5), e = mul(sub(p, cs), 1 / R);
        const u = comb(axis, 1 / sa, e, -ca / sa);
        return { p, u, v: cross(e, u) };
      };
      return { c, A: end(ci, k), B: end(cf, mul(k, -1)) };
    });
    const tangent = (g, f) => comb(g.u, Math.cos(f), g.v, Math.sin(f));
    const first = table(places, phis, (g, f) => onSphere(ci, type, lim, start.p, start.T, g.A.p, tangent(g.A, f)));
    const last = table(places, phis, (g, f) => onSphere(cf, type, lim, g.B.p, tangent(g.B, f), goal.p, goal.T));
    // The path on the third sphere does not depend on its position on the circle.
    const g0 = places[0];
    const middle = table(phis, phis, (f0, f1) =>
      onSphere(g0.c, middleType, lim, g0.A.p, tangent(g0.A, f0), g0.B.p, tangent(g0.B, f1)));
    let best = { length: Infinity };
    for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) for (let l = 0; l < m; l++) {
      const total = len(first[i][j]) + len(middle[j][l]) + len(last[i][l]);
      if (total < best.length) best = { length: total, i, j, l };
    }
    if (best.i === undefined) return null;
    const { i, j, l } = best, g = places[i];
    const mid = onSphere(g.c, middleType, lim, g.A.p, tangent(g.A, phis[j]), g.B.p, tangent(g.B, phis[l]));
    if (!mid) return null;
    return {
      cls: 'sphere', label: `${type.name}, ${TYPES[OPPOSITE[TYPES.indexOf(type)]].name}, ${type.name} spheres`,
      length: first[i][j].length + mid.length + last[i][l].length,
      pieces: [first[i][j], mid, last[i][l]]
    };
  }

  // Shortest path found for each surface and sphere pair, sorted by length.
  // lim = {Rp, Ry}; opts = {n, m, cylinder}.
  function solve(start, goal, lim, opts) {
    const n = (opts && opts.n) || 15, m = (opts && opts.m) || 15, out = [];
    TYPES.forEach((type, i) => {
      if (!opts || opts.cylinder !== false) out.push(cylinderPath(start, goal, type, lim, n, m));
      out.push(planePath(start, goal, type, TYPES[OPPOSITE[i]], lim, n, m));
      out.push(spherePath(start, goal, type, lim, n, m));
    });
    return out.filter(Boolean).sort((a, b) => a.length - b.length);
  }

  // Points {p, T, Y, U, s, surface} along a candidate, `step` apart or less.
  function sample(path, step) {
    const out = [];
    let s0 = 0;
    path.pieces.forEach(piece => {
      const push = (p, T, vec, s) => {
        const pitchType = piece.type.kind === 'p';
        const Y = pitchType ? cross(vec, T) : vec, U = pitchType ? vec : cross(T, vec);
        out.push({ p, T, Y, U, s: s0 + s, surface: piece.surface || 'sphere' });
      };
      if (!piece.surface) {                       // sphere
        const { c, R, r, type } = piece;
        let M = piece.R0, s = 0;
        const emit = () => {
          const xh = [M[0][0], M[1][0], M[2][0]];
          push(comb(c, 1, xh, R), [M[0][1], M[1][1], M[2][1]], mul(xh, -type.sign), s);
        };
        emit();
        piece.angles.forEach((phi, i) => {
          const g = phi * R * (piece.word[i] === 'G' ? 1 : r);
          if (g < 1e-9) return;
          const num = Math.ceil(g / step), D = Sphere.rot(Sphere.axis(piece.word[i], r), phi / num);
          for (let q = 0; q < num; q++) { M = Sphere.mul(M, D); s += g / num; emit(); }
        });
      } else {                                    // cylinder or plane
        const q = piece.q;
        const pts = Planar.samplePath({ x: 0, y: 0, th: piece.th }, q.word, q.tpq, piece.r, step);
        // samplePath rounds the number of steps of each segment in the same way.
        const lens = [0];
        q.tpq.forEach(v => {
          const g = v * piece.r, num = Math.max(1, Math.round(g / step));
          for (let i = 0; i < num; i++) lens.push(lens[lens.length - 1] + g / num);
        });
        pts.forEach((pt, i) => {
          const s = lens[i];
          if (piece.surface === 'plane') {
            push(comb(comb(piece.o, 1, piece.e1, pt.x), 1, piece.e2, pt.y),
              comb(piece.e1, Math.cos(pt.th), piece.e2, Math.sin(pt.th)), mul(piece.e, -piece.type.sign), s);
          } else {
            const a = piece.a0 + pt.x / piece.R;
            const rad = comb(piece.x, Math.cos(a), piece.y, Math.sin(a));
            const around = comb(piece.x, -Math.sin(a), piece.y, Math.cos(a));
            push(comb(comb(piece.c, 1, rad, piece.R), 1, piece.k, pt.y),
              comb(around, Math.cos(pt.th), piece.k, Math.sin(pt.th)), mul(rad, -piece.type.sign), s);
          }
        });
      }
      s0 += piece.length;
    });
    // Yaw (geodesic) and pitch (normal) curvature from the change of T.
    out.forEach((a, i) => {
      const b = out[i + 1], ds = b ? b.s - a.s : 0;
      if (ds > 1e-9 && a.surface === b.surface) {
        const dT = mul(sub(b.T, a.T), 1 / ds);
        a.kg = dot(dT, unit(add(a.Y, b.Y)));
        a.kn = dot(dT, unit(add(a.U, b.U)));
      }
    });
    return out;
  }

  root.PitchYawDubins = { config, solve, sample, TYPES };
})();
