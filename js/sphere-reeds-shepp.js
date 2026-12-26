// Time-optimal paths for a convexified Reeds-Shepp vehicle on the unit sphere,
// with |v| <= 1 and |u| <= umax. Sufficient list of path types from Li, Kumar,
// Darbha, and Zhou (arXiv:2504.00966). A configuration is R = [X T N] with
// N = X x T. A segment is [u, v, angle], where u and v are -1, 0, or 1.
// The authors' code (Apache 2.0) is at
// github.com/sixuli97/Optimal-Spherical-Convexified-Reeds-Shepp-Paths.
// This file does not use it.

(function () {
  const root = typeof window !== 'undefined' ? window : globalThis;
  const TWO_PI = 2 * Math.PI;
  // Q in Appendix A of the paper.
  const Q = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]];
  // Joins between turns: i inflection, c cusp, g great circle arc, t turn in
  // place. Middle angles: p (common unknown angle) or b (the fixed angle beta).
  const PATTERNS = [['g', 'p'], ['t', 'p'], ['ic', 'p'], ['cic', 'pp'], ['ici', 'pp'],
    ['gc', 'pb'], ['cgc', 'bpb'], ['cici', 'ppp'], ['icici', 'pppp']];

  // All words as arrays of [u, v, kind], including the reversed words.
  function makeWords() {
    const out = new Map();
    const add = (segs, mids) => {
      const kinds = 'a' + mids + 'd', word = segs.map((s, i) => [s[0], s[1], kinds[i]]);
      out.set(JSON.stringify(word), word);
    };
    for (const [joins, mids] of PATTERNS) {
      for (const u0 of [1, -1]) {
        for (const v0 of [1, -1]) {
          let partial = [[[u0, v0]]];
          for (const join of joins) {
            partial = partial.flatMap(segs => {
              const [u, v] = segs[segs.length - 1];
              if (join === 'i') return [[...segs, [-u, v]]];
              if (join === 'c') return [[...segs, [u, -v]]];
              if (join === 'g') return [1, -1].map(s => [...segs, [0, v], [s, v]]);
              return [1, -1].map(s => [...segs, [u, 0], [u, s]]);
            });
          }
          for (const segs of partial) {
            add(segs, mids);
            add(segs.slice().reverse(), [...mids].reverse().join(''));
          }
        }
      }
    }
    return [...out.values()];
  }
  const WORDS = makeWords();

  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const apply = (A, v) => [dot(A[0], v), dot(A[1], v), dot(A[2], v)];
  const transpose = A => [0, 1, 2].map(i => [A[0][i], A[1][i], A[2][i]]);
  const mul = (A, B) => { const C = transpose(B); return A.map(row => [dot(row, C[0]), dot(row, C[1]), dot(row, C[2])]); };

  // Unit rotation axis of the segment (u, v), in the body frame.
  function axis(u, v, umax) {
    const w = Math.hypot(u * umax, v);
    return [u * umax / w, 0, v / w];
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

  const pathTime = (segs, umax) => segs.reduce((s, [u, v, phi]) => s + phi / Math.hypot(u * umax, v), 0);

  const wrap = a => {
    a = ((a % TWO_PI) + TWO_PI) % TWO_PI;
    return a > TWO_PI - 1e-11 ? 0 : a;
  };

  // Angle about the unit vector a that carries v onto w.
  function angle(a, v, w) {
    const av = dot(a, v), aw = dot(a, w);
    const vp = v.map((x, i) => x - av * a[i]), wp = w.map((x, i) => x - aw * a[i]);
    if (dot(vp, vp) < 1e-18 || dot(wp, wp) < 1e-18) return 0;
    return wrap(Math.atan2(dot(a, cross(vp, wp)), dot(vp, wp)));
  }

  function bisect(f, a, b) {
    const positive = f(a) > 0;
    for (let k = 0; k < 50; k++) { const m = (a + b) / 2; if ((f(m) > 0) === positive) a = m; else b = m; }
    return (a + b) / 2;
  }

  // Roots on [0, hi] of a trigonometric polynomial of degree four or less.
  function roots(f, hi) {
    const n = 72, grid = Array.from({ length: n + 1 }, (_, i) => hi * i / n);
    const slope = t => f(t + 1e-6) - f(t - 1e-6);
    const slopes = grid.map(slope), knots = [0];
    for (let i = 0; i < n; i++) if ((slopes[i] > 0) !== (slopes[i + 1] > 0)) knots.push(bisect(slope, grid[i], grid[i + 1]));
    knots.push(hi);
    const values = knots.map(f);
    if (Math.max(...values.map(Math.abs)) < 1e-12) return [0, hi / 2, hi];
    // f is monotonic between knots. Knots with f near zero are tangent roots.
    const out = knots.filter((t, i) => Math.abs(values[i]) < 1e-9);
    for (let i = 0; i < knots.length - 1; i++) if (values[i] * values[i + 1] < 0) out.push(bisect(f, knots[i], knots[i + 1]));
    return out;
  }

  // All solutions of one word, as arrays of [u, v, angle].
  function solveWord(word, Rf, umax, beta) {
    const axes = word.map(([u, v]) => axis(u, v, umax));
    const a1 = axes[0], last = axes[axes.length - 1], w = apply(Rf, last);
    const mids = axes.slice(1, -1).map((a, i) => [a, word[i + 1][2]]);
    const throughMiddle = (p, x) => {
      for (let i = mids.length - 1; i >= 0; i--) x = apply(rot(mids[i][0], mids[i][1] === 'p' ? p : beta), x);
      return x;
    };
    const residual = p => dot(a1, throughMiddle(p, last)) - dot(a1, w);
    let found = [0];
    if (mids.some(m => m[1] === 'p')) {
      // A turn angle that repeats in the middle is at most beta.
      const isTurn = word.slice(1, -1).some(s => s[2] === 'p' && s[0] && s[1]);
      found = roots(residual, isTurn ? beta : TWO_PI);
    }
    const out = [];
    for (const p of found) {
      const first = angle(a1, throughMiddle(p, last), w);
      let M = rot(a1, first);
      const angles = [first];
      for (const [a, kind] of mids) {
        const phi = kind === 'p' ? p : beta;
        M = mul(M, rot(a, phi));
        angles.push(phi);
      }
      const e = [0, 1, 0], q = apply(mul(transpose(M), Rf), e); // e is perpendicular to every axis
      const end = wrap(Math.atan2(dot(last, cross(e, q)), dot(e, q)));
      angles.push(end);
      const E = mul(M, rot(last, end));
      const err = Math.max(...[0, 1, 2].flatMap(i => [0, 1, 2].map(j => Math.abs(E[i][j] - Rf[i][j]))));
      if (err < 1e-8) out.push(word.map(([u, v], i) => [u, v, angles[i]]));
    }
    return out;
  }

  // Remove zero segments and merge equal neighbors.
  function trim(segs) {
    const out = [];
    for (const [u, v, phi] of segs) {
      if (phi < 1e-9) continue;
      const prev = out[out.length - 1];
      if (prev && prev[0] === u && prev[1] === v) prev[2] += phi;
      else out.push([u, v, phi]);
    }
    return out;
  }

  // Feasible paths of the listed types from R0 to R1, fastest first.
  function candidates(R0, R1, umax) {
    let Rf = mul(transpose(R0), R1), bound = umax;
    if (umax < 1) {
      Rf = mul(mul(transpose(Q), Rf), Q);
      bound = 1 / umax;
    }
    const beta = Math.acos(-1 / (bound * bound)), best = new Map();
    for (const word of WORDS) {
      for (let segs of solveWord(word, Rf, bound, beta)) {
        if (umax < 1) segs = segs.map(([u, v, phi]) => [v, -u, phi]); // Table V of the paper
        segs = trim(segs);
        const time = pathTime(segs, umax), key = segs.map(s => s[0] + ',' + s[1]).join(';');
        if (!best.has(key) || time < best.get(key).time) best.set(key, { key, segs, time });
      }
    }
    return [...best.values()].sort((a, b) => a.time - b.time);
  }

  root.SphereRS = { WORDS, axis, rot, mul, transpose, frame, pathTime, candidates };
})();
