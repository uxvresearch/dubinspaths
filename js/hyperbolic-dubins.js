// Dubins paths on the hyperbolic plane H^2 (Gaussian curvature K = -1) with
// bounded geodesic curvature |u| <= eps.
// Controllability threshold eps = 1 and bang-singular-bang (CGC) optimality for
// eps <= 1: Sigalotti and Chitour, SIAM J. Control Optim. 45(2):457-482, 2006
// (doi:10.1137/040619739). Optimal CGC and CCC paths for eps > 1 on H^2:
// Mittenhuber (1998) and Monroy-Perez (1998, doi:10.1023/A:1022842019374).

(function () {
  'use strict';

  const root = typeof window !== 'undefined' ? window : globalThis;
  const TWO_PI = 2 * Math.PI;
  const WORDS_CGC = ['LGL', 'RGR', 'LGR', 'RGL'];
  const WORDS_CCC = ['LRL', 'RLR'];

  const dotM = (a, b) => -a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

  function mul(A, B) {
    return [
      [
        A[0][0] * B[0][0] + A[0][1] * B[1][0] + A[0][2] * B[2][0],
        A[0][0] * B[0][1] + A[0][1] * B[1][1] + A[0][2] * B[2][1],
        A[0][0] * B[0][2] + A[0][1] * B[1][2] + A[0][2] * B[2][2],
      ],
      [
        A[1][0] * B[0][0] + A[1][1] * B[1][0] + A[1][2] * B[2][0],
        A[1][0] * B[0][1] + A[1][1] * B[1][1] + A[1][2] * B[2][1],
        A[1][0] * B[0][2] + A[1][1] * B[1][2] + A[1][2] * B[2][2],
      ],
      [
        A[2][0] * B[0][0] + A[2][1] * B[1][0] + A[2][2] * B[2][0],
        A[2][0] * B[0][1] + A[2][1] * B[1][1] + A[2][2] * B[2][1],
        A[2][0] * B[0][2] + A[2][1] * B[1][2] + A[2][2] * B[2][2],
      ],
    ];
  }

  function apply(A, v) {
    return [
      A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
      A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
      A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2],
    ];
  }

  function invM(F) {
    const J = [-1, 1, 1];
    return [0, 1, 2].map((i) => [0, 1, 2].map((j) => J[i] * F[j][i] * J[j]));
  }

  function diskToFrame(x, y, theta) {
    const r2 = x * x + y * y;
    const denom = 1 - r2;
    const X = [(1 + r2) / denom, (2 * x) / denom, (2 * y) / denom];
    const Ex = [(2 * x) / denom, (1 + x * x - y * y) / denom, (2 * x * y) / denom];
    const Ey = [(2 * y) / denom, (2 * x * y) / denom, (1 - x * x + y * y) / denom];
    const c = Math.cos(theta);
    const s = Math.sin(theta);
    const T = [c * Ex[0] + s * Ey[0], c * Ex[1] + s * Ey[1], c * Ex[2] + s * Ey[2]];
    const N = [-s * Ex[0] + c * Ey[0], -s * Ex[1] + c * Ey[1], -s * Ex[2] + c * Ey[2]];
    return [
      [X[0], T[0], N[0]],
      [X[1], T[1], N[1]],
      [X[2], T[2], N[2]],
    ];
  }

  function frameToDisk(F) {
    const X0 = F[0][0], X1 = F[1][0], X2 = F[2][0];
    const x = X1 / (1 + X0);
    const y = X2 / (1 + X0);
    const r2 = x * x + y * y;
    const denom = Math.max(1e-15, 1 - r2);
    const Ex = [(2 * x) / denom, (1 + x * x - y * y) / denom, (2 * x * y) / denom];
    const Ey = [(2 * y) / denom, (2 * x * y) / denom, (1 - x * x + y * y) / denom];
    const T = [F[0][1], F[1][1], F[2][1]];
    return { x, y, th: Math.atan2(dotM(T, Ey), dotM(T, Ex)) };
  }

  function hyperbolicDistance(F0, F1) {
    const X0 = [F0[0][0], F0[1][0], F0[2][0]];
    const X1 = [F1[0][0], F1[1][0], F1[2][0]];
    return Math.acosh(Math.max(1, -dotM(X0, X1)));
  }

  function expSeg(u, s) {
    const W = [[0, 1, 0], [1, 0, -u], [0, u, 0]];
    const W2 = [[1, 0, -u], [0, 1 - u * u, 0], [u, 0, -u * u]];
    const k = u * u - 1;
    let c1, c2;
    if (Math.abs(k) < 1e-10) {
      const s2 = s * s;
      c1 = s * (1 - (k * s2) / 6 + (k * k * s2 * s2) / 120);
      c2 = s2 * (0.5 - (k * s2) / 24 + (k * k * s2 * s2) / 720);
    } else if (k > 0) {
      const w = Math.sqrt(k);
      c1 = Math.sin(w * s) / w;
      c2 = (1 - Math.cos(w * s)) / k;
    } else {
      const a = Math.sqrt(-k);
      c1 = Math.sinh(a * s) / a;
      c2 = (Math.cosh(a * s) - 1) / (-k);
    }
    return [0, 1, 2].map((i) =>
      [0, 1, 2].map((j) => (i === j ? 1 : 0) + c1 * W[i][j] + c2 * W2[i][j])
    );
  }

  function solveTurnLen(u, v, w) {
    const p0 = v[0] - u * v[2], q0 = v[1];
    const p1 = w[0] - u * w[2], q1 = w[1];
    const k = u * u - 1;
    if (k > 1e-12) {
      const om = Math.sqrt(k);
      const y0 = om * q0, y1 = om * q1;
      if (p0 * p0 + y0 * y0 < 1e-24) return [0];
      let ang = ((Math.atan2(p0 * y1 - y0 * p1, p0 * p1 + y0 * y1) % TWO_PI) + TWO_PI) % TWO_PI;
      if (ang > TWO_PI - 1e-8) ang = 0;
      return [ang / om];
    }
    if (Math.abs(k) <= 1e-12) {
      if (Math.abs(p0) < 1e-12) return [0];
      const s = (q1 - q0) / p0;
      return s >= -1e-7 ? [Math.max(0, s)] : [];
    }
    const al = Math.sqrt(-k);
    const vp = p0 + al * q0, vm = p0 - al * q0;
    const wp = p1 + al * q1, wm = p1 - al * q1;
    let s;
    if (Math.abs(vp) >= Math.abs(vm) && Math.abs(vp) > 1e-12) {
      const ratio = wp / vp;
      if (ratio <= 0) return [];
      s = Math.log(ratio) / al;
    } else if (Math.abs(vm) > 1e-12) {
      const ratio = wm / vm;
      if (ratio <= 0) return [];
      s = -Math.log(ratio) / al;
    } else {
      return [0];
    }
    return s >= -1e-7 ? [Math.max(0, s)] : [];
  }

  function solveRemTurn(u, rem) {
    return solveTurnLen(u, [1, 0, 0], [rem[0][0], rem[1][0], rem[2][0]]);
  }

  function matchFrame(E, Rf, tol) {
    const R = mul(invM(E), Rf);
    const t = tol || 1e-5;
    for (let i = 0; i < 3; i++) {
      for (let j = 0; j < 3; j++) {
        if (Math.abs(R[i][j] - (i === j ? 1 : 0)) >= t) return false;
      }
    }
    return true;
  }

  function solveCGC(word, Rf, eps) {
    const u1 = word[0] === 'L' ? eps : -eps;
    const u3 = word[2] === 'L' ? eps : -eps;
    const a1 = [u1, 0, 1];
    const a3 = [u3, 0, 1];
    const target = apply(Rf, a3);
    const ch = (1 - dotM(a1, target)) / (u1 * u3);
    if (ch < 1 - 1e-9) return [];
    const s2 = Math.acosh(Math.max(1, ch));
    if (s2 < 1e-7 && word[0] === word[2]) {
      return solveRemTurn(u1, Rf)
        .filter((st) => matchFrame(expSeg(u1, st), Rf))
        .map((st) => [st, 0, 0]);
    }
    const M2 = expSeg(0, s2);
    const v = apply(M2, a3);
    const out = [];
    for (const s1 of solveTurnLen(u1, v, target)) {
      const M12 = mul(expSeg(u1, s1), M2);
      const rem = mul(invM(M12), Rf);
      for (const s3 of solveRemTurn(u3, rem)) {
        if (matchFrame(mul(M12, expSeg(u3, s3)), Rf)) out.push([s1, s2, s3]);
      }
    }
    return out;
  }

  function solveCCC(word, Rf, eps) {
    if (eps <= 1 + 1e-12) return [];
    const om = Math.sqrt(eps * eps - 1);
    const u1 = word[0] === 'L' ? eps : -eps;
    const u2 = -u1;
    const u3 = u1;
    const a1 = [u1, 0, 1];
    const target = apply(Rf, a1);
    const d = dotM(a1, target);
    const cm = 1 + (om * om * (om * om + d)) / (4 * eps * eps);
    if (Math.abs(cm) > 1 + 1e-9) return [];
    const phi = Math.acos(Math.max(-1, Math.min(1, cm)));
    const out = [];
    for (const m of [phi, -phi]) {
      let phi2 = ((m % TWO_PI) + TWO_PI) % TWO_PI;
      if (phi2 > TWO_PI - 1e-8) phi2 = 0;
      const s2 = phi2 / om;
      const M2 = expSeg(u2, s2);
      const v = apply(M2, a1);
      for (const s1 of solveTurnLen(u1, v, target)) {
        const M12 = mul(expSeg(u1, s1), M2);
        const rem = mul(invM(M12), Rf);
        for (const s3 of solveRemTurn(u3, rem)) {
          if (matchFrame(mul(M12, expSeg(u3, s3)), Rf)) out.push([s1, s2, s3]);
        }
      }
    }
    return out;
  }

  function inSpatialReachable(F0, F1, eps) {
    if (eps > 1 + 1e-12) return true;
    const Rf = mul(invM(F0), F1);
    const X = [Rf[0][0], Rf[1][0], Rf[2][0]];
    if (X[1] < -1e-9) return false;
    return dotM(X, [eps, 0, 1]) <= -eps + 1e-9 && dotM(X, [eps, 0, -1]) <= -eps + 1e-9;
  }

  function candidates(F0, F1, eps) {
    const Rf = mul(invM(F0), F1);
    const out = [];
    for (const word of WORDS_CGC) {
      let best = null;
      for (const lengths of solveCGC(word, Rf, eps)) {
        const cost = lengths[0] + lengths[1] + lengths[2];
        if (!best || cost < best.cost) best = { word, lengths, cost };
      }
      if (best) out.push(best);
    }
    if (eps > 1 + 1e-12) {
      for (const word of WORDS_CCC) {
        let best = null;
        for (const lengths of solveCCC(word, Rf, eps)) {
          const cost = lengths[0] + lengths[1] + lengths[2];
          if (!best || cost < best.cost) best = { word, lengths, cost };
        }
        if (best) out.push(best);
      }
    }
    return out.sort((a, b) => a.cost - b.cost);
  }

  function along(F0, word, lengths, eps, dist) {
    const uMap = { L: eps, R: -eps, G: 0 };
    let F = F0;
    let rem = Math.max(0, dist);
    for (let i = 0; i < word.length; i++) {
      const step = Math.min(lengths[i], rem);
      if (step > 0) F = mul(F, expSeg(uMap[word[i]], step));
      rem -= step;
      if (rem <= 0) break;
    }
    return F;
  }

  function sample(F0, word, lengths, eps, step) {
    const uMap = { L: eps, R: -eps, G: 0 };
    const ds = step || 0.03;
    let F = F0;
    const pts = [{ x: F[1][0] / (1 + F[0][0]), y: F[2][0] / (1 + F[0][0]) }];
    for (let i = 0; i < word.length; i++) {
      const segLen = lengths[i];
      if (segLen <= 0) continue;
      const n = Math.max(1, Math.ceil(segLen / ds));
      const D = expSeg(uMap[word[i]], segLen / n);
      for (let k = 0; k < n; k++) {
        F = mul(F, D);
        pts.push({ x: F[1][0] / (1 + F[0][0]), y: F[2][0] / (1 + F[0][0]) });
      }
    }
    return pts;
  }

  function idealEndpoints(F0, eps) {
    const al = Math.sqrt(Math.max(0, 1 - eps * eps));
    const zp = apply(F0, [1, al, eps]);
    const zm = apply(F0, [1, al, -eps]);
    return [
      { x: zp[1] / zp[0], y: zp[2] / zp[0] },
      { x: zm[1] / zm[0], y: zm[2] / zm[0] },
    ];
  }

  function turningCurve(F0, u, nPts) {
    const n = nPts || 80;
    const k = u * u - 1;
    const pts = [];
    if (k > 1e-12) {
      const period = TWO_PI / Math.sqrt(k);
      for (let i = 0; i <= n; i++) {
        const F = mul(F0, expSeg(u, (period * i) / n));
        pts.push({ x: F[1][0] / (1 + F[0][0]), y: F[2][0] / (1 + F[0][0]) });
      }
      return pts;
    }
    // Non-compact horocycle or hypercycle: sample forward to ideal boundary.
    const maxS = Math.abs(k) < 1e-12 ? 32 : 9 / Math.sqrt(-k);
    for (let i = 0; i <= n; i++) {
      const t = i / n;
      const s = maxS * t * t;
      const F = mul(F0, expSeg(u, s));
      pts.push({ x: F[1][0] / (1 + F[0][0]), y: F[2][0] / (1 + F[0][0]) });
    }
    const al = Math.sqrt(Math.max(0, 1 - u * u));
    const z = apply(F0, [1, al, u]);
    pts.push({ x: z[1] / z[0], y: z[2] / z[0] });
    return pts;
  }

  function spatialWedge(F0, eps, nPts) {
    const arcL = turningCurve(F0, eps, nPts || 72);
    const arcR = turningCurve(F0, -eps, nPts || 72);
    const zp = arcL[arcL.length - 1];
    const zm = arcR[arcR.length - 1];
    // Walk clockwise along unit circle from zp to zm across the forward ideal point F0*(1,1,0).
    const zf = apply(F0, [1, 1, 0]);
    const af = Math.atan2(zf[2], zf[1]);
    let ap = Math.atan2(zp.y, zp.x);
    let am = Math.atan2(zm.y, zm.x);
    // Express ap and am relative to af in (-pi, pi]
    const rel = (a) => {
      let d = ((a - af + Math.PI) % TWO_PI + TWO_PI) % TWO_PI - Math.PI;
      return d;
    };
    const rp = rel(ap);
    const rm = rel(am);
    const bdry = [];
    const steps = 40;
    for (let i = 1; i < steps; i++) {
      const a = af + rp + ((rm - rp) * i) / steps;
      bdry.push({ x: Math.cos(a), y: Math.sin(a) });
    }
    return { arcL, arcR, polygon: arcL.concat(bdry, arcR.slice().reverse()) };
  }

  // For eps <= 1 and a spatially reachable goal point (x1, y1), estimate the
  // interval [lo, hi] of reachable arrival headings at (x1, y1).
  function reachableHeadingInterval(F0, x1, y1, eps) {
    if (eps > 1 + 1e-12) return null;
    const Ftest = diskToFrame(x1, y1, 0);
    if (!inSpatialReachable(F0, Ftest, eps)) return null;
    const isReach = (th) => candidates(F0, diskToFrame(x1, y1, th), eps).length > 0;
    const N = 72;
    const flags = [];
    let any = false;
    for (let i = 0; i < N; i++) {
      const ok = isReach((TWO_PI * i) / N);
      flags.push(ok);
      if (ok) any = true;
    }
    if (!any) return null;
    if (flags.every(Boolean)) return { lo: 0, hi: TWO_PI };
    // Find the start (false -> true) and end (true -> false) transitions.
    let iStart = -1, iEnd = -1;
    for (let i = 0; i < N; i++) {
      const prev = flags[(i + N - 1) % N];
      if (!prev && flags[i]) iStart = i;
      if (prev && !flags[i]) iEnd = i;
    }
    if (iStart < 0 || iEnd < 0) return null;
    const bisectEdge = (a, b, aReach) => {
      let lo = a, hi = b;
      for (let k = 0; k < 22; k++) {
        const mid = 0.5 * (lo + hi);
        if (isReach(mid) === aReach) lo = mid;
        else hi = mid;
      }
      return 0.5 * (lo + hi);
    };
    const lo = bisectEdge((TWO_PI * (iStart - 1)) / N, (TWO_PI * iStart) / N, false);
    let hi = bisectEdge((TWO_PI * (iEnd - 1)) / N, (TWO_PI * iEnd) / N, true);
    while (hi < lo) hi += TWO_PI;
    return { lo, hi };
  }

  root.HyperbolicDubins = {
    WORDS_CGC,
    WORDS_CCC,
    dotM,
    mul,
    apply,
    invM,
    diskToFrame,
    frameToDisk,
    hyperbolicDistance,
    expSeg,
    inSpatialReachable,
    candidates,
    along,
    sample,
    idealEndpoints,
    turningCurve,
    spatialWedge,
    reachableHeadingInterval,
  };
})();
