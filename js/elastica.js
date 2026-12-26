// Clean-room JavaScript implementation of the Euler-Mumford elastica
// Fast-Marching method from J.-M. Mirebeau, "Fast Marching methods for
// Curvature Penalized Shortest Paths," Journal of Mathematical Imaging and
// Vision, vol. 60, no. 6, pp. 784-815, 2018.

const Elastica = (() => {
  const TWO_PI = 2 * Math.PI;
  const HALF = 6;

  function wrapAngle(a) {
    let r = a % TWO_PI;
    if (r < 0) r += TWO_PI;
    return r;
  }

  function angleDiff(a, b) {
    let d = (a - b + Math.PI) % TWO_PI;
    if (d < 0) d += TWO_PI;
    return d - Math.PI;
  }

  // Gauss-Legendre quadrature on [-1, 1] mapped by t = sin(phi) to [-pi/2, pi/2]
  // with cosine weight: int_{-pi/2}^{pi/2} f(phi) cos(phi) dphi = int_{-1}^{1} f(asin(t)) dt.
  function cosineQuadrature(K) {
    const phis = new Float64Array(K);
    const alphas = new Float64Array(K);
    for (let i = 1; i <= K; i++) {
      let x = Math.cos(Math.PI * (i - 0.25) / (K + 0.5));
      let dp = 1;
      for (let it = 0; it < 40; it++) {
        let p0 = 1, p1 = x;
        for (let n = 2; n <= K; n++) {
          const p2 = ((2 * n - 1) * x * p1 - (n - 1) * p0) / n;
          p0 = p1;
          p1 = p2;
        }
        dp = K * (x * p1 - p0) / (x * x - 1);
        const dx = -p1 / dp;
        x += dx;
        if (Math.abs(dx) < 1e-15) break;
      }
      phis[i - 1] = Math.asin(Math.max(-1, Math.min(1, x)));
      alphas[i - 1] = 2 / ((1 - x * x) * dp * dp);
    }
    return { phis, alphas };
  }

  // 3D Selling's algorithm (Voronoi's first reduction, Mirebeau Section 4.1).
  // Decomposes a symmetric positive definite 3x3 matrix M = [m00, m01, m02, m11, m12, m22]
  // as M = sum_{m} lam_m * (v_m x v_m^T) with lam_m >= 0 and integer vectors v_m in Z^3.
  const PAIRS = [
    [0, 1, 2, 3], [0, 2, 1, 3], [0, 3, 1, 2],
    [1, 2, 0, 3], [1, 3, 0, 2], [2, 3, 0, 1]
  ];

  function quadDot(M, a, b) {
    const bx = M[0] * b[0] + M[1] * b[1] + M[2] * b[2];
    const by = M[1] * b[0] + M[3] * b[1] + M[4] * b[2];
    const bz = M[2] * b[0] + M[4] * b[1] + M[5] * b[2];
    return a[0] * bx + a[1] * by + a[2] * bz;
  }

  function selling3D(M) {
    // Canonical superbase of Z^3: e0 + e1 + e2 + e3 = 0, |det| = 1.
    const e = [[-1, -1, -1], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
    for (let it = 0; it < 300; it++) {
      let bestVal = 1e-13;
      let bestPair = -1;
      for (let p = 0; p < 6; p++) {
        const pair = PAIRS[p];
        const v = quadDot(M, e[pair[0]], e[pair[1]]);
        if (v > bestVal) {
          bestVal = v;
          bestPair = p;
        }
      }
      if (bestPair < 0) break;
      const [i, , k, l] = PAIRS[bestPair];
      const ei0 = e[i][0], ei1 = e[i][1], ei2 = e[i][2];
      e[i][0] = -ei0; e[i][1] = -ei1; e[i][2] = -ei2;
      e[k][0] += ei0; e[k][1] += ei1; e[k][2] += ei2;
      e[l][0] += ei0; e[l][1] += ei1; e[l][2] += ei2;
    }

    const out = [];
    for (let p = 0; p < 6; p++) {
      const [i, j, k, l] = PAIRS[p];
      const lam = -quadDot(M, e[i], e[j]);
      if (lam > 1e-14) {
        const ek = e[k], el = e[l];
        const vx = ek[1] * el[2] - ek[2] * el[1];
        const vy = ek[2] * el[0] - ek[0] * el[2];
        const vz = ek[0] * el[1] - ek[1] * el[0];
        out.push({ lam, vx, vy, vz });
      }
    }
    return out;
  }

  // Build forward and reverse sparse stencils for each angular slice ith in [0, Nth).
  // Uses Mirebeau's integral Euler-Mumford Hamiltonian (Proposition 2.9) and
  // Selling decomposition in the intrinsic elastica metric scaled to the grid.
  function buildStencils(Nth, hx, xi, eps = 0.1, K = 5, th0 = 0) {
    const hth = TWO_PI / Nth;
    const { phis, alphas } = cosineQuadrature(K);
    const gx = 1 / (hx * hx);
    const gt = 1 / (xi * hth * xi * hth);
    const e2 = eps * eps;
    const oneMinusE2 = 1 - e2;

    const fwd = new Array(Nth);
    const revMaps = Array.from({ length: Nth }, () => new Map());

    for (let ith = 0; ith < Nth; ith++) {
      const th = th0 + ith * hth;
      const ct = Math.cos(th), st = Math.sin(th);
      const acc = new Map();

      for (let q = 0; q < K; q++) {
        const cp = Math.cos(phis[q]), sp = Math.sin(phis[q]);
        const u0 = ct * cp / hx;
        const u1 = st * cp / hx;
        const u2 = sp / (xi * hth);
        const M = [
          oneMinusE2 * u0 * u0 + e2 * gx,
          oneMinusE2 * u0 * u1,
          oneMinusE2 * u0 * u2,
          oneMinusE2 * u1 * u1 + e2 * gx,
          oneMinusE2 * u1 * u2,
          oneMinusE2 * u2 * u2 + e2 * gt
        ];
        // Orientation vector S * D_xi * v_hat for Proposition 4.14 sign choice.
        const ox = hx * ct * cp;
        const oy = hx * st * cp;
        const oz = xi * hth * sp;
        const terms = selling3D(M);
        const scale = 0.75 * alphas[q];

        for (let t = 0; t < terms.length; t++) {
          let { lam, vx, vy, vz } = terms[t];
          if (vx * ox + vy * oy + vz * oz < 0) {
            vx = -vx; vy = -vy; vz = -vz;
          }
          const w = scale * lam;
          if (w <= 1e-14) continue;
          const key = (vx + 64) | ((vy + 64) << 8) | ((vz + 64) << 16);
          const prev = acc.get(key);
          if (prev) prev.w += w;
          else acc.set(key, { vx, vy, vz, w });
        }
      }

      const n = acc.size;
      const ex = new Int8Array(n);
      const ey = new Int8Array(n);
      const eth = new Int8Array(n);
      const w = new Float64Array(n);
      let idx = 0;
      for (const entry of acc.values()) {
        ex[idx] = entry.vx;
        ey[idx] = entry.vy;
        eth[idx] = entry.vz;
        w[idx] = entry.w;
        idx++;
        const jth = ((ith - entry.vz) % Nth + Nth) % Nth;
        const rkey = (entry.vx + 64) | ((entry.vy + 64) << 8) | ((entry.vz + 64) << 16);
        if (!revMaps[jth].has(rkey)) {
          revMaps[jth].set(rkey, [entry.vx, entry.vy, entry.vz]);
        }
      }
      fwd[ith] = { n, ex, ey, eth, w };
    }

    const rev = new Array(Nth);
    for (let jth = 0; jth < Nth; jth++) {
      const m = revMaps[jth].size;
      const ex = new Int8Array(m);
      const ey = new Int8Array(m);
      const eth = new Int8Array(m);
      let idx = 0;
      for (const entry of revMaps[jth].values()) {
        ex[idx] = entry[0];
        ey[idx] = entry[1];
        eth[idx] = entry[2];
        idx++;
      }
      rev[jth] = { n: m, ex, ey, eth };
    }

    return { fwd, rev, hth };
  }

  // Binary min-heap for Fast Marching (indices + keys in flat typed arrays).
  function createMinHeap(initialCap) {
    let cap = initialCap;
    let keys = new Float64Array(cap);
    let ids = new Int32Array(cap);
    let size = 0;

    function grow() {
      cap *= 2;
      const nk = new Float64Array(cap);
      const ni = new Int32Array(cap);
      nk.set(keys);
      ni.set(ids);
      keys = nk;
      ids = ni;
    }

    function push(key, id) {
      if (size >= cap) grow();
      let i = size++;
      while (i > 0) {
        const p = (i - 1) >> 1;
        if (keys[p] <= key) break;
        keys[i] = keys[p];
        ids[i] = ids[p];
        i = p;
      }
      keys[i] = key;
      ids[i] = id;
    }

    function popId() {
      const top = ids[0];
      size--;
      if (size > 0) {
        const k = keys[size];
        const id = ids[size];
        let i = 0;
        const half = size >> 1;
        while (i < half) {
          let c = (i << 1) + 1;
          const r = c + 1;
          if (r < size && keys[r] < keys[c]) c = r;
          if (k <= keys[c]) break;
          keys[i] = keys[c];
          ids[i] = ids[c];
          i = c;
        }
        keys[i] = k;
        ids[i] = id;
      }
      return top;
    }

    return { push, popId, size: () => size };
  }

  // Exact solution to sum_{r=0}^{m-1} w[r] * max(0, u - vals[r])^2 = alpha2.
  // Uses insertion sort (m is small, typically <= 24) and shifted coordinates
  // to avoid numerical cancellation.
  const tmpVals = new Float64Array(64);
  const tmpWs = new Float64Array(64);

  function solveLocalQuadratic(m, alpha2) {
    if (m === 0) return Infinity;
    for (let i = 1; i < m; i++) {
      const v = tmpVals[i], w = tmpWs[i];
      let j = i - 1;
      while (j >= 0 && tmpVals[j] > v) {
        tmpVals[j + 1] = tmpVals[j];
        tmpWs[j + 1] = tmpWs[j];
        j--;
      }
      tmpVals[j + 1] = v;
      tmpWs[j + 1] = w;
    }
    const u0 = tmpVals[0];
    let sw = tmpWs[0];
    let swd = 0;
    let swd2 = 0;
    let t = Math.sqrt(alpha2 / sw);
    for (let i = 1; i < m; i++) {
      const d = tmpVals[i] - u0;
      if (d >= t) break;
      const w = tmpWs[i];
      sw += w;
      swd += w * d;
      swd2 += w * d * d;
      let disc = swd * swd - sw * (swd2 - alpha2);
      if (disc < 0) disc = 0;
      t = (swd + Math.sqrt(disc)) / sw;
    }
    return u0 + t;
  }

  function pointInRect(x, y, obs, pad = 0) {
    for (let i = 0; i < obs.length; i++) {
      const r = obs[i];
      if (x >= r.x0 - pad && x <= r.x1 + pad && y >= r.y0 - pad && y <= r.y1 + pad) {
        return true;
      }
    }
    return false;
  }

  // Cache stencils keyed by (Nth, hx, xi, eps, K, th0).
  const stencilCache = new Map();
  function getStencils(Nth, hx, xi, eps, K, th0) {
    const key = `${Nth}|${hx.toFixed(6)}|${xi.toFixed(4)}|${eps}|${K}|${th0.toFixed(5)}`;
    let entry = stencilCache.get(key);
    if (!entry) {
      if (stencilCache.size > 16) stencilCache.clear();
      entry = buildStencils(Nth, hx, xi, eps, K, th0);
      stencilCache.set(key, entry);
    }
    return entry;
  }

  function segmentBlocked(blocked, Nxy, x0, y0, dx, dy) {
    // Check intermediate cells along the stencil step (x0, y0) -> (x0 - dx, y0 - dy)
    // so wide stencils cannot tunnel across thin walls or clip obstacle corners.
    const steps = Math.max(Math.abs(dx), Math.abs(dy)) * 2;
    if (steps <= 2) return false;
    for (let s = 1; s < steps; s++) {
      const ix = Math.round(x0 - (dx * s) / steps);
      const iy = Math.round(y0 - (dy * s) / steps);
      if (blocked[iy * Nxy + ix]) return true;
    }
    return false;
  }

  // Solve the generalized eikonal PDE on [-half, half]^2 x S^1 from a seed pose `start`.
  // opts: { start: {x, y, th}, xi, Nxy, Nth, half, obstacles, eps, K, order }
  function solveField(opts) {
    const t0 = performance.now();
    const half = opts.half ?? HALF;
    const Nxy = opts.Nxy ?? 45;
    const Nth = opts.Nth ?? 36;
    const xi = opts.xi ?? 1.2;
    const eps = opts.eps ?? 0.1;
    const K = opts.K ?? 5;
    const order = opts.order ?? 2;
    const obstacles = opts.obstacles ?? [];
    const start = opts.start;

    const hx = (2 * half) / (Nxy - 1);
    const th0 = wrapAngle(start.th);
    const { fwd, rev, hth } = getStencils(Nth, hx, xi, eps, K, th0);

    // Shift grid origin by at most +-0.5 cell so `start` lies on an exact grid node.
    const sx = Math.max(0, Math.min(Nxy - 1, Math.round((start.x + half) / hx)));
    const sy = Math.max(0, Math.min(Nxy - 1, Math.round((start.y + half) / hx)));
    const xmin = start.x - sx * hx;
    const ymin = start.y - sy * hx;
    const sth = 0; // Grid angle slice ith corresponds to th0 + ith * hth.

    const N = Nxy * Nxy * Nth;
    const U = new Float64Array(N);
    U.fill(Infinity);
    const state = new Uint8Array(N); // 0=far, 1=trial, 2=accepted

    // Spatial obstacle mask (same for all orientations), padded slightly so
    // wide stencils and continuous backtracking stay clear of obstacle edges.
    const hasObs = obstacles.length > 0;
    const blocked = new Uint8Array(Nxy * Nxy);
    if (hasObs) {
      const pad = 0.35 * hx;
      for (let iy = 0; iy < Nxy; iy++) {
        const y = ymin + iy * hx;
        for (let ix = 0; ix < Nxy; ix++) {
          const x = xmin + ix * hx;
          if (pointInRect(x, y, obstacles, pad)) {
            blocked[iy * Nxy + ix] = 1;
          }
        }
      }
      // Ensure the start cell itself is never blocked.
      blocked[sy * Nxy + sx] = 0;
    }

    const sId = (sy * Nxy + sx) * Nth + sth;
    U[sId] = 0;
    state[sId] = 1;
    const heap = createMinHeap(Math.min(N, 16384));
    heap.push(0, sId);

    const strideY = Nxy * Nth;

    // Fast-Marching main loop (causal single-pass dynamic programming).
    while (heap.size() > 0) {
      const cur = heap.popId();
      if (state[cur] === 2) continue;
      state[cur] = 2;

      const ith = cur % Nth;
      const xy = (cur - ith) / Nth;
      const ix = xy % Nxy;
      const iy = (xy - ix) / Nxy;

      const r = rev[ith];
      const rex = r.ex, rey = r.ey, reth = r.eth, rn = r.n;

      for (let a = 0; a < rn; a++) {
        const nx = ix + rex[a];
        const ny = iy + rey[a];
        if (nx < 0 || nx >= Nxy || ny < 0 || ny >= Nxy) continue;
        if (blocked[ny * Nxy + nx]) continue;

        let nth = ith + reth[a];
        while (nth < 0) nth += Nth;
        while (nth >= Nth) nth -= Nth;

        const nid = ny * strideY + nx * Nth + nth;
        if (state[nid] === 2) continue;

        // Evaluate forward stencil at (nx, ny, nth) using only Accepted neighbors.
        const f = fwd[nth];
        const fex = f.ex, fey = f.ey, feth = f.eth, fw = f.w, fn = f.n;
        let m = 0;

        for (let b = 0; b < fn; b++) {
          const dx = fex[b], dy = fey[b], dt = feth[b];
          const qx = nx - dx;
          const qy = ny - dy;
          if (qx < 0 || qx >= Nxy || qy < 0 || qy >= Nxy) continue;
          if (hasObs && (blocked[qy * Nxy + qx] || segmentBlocked(blocked, Nxy, nx, ny, dx, dy))) continue;
          let qth = nth - dt;
          while (qth < 0) qth += Nth;
          while (qth >= Nth) qth -= Nth;

          const qid = qy * strideY + qx * Nth + qth;
          if (state[qid] !== 2) continue;
          const u1 = U[qid];

          if (order === 2) {
            const qx2 = nx - 2 * dx;
            const qy2 = ny - 2 * dy;
            if (qx2 >= 0 && qx2 < Nxy && qy2 >= 0 && qy2 < Nxy &&
                (!hasObs || (!blocked[qy2 * Nxy + qx2] && !segmentBlocked(blocked, Nxy, qx, qy, dx, dy)))) {
              let qth2 = nth - 2 * dt;
              while (qth2 < 0) qth2 += Nth;
              while (qth2 >= Nth) qth2 -= Nth;
              const qid2 = qy2 * strideY + qx2 * Nth + qth2;
              if (state[qid2] === 2 && U[qid2] <= u1) {
                tmpVals[m] = (4 * u1 - U[qid2]) / 3;
                tmpWs[m] = fw[b] * 2.25;
                m++;
                continue;
              }
            }
          }
          tmpVals[m] = u1;
          tmpWs[m] = fw[b];
          m++;
        }

        const uNew = solveLocalQuadratic(m, 1.0);
        if (uNew < U[nid]) {
          U[nid] = uNew;
          state[nid] = 1;
          heap.push(uNew, nid);
        }
      }
    }

    const solveTimeMs = performance.now() - t0;

    return {
      U, blocked, fwd, Nxy, Nth, xmin, ymin, hx, hth, th0, xi, eps, K, order,
      sx, sy, sth, sId, start: { x: start.x, y: start.y, th: start.th },
      obstacles, solveTimeMs
    };
  }

  // Evaluate PDE value U at an arbitrary pose (x, y, th) using jump-safe interpolation.
  function valueAt(field, x, y, th) {
    const { U, Nxy, Nth, xmin, ymin, hx, hth, th0, xi } = field;
    const fx = (x - xmin) / hx;
    const fy = (y - ymin) / hx;
    const ft = wrapAngle(th - th0) / hth;
    const ix = Math.max(0, Math.min(Nxy - 2, Math.floor(fx)));
    const iy = Math.max(0, Math.min(Nxy - 2, Math.floor(fy)));
    const it = ((Math.floor(ft) % Nth) + Nth) % Nth;
    const tx = Math.max(0, Math.min(1, fx - ix));
    const ty = Math.max(0, Math.min(1, fy - iy));
    const tt = ft - Math.floor(ft);

    let uMin = Infinity;
    const cVals = new Float64Array(8);
    const cWs = new Float64Array(8);
    let k = 0;
    for (let dx = 0; dx <= 1; dx++) {
      const wx = dx ? tx : 1 - tx;
      for (let dy = 0; dy <= 1; dy++) {
        const wy = dy ? ty : 1 - ty;
        for (let dt = 0; dt <= 1; dt++) {
          const wt = dt ? tt : 1 - tt;
          const id = ((iy + dy) * Nxy + (ix + dx)) * Nth + ((it + dt) % Nth);
          const v = U[id];
          cVals[k] = v;
          cWs[k] = wx * wy * wt;
          if (v < uMin) uMin = v;
          k++;
        }
      }
    }
    if (!Number.isFinite(uMin)) return Infinity;
    const tol = 2.0 * (hx + xi * hth);
    let sum = 0, wSum = 0;
    for (let i = 0; i < 8; i++) {
      if (Number.isFinite(cVals[i]) && cVals[i] <= uMin + tol) {
        sum += cWs[i] * cVals[i];
        wSum += cWs[i];
      }
    }
    return wSum > 1e-12 ? sum / wSum : uMin;
  }

  // Minimum value over all orientations at each spatial node (for level-set display).
  function minValueGrid(field) {
    const { U, Nxy, Nth, blocked } = field;
    const out = new Float64Array(Nxy * Nxy);
    let maxFinite = 0;
    for (let xy = 0; xy < Nxy * Nxy; xy++) {
      if (blocked[xy]) {
        out[xy] = Infinity;
        continue;
      }
      let m = Infinity;
      const base = xy * Nth;
      for (let ith = 0; ith < Nth; ith++) {
        const v = U[base + ith];
        if (v < m) m = v;
      }
      out[xy] = m;
      if (Number.isFinite(m) && m > maxFinite) maxFinite = m;
    }
    return { values: out, maxFinite };
  }

  // Upwind geodesic backtracking from goal to start (Mirebeau Section 5.1).
  // Integrates d(gamma)/dt = -dH(du(gamma)) with Heun's 2nd-order method
  // and discontinuity-safe cell interpolation around the seed and cut loci.
  function extractPath(field, goal) {
    const { U, blocked, fwd, Nxy, Nth, xmin, ymin, hx, hth, th0, xi, sId, start, obstacles } = field;
    const strideY = Nxy * Nth;

    if (pointInRect(goal.x, goal.y, obstacles, 0)) {
      return { reachable: false, points: [], cost: Infinity, length: Infinity, bending: Infinity, maxKappa: 0, pdeValue: Infinity };
    }
    const pdeValue = valueAt(field, goal.x, goal.y, goal.th);
    if (!Number.isFinite(pdeValue)) {
      return { reachable: false, points: [], cost: Infinity, length: Infinity, bending: Infinity, maxKappa: 0, pdeValue: Infinity };
    }

    const hasObs = obstacles.length > 0;

    function nodeFlow(ix, iy, ith, out) {
      const nid = iy * strideY + ix * Nth + ith;
      const uc = U[nid];
      if (!Number.isFinite(uc) || nid === sId) {
        out[0] = 0; out[1] = 0; out[2] = 0;
        return false;
      }
      const f = fwd[ith];
      const fex = f.ex, fey = f.ey, feth = f.eth, fw = f.w, fn = f.n;
      let vx = 0, vy = 0, vt = 0;
      for (let b = 0; b < fn; b++) {
        const dx = fex[b], dy = fey[b], dt = feth[b];
        const qx = ix - dx;
        const qy = iy - dy;
        if (qx < 0 || qx >= Nxy || qy < 0 || qy >= Nxy) continue;
        if (hasObs && (blocked[qy * Nxy + qx] || segmentBlocked(blocked, Nxy, ix, iy, dx, dy))) continue;
        let qth = ith - dt;
        while (qth < 0) qth += Nth;
        while (qth >= Nth) qth -= Nth;
        const du = uc - U[qy * strideY + qx * Nth + qth];
        if (du > 0) {
          const c = fw[b] * du;
          vx += c * dx * hx;
          vy += c * dy * hx;
          vt += c * dt * hth;
        }
      }
      out[0] = vx; out[1] = vy; out[2] = vt;
      return vx !== 0 || vy !== 0 || vt !== 0;
    }

    const tmpFlow = new Float64Array(3);
    const jumpTol = 2.0 * (hx + xi * hth);

    function cellFlow(x, y, th, uCap, out) {
      const fx = (x - xmin) / hx;
      const fy = (y - ymin) / hx;
      const ft = wrapAngle(th - th0) / hth;
      const ix = Math.max(0, Math.min(Nxy - 2, Math.floor(fx)));
      const iy = Math.max(0, Math.min(Nxy - 2, Math.floor(fy)));
      const it = ((Math.floor(ft) % Nth) + Nth) % Nth;
      const tx = Math.max(0, Math.min(1, fx - ix));
      const ty = Math.max(0, Math.min(1, fy - iy));
      const tt = ft - Math.floor(ft);

      let uMin = Infinity;
      let hasSeed = false;
      const cX = new Int32Array(8), cY = new Int32Array(8), cT = new Int32Array(8);
      const cU = new Float64Array(8), cW = new Float64Array(8);
      let count = 0;

      for (let dx = 0; dx <= 1; dx++) {
        const wx = dx ? tx : 1 - tx;
        const cx = ix + dx;
        for (let dy = 0; dy <= 1; dy++) {
          const wy = dy ? ty : 1 - ty;
          const cy = iy + dy;
          if (blocked[cy * Nxy + cx]) continue;
          for (let dt = 0; dt <= 1; dt++) {
            const wt = dt ? tt : 1 - tt;
            const ct = (it + dt) % Nth;
            const cid = cy * strideY + cx * Nth + ct;
            if (cid === sId) hasSeed = true;
            const uc = U[cid];
            if (Number.isFinite(uc)) {
              if (uc < uMin) uMin = uc;
              cX[count] = cx; cY[count] = cy; cT[count] = ct;
              cU[count] = uc; cW[count] = wx * wy * wt;
              count++;
            }
          }
        }
      }

      const thresh = Math.min(uMin + jumpTol, uCap + jumpTol);
      let vx = 0, vy = 0, vt = 0, wSum = 0, uSum = 0;
      for (let i = 0; i < count; i++) {
        if (cU[i] <= thresh && nodeFlow(cX[i], cY[i], cT[i], tmpFlow)) {
          const w = cW[i];
          vx += w * tmpFlow[0];
          vy += w * tmpFlow[1];
          vt += w * tmpFlow[2];
          wSum += w;
          uSum += w * cU[i];
        }
      }

      if (wSum > 1e-12) {
        out[0] = vx / wSum;
        out[1] = vy / wSum;
        out[2] = vt / wSum;
        return { ok: true, u: uSum / wSum, hasSeed };
      }

      // Fallback: choose the lowest-U non-seed corner in the cell.
      let bestU = Infinity;
      let bestIdx = -1;
      for (let i = 0; i < count; i++) {
        if (cU[i] < bestU && nodeFlow(cX[i], cY[i], cT[i], tmpFlow)) {
          bestU = cU[i];
          bestIdx = i;
        }
      }
      if (bestIdx >= 0) {
        nodeFlow(cX[bestIdx], cY[bestIdx], cT[bestIdx], out);
        return { ok: true, u: bestU, hasSeed };
      }
      out[0] = 0; out[1] = 0; out[2] = 0;
      return { ok: false, u: uMin, hasSeed };
    }

    let x = goal.x, y = goal.y, th = goal.th;
    const raw = [{ x, y, th }];
    const maxStep = 0.22 * hx;
    const v1 = new Float64Array(3), v2 = new Float64Array(3);
    let uCur = pdeValue;
    let reached = false;

    for (let step = 0; step < 3000; step++) {
      const dPos = Math.hypot(x - start.x, y - start.y);
      const dTh = Math.abs(angleDiff(th, start.th));
      const r1 = cellFlow(x, y, th, uCur, v1);
      if (r1.u < uCur) uCur = r1.u;

      if ((r1.hasSeed && dPos < 1.15 * hx && dTh < 1.5 * hth) ||
          (dPos < 0.55 * hx && dTh < 1.1 * hth && r1.u < 3.0 * (hx + xi * hth))) {
        reached = true;
        break;
      }
      if (!r1.ok) break;

      const spd1 = Math.hypot(v1[0], v1[1], xi * v1[2]);
      if (spd1 < 1e-12) break;
      const h = Math.min(maxStep, 0.45 * (dPos + xi * dTh) + 0.04 * hx) / spd1;

      const x1 = x - h * v1[0];
      const y1 = y - h * v1[1];
      const th1 = th - h * v1[2];
      const r2 = cellFlow(x1, y1, th1, uCur, v2);
      const spd2 = Math.hypot(v2[0], v2[1], xi * v2[2]);

      let nx, ny, nth;
      if (!r2.ok || spd2 < 1e-12) {
        nx = x1; ny = y1; nth = th1;
      } else {
        nx = x - 0.5 * h * (v1[0] + v2[0]);
        ny = y - 0.5 * h * (v1[1] + v2[1]);
        nth = th - 0.5 * h * (v1[2] + v2[2]);
      }

      // Clamp to grid domain bounds.
      nx = Math.max(xmin, Math.min(xmin + (Nxy - 1) * hx, nx));
      ny = Math.max(ymin, Math.min(ymin + (Nxy - 1) * hx, ny));

      // Keep continuous backtracking cleanly outside obstacle faces when rounding sharp corners.
      if (hasObs) {
        const margin = 0.04 * hx;
        for (let oi = 0; oi < obstacles.length; oi++) {
          const r = obstacles[oi];
          if (nx > r.x0 - margin && nx < r.x1 + margin && ny > r.y0 - margin && ny < r.y1 + margin) {
            const dL = Math.abs(nx - (r.x0 - margin));
            const dR = Math.abs((r.x1 + margin) - nx);
            const dB = Math.abs(ny - (r.y0 - margin));
            const dT = Math.abs((r.y1 + margin) - ny);
            const m = Math.min(dL, dR, dB, dT);
            if (m === dL) nx = r.x0 - margin;
            else if (m === dR) nx = r.x1 + margin;
            else if (m === dB) ny = r.y0 - margin;
            else ny = r.y1 + margin;
          }
        }
      }

      if (Math.hypot(nx - x, ny - y, xi * (nth - th)) < 1e-9) break;
      x = nx; y = ny; th = nth;
      raw.push({ x, y, th });
    }

    // Finish cleanly at the exact start pose without introducing sub-cell kinks.
    if (reached) {
      const last = raw[raw.length - 1];
      const gap = Math.hypot(last.x - start.x, last.y - start.y);
      if (gap > 1e-4) {
        // Linearly interpolate position and heading over the single sub-cell gap
        // (<= ~1 grid cell) so curvature stays smooth into the seed node.
        const subN = Math.max(2, Math.ceil(gap / (0.22 * hx)));
        const dth = angleDiff(start.th, last.th);
        for (let i = 1; i <= subN; i++) {
          const t = i / subN;
          raw.push({
            x: last.x + t * (start.x - last.x),
            y: last.y + t * (start.y - last.y),
            th: last.th + t * dth
          });
        }
      } else {
        raw[raw.length - 1] = { x: start.x, y: start.y, th: start.th };
      }
    }

    raw.reverse();

    // Compute arc length, signed curvature profile, bending energy, and total elastica cost.
    const points = [];
    let s = 0, bending = 0, maxKappa = 0;
    const n = raw.length;
    const segDs = new Float64Array(n);
    const segK = new Float64Array(n);

    for (let i = 0; i < n - 1; i++) {
      const ds = Math.hypot(raw[i + 1].x - raw[i].x, raw[i + 1].y - raw[i].y);
      segDs[i] = ds;
      if (ds > 1e-10) {
        const dth = angleDiff(raw[i + 1].th, raw[i].th);
        segK[i] = dth / ds;
      }
    }

    for (let i = 0; i < n; i++) {
      let k;
      if (i === 0) k = segK[0];
      else if (i === n - 1) k = segK[Math.max(0, n - 2)];
      else {
        const d1 = segDs[i - 1], d2 = segDs[i];
        k = (d1 + d2 > 1e-10) ? (segK[i - 1] * d1 + segK[i] * d2) / (d1 + d2) : 0;
      }
      if (Math.abs(k) > maxKappa) maxKappa = Math.abs(k);
      points.push({ x: raw[i].x, y: raw[i].y, th: raw[i].th, s, k });
      if (i < n - 1) {
        const ds = segDs[i];
        s += ds;
        bending += ds * (xi * segK[i]) * (xi * segK[i]);
      }
    }

    return {
      reachable: reached,
      points,
      length: s,
      bending,
      cost: s + bending,
      maxKappa,
      pdeValue
    };
  }

  // Presets listed in alphabetical order (matching site convention).
  const PRESETS = [
    {
      id: 'wall',
      name: 'Around a wall',
      start: { x: -3.5, y: -1.5, th: 0.15 },
      goal: { x: 3.5, y: 1.5, th: -0.15 },
      xi: 1.2,
      obstacles: [{ x0: -0.5, y0: -6.0, x1: 0.5, y1: 1.6 }]
    },
    {
      id: 'c-curve',
      name: 'C-curve',
      start: { x: -3.2, y: -0.5, th: Math.PI / 3 },
      goal: { x: 3.2, y: -0.5, th: -Math.PI / 3 },
      xi: 1.2,
      obstacles: []
    },
    {
      id: 'corridor',
      name: 'Corridor',
      start: { x: -4.2, y: -2.8, th: 0.25 },
      goal: { x: 4.2, y: 2.8, th: 0.25 },
      xi: 1.0,
      obstacles: [
        { x0: -1.8, y0: -6.0, x1: -1.0, y1: 0.8 },
        { x0: 1.0, y0: -0.8, x1: 1.8, y1: 6.0 }
      ]
    },
    {
      id: 's-curve',
      name: 'S-curve',
      start: { x: -3.5, y: -1.8, th: 0 },
      goal: { x: 3.5, y: 1.8, th: 0 },
      xi: 1.2,
      obstacles: []
    },
    {
      id: 'u-turn',
      name: 'U-turn',
      start: { x: -2.2, y: -2.0, th: 0 },
      goal: { x: -2.2, y: 2.0, th: Math.PI },
      xi: 1.2,
      obstacles: []
    }
  ];

  return {
    HALF,
    PRESETS,
    cosineQuadrature,
    selling3D,
    buildStencils,
    solveField,
    valueAt,
    minValueGrid,
    extractPath
  };
})();
