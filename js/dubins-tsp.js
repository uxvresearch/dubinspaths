// Heuristics for the Dubins traveling salesman problem (no DOM code).
// Requires DubinsCore (js/dubins-core.js). A target is {x, y}, a
// configuration is {x, y, th}, and a tour is closed.
// Alternating Algorithm: Savla, Frazzoli, and Bullo, ACC 2005.
// Nearest neighbor and heading discretization: Le Ny, Feron, and Frazzoli,
// IEEE TAC 2012.
// Steady-wind trochoid legs: R. L. McNeely, R. V. Iyer, and P. R. Chandler,
// JGCD, vol. 30, no. 5, pp. 1299-1306, 2007 (doi:10.2514/1.26055).

const DubinsTSP = (() => {
  const TAU = 2 * Math.PI;
  const wrap = (a) => ((a % TAU) + TAU) % TAU;
  // A turn that differs from a full circle only by round-off is zero.
  const snap = (a) => (a > TAU - 1e-7 ? 0 : a);

  // Shortest Dubins path between two configurations.
  function path(a, b, r) {
    const dx = b.x - a.x, dy = b.y - a.y;
    const d = Math.hypot(dx, dy) / r;
    const line = d > 0 ? Math.atan2(dy, dx) : 0;
    const c = DubinsCore.candidates(wrap(a.th - line), wrap(b.th - line), d);
    let best = null;
    for (const word in c) {
      const s = c[word];
      const tpq = [snap(s[0]), word[1] === 'S' ? s[1] : snap(s[1]), snap(s[2])];
      const length = (tpq[0] + tpq[1] + tpq[2]) * r;
      if (!best || length < best.length) best = { word, tpq, length };
    }
    return best;
  }

  const dist = (p, q) => Math.hypot(p.x - q.x, p.y - q.y);
  const heading = (p, q) => Math.atan2(q.y - p.y, q.x - p.x);

  function cycleLength(pts, order) {
    let s = 0;
    for (let i = 0; i < order.length; i++) s += dist(pts[order[i]], pts[order[(i + 1) % order.length]]);
    return s;
  }

  // Exact Euclidean tour by the Held-Karp dynamic program.
  function heldKarp(pts) {
    const n = pts.length, m = n - 1, full = 1 << m;
    const cost = new Float64Array(full * m).fill(Infinity);
    const prev = new Int8Array(full * m).fill(-1);
    for (let j = 0; j < m; j++) cost[(1 << j) * m + j] = dist(pts[0], pts[j + 1]);
    for (let set = 1; set < full; set++) {
      for (let j = 0; j < m; j++) {
        const c = cost[set * m + j];
        if (c === Infinity) continue;
        for (let k = 0; k < m; k++) {
          if (set & (1 << k)) continue;
          const id = (set | (1 << k)) * m + k, v = c + dist(pts[j + 1], pts[k + 1]);
          if (v < cost[id]) { cost[id] = v; prev[id] = j; }
        }
      }
    }
    let end = 0, best = Infinity;
    for (let j = 0; j < m; j++) {
      const v = cost[(full - 1) * m + j] + dist(pts[j + 1], pts[0]);
      if (v < best) { best = v; end = j; }
    }
    const order = [];
    for (let set = full - 1, j = end; j >= 0;) {
      order.push(j + 1);
      const p = prev[set * m + j];
      set ^= 1 << j;
      j = p;
    }
    order.push(0);
    return order.reverse();
  }

  // All orders obtained by moving a segment of up to three entries (possibly
  // reversed) or by reversing a longer segment. Entry 0 stays first.
  function neighbors(order) {
    const n = order.length, out = [];
    for (let len = 1; len <= 3; len++) {
      for (let i = 1; i + len <= n; i++) {
        const seg = order.slice(i, i + len);
        const rest = order.slice(0, i).concat(order.slice(i + len));
        for (let k = 1; k <= rest.length; k++) {
          if (k !== i) out.push(rest.slice(0, k).concat(seg, rest.slice(k)));
          if (len > 1) out.push(rest.slice(0, k).concat(seg.slice().reverse(), rest.slice(k)));
        }
      }
    }
    for (let i = 1; i < n; i++) {
      for (let j = i + 4; j <= n; j++) {
        out.push(order.slice(0, i).concat(order.slice(i, j).reverse(), order.slice(j)));
      }
    }
    return out;
  }

  // Exact for up to 12 targets, and a local search from several
  // nearest-neighbor starts otherwise.
  function etsp(pts) {
    const n = pts.length;
    if (n <= 12) {
      const order = heldKarp(pts);
      return { order, length: cycleLength(pts, order), exact: true };
    }
    let best = null, bestL = Infinity;
    for (let s = 0; s < n; s += 4) {
      const order = [s], left = new Set(pts.keys());
      left.delete(s);
      while (left.size) {
        let pick = -1;
        for (const j of left) if (pick < 0 || dist(pts[order[order.length - 1]], pts[j]) < dist(pts[order[order.length - 1]], pts[pick])) pick = j;
        order.push(pick);
        left.delete(pick);
      }
      let cur = order.slice(order.indexOf(0)).concat(order.slice(0, order.indexOf(0)));
      let curL = cycleLength(pts, cur), improved = true;
      while (improved) {
        improved = false;
        for (const cand of neighbors(cur)) {
          const L = cycleLength(pts, cand);
          if (L < curL - 1e-9) { cur = cand; curL = L; improved = true; break; }
        }
      }
      if (curL < bestL) { best = cur; bestL = curL; }
    }
    return { order: best, length: bestL, exact: false };
  }

  function tourLength(configs, r) {
    let s = 0;
    for (let i = 0; i < configs.length; i++) s += path(configs[i], configs[(i + 1) % configs.length], r).length;
    return s;
  }

  // Heading at each target (indexed by target) from the Alternating
  // Algorithm: every other edge of the Euclidean tour is kept straight.
  function alternatingHeadings(pts, order) {
    const n = order.length, th = new Array(n);
    for (let i = 0; i < n; i += 2) {
      const a = order[i], b = order[(i + 1) % n];
      th[a] = heading(pts[a], pts[b]);
      if (i + 1 < n) th[b] = th[a];
    }
    return th;
  }

  function alternating(pts, order, r) {
    const th = alternatingHeadings(pts, order);
    const configs = order.map((i) => ({ x: pts[i].x, y: pts[i].y, th: th[i] }));
    return { order: order.slice(), configs, length: tourLength(configs, r) };
  }

  // Visit the closest unvisited target in the Dubins metric, with the arrival
  // heading chosen among m uniformly spaced values. The initial heading points
  // from the first target toward its closest Euclidean neighbor.
  function nearestNeighbor(pts, r, m = 90) {
    let first = 1;
    for (let j = 2; j < pts.length; j++) if (dist(pts[0], pts[j]) < dist(pts[0], pts[first])) first = j;
    const order = [0];
    const configs = [{ x: pts[0].x, y: pts[0].y, th: heading(pts[0], pts[first]) }];
    const left = new Set(pts.keys());
    left.delete(0);
    while (left.size) {
      const here = configs[configs.length - 1];
      let best = Infinity, pick = null, idx = -1;
      for (const j of left) {
        for (let k = 0; k < m; k++) {
          const q = { x: pts[j].x, y: pts[j].y, th: (TAU * k) / m };
          const L = path(here, q, r).length;
          if (L < best) { best = L; pick = q; idx = j; }
        }
      }
      order.push(idx);
      configs.push(pick);
      left.delete(idx);
    }
    return { order, configs, length: tourLength(configs, r) };
  }

  // Sampled configurations for every target: k uniform headings plus the
  // Alternating Algorithm heading, at the target and, when delta > 0, at m
  // points on the circle of radius delta around it.
  function samples(pts, k, extra, delta = 0, m = 8) {
    return pts.map((p, i) => {
      const where = [{ x: p.x, y: p.y }];
      if (delta > 0) for (let j = 0; j < m; j++) where.push({ x: p.x + delta * Math.cos((TAU * j) / m), y: p.y + delta * Math.sin((TAU * j) / m) });
      const ths = [];
      for (let h = 0; h < k; h++) ths.push((TAU * h) / k);
      if (extra) ths.push(extra[i]);
      const set = [];
      for (const w of where) for (const th of ths) set.push({ x: w.x, y: w.y, th });
      return set;
    });
  }

  // Pairwise Dubins lengths between sample sets, computed when first needed.
  function lengthTable(sets, r) {
    const cache = new Map(), n = sets.length;
    return (i, j) => {
      let d = cache.get(i * n + j);
      if (!d) {
        const A = sets[i], B = sets[j];
        d = new Float64Array(A.length * B.length);
        for (let a = 0; a < A.length; a++) for (let b = 0; b < B.length; b++) d[a * B.length + b] = path(A[a], B[b], r).length;
        cache.set(i * n + j, d);
      }
      return d;
    };
  }

  // Shortest closed tour through one sample per target in the given order
  // (dynamic program, repeated for every sample of the first target). Returns
  // null if no tour is shorter than bound.
  function bestHeadings(sets, table, order, bound = Infinity) {
    const n = order.length, S = sets[0].length;
    let best = bound, choice = null;
    let cost = new Float64Array(S), next = new Float64Array(S);
    const back = [];
    for (let i = 0; i < n; i++) back.push(new Int32Array(S));
    for (let s = 0; s < S; s++) {
      cost.fill(Infinity);
      cost[s] = 0;
      let alive = true;
      for (let i = 1; i < n && alive; i++) {
        const d = table(order[i - 1], order[i]);
        next.fill(Infinity);
        for (let a = 0; a < S; a++) {
          const c = cost[a];
          if (c >= best) continue;
          for (let b = 0; b < S; b++) {
            const v = c + d[a * S + b];
            if (v < next[b]) { next[b] = v; back[i][b] = a; }
          }
        }
        [cost, next] = [next, cost];
        alive = cost.some((v) => v < best);
      }
      if (!alive) continue;
      const d = table(order[n - 1], order[0]);
      let end = -1;
      for (let a = 0; a < S; a++) {
        const v = cost[a] + d[a * S + s];
        if (v < best - 1e-12) { best = v; end = a; }
      }
      if (end >= 0) {
        choice = new Array(n);
        for (let i = n - 1, a = end; i >= 0; a = back[i][a], i--) choice[i] = i ? a : s;
      }
    }
    if (!choice) return null;
    return { order: order.slice(), configs: order.map((t, i) => sets[t][choice[i]]), length: best };
  }

  // Local search over the visiting order, with the headings re-optimized by
  // the dynamic program for every candidate order.
  function searchOrder(sets, table, starts) {
    let cur = null;
    for (const o of starts) cur = bestHeadings(sets, table, o, cur ? cur.length : Infinity) || cur;
    let improved = true;
    while (improved) {
      improved = false;
      for (const cand of neighbors(cur.order)) {
        const res = bestHeadings(sets, table, cand, cur.length - 1e-9);
        if (res) { cur = res; improved = true; break; }
      }
    }
    return cur;
  }

  // Polyline of a closed tour.
  function sampleTour(configs, r, step = 0.04) {
    let pts = [];
    configs.forEach((c, i) => {
      const p = path(c, configs[(i + 1) % configs.length], r);
      pts = pts.concat(DubinsCore.samplePath(c, p.word, p.tpq, r, step));
    });
    return pts;
  }

  const angMod = (a) => { const v = ((a % TAU) + TAU) % TAU; return TAU - v < 1e-9 ? 0 : v; };

  function evalLsrRslF(d0x, d0y, ath, bth, s1, r, wx, wy, T) {
    const vx = d0x - wx * T, vy = d0y - wy * T;
    const pSq = vx * vx + vy * vy - 4 * r * r;
    if (pSq < -1e-9 * r * r) return NaN;
    const p = Math.sqrt(Math.max(0, pSq));
    const phi = Math.atan2(vy, vx) + s1 * Math.atan2(2 * r, p);
    const t = angMod(s1 * (phi - ath));
    const q = angMod(s1 * (phi - bth));
    return r * (t + q) + p - T;
  }

  function evalLsrRslFull(d0x, d0y, ath, bth, s1, r, wx, wy, T) {
    const vx = d0x - wx * T, vy = d0y - wy * T;
    const pSq = vx * vx + vy * vy - 4 * r * r;
    if (pSq < -1e-9 * r * r) return null;
    const p = Math.sqrt(Math.max(0, pSq));
    const phi = Math.atan2(vy, vx) + s1 * Math.atan2(2 * r, p);
    const t = angMod(s1 * (phi - ath));
    const q = angMod(s1 * (phi - bth));
    return { f: r * (t + q) + p - T, tpq: [t, p / r, q] };
  }

  function evalCccFull(a, b, s1, r, wx, wy, T) {
    const dx = b.x - wx * T - a.x, dy = b.y - wy * T - a.y;
    const dist = Math.hypot(dx, dy);
    const D = dist / r;
    const line = dist > 0 ? Math.atan2(dy, dx) : 0;
    const alpha = wrap(a.th - line), beta = wrap(b.th - line);
    const sa = Math.sin(alpha), ca = Math.cos(alpha);
    const sb = Math.sin(beta), cb = Math.cos(beta);
    const cab = Math.cos(alpha - beta);
    if (s1 < 0) {
      const tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
      if (Math.abs(tmp) > 1 + 1e-9) return null;
      const p = snap(DubinsCore.mod2pi(TAU - Math.acos(Math.max(-1, Math.min(1, tmp)))));
      const t = snap(DubinsCore.mod2pi(alpha - Math.atan2(ca - cb, D - sa + sb) + p / 2));
      const q = snap(DubinsCore.mod2pi(alpha - beta - t + p));
      return { f: (t + p + q) * r - T, tpq: [t, p, q] };
    }
    const tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
    if (Math.abs(tmp) > 1 + 1e-9) return null;
    const p = snap(DubinsCore.mod2pi(TAU - Math.acos(Math.max(-1, Math.min(1, tmp)))));
    const t = snap(DubinsCore.mod2pi(-alpha - Math.atan2(ca - cb, D + sa - sb) + p / 2));
    const q = snap(DubinsCore.mod2pi(DubinsCore.mod2pi(beta) - alpha - t + p));
    return { f: (t + p + q) * r - T, tpq: [t, p, q] };
  }

  function evalCccF(ax, ay, ath, bx, by, bth, s1, r, wx, wy, T) {
    const dx = bx - wx * T - ax, dy = by - wy * T - ay;
    const dist = Math.hypot(dx, dy);
    const D = dist / r;
    const line = dist > 0 ? Math.atan2(dy, dx) : 0;
    const alpha = wrap(ath - line), beta = wrap(bth - line);
    const sa = Math.sin(alpha), ca = Math.cos(alpha);
    const sb = Math.sin(beta), cb = Math.cos(beta);
    const cab = Math.cos(alpha - beta);
    if (s1 < 0) {
      const tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
      if (Math.abs(tmp) > 1 + 1e-9) return NaN;
      const p = snap(DubinsCore.mod2pi(TAU - Math.acos(Math.max(-1, Math.min(1, tmp)))));
      const t = snap(DubinsCore.mod2pi(alpha - Math.atan2(ca - cb, D - sa + sb) + p / 2));
      const q = snap(DubinsCore.mod2pi(alpha - beta - t + p));
      return (t + p + q) * r - T;
    }
    const tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
    if (Math.abs(tmp) > 1 + 1e-9) return NaN;
    const p = snap(DubinsCore.mod2pi(TAU - Math.acos(Math.max(-1, Math.min(1, tmp)))));
    const t = snap(DubinsCore.mod2pi(-alpha - Math.atan2(ca - cb, D + sa - sb) + p / 2));
    const q = snap(DubinsCore.mod2pi(DubinsCore.mod2pi(beta) - alpha - t + p));
    return (t + p + q) * r - T;
  }

  // Minimum-time steady-wind trochoid leg (unit airspeed V=1, |w| < 1),
  // solving L_word(b - w*T) = T across all six Dubins words (McNeely, Iyer,
  // and Chandler, 2007). Uses exact quadratics for LSL/RSR, exact monotone
  // intervals for LSR/RSL, and pruned root-finding for RLR/LRL.
  function windPath(a, b, r, wx, wy) {
    const W2 = wx * wx + wy * wy;
    if (W2 < 1e-24) {
      const p = path(a, b, r);
      return { word: p.word, tpq: p.tpq, length: p.length, time: p.length };
    }
    const W = Math.sqrt(W2);
    const distAB = Math.hypot(b.x - a.x, b.y - a.y);
    if (distAB < 1e-12 && angMod(b.th - a.th) < 1e-7) {
      return { word: 'LSL', tpq: [0, 0, 0], length: 0, time: 0 };
    }
    const sa = Math.sin(a.th), ca = Math.cos(a.th);
    const sb = Math.sin(b.th), cb = Math.cos(b.th);
    const c1Lx = a.x - r * sa, c1Ly = a.y + r * ca;
    const c1Rx = a.x + r * sa, c1Ry = a.y - r * ca;
    const c2Lx = b.x - r * sb, c2Ly = b.y + r * cb;
    const c2Rx = b.x + r * sb, c2Ry = b.y - r * cb;

    const Tlo = distAB / (1 + W);
    let best = null;
    let Tcap = (distAB + 6 * Math.PI * r) / (1 - W);

    // 1. LSL and RSR exact quadratics.
    for (let s1 = 1; s1 >= -1; s1 -= 2) {
      const word = s1 > 0 ? 'LSL' : 'RSR';
      const d0x = s1 > 0 ? c2Lx - c1Lx : c2Rx - c1Rx;
      const d0y = s1 > 0 ? c2Ly - c1Ly : c2Ry - c1Ry;
      const d02 = d0x * d0x + d0y * d0y;
      const d0w = d0x * wx + d0y * wy;
      const dTh0 = angMod(s1 * (b.th - a.th));
      const qa = 1 - W2;
      for (let m = 0; m <= 1; m++) {
        const A = r * (dTh0 + m * TAU);
        if (best && A >= best.time) break;
        const qb = 2 * (d0w - A);
        const qc = A * A - d02;
        const disc = qb * qb - 4 * qa * qc;
        if (disc < -1e-10) continue;
        const sq = Math.sqrt(Math.max(0, disc));
        for (let sign = -1; sign <= 1; sign += 2) {
          const T = (-qb + sign * sq) / (2 * qa);
          if (T < Math.max(0, A - 1e-8) || (best && T >= best.time)) continue;
          const vx = d0x - wx * T, vy = d0y - wy * T;
          const pLen = Math.hypot(vx, vy);
          let t, q, Tchk;
          if (pLen < 1e-9 * r) {
            if (m === 0 && Math.abs(A - T) < 1e-6 * r) { t = dTh0; q = 0; Tchk = A; } else continue;
          } else {
            const phi = Math.atan2(vy, vx);
            t = angMod(s1 * (phi - a.th));
            q = angMod(s1 * (b.th - phi));
            Tchk = r * (t + q) + pLen;
          }
          if (Math.abs(Tchk - T) < 1e-6 * Math.max(1, r) && (!best || Tchk < best.time)) {
            best = { word, tpq: [t, pLen / r, q], length: Tchk, time: Tchk };
            if (Tchk < Tcap) Tcap = Tchk;
          }
        }
      }
    }

    // 2. LSR and RSL exact piecewise-monotone sub-intervals.
    for (let s1 = 1; s1 >= -1; s1 -= 2) {
      const word = s1 > 0 ? 'LSR' : 'RSL';
      const d0x = s1 > 0 ? c2Rx - c1Lx : c2Lx - c1Rx;
      const d0y = s1 > 0 ? c2Ry - c1Ly : c2Ly - c1Ry;
      const d02 = d0x * d0x + d0y * d0y;
      const d0w = d0x * wx + d0y * wy;
      const disc = d0w * d0w - W2 * (d02 - 4 * r * r);
      const ivs = [];
      if (disc <= 0) {
        if (Tlo <= Tcap) ivs.push([Tlo, Tcap]);
      } else {
        const sq = Math.sqrt(disc);
        const r1 = (d0w - sq) / W2, r2 = (d0w + sq) / W2;
        if (Tlo < r1 && Tlo <= Tcap) ivs.push([Tlo, Math.min(Tcap, r1)]);
        if (r2 < Tcap && Tlo <= Tcap) ivs.push([Math.max(Tlo, r2), Tcap]);
      }
      if (!ivs.length) continue;

      let j0 = -1, j1 = -1;
      for (let ti = 0; ti < 2; ti++) {
        const ux = ti === 0 ? ca : cb, uy = ti === 0 ? sa : sb;
        const nx = -uy, ny = ux;
        const den = wx * nx + wy * ny;
        if (Math.abs(den) > 1e-12) {
          const Tj = (d0x * nx + d0y * ny + 2 * s1 * r) / den;
          if (Tj > Tlo && Tj < Tcap && (d0x - wx * Tj) * ux + (d0y - wy * Tj) * uy >= -1e-7 * r) {
            if (ti === 0) j0 = Tj; else j1 = Tj;
          }
        }
      }
      if (j0 > j1 && j1 >= 0) { const tmp = j0; j0 = j1; j1 = tmp; }

      for (let iv = 0; iv < ivs.length; iv++) {
        const ia = ivs[iv][0], ib = Math.min(Tcap, ivs[iv][1]);
        if (ib <= ia) continue;
        const pts = [ia];
        if (j0 > ia + 1e-9 && j0 < ib - 1e-9) pts.push(j0);
        if (j1 > ia + 1e-9 && j1 < ib - 1e-9 && (pts.length === 1 || j1 > pts[1] + 1e-9)) pts.push(j1);
        pts.push(ib);
        for (let seg = 0; seg < pts.length - 1; seg++) {
          const sLo = pts[seg], sHi = pts[seg + 1];
          if (best && sLo >= best.time) break;
          const eps = Math.min(1e-9, 1e-4 * (sHi - sLo));
          let lo = sLo + eps, hi = Math.min(sHi - eps, best ? best.time : sHi);
          if (hi <= lo) continue;
          let fa = evalLsrRslF(d0x, d0y, a.th, b.th, s1, r, wx, wy, lo);
          if (!(fa >= -1e-7)) continue;
          let fb = evalLsrRslF(d0x, d0y, a.th, b.th, s1, r, wx, wy, hi);
          if (!(fb <= 1e-7)) continue;
          let mid = lo, fm = fa;
          if (Math.abs(fa) < 1e-9) { mid = lo; fm = fa; }
          else if (Math.abs(fb) < 1e-9) { mid = hi; fm = fb; }
          else {
            for (let it = 0; it < 42; it++) {
              if (hi - lo < 1e-12 * Math.max(1, hi)) break;
              let cand = (it % 3 !== 2 && Math.abs(fb - fa) > 1e-14)
                ? lo - fa * (hi - lo) / (fb - fa) : 0.5 * (lo + hi);
              if (!(cand > lo + 0.05 * (hi - lo) && cand < hi - 0.05 * (hi - lo))) cand = 0.5 * (lo + hi);
              mid = cand;
              fm = evalLsrRslF(d0x, d0y, a.th, b.th, s1, r, wx, wy, mid);
              if (isNaN(fm) || Math.abs(fm) < 1e-11) break;
              if (fm > 0) { lo = mid; fa = fm; } else { hi = mid; fb = fm; }
            }
          }
          const ef = evalLsrRslFull(d0x, d0y, a.th, b.th, s1, r, wx, wy, mid);
          if (ef && Math.abs(ef.f) < 1e-6 * Math.max(1, r)) {
            const Tsol = (ef.tpq[0] + ef.tpq[1] + ef.tpq[2]) * r;
            if (!best || Tsol < best.time) {
              best = { word, tpq: ef.tpq, length: Tsol, time: Tsol };
              Tcap = Tsol;
            }
          }
        }
      }
    }

    // 3. RLR and LRL pruned to ||c2(T) - c1|| <= 4r.
    for (let s1 = 1; s1 >= -1; s1 -= 2) {
      const word = s1 > 0 ? 'LRL' : 'RLR';
      const d0x = s1 > 0 ? c2Lx - c1Lx : c2Rx - c1Rx;
      const d0y = s1 > 0 ? c2Ly - c1Ly : c2Ry - c1Ry;
      const d02 = d0x * d0x + d0y * d0y;
      const d0w = d0x * wx + d0y * wy;
      const disc = d0w * d0w - W2 * (d02 - 16 * r * r);
      if (disc < 0) continue;
      const sq = Math.sqrt(disc);
      const ia = Math.max(Tlo, (d0w - sq) / W2);
      const ib = Math.min(Tcap, (d0w + sq) / W2);
      if (ib <= ia) continue;
      const steps = Math.max(16, Math.min(100, Math.ceil((ib - ia) / (0.14 * r))));
      const dt = (ib - ia) / steps;
      let prevT = ia, prevE = evalCccFull(a, b, s1, r, wx, wy, ia);
      for (let i = 1; i <= steps; i++) {
        const curT = i === steps ? ib : ia + i * dt;
        if (best && prevT >= best.time) break;
        const curE = evalCccFull(a, b, s1, r, wx, wy, curT);
        if (prevE && curE && ((prevE.f > 0) !== (curE.f > 0) || Math.abs(curE.f) < 1e-8)) {
          let lo = prevT, hi = curT, fa = prevE.f, mid = curT, em = curE;
          for (let it = 0; it < 44; it++) {
            mid = 0.5 * (lo + hi);
            em = evalCccFull(a, b, s1, r, wx, wy, mid);
            if (!em || Math.abs(em.f) < 1e-11 || hi - lo < 1e-12 * Math.max(1, hi)) break;
            if ((em.f > 0) === (fa > 0)) { lo = mid; fa = em.f; } else { hi = mid; }
          }
          if (em && Math.abs(em.f) < 1e-6 * Math.max(1, r)) {
            const Tsol = (em.tpq[0] + em.tpq[1] + em.tpq[2]) * r;
            if (!best || Tsol < best.time) {
              best = { word, tpq: em.tpq, length: Tsol, time: Tsol };
              Tcap = Tsol;
            }
          }
        }
        prevT = curT; prevE = curE;
      }
    }
    return best;
  }

  // Scalar travel time of the optimal steady-wind trochoid leg.
  function windTime(a, b, r, wx, wy) {
    const W2 = wx * wx + wy * wy;
    if (W2 < 1e-24) return path(a, b, r).length;
    const W = Math.sqrt(W2);
    const distAB = Math.hypot(b.x - a.x, b.y - a.y);
    if (distAB < 1e-12 && angMod(b.th - a.th) < 1e-7) return 0;
    const sa = Math.sin(a.th), ca = Math.cos(a.th);
    const sb = Math.sin(b.th), cb = Math.cos(b.th);
    const c1Lx = a.x - r * sa, c1Ly = a.y + r * ca;
    const c1Rx = a.x + r * sa, c1Ry = a.y - r * ca;
    const c2Lx = b.x - r * sb, c2Ly = b.y + r * cb;
    const c2Rx = b.x + r * sb, c2Ry = b.y - r * cb;
    const Tlo = distAB / (1 + W);
    let best = Infinity, Tcap = (distAB + 6 * Math.PI * r) / (1 - W);

    for (let s1 = 1; s1 >= -1; s1 -= 2) {
      const d0x = s1 > 0 ? c2Lx - c1Lx : c2Rx - c1Rx;
      const d0y = s1 > 0 ? c2Ly - c1Ly : c2Ry - c1Ry;
      const d02 = d0x * d0x + d0y * d0y, d0w = d0x * wx + d0y * wy;
      const dTh0 = angMod(s1 * (b.th - a.th)), qa = 1 - W2;
      for (let m = 0; m <= 1; m++) {
        const A = r * (dTh0 + m * TAU);
        if (A >= best) break;
        const qb = 2 * (d0w - A), qc = A * A - d02;
        const disc = qb * qb - 4 * qa * qc;
        if (disc < -1e-10) continue;
        const sq = Math.sqrt(Math.max(0, disc));
        for (let sign = -1; sign <= 1; sign += 2) {
          const T = (-qb + sign * sq) / (2 * qa);
          if (T < Math.max(0, A - 1e-8) || T >= best) continue;
          const vx = d0x - wx * T, vy = d0y - wy * T, pLen = Math.hypot(vx, vy);
          let Tchk;
          if (pLen < 1e-9 * r) {
            if (m === 0 && Math.abs(A - T) < 1e-6 * r) Tchk = A; else continue;
          } else {
            const phi = Math.atan2(vy, vx);
            Tchk = r * (angMod(s1 * (phi - a.th)) + angMod(s1 * (b.th - phi))) + pLen;
          }
          if (Math.abs(Tchk - T) < 1e-6 * Math.max(1, r) && Tchk < best) { best = Tchk; Tcap = Tchk; }
        }
      }
    }

    for (let s1 = 1; s1 >= -1; s1 -= 2) {
      const d0x = s1 > 0 ? c2Rx - c1Lx : c2Lx - c1Rx;
      const d0y = s1 > 0 ? c2Ry - c1Ly : c2Ly - c1Ry;
      const d02 = d0x * d0x + d0y * d0y, d0w = d0x * wx + d0y * wy;
      const disc = d0w * d0w - W2 * (d02 - 4 * r * r);
      let nIv = 0, iv0a = 0, iv0b = 0, iv1a = 0, iv1b = 0;
      if (disc <= 0) {
        if (Tlo <= Tcap) { iv0a = Tlo; iv0b = Tcap; nIv = 1; }
      } else {
        const sq = Math.sqrt(disc), r1 = (d0w - sq) / W2, r2 = (d0w + sq) / W2;
        if (Tlo < r1 && Tlo <= Tcap) { iv0a = Tlo; iv0b = Math.min(Tcap, r1); nIv = 1; }
        if (r2 < Tcap && Tlo <= Tcap) {
          if (nIv === 0) { iv0a = Math.max(Tlo, r2); iv0b = Tcap; nIv = 1; }
          else { iv1a = Math.max(Tlo, r2); iv1b = Tcap; nIv = 2; }
        }
      }
      if (!nIv) continue;
      let j0 = -1, j1 = -1;
      for (let ti = 0; ti < 2; ti++) {
        const ux = ti === 0 ? ca : cb, uy = ti === 0 ? sa : sb;
        const nx = -uy, ny = ux, den = wx * nx + wy * ny;
        if (Math.abs(den) > 1e-12) {
          const Tj = (d0x * nx + d0y * ny + 2 * s1 * r) / den;
          if (Tj > Tlo && Tj < Tcap && (d0x - wx * Tj) * ux + (d0y - wy * Tj) * uy >= -1e-7 * r) {
            if (ti === 0) j0 = Tj; else j1 = Tj;
          }
        }
      }
      if (j0 > j1 && j1 >= 0) { const tmp = j0; j0 = j1; j1 = tmp; }
      for (let iv = 0; iv < nIv; iv++) {
        const ia = iv === 0 ? iv0a : iv1a, ib = Math.min(best, iv === 0 ? iv0b : iv1b);
        if (ib <= ia) continue;
        let p0 = ia, p1 = ib, p2 = -1, p3 = -1, nPts = 2;
        if (j0 > ia + 1e-9 && j0 < ib - 1e-9) { p1 = j0; p2 = ib; nPts = 3; }
        if (j1 > ia + 1e-9 && j1 < ib - 1e-9) {
          if (nPts === 2) { p1 = j1; p2 = ib; nPts = 3; }
          else if (j1 > p1 + 1e-9) { p2 = j1; p3 = ib; nPts = 4; }
        }
        for (let seg = 0; seg < nPts - 1; seg++) {
          const sLo = seg === 0 ? p0 : (seg === 1 ? p1 : p2);
          const sHi = seg === 0 ? p1 : (seg === 1 ? p2 : p3);
          if (sLo >= best) break;
          const eps = Math.min(1e-9, 1e-4 * (sHi - sLo));
          let lo = sLo + eps, hi = Math.min(sHi - eps, best);
          if (hi <= lo) continue;
          let fa = evalLsrRslF(d0x, d0y, a.th, b.th, s1, r, wx, wy, lo);
          if (!(fa >= -1e-7)) continue;
          let fb = evalLsrRslF(d0x, d0y, a.th, b.th, s1, r, wx, wy, hi);
          if (!(fb <= 1e-7)) continue;
          if (Math.abs(fa) < 1e-9) { if (lo < best) { best = lo; Tcap = lo; } break; }
          if (Math.abs(fb) < 1e-9) { if (hi < best) { best = hi; Tcap = hi; } break; }
          let mid = lo, fm = fa;
          for (let it = 0; it < 36; it++) {
            if (hi - lo < 1e-10 * Math.max(1, hi)) break;
            let cand = (it % 3 !== 2 && Math.abs(fb - fa) > 1e-14)
              ? lo - fa * (hi - lo) / (fb - fa) : 0.5 * (lo + hi);
            if (!(cand > lo + 0.05 * (hi - lo) && cand < hi - 0.05 * (hi - lo))) cand = 0.5 * (lo + hi);
            mid = cand;
            fm = evalLsrRslF(d0x, d0y, a.th, b.th, s1, r, wx, wy, mid);
            if (isNaN(fm) || Math.abs(fm) < 1e-10) break;
            if (fm > 0) { lo = mid; fa = fm; } else { hi = mid; fb = fm; }
          }
          if (Math.abs(fm) < 1e-6 * Math.max(1, r) && mid < best) { best = mid; Tcap = mid; }
        }
      }
    }

    for (let s1 = 1; s1 >= -1; s1 -= 2) {
      const d0x = s1 > 0 ? c2Lx - c1Lx : c2Rx - c1Rx;
      const d0y = s1 > 0 ? c2Ly - c1Ly : c2Ry - c1Ry;
      const d02 = d0x * d0x + d0y * d0y, d0w = d0x * wx + d0y * wy;
      const disc = d0w * d0w - W2 * (d02 - 16 * r * r);
      if (disc < 0) continue;
      const sq = Math.sqrt(disc);
      const ia = Math.max(Tlo, (d0w - sq) / W2), ib = Math.min(Tcap, (d0w + sq) / W2);
      if (ib <= ia) continue;
      const steps = Math.max(16, Math.min(80, Math.ceil((ib - ia) / (0.15 * r))));
      const dt = (ib - ia) / steps;
      let prevT = ia, prevF = evalCccF(a.x, a.y, a.th, b.x, b.y, b.th, s1, r, wx, wy, ia);
      for (let i = 1; i <= steps; i++) {
        const curT = i === steps ? ib : ia + i * dt;
        if (prevT >= best) break;
        const curF = evalCccF(a.x, a.y, a.th, b.x, b.y, b.th, s1, r, wx, wy, curT);
        if (!isNaN(prevF) && !isNaN(curF) && ((prevF > 0) !== (curF > 0) || Math.abs(curF) < 1e-8)) {
          let lo = prevT, hi = curT, fa = prevF, mid = curT, fm = curF;
          for (let it = 0; it < 40; it++) {
            mid = 0.5 * (lo + hi);
            fm = evalCccF(a.x, a.y, a.th, b.x, b.y, b.th, s1, r, wx, wy, mid);
            if (isNaN(fm) || Math.abs(fm) < 1e-10 || hi - lo < 1e-10 * Math.max(1, hi)) break;
            if ((fm > 0) === (fa > 0)) { lo = mid; fa = fm; } else { hi = mid; }
          }
          if (!isNaN(fm) && Math.abs(fm) < 1e-6 * Math.max(1, r) && mid < best) { best = mid; Tcap = mid; }
        }
        prevT = curT; prevF = curF;
      }
    }
    return best;
  }

  function windTourTime(configs, r, wx, wy) {
    let s = 0;
    for (let i = 0; i < configs.length; i++) s += windTime(configs[i], configs[(i + 1) % configs.length], r, wx, wy);
    return s;
  }

  // Wind-corrected Alternating Algorithm headings (McNeely et al., 2007, Eq. 7)
  // so odd Euclidean edges are tracked straight over the ground.
  function windAlternatingHeadings(pts, order, wx, wy) {
    const W = Math.hypot(wx, wy);
    if (W < 1e-12) return alternatingHeadings(pts, order);
    const psiW = Math.atan2(wy, wx);
    const n = order.length, th = new Array(n);
    for (let i = 0; i < n; i += 2) {
      const a = order[i], b = order[(i + 1) % n];
      const track = heading(pts[a], pts[b]);
      const air = track + Math.asin(Math.max(-1, Math.min(1, W * Math.sin(track - psiW))));
      th[a] = air;
      if (i + 1 < n) th[b] = air;
    }
    return th;
  }

  function windAlternating(pts, order, r, wx, wy) {
    if (Math.hypot(wx, wy) < 1e-12) return alternating(pts, order, r);
    const th = windAlternatingHeadings(pts, order, wx, wy);
    const configs = order.map((i) => ({ x: pts[i].x, y: pts[i].y, th: th[i] }));
    const T = windTourTime(configs, r, wx, wy);
    return { order: order.slice(), configs, length: T, time: T };
  }

  function windNearestNeighbor(pts, r, wx, wy, m = 36) {
    if (Math.hypot(wx, wy) < 1e-12) return nearestNeighbor(pts, r);
    const W = Math.hypot(wx, wy), psiW = Math.atan2(wy, wx);
    let first = 1;
    for (let j = 2; j < pts.length; j++) if (dist(pts[0], pts[j]) < dist(pts[0], pts[first])) first = j;
    const track0 = heading(pts[0], pts[first]);
    const th0 = track0 + Math.asin(Math.max(-1, Math.min(1, W * Math.sin(track0 - psiW))));
    const order = [0];
    const configs = [{ x: pts[0].x, y: pts[0].y, th: th0 }];
    const left = new Set(pts.keys());
    left.delete(0);
    while (left.size) {
      const here = configs[configs.length - 1];
      let best = Infinity, pick = null, idx = -1;
      for (const j of left) {
        for (let k = 0; k < m; k++) {
          const q = { x: pts[j].x, y: pts[j].y, th: (TAU * k) / m };
          const T = windTime(here, q, r, wx, wy);
          if (T < best) { best = T; pick = q; idx = j; }
        }
      }
      order.push(idx);
      configs.push(pick);
      left.delete(idx);
    }
    const T = windTourTime(configs, r, wx, wy);
    return { order, configs, length: T, time: T };
  }

  function windLengthTable(sets, r, wx, wy) {
    if (Math.hypot(wx, wy) < 1e-12) return lengthTable(sets, r);
    const cache = new Map(), n = sets.length;
    return (i, j) => {
      let d = cache.get(i * n + j);
      if (!d) {
        const A = sets[i], B = sets[j];
        d = new Float64Array(A.length * B.length);
        for (let a = 0; a < A.length; a++) {
          for (let b = 0; b < B.length; b++) {
            d[a * B.length + b] = windTime(A[a], B[b], r, wx, wy);
          }
        }
        cache.set(i * n + j, d);
      }
      return d;
    };
  }

  // Exact closed-form ground-frame trochoid sampling along one leg.
  function sampleWindLeg(a, word, tpq, r, wx, wy, step = 0.04, t0 = 0) {
    const types = { L: 1, S: 0, R: -1 };
    let x = a.x, y = a.y, th = a.th, t = t0;
    const pts = [{ x, y, th, t }];
    for (let i = 0; i < 3; i++) {
      const letter = word[i];
      const segT = tpq[i] * r;
      if (segT <= 1e-12) continue;
      const n = Math.max(1, Math.ceil(segT / step));
      const dt = segT / n;
      const sgn = types[letter];
      for (let k = 0; k < n; k++) {
        if (letter === 'S') {
          x += (Math.cos(th) + wx) * dt;
          y += (Math.sin(th) + wy) * dt;
        } else {
          const dth = (sgn / r) * dt;
          x += sgn * r * (Math.sin(th + dth) - Math.sin(th)) + wx * dt;
          y += sgn * r * (-Math.cos(th + dth) + Math.cos(th)) + wy * dt;
          th += dth;
        }
        t += dt;
        pts.push({ x, y, th, t });
      }
    }
    return pts;
  }

  function sampleWindTour(configs, r, wx, wy, step = 0.04) {
    let pts = [], tCur = 0;
    configs.forEach((c, i) => {
      const p = windPath(c, configs[(i + 1) % configs.length], r, wx, wy);
      const legPts = sampleWindLeg(c, p.word, p.tpq, r, wx, wy, step, tCur);
      tCur += p.time;
      pts = pts.concat(legPts);
    });
    return pts;
  }

  return {
    path, etsp, heldKarp, cycleLength, neighbors, tourLength,
    alternatingHeadings, alternating, nearestNeighbor, samples, lengthTable,
    bestHeadings, searchOrder, sampleTour,
    windPath, windTime, windTourTime, windAlternatingHeadings, windAlternating,
    windNearestNeighbor, windLengthTable, sampleWindLeg, sampleWindTour,
  };
})();
