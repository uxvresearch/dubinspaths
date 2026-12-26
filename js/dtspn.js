// Closed Dubins tour through disks (Dubins TSP with neighborhoods), sampled,
// and optional field-of-view heading cones with reversible Reeds-Shepp legs
// (Rathinam, Manyam, and Zhang, IEEE RA-L, 2019). No DOM access.
// Requires dubins-core.js, path-to-circle.js, and reeds-shepp.js.

const DTSPN = (() => {
  const TAU = 2 * Math.PI, POINTS = 8, HEADINGS = 8;

  // Shortest closed order of the disk centers (all permutations).
  function order(c) {
    let best = null;
    const d = (a, b) => Math.hypot(c[a].x - c[b].x, c[a].y - c[b].y);
    (function visit(seq, rest) {
      if (!rest.length) {
        const len = seq.reduce((s, a, i) => s + d(a, seq[(i + 1) % seq.length]), 0);
        if (!best || len < best.len) best = { seq, len };
        return;
      }
      rest.forEach((x) => visit(seq.concat(x), rest.filter((y) => y !== x)));
    })([0], c.map((_, i) => i).slice(1));
    return best.seq;
  }

  // Sampled configurations of one disk: the center and boundary points.
  function samples(c, rho) {
    const pts = [{ x: c.x, y: c.y }];
    if (rho > 0) for (let i = 0; i < POINTS; i++) pts.push({ x: c.x + rho * Math.cos(i * TAU / POINTS), y: c.y + rho * Math.sin(i * TAU / POINTS) });
    return pts.flatMap((p) => Array.from({ length: HEADINGS }, (_, h) => ({ x: p.x, y: p.y, th: h * TAU / HEADINGS })));
  }

  const leg = (a, b, r) => {
    let best = null;
    const all = PathToCircle.words(a, b, r);
    for (const word in all) if (!best || all[word].length < best.length) best = { word, ...all[word] };
    return best;
  };

  // Shortest closed tour over the samples in the given order (dynamic program).
  function solve(centers, rho, r) {
    const seq = order(centers), sets = seq.map((i) => samples(centers[i], rho)), n = sets.length;
    const tables = sets.map((set, i) => set.map((a) => sets[(i + 1) % n].map((b) => leg(a, b, r).length)));
    let best = null;
    for (let s = 0; s < sets[0].length; s++) {
      let cost = sets[0].map((_, j) => (j === s ? 0 : Infinity));
      const back = [];
      for (let i = 0; i < n; i++) {
        const next = new Array(sets[(i + 1) % n].length).fill(Infinity), from = [];
        cost.forEach((v, j) => {
          if (v === Infinity) return;
          tables[i][j].forEach((len, k) => { if (v + len < next[k]) { next[k] = v + len; from[k] = j; } });
        });
        cost = next; back.push(from);
      }
      if (!best || cost[s] < best.length) {
        const idx = [];
        let k = s;
        for (let i = n - 1; i >= 0; i--) { k = back[i][k]; idx[i] = k; }
        best = { length: cost[s], poses: idx.map((j, i) => sets[i][j]) };
      }
    }
    best.legs = best.poses.map((a, i) => ({ start: a, ...leg(a, best.poses[(i + 1) % n], r) }));
    best.order = seq;
    return best;
  }

  // ------------------------------------------------------------------
  // Reeds-Shepp Interval Problem (RSIP) and FOV-constrained closed tour
  // (Rathinam, Manyam, and Zhang, IEEE RA-L, 2019, Theorem 1 & Sec. VI).
  // ------------------------------------------------------------------
  const PI = Math.PI;
  const RS_SWAP = { L: 'R', R: 'L', S: 'S' };
  const modPi = (a) => {
    a = ((a % TAU) + TAU) % TAU;
    return a > PI ? a - TAU : a;
  };
  const mod2piSnap = (a) => {
    a = ((a % TAU) + TAU) % TAU;
    return TAU - a < 1e-10 ? 0 : a;
  };
  const inCone = (th, iv) => iv.half >= PI - 1e-9 || Math.abs(modPi(th - iv.mid)) <= iv.half;

  function endRS(segs) {
    let x = 0, y = 0, th = 0;
    for (const [l, s] of segs) {
      if (l === 'S') { x += s * Math.cos(th); y += s * Math.sin(th); }
      else {
        const k = l === 'L' ? 1 : -1;
        x += k * (Math.sin(th + k * s) - Math.sin(th));
        y -= k * (Math.cos(th + k * s) - Math.cos(th));
        th += k * s;
      }
    }
    return [x, y, th];
  }

  function reverseSegs(segs) {
    return segs.slice().reverse().map(([l, s]) => [l, -s]);
  }

  function segsWord(segs) {
    return segs.map(([l, q]) => l + (q > 0 ? '+' : '-')).join(' ');
  }

  function rsShortest(a, b, r) {
    const cands = ReedsShepp.candidates(a, b, r);
    return cands[0] || { word: '', length: 0, segs: [] };
  }

  // Cases 6 & 9 of Theorem 1 (Table II): fixed start heading th1, free end
  // heading inside interval iv2. Sufficient family: C S, C|C, C C|C, C|C_{pi/2} S.
  function rsipFixedStart(p1, th1, p2, iv2, r) {
    const c = Math.cos(th1), s = Math.sin(th1);
    const x0 = (c * (p2.x - p1.x) + s * (p2.y - p1.y)) / r;
    const y0 = (-s * (p2.x - p1.x) + c * (p2.y - p1.y)) / r;
    let best = null;

    function consider(baseSegs, flip, refl) {
      const tSegs = [];
      for (const [l, q] of baseSegs) {
        if (Math.abs(q) > 1e-10) tSegs.push([refl > 0 ? l : RS_SWAP[l], flip * q]);
      }
      const [ex, ey, eth] = endRS(tSegs);
      if (Math.hypot(ex - x0, ey - y0) > 1e-6) return;
      const th2 = modPi(th1 + eth);
      if (!inCone(th2, iv2)) return;
      const len = r * tSegs.reduce((acc, [, q]) => acc + Math.abs(q), 0);
      if (!best || len < best.length) {
        best = { length: len, th1: modPi(th1), th2, segs: tSegs };
      }
    }

    for (const flip of [1, -1]) {
      for (const refl of [1, -1]) {
        const x = flip * x0, y = refl * y0;
        const vx = x, vy = y - 1;
        const rho2 = vx * vx + vy * vy, rho = Math.sqrt(rho2);
        const gamma = Math.atan2(vy, vx);

        // 1. L+(a) S+(d)
        if (rho >= 1 - 1e-10) {
          const d = Math.sqrt(Math.max(0, rho2 - 1));
          const a = mod2piSnap(gamma + Math.atan2(1, d));
          if (a <= PI + 1e-9) consider([['L', a], ['S', d]], flip, refl);
        }

        // 2. L+(a) R-(b)
        if (rho >= 1 - 1e-10 && rho <= 3 + 1e-10) {
          const cosA = Math.max(-1, Math.min(1, (rho2 + 3) / (4 * Math.max(rho, 1e-12))));
          const alpha = Math.acos(cosA);
          for (const sgn of [1, -1]) {
            const a = mod2piSnap(gamma + sgn * alpha + PI / 2);
            if (a <= PI + 1e-9) {
              const c2x = 2 * Math.sin(a), c2y = 1 - 2 * Math.cos(a);
              const phi = Math.atan2(c2x - x, y - c2y);
              const b = mod2piSnap(phi - a);
              if (b <= PI + 1e-9) consider([['L', a], ['R', -b]], flip, refl);
            }
          }
        }

        // 3. L+(a) R+(b) L-(b)
        if (rho2 >= 0.5 - 1e-10 && rho2 <= 5 + 1e-10) {
          const rad = Math.sqrt(Math.max(0, 2 * rho2 - 1));
          for (const sgn of [1, -1]) {
            const cosB = (3 + sgn * rad) / 4;
            if (cosB >= -1e-10 && cosB <= 1 + 1e-10) {
              const b = Math.acos(Math.max(0, Math.min(1, cosB)));
              const re = -1 + 2 * (1 - cosB) * cosB;
              const im = -2 * (1 - cosB) * Math.sin(b);
              const a = mod2piSnap(gamma - Math.atan2(im, re) - PI / 2);
              if (a <= PI + 1e-9) consider([['L', a], ['R', b], ['L', -b]], flip, refl);
            }
          }
        }

        // 4. L+(a) R-(pi/2) S-(d)
        if (rho2 >= 5 - 1e-10) {
          const d = Math.sqrt(Math.max(0, rho2 - 1)) - 2;
          if (d >= -1e-10) {
            const dd = Math.max(0, d);
            const a = mod2piSnap(gamma - Math.atan2(-(2 + dd), -1));
            if (a <= PI + 1e-9) consider([['L', a], ['R', -PI / 2], ['S', -dd]], flip, refl);
          }
        }
      }
    }
    return best;
  }

  // Exact Reeds-Shepp Interval Problem between (p1, iv1) and (p2, iv2),
  // where each interval is { mid, half } with half in [0, pi].
  // Optional precomputed boundary table corners = [[c00, c01], [c10, c11]].
  function rsip(p1, iv1, p2, iv2, r, corners) {
    let best = null;
    const upd = (cand) => { if (cand && (!best || cand.length < best.length)) best = cand; };
    const dx = (p2.x - p1.x) / r, dy = (p2.y - p1.y) / r;
    const D = Math.hypot(dx, dy);

    if (D < 1e-10) {
      const probes = [iv1.mid, iv2.mid, iv1.mid - iv1.half, iv1.mid + iv1.half, iv2.mid - iv2.half, iv2.mid + iv2.half];
      for (const th of probes) {
        if (inCone(th, iv1) && inCone(th, iv2)) {
          return { length: 0, th1: modPi(th), th2: modPi(th), segs: [], word: '' };
        }
      }
    }

    const psi = Math.atan2(dy, dx);

    // Case 5 (Table II): Interior-Interior { S, l|l, r|r, l_{pi/2}|l_{pi/2} S }
    for (const sign of [1, -1]) {
      const th = modPi(sign > 0 ? psi : psi + PI);
      if (inCone(th, iv1) && inCone(th, iv2)) {
        upd({ length: r * D, th1: th, th2: th, segs: D > 1e-10 ? [['S', sign * D]] : [] });
      }
    }
    if (D <= 2 + 1e-10) {
      const b = Math.acos(Math.max(-1, Math.min(1, 1 - D / 2)));
      const sym = [
        [psi + PI / 2 - b, psi + PI / 2 + b, [['L', b], ['R', -b]]],
        [psi - PI / 2 - b, psi - PI / 2 + b, [['R', -b], ['L', b]]],
        [psi - PI / 2 + b, psi - PI / 2 - b, [['R', b], ['L', -b]]],
        [psi + PI / 2 + b, psi + PI / 2 - b, [['L', -b], ['R', b]]],
      ];
      for (const [t1, t2, segs] of sym) {
        const m1 = modPi(t1), m2 = modPi(t2);
        if (inCone(m1, iv1) && inCone(m2, iv2)) {
          upd({ length: 2 * r * b, th1: m1, th2: m2, segs: b > 1e-10 ? segs : [] });
        }
      }
    }
    if (D >= 2 - 1e-10) {
      const d = Math.max(0, D - 2);
      const sym = [
        [psi, psi + PI, [['L', PI / 2], ['R', -PI / 2], ['S', -d]]],
        [psi + PI, psi, [['R', -PI / 2], ['L', PI / 2], ['S', d]]],
      ];
      for (const [t1, t2, segs] of sym) {
        const m1 = modPi(t1), m2 = modPi(t2);
        if (inCone(m1, iv1) && inCone(m2, iv2)) {
          upd({ length: r * (PI + d), th1: m1, th2: m2, segs: segs.filter(([, q]) => Math.abs(q) > 1e-10) });
        }
      }
    }

    const b1 = iv1.half >= PI - 1e-9 ? [] : (iv1.half < 1e-11 ? [iv1.mid] : [iv1.mid - iv1.half, iv1.mid + iv1.half]);
    const b2 = iv2.half >= PI - 1e-9 ? [] : (iv2.half < 1e-11 ? [iv2.mid] : [iv2.mid - iv2.half, iv2.mid + iv2.half]);

    // Cases 1-4 (Table II): Boundary-Boundary
    for (let i1 = 0; i1 < b1.length; i1++) {
      for (let i2 = 0; i2 < b2.length; i2++) {
        const res = corners ? corners[i1][i2] : rsShortest({ x: p1.x, y: p1.y, th: b1[i1] }, { x: p2.x, y: p2.y, th: b2[i2] }, r);
        upd({ length: res.length, th1: modPi(b1[i1]), th2: modPi(b2[i2]), segs: res.segs });
      }
    }

    // Cases 6 & 9 (Table II): Fixed start boundary, free end interior
    for (let i1 = 0; i1 < b1.length; i1++) {
      upd(rsipFixedStart(p1, b1[i1], p2, iv2, r));
    }

    // Cases 7 & 8 (Table II): Free start interior, fixed end boundary
    for (let i2 = 0; i2 < b2.length; i2++) {
      const rev = rsipFixedStart(p2, b2[i2], p1, iv1, r);
      if (rev) upd({ length: rev.length, th1: rev.th2, th2: rev.th1, segs: reverseSegs(rev.segs) });
    }

    if (best) best.word = segsWord(best.segs);
    return best;
  }

  // Count total cusps (direction reversals) and their world positions along a closed tour.
  function countCusps(legs, r) {
    const pts = [];
    const firstSign = [], lastSign = [];
    for (let li = 0; li < legs.length; li++) {
      const leg = legs[li];
      let { x, y, th } = leg.start;
      let fS = 0, prevS = 0;
      for (const [l, s] of leg.segs) {
        if (Math.abs(s) <= 1e-10) continue;
        const sgn = s > 0 ? 1 : -1;
        if (fS === 0) fS = sgn;
        else if (sgn !== prevS) pts.push({ x, y });
        if (l === 'S') { x += s * r * Math.cos(th); y += s * r * Math.sin(th); }
        else {
          const k = l === 'L' ? 1 : -1;
          x += k * r * (Math.sin(th + k * s) - Math.sin(th));
          y -= k * r * (Math.cos(th + k * s) - Math.cos(th));
          th += k * s;
        }
        prevS = sgn;
      }
      firstSign.push(fS);
      lastSign.push(prevS);
    }
    for (let li = 0; li < legs.length; li++) {
      const next = (li + 1) % legs.length;
      if (lastSign[li] !== 0 && firstSign[next] !== 0 && lastSign[li] !== firstSign[next]) {
        pts.push({ x: legs[next].start.x, y: legs[next].start.y });
      }
    }
    return { count: pts.length, points: pts };
  }

  // Partition each waypoint's FOV interval [th - half, th + half] into k sub-intervals.
  function makeSubIntervals(waypoints, halfAngle, k) {
    return waypoints.map((w) => {
      const center = w.th || 0;
      if (halfAngle <= 1e-11) {
        return { bounds: [center], ivs: [{ mid: modPi(center), half: 0 }] };
      }
      if (k <= 1 && halfAngle >= PI - 1e-9) {
        return { bounds: [center], ivs: [{ mid: modPi(center), half: halfAngle }] };
      }
      const bounds = [];
      for (let j = 0; j <= k; j++) bounds.push(center - halfAngle + (2 * halfAngle * j) / k);
      const ivs = [];
      const subHalf = halfAngle / k;
      for (let m = 0; m < k; m++) {
        ivs.push({ mid: modPi(0.5 * (bounds[m] + bounds[m + 1])), half: subHalf });
      }
      return { bounds, ivs };
    });
  }

  // Precompute pairwise RSIP edge table for all ordered waypoint pairs and sub-intervals.
  function buildRsipTables(waypoints, parts, r) {
    const n = waypoints.length;
    const edges = Array.from({ length: n }, () => new Array(n));
    for (let i = 0; i < n; i++) {
      for (let j = i + 1; j < n; j++) {
        const pi = waypoints[i], pj = waypoints[j];
        const bi = parts[i].bounds, bj = parts[j].bounds;
        const ivi = parts[i].ivs, ivj = parts[j].ivs;
        const ki = ivi.length, kj = ivj.length;
        const bb = Array.from({ length: bi.length }, (_, a) =>
          Array.from({ length: bj.length }, (_, b) =>
            rsShortest({ x: pi.x, y: pi.y, th: bi[a] }, { x: pj.x, y: pj.y, th: bj[b] }, r)
          )
        );
        const fwd = Array.from({ length: ki }, () => new Array(kj));
        const bwd = Array.from({ length: kj }, () => new Array(ki));
        for (let m = 0; m < ki; m++) {
          for (let p = 0; p < kj; p++) {
            const cMat = bi.length > 1 && bj.length > 1
              ? [[bb[m][p], bb[m][p + 1]], [bb[m + 1][p], bb[m + 1][p + 1]]]
              : [[bb[0][0]]];
            const res = rsip(pi, ivi[m], pj, ivj[p], r, cMat);
            fwd[m][p] = res;
            bwd[p][m] = { length: res.length, th1: res.th2, th2: res.th1, segs: reverseSegs(res.segs) };
          }
        }
        edges[i][j] = fwd;
        edges[j][i] = bwd;
      }
    }
    return edges;
  }

  // Step 4: Convert a sequence and lower-bound sub-interval assignment into a feasible
  // closed Reeds-Shepp tour with continuous headings inside every waypoint cone.
  function feasibleOnSequence(waypoints, seq, halfAngle, r, lbAngles, parts) {
    const n = seq.length;
    // Collect candidate headings per waypoint strictly inside its FOV cone.
    const cands = seq.map((w, t) => {
      const wp = waypoints[w], center = wp.th || 0;
      if (halfAngle <= 1e-11) return [modPi(center)];
      const raw = [];
      if (lbAngles) { raw.push(lbAngles[t].a, lbAngles[t].d); }
      raw.push(center);
      if (parts) parts[w].bounds.forEach((b) => raw.push(b));
      const prev = waypoints[seq[(t + n - 1) % n]];
      const next = waypoints[seq[(t + 1) % n]];
      const pIn = Math.atan2(wp.y - prev.y, wp.x - prev.x);
      const pOut = Math.atan2(next.y - wp.y, next.x - wp.x);
      raw.push(pIn, pIn + PI, pOut, pOut + PI);
      const iv = { mid: modPi(center), half: halfAngle };
      const uniq = [];
      for (const a of raw) {
        const ma = modPi(a);
        if (!inCone(ma, iv)) continue;
        if (!uniq.some((u) => Math.abs(modPi(u - ma)) < 1e-4)) uniq.push(ma);
      }
      return uniq.length ? uniq : [modPi(center)];
    });

    // Exact cyclic DP over the candidate headings along seq.
    const costTab = seq.map((w, t) => {
      const p1 = waypoints[w], p2 = waypoints[seq[(t + 1) % n]];
      const c1 = cands[t], c2 = cands[(t + 1) % n];
      return c1.map((t1) => c2.map((t2) => rsShortest({ x: p1.x, y: p1.y, th: t1 }, { x: p2.x, y: p2.y, th: t2 }, r).length));
    });

    let bestLen = Infinity, bestIdx = null;
    const m0Count = cands[0].length;
    for (let s = 0; s < m0Count; s++) {
      let dp = new Array(m0Count).fill(Infinity);
      dp[s] = 0;
      const back = [];
      for (let t = 0; t < n; t++) {
        const nextCount = cands[(t + 1) % n].length;
        const nextDp = new Array(nextCount).fill(Infinity);
        const from = new Array(nextCount).fill(-1);
        for (let j = 0; j < dp.length; j++) {
          if (dp[j] === Infinity) continue;
          const row = costTab[t][j];
          for (let k = 0; k < nextCount; k++) {
            const v = dp[j] + row[k];
            if (v < nextDp[k]) { nextDp[k] = v; from[k] = j; }
          }
        }
        dp = nextDp;
        back.push(from);
      }
      if (dp[s] < bestLen) {
        bestLen = dp[s];
        const idx = new Array(n);
        let cur = s;
        for (let t = n - 1; t >= 0; t--) { cur = back[t][cur]; idx[t] = cur; }
        bestIdx = idx;
      }
    }

    // Continuous golden-section coordinate refinement strictly inside each cone.
    const offsets = bestIdx.map((idx, t) => {
      const center = waypoints[seq[t]].th || 0;
      return Math.max(-halfAngle, Math.min(halfAngle, modPi(cands[t][idx] - center)));
    });
    if (halfAngle > 1e-11 && n >= 2) {
      const PHI = 0.5 * (Math.sqrt(5) - 1);
      const stepWin = Math.min(halfAngle, PI / 4);
      for (let sweep = 0; sweep < 4; sweep++) {
        const win = stepWin * Math.pow(0.45, sweep);
        for (let t = 0; t < n; t++) {
          const wPrev = waypoints[seq[(t + n - 1) % n]];
          const wCur = waypoints[seq[t]];
          const wNext = waypoints[seq[(t + 1) % n]];
          const thPrev = (wPrev.th || 0) + offsets[(t + n - 1) % n];
          const thNext = (wNext.th || 0) + offsets[(t + 1) % n];
          const center = wCur.th || 0;
          const evalOff = (u) => {
            const th = center + u;
            return rsShortest({ x: wPrev.x, y: wPrev.y, th: thPrev }, { x: wCur.x, y: wCur.y, th }, r).length
              + rsShortest({ x: wCur.x, y: wCur.y, th }, { x: wNext.x, y: wNext.y, th: thNext }, r).length;
          };
          let bestU = offsets[t], bestF = evalOff(bestU);
          let lo = Math.max(-halfAngle, bestU - win);
          let hi = Math.min(halfAngle, bestU + win);
          let c1 = hi - PHI * (hi - lo), c2 = lo + PHI * (hi - lo);
          let f1 = evalOff(c1), f2 = evalOff(c2);
          for (let it = 0; it < 14; it++) {
            if (f1 < f2) { hi = c2; c2 = c1; f2 = f1; c1 = hi - PHI * (hi - lo); f1 = evalOff(c1); }
            else { lo = c1; c1 = c2; f1 = f2; c2 = lo + PHI * (hi - lo); f2 = evalOff(c2); }
          }
          const candU = Math.max(-halfAngle, Math.min(halfAngle, 0.5 * (lo + hi)));
          const candF = evalOff(candU);
          if (candF < bestF) offsets[t] = candU;
        }
      }
    }

    const poses = seq.map((w, t) => {
      const wp = waypoints[w];
      const u = Math.max(-halfAngle, Math.min(halfAngle, offsets[t]));
      return { x: wp.x, y: wp.y, th: modPi((wp.th || 0) + u), wpIndex: w };
    });
    const legs = poses.map((a, t) => {
      const b = poses[(t + 1) % n];
      const res = rsShortest(a, b, r);
      return { start: a, end: b, word: res.word, length: res.length, segs: res.segs };
    });
    const length = legs.reduce((acc, l) => acc + l.length, 0);
    const cuspInfo = countCusps(legs, r);
    return { order: seq.slice(), poses, legs, length, cusps: cuspInfo.count, cuspPoints: cuspInfo.points };
  }

  // Variant 1 (closed tour on a fixed visiting sequence seq): computes both the
  // Algorithm Approx lower bound and feasible upper-bounding Reeds-Shepp tour.
  function solveFovFixedOrder(waypoints, seq, halfAngle, r, opts) {
    const n = seq.length;
    const half = Math.max(0, Math.min(PI, halfAngle));
    const k = half <= 1e-11 ? 1 : ((opts && opts.subIntervals) || (half <= PI / 2 ? 8 : 12));
    const parts = makeSubIntervals(waypoints, half, k);
    const edges = buildRsipTables(waypoints, parts, r);

    let lb = Infinity, bestSubs = null;
    for (let s = 0; s < k; s++) {
      let dp = new Array(k).fill(Infinity);
      dp[s] = 0;
      const back = [];
      for (let t = 0; t < n; t++) {
        const u = seq[t], v = seq[(t + 1) % n];
        const nextDp = new Array(k).fill(Infinity);
        const from = new Array(k).fill(-1);
        for (let m = 0; m < k; m++) {
          if (dp[m] === Infinity) continue;
          const row = edges[u][v][m];
          for (let p = 0; p < k; p++) {
            const val = dp[m] + row[p].length;
            if (val < nextDp[p]) { nextDp[p] = val; from[p] = m; }
          }
        }
        dp = nextDp;
        back.push(from);
      }
      if (dp[s] < lb) {
        lb = dp[s];
        const subs = new Array(n);
        let cur = s;
        for (let t = n - 1; t >= 0; t--) { cur = back[t][cur]; subs[t] = cur; }
        bestSubs = subs;
      }
    }

    const lbLegs = seq.map((u, t) => {
      const v = seq[(t + 1) % n];
      const e = edges[u][v][bestSubs[t]][bestSubs[(t + 1) % n]];
      return { start: { x: waypoints[u].x, y: waypoints[u].y, th: e.th1 }, end: { x: waypoints[v].x, y: waypoints[v].y, th: e.th2 }, length: e.length, segs: e.segs };
    });
    const lbAngles = seq.map((_, t) => ({ a: lbLegs[(t + n - 1) % n].end.th, d: lbLegs[t].start.th }));
    const feas = feasibleOnSequence(waypoints, seq, half, r, lbAngles, parts);
    return { ...feas, lowerBound: lb, lbLegs, subIntervals: k, deltaTheta: k > 0 ? (2 * half) / k : 0 };
  }

  // Variant 2 (closed tour, unspecified visiting sequence): Algorithm Approx
  // (Rathinam, Manyam, and Zhang, 2019, Sec. VI.A) solving the One-in-a-Set TSP
  // lower bound exactly via Held-Karp DP, followed by feasible tour construction.
  function solveFovTour(waypoints, halfAngle, r, opts) {
    const t0 = typeof performance !== 'undefined' ? performance.now() : 0;
    const n = waypoints.length;
    const half = Math.max(0, Math.min(PI, halfAngle));
    if (n <= 1) {
      const p = n ? [{ x: waypoints[0].x, y: waypoints[0].y, th: modPi(waypoints[0].th || 0), wpIndex: 0 }] : [];
      return { order: n ? [0] : [], poses: p, legs: [], length: 0, lowerBound: 0, lbLegs: [], cusps: 0, cuspPoints: [], subIntervals: 1, deltaTheta: 0, solveMs: 0 };
    }
    const kDef = half <= 1e-11 ? 1 : (n <= 5 ? (half <= PI / 2 ? 8 : 12) : (n <= 7 ? 6 : 4));
    const k = half <= 1e-11 ? 1 : ((opts && opts.subIntervals) || kDef);
    const parts = makeSubIntervals(waypoints, half, k);
    const edges = buildRsipTables(waypoints, parts, r);

    let lb = Infinity, bestSeq = null, bestSubs = null;
    if (n === 2) {
      for (let m0 = 0; m0 < k; m0++) {
        for (let m1 = 0; m1 < k; m1++) {
          const cost = edges[0][1][m0][m1].length + edges[1][0][m1][m0].length;
          if (cost < lb) { lb = cost; bestSeq = [0, 1]; bestSubs = [m0, m1]; }
        }
      }
    } else {
      const rem = n - 1;
      const maskCount = 1 << rem;
      const strideW = k;
      const strideM = rem * strideW;
      const dp = new Float64Array(maskCount * strideM);
      const parentW = new Int8Array(maskCount * strideM);
      const parentS = new Int8Array(maskCount * strideM);
      const fullMask = maskCount - 1;

      for (let m0 = 0; m0 < k; m0++) {
        dp.fill(Infinity);
        for (let u = 0; u < rem; u++) {
          const mask = 1 << u;
          const base = mask * strideM + u * strideW;
          const row = edges[0][u + 1][m0];
          for (let mu = 0; mu < k; mu++) {
            dp[base + mu] = row[mu].length;
            parentW[base + mu] = -1;
            parentS[base + mu] = m0;
          }
        }
        for (let mask = 1; mask < maskCount; mask++) {
          if ((mask & (mask - 1)) === 0) continue;
          for (let v = 0; v < rem; v++) {
            const vBit = 1 << v;
            if (!(mask & vBit)) continue;
            const prevMask = mask ^ vBit;
            const dstBase = mask * strideM + v * strideW;
            for (let u = 0; u < rem; u++) {
              if (!(prevMask & (1 << u))) continue;
              const srcBase = prevMask * strideM + u * strideW;
              const tab = edges[u + 1][v + 1];
              for (let mu = 0; mu < k; mu++) {
                const baseVal = dp[srcBase + mu];
                if (baseVal === Infinity) continue;
                const row = tab[mu];
                for (let mv = 0; mv < k; mv++) {
                  const cand = baseVal + row[mv].length;
                  if (cand < dp[dstBase + mv]) {
                    dp[dstBase + mv] = cand;
                    parentW[dstBase + mv] = u;
                    parentS[dstBase + mv] = mu;
                  }
                }
              }
            }
          }
        }
        for (let u = 0; u < rem; u++) {
          const base = fullMask * strideM + u * strideW;
          const retTab = edges[u + 1][0];
          for (let mu = 0; mu < k; mu++) {
            const total = dp[base + mu] + retTab[mu][m0].length;
            if (total < lb) {
              lb = total;
              const seq = new Array(n);
              const subs = new Array(n);
              seq[0] = 0; subs[0] = m0;
              let curMask = fullMask, curU = u, curS = mu;
              for (let pos = n - 1; pos >= 1; pos--) {
                seq[pos] = curU + 1;
                subs[pos] = curS;
                const idx = curMask * strideM + curU * strideW + curS;
                const pU = parentW[idx], pS = parentS[idx];
                curMask ^= (1 << curU);
                curU = pU;
                curS = pS;
              }
              bestSeq = seq;
              bestSubs = subs;
            }
          }
        }
      }
    }

    const lbLegs = bestSeq.map((u, t) => {
      const v = bestSeq[(t + 1) % n];
      const e = edges[u][v][bestSubs[t]][bestSubs[(t + 1) % n]];
      return { start: { x: waypoints[u].x, y: waypoints[u].y, th: e.th1 }, end: { x: waypoints[v].x, y: waypoints[v].y, th: e.th2 }, length: e.length, segs: e.segs };
    });
    const lbAngles = bestSeq.map((_, t) => ({ a: lbLegs[(t + n - 1) % n].end.th, d: lbLegs[t].start.th }));
    let bestFeas = feasibleOnSequence(waypoints, bestSeq, half, r, lbAngles, parts);

    // Also check Euclidean TSP order when it differs from the lower-bound order.
    if (n >= 3 && n <= 8) {
      const euSeq = order(waypoints);
      const same = euSeq.every((v, i) => v === bestSeq[i]) || euSeq.every((v, i) => v === bestSeq[(n - i) % n]);
      if (!same) {
        const alt = feasibleOnSequence(waypoints, euSeq, half, r, null, parts);
        if (alt.length < bestFeas.length) bestFeas = alt;
      }
    }

    const solveMs = typeof performance !== 'undefined' ? performance.now() - t0 : 0;
    return {
      ...bestFeas,
      lowerBound: lb,
      lbLegs,
      subIntervals: k,
      deltaTheta: k > 0 ? (2 * half) / k : 0,
      solveMs,
    };
  }

  return { order, samples, leg, solve, rsip, solveFovTour, solveFovFixedOrder, countCusps };
})();
