// Variable-Speed Traveling Salesman Problem (VS-TSP) for curvature-constrained vehicles
// (K. Kucerova, P. Vana, and J. Faigl, IEEE/RSJ IROS 2021, doi:10.1109/IROS51168.2021.9636762).

(function (global) {
  'use strict';

  const TAU = 2 * Math.PI;
  const G_ACCEL = 9.80665;

  function mod2pi(a) {
    return ((a % TAU) + TAU) % TAU;
  }

  function snap(a) {
    return TAU - a < 1e-7 ? 0.0 : a;
  }

  function speedForRadius(r, vMax, latAccel) {
    return Math.min(vMax, Math.sqrt(Math.max(0, r * latAccel)));
  }

  function radiusForSpeed(v, latAccel) {
    return (v * v) / latAccel;
  }

  function radiiSamplesExp(rMin, rMax, count) {
    if (count <= 1 || rMax <= rMin * (1 + 1e-9)) return [rMin];
    const l0 = Math.log(rMin), l1 = Math.log(rMax);
    const out = [];
    for (let i = 0; i < count; i++) out.push(Math.exp(l0 + (l1 - l0) * i / (count - 1)));
    return out;
  }

  function cscMultiRadius(p0, p1, r1, r2, word) {
    const s1 = word[0] === 'L' ? 1 : -1;
    const s2 = word[2] === 'L' ? 1 : -1;
    const c1x = p0.x - s1 * r1 * Math.sin(p0.th);
    const c1y = p0.y + s1 * r1 * Math.cos(p0.th);
    const c2x = p1.x - s2 * r2 * Math.sin(p1.th);
    const c2y = p1.y + s2 * r2 * Math.cos(p1.th);
    const dx = c2x - c1x, dy = c2y - c1y;
    const dist = Math.hypot(dx, dy);
    let straight, ang;
    if (s1 === s2) {
      const dr = r1 - r2;
      if (dist < Math.abs(dr) - 1e-9) return null;
      if (dist < 1e-12 && Math.abs(dr) < 1e-12) {
        straight = 0;
        ang = p0.th;
      } else {
        straight = Math.sqrt(Math.max(0, dist * dist - dr * dr));
        ang = Math.atan2(dy, dx) + Math.atan2(s1 * dr, straight);
      }
    } else {
      const sr = r1 + r2;
      if (dist < sr - 1e-9) return null;
      straight = Math.sqrt(Math.max(0, dist * dist - sr * sr));
      ang = Math.atan2(dy, dx) + Math.atan2(s1 * sr, straight);
    }
    const phi1 = snap(mod2pi(s1 * (ang - p0.th)));
    const phi2 = snap(mod2pi(s2 * (p1.th - ang)));
    const l1 = r1 * phi1, l2 = straight, l3 = r2 * phi2;
    return { word, r1, r2, l1, l2, l3, length: l1 + l2 + l3 };
  }

  function segmentMinTime(length, v0, v1, vCap, aMax, dMax) {
    if (length <= 1e-12) {
      return Math.abs(v0 - v1) < 1e-6 ? { t: 0, vp: v0 } : { t: Infinity, vp: v0 };
    }
    if (v0 > vCap + 1e-9 || v1 > vCap + 1e-9) return { t: Infinity, vp: v0 };
    if (v1 * v1 > v0 * v0 + 2 * aMax * length + 1e-9) return { t: Infinity, vp: v0 };
    if (v0 * v0 > v1 * v1 + 2 * dMax * length + 1e-9) return { t: Infinity, vp: v0 };
    const vpSq = (2 * aMax * dMax * length + dMax * v0 * v0 + aMax * v1 * v1) / (aMax + dMax);
    const vp = Math.min(vCap, Math.sqrt(Math.max(0, vpSq)));
    const sAcc = Math.max(0, (vp * vp - v0 * v0) / (2 * aMax));
    const sDec = Math.max(0, (vp * vp - v1 * v1) / (2 * dMax));
    const sCruise = Math.max(0, length - sAcc - sDec);
    const t = (vp - v0) / aMax + (vp - v1) / dMax + (vp > 1e-12 ? sCruise / vp : 0);
    return { t, vp };
  }

  function legMinTime(path, vIn, vOut, vMin, vMax, aMax, dMax, latAccel) {
    if (!path) return { t: Infinity, prof: null };
    const vCap1 = speedForRadius(path.r1, vMax, latAccel);
    const vCap2 = vMax;
    const vCap3 = speedForRadius(path.r2, vMax, latAccel);
    if (vIn > vCap1 + 1e-9 || vOut > vCap3 + 1e-9) return { t: Infinity, prof: null };

    const l1 = path.l1, l2 = path.l2, l3 = path.l3;
    const vaHiFwd = Math.min(vCap1, Math.sqrt(vIn * vIn + 2 * aMax * l1));
    const vaLoFwd = Math.max(vMin, Math.sqrt(Math.max(0, vIn * vIn - 2 * dMax * l1)));
    const vbHiBwd = Math.min(vCap3, Math.sqrt(vOut * vOut + 2 * dMax * l3));
    const vbLoBwd = Math.max(vMin, Math.sqrt(Math.max(0, vOut * vOut - 2 * aMax * l3)));

    const vaHi = Math.min(vaHiFwd, Math.sqrt(vbHiBwd * vbHiBwd + 2 * dMax * l2));
    const vaLo = Math.max(vaLoFwd, Math.sqrt(Math.max(0, vbLoBwd * vbLoBwd - 2 * aMax * l2)));
    if (vaLo > vaHi + 1e-9) return { t: Infinity, prof: null };

    const va = vaHi;
    const vbHi = Math.min(vbHiBwd, Math.sqrt(va * va + 2 * aMax * l2));
    const vbLo = Math.max(vbLoBwd, Math.sqrt(Math.max(0, va * va - 2 * dMax * l2)));
    if (vbLo > vbHi + 1e-9) return { t: Infinity, prof: null };
    const vb = vbHi;

    const s1 = segmentMinTime(l1, vIn, va, vCap1, aMax, dMax);
    const s2 = segmentMinTime(l2, va, vb, vCap2, aMax, dMax);
    const s3 = segmentMinTime(l3, vb, vOut, vCap3, aMax, dMax);
    const tot = s1.t + s2.t + s3.t;
    if (!Number.isFinite(tot)) return { t: Infinity, prof: null };
    return {
      t: tot,
      prof: { vIn, va, vb, vOut, vp1: s1.vp, vp2: s2.vp, vp3: s3.vp, t1: s1.t, t2: s2.t, t3: s3.t },
    };
  }

  function fastestLeg(p0, p1, vIn, vOut, radii, vMin, vMax, aMax, dMax, latAccel) {
    let bestT = Infinity, bestPath = null, bestProf = null;
    const rReq1 = radiusForSpeed(vIn, latAccel) - 1e-6;
    const rReq2 = radiusForSpeed(vOut, latAccel) - 1e-6;
    const words = ['LSL', 'RSR', 'LSR', 'RSL'];
    for (let i = 0; i < radii.length; i++) {
      const r1 = radii[i];
      if (r1 < rReq1) continue;
      for (let j = 0; j < radii.length; j++) {
        const r2 = radii[j];
        if (r2 < rReq2) continue;
        for (let w = 0; w < 4; w++) {
          const cand = cscMultiRadius(p0, p1, r1, r2, words[w]);
          if (!cand) continue;
          const res = legMinTime(cand, vIn, vOut, vMin, vMax, aMax, dMax, latAccel);
          if (res.t < bestT - 1e-9 || (Math.abs(res.t - bestT) <= 1e-9 && bestPath && cand.length < bestPath.length)) {
            bestT = res.t; bestPath = cand; bestProf = res.prof;
          }
        }
      }
    }
    return { time: bestT, path: bestPath, profile: bestProf };
  }

  function sampleLegWithSpeed(p0, path, prof, aMax, dMax, nPerSeg) {
    let x = p0.x, y = p0.y, th = p0.th;
    let tAcc = 0, sAcc = 0;
    const pts = [{ x, y, th: mod2pi(th), s: 0, t: 0, v: prof.vIn }];
    const segs = [
      { kind: path.word[0], rad: path.r1, len: path.l1, v0: prof.vIn, v1: prof.va, vp: prof.vp1 },
      { kind: 'S', rad: Infinity, len: path.l2, v0: prof.va, v1: prof.vb, vp: prof.vp2 },
      { kind: path.word[2], rad: path.r2, len: path.l3, v0: prof.vb, v1: prof.vOut, vp: prof.vp3 },
    ];
    const nSeg = Math.max(4, nPerSeg || 18);
    for (let si = 0; si < 3; si++) {
      const sg = segs[si];
      if (sg.len <= 1e-9) continue;
      const sUp = Math.max(0, (sg.vp * sg.vp - sg.v0 * sg.v0) / (2 * aMax));
      const sDn = Math.max(0, (sg.vp * sg.vp - sg.v1 * sg.v1) / (2 * dMax));
      const sMid = Math.max(0, sg.len - sUp - sDn);
      const tUp = (sg.vp - sg.v0) / aMax;
      const tMid = sg.vp > 1e-12 ? sMid / sg.vp : 0;
      let prevU = 0;
      for (let m = 1; m <= nSeg; m++) {
        const u = sg.len * m / nSeg;
        const ds = u - prevU;
        prevU = u;
        if (sg.kind === 'S') {
          x += ds * Math.cos(th);
          y += ds * Math.sin(th);
        } else {
          const sgn = sg.kind === 'L' ? 1 : -1;
          const nxt = th + sgn * ds / sg.rad;
          x += sgn * sg.rad * (Math.sin(nxt) - Math.sin(th));
          y -= sgn * sg.rad * (Math.cos(nxt) - Math.cos(th));
          th = nxt;
        }
        let vU, dtLoc;
        if (u <= sUp + 1e-12) {
          vU = Math.sqrt(Math.max(0, sg.v0 * sg.v0 + 2 * aMax * u));
          dtLoc = (vU - sg.v0) / aMax;
        } else if (u <= sUp + sMid + 1e-12) {
          vU = sg.vp;
          dtLoc = tUp + (u - sUp) / sg.vp;
        } else {
          const rem = Math.max(0, sg.len - u);
          vU = Math.sqrt(Math.max(0, sg.v1 * sg.v1 + 2 * dMax * rem));
          dtLoc = tUp + tMid + (sg.vp - vU) / dMax;
        }
        pts.push({ x, y, th: mod2pi(th), s: sAcc + u, t: tAcc + dtLoc, v: vU });
      }
      tAcc += segmentMinTime(sg.len, sg.v0, sg.v1, sg.vp, aMax, dMax).t;
      sAcc += sg.len;
    }
    return pts;
  }

  function dpTourTime(order, targets, stateList, costCache, evalFn) {
    const n = order.length, m = stateList.length;
    function getEdge(u, v) {
      const key = u * 1024 + v;
      let tbl = costCache.get(key);
      if (!tbl) {
        const pu = targets[u], pv = targets[v];
        tbl = Array.from({ length: m }, (_, a) =>
          Array.from({ length: m }, (_, b) =>
            evalFn({ x: pu.x, y: pu.y, th: stateList[a].th }, { x: pv.x, y: pv.y, th: stateList[b].th },
              stateList[a].v, stateList[b].v)
          )
        );
        costCache.set(key, tbl);
      }
      return tbl;
    }

    let bestTime = Infinity, bestStates = null;
    for (let s0 = 0; s0 < m; s0++) {
      let dp = new Array(m).fill(Infinity);
      dp[s0] = 0;
      const back = [];
      for (let step = 1; step < n; step++) {
        const tbl = getEdge(order[step - 1], order[step]);
        const newDp = new Array(m).fill(Infinity);
        const ch = new Array(m).fill(0);
        for (let b = 0; b < m; b++) {
          for (let a = 0; a < m; a++) {
            const val = dp[a] + tbl[a][b];
            if (val < newDp[b]) { newDp[b] = val; ch[b] = a; }
          }
        }
        dp = newDp;
        back.push(ch);
      }
      const closeTbl = getEdge(order[n - 1], order[0]);
      for (let a = 0; a < m; a++) {
        const tot = dp[a] + closeTbl[a][s0];
        if (tot < bestTime) {
          bestTime = tot;
          const idxs = [a];
          for (let b = back.length - 1; b >= 0; b--) idxs.push(back[b][idxs[idxs.length - 1]]);
          idxs.reverse();
          bestStates = idxs;
        }
      }
    }
    return { time: bestTime, states: bestStates };
  }

  function solveVsTsp(opts) {
    const targets = opts.targets;
    const vMin = opts.vMin !== undefined ? opts.vMin : 30.0;
    const vMax = opts.vMax !== undefined ? opts.vMax : 67.0;
    const aMax = opts.aMax !== undefined ? opts.aMax : 2.0;
    const dMax = opts.dMax !== undefined ? opts.dMax : 3.0;
    const phiMaxDeg = opts.phiMaxDeg !== undefined ? opts.phiMaxDeg : 60.0;
    const nHeadings = opts.nHeadings || 6;
    const nSpeeds = opts.nSpeeds || 3;
    const nRadii = opts.nRadii || 4;
    const mode = opts.mode || 'variable';

    const n = targets.length;
    if (n < 2) return null;
    const latAccel = G_ACCEL * Math.tan(phiMaxDeg * Math.PI / 180.0);
    const rMin = radiusForSpeed(vMin, latAccel);
    const rMax = radiusForSpeed(vMax, latAccel);

    let speeds, radii;
    if (mode === 'fixed_min') { speeds = [vMin]; radii = [rMin]; }
    else if (mode === 'fixed_max') { speeds = [vMax]; radii = [rMax]; }
    else {
      speeds = Array.from({ length: nSpeeds }, (_, i) => vMin + (vMax - vMin) * i / Math.max(1, nSpeeds - 1));
      radii = radiiSamplesExp(rMin, rMax, nRadii);
    }

    const headings = Array.from({ length: nHeadings }, (_, i) => TAU * i / nHeadings);
    const stateList = [];
    for (let hi = 0; hi < headings.length; hi++) {
      for (let vi = 0; vi < speeds.length; vi++) {
        stateList.push({ th: headings[hi], v: speeds[vi] });
      }
    }

    // Euclidean cheapest insertion
    let order = [0, 1];
    const remaining = [];
    for (let i = 2; i < n; i++) remaining.push(i);
    while (remaining.length) {
      let bestIns = null;
      for (let ri = 0; ri < remaining.length; ri++) {
        const cand = remaining[ri];
        for (let pos = 0; pos < order.length; pos++) {
          const u = order[pos], v = order[(pos + 1) % order.length];
          const dAdd = Math.hypot(targets[u].x - targets[cand].x, targets[u].y - targets[cand].y)
            + Math.hypot(targets[cand].x - targets[v].x, targets[cand].y - targets[v].y)
            - Math.hypot(targets[u].x - targets[v].x, targets[u].y - targets[v].y);
          if (!bestIns || dAdd < bestIns.dAdd) bestIns = { dAdd, cand, pos: pos + 1, ri };
        }
      }
      order.splice(bestIns.pos, 0, bestIns.cand);
      remaining.splice(bestIns.ri, 1);
    }

    const costCache = new Map();
    const edgeTime = (p0, p1, vi, vo) => fastestLeg(p0, p1, vi, vo, radii, vMin, vMax, aMax, dMax, latAccel).time;
    let best = dpTourTime(order, targets, stateList, costCache, edgeTime);

    let improved = true, iters = 0;
    while (improved && iters < 4) {
      improved = false; iters++;
      for (let i = 1; i < n - 1; i++) {
        for (let j = i + 1; j < n; j++) {
          const candOrd = order.slice(0, i).concat(order.slice(i, j + 1).reverse(), order.slice(j + 1));
          const res = dpTourTime(candOrd, targets, stateList, costCache, edgeTime);
          if (res.time + 1e-6 < best.time) { best = res; order = candOrd; improved = true; }
        }
      }
      for (let i = 1; i < n; i++) {
        const node = order[i];
        const base = order.slice(0, i).concat(order.slice(i + 1));
        for (let j = 1; j < n; j++) {
          if (j === i) continue;
          const candOrd = base.slice(0, j).concat([node], base.slice(j));
          const res = dpTourTime(candOrd, targets, stateList, costCache, edgeTime);
          if (res.time + 1e-6 < best.time) { best = res; order = candOrd; improved = true; }
        }
      }
    }

    const legs = [];
    let totalLength = 0;
    for (let k = 0; k < n; k++) {
      const u = order[k], v = order[(k + 1) % n];
      const st0 = stateList[best.states[k]], st1 = stateList[best.states[(k + 1) % n]];
      const p0 = { x: targets[u].x, y: targets[u].y, th: st0.th };
      const p1 = { x: targets[v].x, y: targets[v].y, th: st1.th };
      const leg = fastestLeg(p0, p1, st0.v, st1.v, radii, vMin, vMax, aMax, dMax, latAccel);
      totalLength += leg.path.length;
      legs.push({ p0, p1, time: leg.time, path: leg.path, profile: leg.profile });
    }

    return { mode, order, totalTime: best.time, totalLength, rMin, rMax, legs, aMax, dMax, vMin, vMax };
  }

  global.VariableSpeedTSP = {
    TAU,
    G_ACCEL,
    speedForRadius,
    radiusForSpeed,
    cscMultiRadius,
    segmentMinTime,
    legMinTime,
    fastestLeg,
    sampleLegWithSpeed,
    solveVsTsp,
  };
})(typeof window !== 'undefined' ? window : globalThis);
