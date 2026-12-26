// Inspection and monitoring tours with G1 cubic Bezier curves and disk neighborhoods
// (J. Faigl and P. Vana, IEEE RA-L 2018, doi:10.1109/LRA.2018.2789844).

(function (global) {
  'use strict';

  const TAU = 2 * Math.PI;

  function cubicBezierPoint(p0, p1, p2, p3, u) {
    const m = 1 - u, m2 = m * m, u2 = u * u;
    const b0 = m2 * m, b1 = 3 * m2 * u, b2 = 3 * m * u2, b3 = u2 * u;
    return {
      x: b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
      y: b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y,
    };
  }

  function buildBezierSegments(waypoints, handleScale) {
    const n = waypoints.length;
    const tangents = [];
    for (let i = 0; i < n; i++) {
      const prevP = waypoints[(i - 1 + n) % n];
      const nextP = waypoints[(i + 1) % n];
      const tx = nextP.x - prevP.x, ty = nextP.y - prevP.y;
      const norm = Math.hypot(tx, ty);
      tangents.push(norm < 1e-12 ? { x: 1, y: 0 } : { x: tx / norm, y: ty / norm });
    }
    const segs = [];
    for (let i = 0; i < n; i++) {
      const p0 = waypoints[i], p3 = waypoints[(i + 1) % n];
      const chord = Math.hypot(p3.x - p0.x, p3.y - p0.y);
      const hLen = handleScale * chord;
      const t0 = tangents[i], t1 = tangents[(i + 1) % n];
      segs.push({
        p0,
        p1: { x: p0.x + hLen * t0.x, y: p0.y + hLen * t0.y },
        p2: { x: p3.x - hLen * t1.x, y: p3.y - hLen * t1.y },
        p3,
      });
    }
    return segs;
  }

  function evaluateVelocityProfile(segments, vMax, aMax, samplesPerSeg) {
    const nS = samplesPerSeg || 24;
    const rawPts = [];
    for (let si = 0; si < segments.length; si++) {
      const s = segments[si];
      for (let m = 0; m < nS; m++) {
        rawPts.push(cubicBezierPoint(s.p0, s.p1, s.p2, s.p3, m / nS));
      }
    }
    const pts = [rawPts[0]];
    for (let i = 1; i < rawPts.length; i++) {
      const last = pts[pts.length - 1];
      if (Math.hypot(rawPts[i].x - last.x, rawPts[i].y - last.y) > 1e-6) pts.push(rawPts[i]);
    }
    if (pts.length > 2 && Math.hypot(pts[0].x - pts[pts.length - 1].x, pts[0].y - pts[pts.length - 1].y) <= 1e-6) {
      pts.pop();
    }

    const mCnt = pts.length;
    if (mCnt < 3) return { time: 0, length: 0, maxCurvature: 0, points: [] };

    const ds = new Float64Array(mCnt);
    let totalLen = 0;
    for (let i = 0; i < mCnt; i++) {
      const nxt = pts[(i + 1) % mCnt];
      ds[i] = Math.hypot(nxt.x - pts[i].x, nxt.y - pts[i].y);
      totalLen += ds[i];
    }

    const kappa = new Float64Array(mCnt);
    const speeds = new Float64Array(mCnt);
    let maxKap = 0;
    for (let i = 0; i < mCnt; i++) {
      const prevP = pts[(i - 1 + mCnt) % mCnt], curP = pts[i], nextP = pts[(i + 1) % mCnt];
      const d1x = curP.x - prevP.x, d1y = curP.y - prevP.y;
      const d2x = nextP.x - curP.x, d2y = nextP.y - curP.y;
      const l1 = Math.hypot(d1x, d1y), l2 = Math.hypot(d2x, d2y);
      let vCap = vMax;
      if (l1 > 1e-12 && l2 > 1e-12) {
        const cosA = Math.max(-1, Math.min(1, (d1x * d2x + d1y * d2y) / (l1 * l2)));
        const kap = 2 * Math.acos(cosA) / (l1 + l2);
        kappa[i] = kap;
        if (kap > maxKap) maxKap = kap;
        if (kap > 1e-9) vCap = Math.min(vMax, Math.sqrt(aMax / kap));
      }
      speeds[i] = vCap;
    }

    for (let pass = 0; pass < 2; pass++) {
      for (let i = 0; i < mCnt; i++) {
        const nxt = (i + 1) % mCnt;
        const vCur = speeds[i];
        const aCent = vCur * vCur * kappa[i];
        const aTan = Math.sqrt(Math.max(0, aMax * aMax - aCent * aCent));
        const vLim = Math.sqrt(vCur * vCur + 2 * aTan * ds[i]);
        if (vLim < speeds[nxt]) speeds[nxt] = vLim;
      }
      for (let i = mCnt - 1; i >= 0; i--) {
        const prv = (i - 1 + mCnt) % mCnt;
        const vCur = speeds[i];
        const aCent = vCur * vCur * kappa[i];
        const aTan = Math.sqrt(Math.max(0, aMax * aMax - aCent * aCent));
        const vLim = Math.sqrt(vCur * vCur + 2 * aTan * ds[prv]);
        if (vLim < speeds[prv]) speeds[prv] = vLim;
      }
    }

    const times = new Float64Array(mCnt + 1);
    let minSpd = Infinity, maxSpd = 0;
    for (let i = 0; i < mCnt; i++) {
      if (speeds[i] < minSpd) minSpd = speeds[i];
      if (speeds[i] > maxSpd) maxSpd = speeds[i];
      const nxt = (i + 1) % mCnt;
      const vAvg = Math.max(1e-4, 0.5 * (speeds[i] + speeds[nxt]));
      times[i + 1] = times[i] + ds[i] / vAvg;
    }

    const outPts = [];
    for (let i = 0; i < mCnt; i++) {
      outPts.push({ x: pts[i].x, y: pts[i].y, t: times[i], v: speeds[i], kappa: kappa[i] });
    }
    outPts.push({ x: pts[0].x, y: pts[0].y, t: times[mCnt], v: speeds[0], kappa: kappa[0] });

    return { time: times[mCnt], length: totalLen, maxCurvature: maxKap, minSpeed: minSpd, maxSpeed: maxSpd, points: outPts };
  }

  function projectIntoDisk(pt, center, radius) {
    const dx = pt.x - center.x, dy = pt.y - center.y;
    const d = Math.hypot(dx, dy);
    if (d <= radius || d < 1e-12) return { x: pt.x, y: pt.y };
    return { x: center.x + dx * radius / d, y: center.y + dy * radius / d };
  }

  function gsoaOrderAndInit(targets, diskRadius) {
    const n = targets.length;
    const cx = targets.reduce((s, t) => s + t.x, 0) / n;
    const cy = targets.reduce((s, t) => s + t.y, 0) / n;
    const m = Math.max(8, 2 * n);
    const ring = Array.from({ length: m }, (_, i) => ({
      x: cx + 0.5 * Math.cos(TAU * i / m),
      y: cy + 0.5 * Math.sin(TAU * i / m),
    }));

    let gain = 0.6, sigma = Math.max(2.0, m * 0.25);
    for (let ep = 0; ep < 60; ep++) {
      for (let step = 0; step < n; step++) {
        const tIdx = (step * 7 + ep) % n;
        const tx = targets[tIdx].x, ty = targets[tIdx].y;
        let win = 0, bestD2 = Infinity;
        for (let k = 0; k < m; k++) {
          const d2 = (ring[k].x - tx) ** 2 + (ring[k].y - ty) ** 2;
          if (d2 < bestD2) { bestD2 = d2; win = k; }
        }
        const dx = ring[win].x - tx, dy = ring[win].y - ty;
        const d = Math.hypot(dx, dy);
        const gx = (d > diskRadius && d > 1e-9) ? tx + dx * diskRadius / d : ring[win].x;
        const gy = (d > diskRadius && d > 1e-9) ? ty + dy * diskRadius / d : ring[win].y;
        const lim = Math.max(1, Math.floor(3.0 * sigma));
        for (let k = 0; k < m; k++) {
          const rd = Math.min(Math.abs(k - win), m - Math.abs(k - win));
          if (rd <= lim) {
            const rate = gain * Math.exp(-(rd * rd) / (2 * sigma * sigma));
            ring[k].x += rate * (gx - ring[k].x);
            ring[k].y += rate * (gy - ring[k].y);
          }
        }
      }
      sigma = Math.max(0.8, sigma * 0.94);
      gain = Math.max(0.08, gain * 0.96);
    }

    const assigned = targets.map((t, i) => {
      let bestK = 0, bestD2 = Infinity;
      for (let k = 0; k < m; k++) {
        const d2 = (ring[k].x - t.x) ** 2 + (ring[k].y - t.y) ** 2;
        if (d2 < bestD2) { bestD2 = d2; bestK = k; }
      }
      return { k: bestK, idx: i, wp: projectIntoDisk(ring[bestK], t, diskRadius) };
    });
    assigned.sort((a, b) => (a.k - b.k) || (a.idx - b.idx));
    return { order: assigned.map((a) => a.idx), waypoints: assigned.map((a) => a.wp) };
  }

  function solveBezierTour(opts) {
    const targets = opts.targets;
    const diskRadius = opts.diskRadius !== undefined ? opts.diskRadius : 1.0;
    const vMax = opts.vMax !== undefined ? opts.vMax : 8.0;
    const aMax = opts.aMax !== undefined ? opts.aMax : 3.0;
    const handleScale = opts.handleScale !== undefined ? opts.handleScale : 0.35;
    const refineSweeps = opts.refineSweeps !== undefined ? opts.refineSweeps : 6;
    const n = targets.length;
    if (n < 3) return null;

    const init = gsoaOrderAndInit(targets, diskRadius);
    const order = init.order;
    const waypoints = init.waypoints;
    const orderedCenters = order.map((i) => targets[i]);

    function evalWps(wps, hs) {
      const segs = buildBezierSegments(wps, hs);
      return { prof: evaluateVelocityProfile(segs, vMax, aMax, 20), segs };
    }

    let best = evalWps(waypoints, handleScale);
    let bestT = best.prof.time;

    if (diskRadius > 1e-6) {
      let stepSize = diskRadius * 0.55;
      const dirs = [
        [1, 0], [-1, 0], [0, 1], [0, -1],
        [0.70710678, 0.70710678], [-0.70710678, 0.70710678],
        [0.70710678, -0.70710678], [-0.70710678, -0.70710678],
      ];
      for (let sw = 0; sw < refineSweeps; sw++) {
        let improved = false;
        for (let i = 0; i < n; i++) {
          const baseWp = waypoints[i];
          let bestLocal = baseWp;
          for (let d = 0; d < dirs.length; d++) {
            const trial = projectIntoDisk(
              { x: baseWp.x + stepSize * dirs[d][0], y: baseWp.y + stepSize * dirs[d][1] },
              orderedCenters[i], diskRadius
            );
            if (Math.hypot(trial.x - baseWp.x, trial.y - baseWp.y) < 1e-6) continue;
            waypoints[i] = trial;
            const cand = evalWps(waypoints, handleScale);
            if (cand.prof.time + 1e-5 < bestT) {
              bestT = cand.prof.time; best = cand; bestLocal = trial; improved = true;
            }
          }
          waypoints[i] = bestLocal;
        }
        stepSize *= 0.55;
        if (!improved && stepSize < 0.04 * diskRadius) break;
      }
    }

    let bestHs = handleScale;
    const hsChoices = [0.22, 0.28, 0.35, 0.42, 0.48];
    for (let i = 0; i < hsChoices.length; i++) {
      const cand = evalWps(waypoints, hsChoices[i]);
      if (cand.prof.time + 1e-5 < bestT) { bestT = cand.prof.time; best = cand; bestHs = hsChoices[i]; }
    }

    const centerSegs = buildBezierSegments(orderedCenters, bestHs);
    const centerProf = evaluateVelocityProfile(centerSegs, vMax, aMax, 20);

    return {
      order, waypoints, handleScale: bestHs,
      segments: best.segs, profile: best.prof,
      centerSegments: centerSegs, centerProfile: centerProf,
      vMax, aMax,
    };
  }

  global.BezierSurveillance = {
    TAU,
    cubicBezierPoint,
    buildBezierSegments,
    evaluateVelocityProfile,
    solveBezierTour,
  };
})(typeof window !== 'undefined' ? window : globalThis);
