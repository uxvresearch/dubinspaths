// 3D Dubins airplane inspection tours with visibility volumes and dwell time
// (C. Hague, A. Willis, D. Maity, and A. Wolek, JAIS 2026, doi:10.2514/1.I011541).

(function (global) {
  'use strict';

  const TAU = 2 * Math.PI;

  function mod2pi(a) {
    return ((a % TAU) + TAU) % TAU;
  }

  function snap(a) {
    return TAU - a < 1e-7 ? 0.0 : a;
  }

  function dubins2D(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const dist = Math.hypot(dx, dy);
    const d = dist / r;
    const dth = mod2pi(p1.th - p0.th);
    if (d < 1e-7 && Math.min(dth, TAU - dth) < 1e-7) {
      return { word: 'LSL', t: 0, p: 0, q: 0, length: 0, r };
    }
    const th = Math.atan2(dy, dx);
    const a = mod2pi(p0.th - th);
    const b = mod2pi(p1.th - th);
    const ca = Math.cos(a), sa = Math.sin(a);
    const cb = Math.cos(b), sb = Math.sin(b);
    const cAb = Math.cos(a - b);

    let best = null;
    function consider(word, t, p, q) {
      if (t < -1e-9 || p < -1e-9 || q < -1e-9) return;
      const t0 = snap(Math.max(0, t));
      const p0v = word[1] === 'S' ? Math.max(0, p) : snap(Math.max(0, p));
      const q0 = snap(Math.max(0, q));
      const length = r * (t0 + p0v + q0);
      if (!best || length < best.length) {
        best = { word, t: t0, p: p0v, q: q0, length, r };
      }
    }

    let tmp = 2 + d * d - 2 * cAb + 2 * d * (sa - sb);
    if (tmp >= 0) {
      const p = Math.sqrt(tmp);
      const ang = Math.atan2(cb - ca, d + sa - sb);
      consider('LSL', mod2pi(-a + ang), p, mod2pi(b - ang));
    }

    tmp = 2 + d * d - 2 * cAb + 2 * d * (sb - sa);
    if (tmp >= 0) {
      const p = Math.sqrt(tmp);
      const ang = Math.atan2(ca - cb, d - sa + sb);
      consider('RSR', mod2pi(a - ang), p, mod2pi(-b + ang));
    }

    tmp = -2 + d * d + 2 * cAb + 2 * d * (sa + sb);
    if (tmp >= 0) {
      const p = Math.sqrt(tmp);
      const ang = Math.atan2(-ca - cb, d + sa + sb) - Math.atan2(-2, p);
      consider('LSR', mod2pi(-a + ang), p, mod2pi(-b + ang));
    }

    tmp = -2 + d * d + 2 * cAb - 2 * d * (sa + sb);
    if (tmp >= 0) {
      const p = Math.sqrt(tmp);
      const ang = Math.atan2(ca + cb, d - sa - sb) - Math.atan2(2, p);
      consider('RSL', mod2pi(a - ang), p, mod2pi(b - ang));
    }

    tmp = (6 - d * d + 2 * cAb + 2 * d * (sa - sb)) / 8;
    if (Math.abs(tmp) <= 1) {
      const p = mod2pi(TAU - Math.acos(tmp));
      const t = mod2pi(a - Math.atan2(ca - cb, d - sa + sb) + 0.5 * p);
      consider('RLR', t, p, mod2pi(a - b - t + p));
    }

    tmp = (6 - d * d + 2 * cAb + 2 * d * (sb - sa)) / 8;
    if (Math.abs(tmp) <= 1) {
      const p = mod2pi(TAU - Math.acos(tmp));
      const t = mod2pi(-a + Math.atan2(-ca + cb, d + sa - sb) + 0.5 * p);
      consider('LRL', t, p, mod2pi(b - a - t + p));
    }

    return best;
  }

  function sampleDubins2D(p0, path, s) {
    let x = p0.x, y = p0.y, th = p0.th;
    const r = path.r;
    let rem = Math.max(0, Math.min(s, path.length));
    const params = [path.t, path.p, path.q];
    for (let i = 0; i < 3; i++) {
      const letter = path.word[i];
      const seg = params[i] * r;
      const step = Math.min(rem, seg);
      if (step > 0) {
        if (letter === 'S') {
          x += step * Math.cos(th);
          y += step * Math.sin(th);
        } else {
          const sgn = letter === 'L' ? 1 : -1;
          const nxt = th + sgn * step / r;
          x += sgn * r * (Math.sin(nxt) - Math.sin(th));
          y -= sgn * r * (Math.cos(nxt) - Math.cos(th));
          th = nxt;
        }
        rem -= step;
      }
      if (rem <= 1e-12) break;
    }
    return { x, y, th: mod2pi(th) };
  }

  function verticalCscOk(z0, g0, z1, g1, sh, rv, gMin, gMax) {
    const vpath = dubins2D({ x: 0, y: z0, th: g0 }, { x: sh, y: z1, th: g1 }, rv);
    if (!vpath) return null;
    const nChk = 24;
    let prevS = -1e-9;
    for (let m = 0; m <= nChk; m++) {
      const sv = vpath.length * m / nChk;
      const pt = sampleDubins2D({ x: 0, y: z0, th: g0 }, vpath, sv);
      let pitch = pt.th;
      if (pitch > Math.PI) pitch -= TAU;
      if (pitch < gMin - 1e-4 || pitch > gMax + 1e-4) return null;
      if (pt.x < prevS - 1e-4) return null;
      prevS = pt.x;
    }
    return vpath;
  }

  function dubins3D(q0, q1, rhoMin, gMin, gMax) {
    const alphas = [0.5235987756, 0.35, 0.7853981634, 1.0471975512, 1.25];
    let best = null;
    const dz = q1.z - q0.z;

    for (let ai = 0; ai < alphas.length; ai++) {
      const ang = alphas[ai];
      const rh = rhoMin / Math.cos(ang);
      const rv = rhoMin / Math.sin(ang);
      const hpath = dubins2D({ x: q0.x, y: q0.y, th: q0.psi }, { x: q1.x, y: q1.y, th: q1.psi }, rh);
      if (!hpath) continue;
      const shBase = hpath.length;
      let sReq = 0;
      if (dz > 0) sReq = dz / Math.max(1e-6, Math.tan(gMax));
      else if (dz < 0) sReq = Math.abs(dz) / Math.max(1e-6, Math.tan(Math.abs(gMin)));
      const extraLoops = shBase < sReq ? Math.ceil((sReq - shBase) / (TAU * rh)) : 0;
      for (let lIdx = 0; lIdx < 2; lIdx++) {
        const loops = extraLoops + lIdx;
        const sh = shBase + loops * TAU * rh;
        const vpath = verticalCscOk(q0.z, q0.gam, q1.z, q1.gam, sh, rv, gMin, gMax);
        if (vpath) {
          if (!best || vpath.length < best.length) {
            best = { hpath, vpath, rh, rv, loops, length: vpath.length };
          }
          break;
        }
      }
    }

    if (!best) {
      const rh = 2.0 * rhoMin;
      const rv = 1.0 / Math.sqrt(1.0 / (rhoMin * rhoMin) - 1.0 / (rh * rh));
      const hpath = dubins2D({ x: q0.x, y: q0.y, th: q0.psi }, { x: q1.x, y: q1.y, th: q1.psi }, rh);
      for (let loops = 1; loops <= 12; loops++) {
        const sh = hpath.length + loops * TAU * rh;
        const vpath = verticalCscOk(q0.z, q0.gam, q1.z, q1.gam, sh, rv, gMin, gMax);
        if (vpath) {
          best = { hpath, vpath, rh, rv, loops, length: vpath.length };
          break;
        }
      }
    }
    return best;
  }

  function sampleDubins3D(q0, path3d, step) {
    const ds = step || 8.0;
    const vpath = path3d.vpath, hpath = path3d.hpath;
    const rh = path3d.rh, loops = path3d.loops;
    const n = Math.max(6, Math.ceil(vpath.length / ds));
    const pts = [];
    const loopLen = loops * TAU * rh;
    const loopDir = hpath.word[0] === 'L' ? 1.0 : -1.0;

    for (let m = 0; m <= n; m++) {
      const sv = vpath.length * m / n;
      const vp = sampleDubins2D({ x: 0, y: q0.z, th: q0.gam }, vpath, sv);
      let gam = vp.th;
      if (gam > Math.PI) gam -= TAU;
      let x, y, psi;
      if (vp.x <= loopLen && loops > 0) {
        const ang = q0.psi + loopDir * vp.x / rh;
        x = q0.x + loopDir * rh * (Math.sin(ang) - Math.sin(q0.psi));
        y = q0.y - loopDir * rh * (Math.cos(ang) - Math.cos(q0.psi));
        psi = mod2pi(ang);
      } else {
        const hp = sampleDubins2D({ x: q0.x, y: q0.y, th: q0.psi }, hpath, vp.x - loopLen);
        x = hp.x; y = hp.y; psi = hp.th;
      }
      pts.push({ x, y, z: vp.y, psi, gam });
    }
    return pts;
  }

  function modifiedEuclideanDist(p0, p1, gMin, gMax) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, dz = p1.z - p0.z;
    const eucl = Math.sqrt(dx * dx + dy * dy + dz * dz);
    if (Math.abs(dz) < 1e-12) return eucl;
    const gLim = dz > 0 ? gMax : Math.abs(gMin);
    return Math.max(Math.abs(dz) / Math.sin(gLim), eucl);
  }

  function segmentHitsBox3D(p0, p1, b) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, dz = p1.z - p0.z;
    let tmin = 0, tmax = 1;
    const axes = [
      [p0.x, dx, b.x0, b.x1],
      [p0.y, dy, b.y0, b.y1],
      [p0.z, dz, 0.0, b.h],
    ];
    for (let i = 0; i < 3; i++) {
      const orig = axes[i][0], delta = axes[i][1], lo = axes[i][2], hi = axes[i][3];
      if (Math.abs(delta) < 1e-12) {
        if (orig < lo || orig > hi) return false;
      } else {
        let t1 = (lo - orig) / delta;
        let t2 = (hi - orig) / delta;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
        if (t1 > tmin) tmin = t1;
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) return false;
      }
    }
    return tmax >= 1e-6 && tmin <= 1.0 - 1e-6;
  }

  function visibilityRadius(target, z, dMax, hView, camera, fovHalf) {
    const dz = z - target.z;
    if (dz < hView - 1e-9 || dz > dMax + 1e-9) return 0;
    const rSphere = Math.sqrt(Math.max(0, dMax * dMax - dz * dz));
    if (camera === 'downward') return Math.min(rSphere, dz * Math.tan(fovHalf));
    return rSphere;
  }

  function pointInVisibility(g, target, buildings, zMin, zMax, dMax, hView, camera, fovHalf) {
    if (g.z < zMin - 1e-9 || g.z > zMax + 1e-9) return false;
    const dz = g.z - target.z;
    if (dz < hView - 1e-9) return false;
    const dist = Math.sqrt((g.x - target.x) ** 2 + (g.y - target.y) ** 2 + dz * dz);
    if (dist > dMax + 1e-9) return false;
    if (camera === 'downward') {
      if (Math.hypot(g.x - target.x, g.y - target.y) > dz * Math.tan(fovHalf) + 1e-9) return false;
    }
    for (let i = 0; i < buildings.length; i++) {
      if (segmentHitsBox3D(target, g, buildings[i])) return false;
    }
    return true;
  }

  function sampleVisibilityVolume(target, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nPts, nPsi, dDwell) {
    let zLo = Math.max(zMin, target.z + hView);
    let rLo = visibilityRadius(target, zLo, dMax, hView, camera, fovHalf);
    if (dDwell > 0 && 2 * rLo < dDwell + 1e-6) {
      let bestZ = zLo, bestR = rLo;
      const zHi = Math.min(zMax, target.z + dMax - 1.0);
      for (let m = 1; m <= 15; m++) {
        const zt = zLo + (zHi - zLo) * m / 15.0;
        const rt = visibilityRadius(target, zt, dMax, hView, camera, fovHalf);
        if (rt > bestR) { bestZ = zt; bestR = rt; }
      }
      zLo = bestZ; rLo = bestR;
    }

    const poses = [];
    if (dDwell <= 1e-6) {
      for (let m = 0; m < nPts; m++) {
        const phi = TAU * m / nPts;
        let gx = target.x + rLo * Math.cos(phi);
        let gy = target.y + rLo * Math.sin(phi);
        if (!pointInVisibility({ x: gx, y: gy, z: zLo }, target, buildings, zMin, zMax, dMax, hView, camera, fovHalf)) {
          let ok = false;
          const fracs = [0.75, 0.5, 0.25, 0.0];
          for (let f = 0; f < fracs.length; f++) {
            const tx = target.x + fracs[f] * rLo * Math.cos(phi);
            const ty = target.y + fracs[f] * rLo * Math.sin(phi);
            if (pointInVisibility({ x: tx, y: ty, z: zLo }, target, buildings, zMin, zMax, dMax, hView, camera, fovHalf)) {
              gx = tx; gy = ty; ok = true; break;
            }
          }
          if (!ok) continue;
        }
        const psiTan = mod2pi(phi + 0.5 * Math.PI);
        for (let j = 0; j < nPsi; j++) {
          const psi = nPsi > 1 ? mod2pi(psiTan + j * Math.PI / (nPsi - 1)) : psiTan;
          const p = { x: gx, y: gy, z: zLo, psi, gam: 0.0 };
          poses.push({ inPose: p, outPose: p });
        }
      }
    } else {
      const halfD = 0.5 * dDwell;
      const chordR = Math.min(rLo, Math.max(0, rLo * 0.92));
      const maxOff = Math.sqrt(Math.max(0, chordR * chordR - halfD * halfD));
      const offsets = maxOff < 1e-3 ? [0] : [0, 0.65 * maxOff, -0.65 * maxOff];
      for (let m = 0; m < nPts; m++) {
        const psi = TAU * m / nPts;
        const ct = Math.cos(psi), st = Math.sin(psi);
        const nx = -st, ny = ct;
        for (let oi = 0; oi < offsets.length; oi++) {
          const off = offsets[oi];
          const cx = target.x + off * nx, cy = target.y + off * ny;
          const pIn = { x: cx - halfD * ct, y: cy - halfD * st, z: zLo };
          const pMid = { x: cx, y: cy, z: zLo };
          const pOut = { x: cx + halfD * ct, y: cy + halfD * st, z: zLo };
          if (
            pointInVisibility(pIn, target, buildings, zMin, zMax, dMax, hView, camera, fovHalf) &&
            pointInVisibility(pMid, target, buildings, zMin, zMax, dMax, hView, camera, fovHalf) &&
            pointInVisibility(pOut, target, buildings, zMin, zMax, dMax, hView, camera, fovHalf)
          ) {
            poses.push({
              inPose: { x: pIn.x, y: pIn.y, z: zLo, psi, gam: 0.0 },
              outPose: { x: pOut.x, y: pOut.y, z: zLo, psi, gam: 0.0 },
            });
          }
        }
      }
    }
    if (!poses.length) {
      const p = { x: target.x, y: target.y, z: zLo, psi: 0, gam: 0 };
      poses.push({ inPose: p, outPose: p });
    }
    return poses;
  }

  function bitCount(x) {
    let c = 0;
    while (x) { x &= x - 1; c++; }
    return c;
  }

  function orderMETSP(points, gMin, gMax) {
    const n = points.length;
    if (n <= 2) return points.map((_, i) => i);
    const cost = Array.from({ length: n }, (_, i) =>
      Array.from({ length: n }, (_, j) => modifiedEuclideanDist(points[i], points[j], gMin, gMax))
    );
    if (n <= 10) {
      const full = (1 << n) - 1;
      const dp = new Map();
      const parent = new Map();
      const key = (m, j) => (m << 4) | j;
      for (let j = 1; j < n; j++) {
        const mask = 1 | (1 << j);
        dp.set(key(mask, j), cost[0][j]);
        parent.set(key(mask, j), 0);
      }
      for (let sz = 3; sz <= n; sz++) {
        for (let mask = 1; mask <= full; mask += 2) {
          if (bitCount(mask) !== sz) continue;
          for (let j = 1; j < n; j++) {
            if (!(mask & (1 << j))) continue;
            const prevMask = mask ^ (1 << j);
            let bestV = Infinity, bestK = -1;
            for (let k = 1; k < n; k++) {
              if (!(prevMask & (1 << k))) continue;
              const v = dp.get(key(prevMask, k)) + cost[k][j];
              if (v < bestV) { bestV = v; bestK = k; }
            }
            dp.set(key(mask, j), bestV);
            parent.set(key(mask, j), bestK);
          }
        }
      }
      let bestTot = Infinity, last = 1;
      for (let j = 1; j < n; j++) {
        const v = dp.get(key(full, j)) + cost[j][0];
        if (v < bestTot) { bestTot = v; last = j; }
      }
      const order = [last];
      let mask = full;
      while (last !== 0) {
        const p = parent.get(key(mask, last));
        mask ^= (1 << last);
        order.push(p);
        last = p;
      }
      order.reverse();
      return order;
    }

    const unvis = new Set();
    for (let i = 1; i < n; i++) unvis.add(i);
    let order = [0];
    while (unvis.size) {
      const cur = order[order.length - 1];
      let nxt = -1, best = Infinity;
      unvis.forEach((j) => { if (cost[cur][j] < best) { best = cost[cur][j]; nxt = j; } });
      order.push(nxt);
      unvis.delete(nxt);
    }
    return order;
  }

  function bisectingAngleHeuristic(vertices, rhoMin, gMin, gMax) {
    const n = vertices.length;
    const poses = vertices.map((vc, i) => {
      const vp = vertices[(i - 1 + n) % n];
      const vn = vertices[(i + 1) % n];
      const ux = vc.x - vp.x, uy = vc.y - vp.y, uz = vc.z - vp.z;
      const wx = vn.x - vc.x, wy = vn.y - vc.y, wz = vn.z - vc.z;
      const un = Math.sqrt(ux * ux + uy * uy + uz * uz) || 1;
      const wn = Math.sqrt(wx * wx + wy * wy + wz * wz) || 1;
      const bx = ux / un + wx / wn, by = uy / un + wy / wn, bz = uz / un + wz / wn;
      const bn = Math.hypot(bx, by);
      let psi, gam;
      if (bn < 1e-9) { psi = mod2pi(Math.atan2(wy, wx)); gam = 0; }
      else { psi = mod2pi(Math.atan2(by, bx)); gam = Math.atan2(bz, bn); }
      gam = Math.max(gMin, Math.min(gMax, gam));
      return { x: vc.x, y: vc.y, z: vc.z, psi, gam };
    });

    let i = 0;
    while (i < n) {
      const vc = vertices[i], vn = vertices[(i + 1) % n];
      const wx = vn.x - vc.x, wy = vn.y - vc.y, wz = vn.z - vc.z;
      const dxy = Math.hypot(wx, wy);
      if (dxy < 4.0 * rhoMin && dxy > 1e-6) {
        const psi = mod2pi(Math.atan2(wy, wx));
        const gam = Math.max(gMin, Math.min(gMax, Math.atan2(wz, dxy)));
        poses[i].psi = psi; poses[i].gam = gam;
        poses[(i + 1) % n].psi = psi; poses[(i + 1) % n].gam = gam;
        i += 2;
      } else {
        i += 1;
      }
    }
    return poses;
  }

  function solveTour(opts) {
    const targets = opts.targets;
    const buildings = opts.buildings || [];
    const rhoMin = opts.rhoMin !== undefined ? opts.rhoMin : 40.0;
    const gMin = opts.gMin !== undefined ? opts.gMin : -Math.PI / 12;
    const gMax = opts.gMax !== undefined ? opts.gMax : Math.PI / 9;
    const zMin = opts.zMin !== undefined ? opts.zMin : 110.0;
    const zMax = opts.zMax !== undefined ? opts.zMax : 220.0;
    const dMax = opts.dMax !== undefined ? opts.dMax : 150.0;
    const hView = opts.hView !== undefined ? opts.hView : 50.0;
    const camera = opts.camera || 'gimballed';
    const fovHalf = opts.fovHalf !== undefined ? opts.fovHalf : 0.55;
    const dDwell = opts.dDwell !== undefined ? opts.dDwell : 0.0;
    const method = opts.method || 'edge';
    const nPts = opts.nPts || 8;
    const nPsi = opts.nPsi || 4;

    const n = targets.length;
    if (n < 2) return null;

    const samples = targets.map((t) =>
      sampleVisibilityVolume(
        t, buildings, zMin, zMax, dMax, hView, camera, fovHalf,
        nPts, (method === 'bisect' && dDwell <= 1e-6) ? 1 : nPsi,
        method === 'bisect' ? 0.0 : dDwell
      )
    );
    const repPts = targets.map((t) => ({ x: t.x, y: t.y, z: Math.max(zMin, t.z + hView) }));
    const order = orderMETSP(repPts, gMin, gMax);
    const orderedSamples = order.map((idx) => samples[idx]);

    if (method === 'bisect' && dDwell <= 1e-6) {
      let bestMetsp = Infinity;
      let bestVerts = null;
      const firstCands = orderedSamples[0];
      for (let s0 = 0; s0 < firstCands.length; s0++) {
        const p0 = firstCands[s0].inPose;
        let dp = new Array(firstCands.length).fill(Infinity);
        dp[s0] = 0;
        const back = [];
        for (let step = 1; step < n; step++) {
          const prevC = orderedSamples[step - 1], curC = orderedSamples[step];
          const newDp = new Array(curC.length).fill(Infinity);
          const ch = new Array(curC.length).fill(0);
          for (let bi = 0; bi < curC.length; bi++) {
            const pb = curC[bi].inPose;
            for (let ai = 0; ai < prevC.length; ai++) {
              const val = dp[ai] + modifiedEuclideanDist(prevC[ai].inPose, pb, gMin, gMax);
              if (val < newDp[bi]) { newDp[bi] = val; ch[bi] = ai; }
            }
          }
          dp = newDp;
          back.push(ch);
        }
        const lastC = orderedSamples[n - 1];
        for (let ai = 0; ai < lastC.length; ai++) {
          const tot = dp[ai] + modifiedEuclideanDist(lastC[ai].inPose, p0, gMin, gMax);
          if (tot < bestMetsp) {
            bestMetsp = tot;
            const idxs = [ai];
            for (let b = back.length - 1; b >= 0; b--) idxs.push(back[b][idxs[idxs.length - 1]]);
            idxs.reverse();
            bestVerts = idxs.map((ci, k) => orderedSamples[k][ci].inPose);
          }
        }
      }
      if (!bestVerts) return null;
      const poses = bisectingAngleHeuristic(bestVerts, rhoMin, gMin, gMax);
      const chosen = poses.map((p) => ({ inPose: p, outPose: p }));
      const legs = poses.map((p, i) => dubins3D(p, poses[(i + 1) % n], rhoMin, gMin, gMax));
      if (legs.some((l) => !l)) return null;
      const totalLength = legs.reduce((acc, l) => acc + l.length, 0);
      return { order, chosen, legs, totalLength, dwellLength: 0, lowerBound: bestMetsp };
    }

    // 3D-Edge sampling with cyclic DP over exact decoupled 3D Dubins legs
    const legTables = [];
    for (let step = 0; step < n; step++) {
      const cFrom = orderedSamples[step], cTo = orderedSamples[(step + 1) % n];
      const tbl = cFrom.map((a) => cTo.map((b) => dubins3D(a.outPose, b.inPose, rhoMin, gMin, gMax)));
      legTables.push(tbl);
    }

    let bestTotal = Infinity;
    let bestIdxs = null;
    const n0 = orderedSamples[0].length;
    for (let s0 = 0; s0 < n0; s0++) {
      let dp = new Array(n0).fill(Infinity);
      dp[s0] = 0;
      const back = [];
      for (let step = 1; step < n; step++) {
        const tbl = legTables[step - 1];
        const nPrev = orderedSamples[step - 1].length;
        const nCur = orderedSamples[step].length;
        const newDp = new Array(nCur).fill(Infinity);
        const ch = new Array(nCur).fill(0);
        for (let bi = 0; bi < nCur; bi++) {
          for (let ai = 0; ai < nPrev; ai++) {
            const leg = tbl[ai][bi];
            if (!leg) continue;
            const val = dp[ai] + leg.length;
            if (val < newDp[bi]) { newDp[bi] = val; ch[bi] = ai; }
          }
        }
        dp = newDp;
        back.push(ch);
      }
      const closeTbl = legTables[n - 1];
      for (let ai = 0; ai < orderedSamples[n - 1].length; ai++) {
        const leg = closeTbl[ai][s0];
        if (!leg) continue;
        const tot = dp[ai] + leg.length;
        if (tot < bestTotal) {
          bestTotal = tot;
          const idxs = [ai];
          for (let b = back.length - 1; b >= 0; b--) idxs.push(back[b][idxs[idxs.length - 1]]);
          idxs.reverse();
          bestIdxs = idxs;
        }
      }
    }

    if (!bestIdxs) return null;
    const chosen = bestIdxs.map((ci, k) => orderedSamples[k][ci]);
    const legs = bestIdxs.map((ci, k) => legTables[k][ci][bestIdxs[(k + 1) % n]]);
    const dwellLength = chosen.reduce((acc, c) =>
      acc + Math.hypot(c.outPose.x - c.inPose.x, c.outPose.y - c.inPose.y, c.outPose.z - c.inPose.z), 0);
    const totalLength = bestTotal + dwellLength;
    let lb = dwellLength;
    for (let k = 0; k < n; k++) {
      lb += modifiedEuclideanDist(chosen[k].outPose, chosen[(k + 1) % n].inPose, gMin, gMax);
    }
    return { order, chosen, legs, totalLength, dwellLength, lowerBound: lb };
  }

  global.DubinsAirplaneTSP = {
    TAU,
    mod2pi,
    dubins2D,
    dubins3D,
    sampleDubins3D,
    modifiedEuclideanDist,
    visibilityRadius,
    pointInVisibility,
    solveTour,
  };
})(typeof window !== 'undefined' ? window : globalThis);
