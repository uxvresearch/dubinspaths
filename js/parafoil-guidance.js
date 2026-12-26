// Autonomous parafoil terminal guidance using Modified Dubins Paths
// (B. J. Rademacher, P. Lu, A. L. Strahan, and C. J. Cerimele, JGCD 2009, doi:10.2514/1.44862).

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

  function parafoilTurnParams(sigma, vG, glideRatio) {
    const tanGamG = 1.0 / glideRatio;
    const gamG = Math.atan(tanGamG);
    const cosS = Math.cos(sigma);
    const tanGam = tanGamG / cosS;
    const gam = Math.atan(tanGam);
    const v = vG * Math.sqrt(Math.cos(gam) / (Math.cos(gamG) * cosS));
    const r = (v * v * Math.cos(gam)) / (G_ACCEL * Math.tan(sigma));
    return {
      sigma, tanGamG, tanGam, gamG, gam, vG, v, r,
      sinkTurn: v * Math.sin(gam),
      sinkStraight: vG * Math.sin(gamG),
    };
  }

  function dubinsWordAtRadius(p0, p1, r, word) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const dist = Math.hypot(dx, dy);
    const d = dist / r;
    const th = dist > 1e-12 ? Math.atan2(dy, dx) : p0.th;
    const a = mod2pi(p0.th - th);
    const b = mod2pi(p1.th - th);
    const ca = Math.cos(a), sa = Math.sin(a);
    const cb = Math.cos(b), sb = Math.sin(b);
    const cAb = Math.cos(a - b);

    if (word === 'LSL') {
      const tmp = 2 + d * d - 2 * cAb + 2 * d * (sa - sb);
      if (tmp < 0) return null;
      const p = Math.sqrt(tmp), ang = Math.atan2(cb - ca, d + sa - sb);
      const t = snap(mod2pi(-a + ang)), q = snap(mod2pi(b - ang));
      return { word, r, t, p, q, turnAng: t + q, straight: r * p };
    }
    if (word === 'RSR') {
      const tmp = 2 + d * d - 2 * cAb + 2 * d * (sb - sa);
      if (tmp < 0) return null;
      const p = Math.sqrt(tmp), ang = Math.atan2(ca - cb, d - sa + sb);
      const t = snap(mod2pi(a - ang)), q = snap(mod2pi(-b + ang));
      return { word, r, t, p, q, turnAng: t + q, straight: r * p };
    }
    if (word === 'LSR') {
      const tmp = -2 + d * d + 2 * cAb + 2 * d * (sa + sb);
      if (tmp < 0) return null;
      const p = Math.sqrt(tmp), ang = Math.atan2(-ca - cb, d + sa + sb) - Math.atan2(-2, p);
      const t = snap(mod2pi(-a + ang)), q = snap(mod2pi(-b + ang));
      return { word, r, t, p, q, turnAng: t + q, straight: r * p };
    }
    if (word === 'RSL') {
      const tmp = -2 + d * d + 2 * cAb - 2 * d * (sa + sb);
      if (tmp < 0) return null;
      const p = Math.sqrt(tmp), ang = Math.atan2(ca + cb, d - sa - sb) - Math.atan2(2, p);
      const t = snap(mod2pi(a - ang)), q = snap(mod2pi(b - ang));
      return { word, r, t, p, q, turnAng: t + q, straight: r * p };
    }
    if (word === 'RLR') {
      const tmp = (6 - d * d + 2 * cAb + 2 * d * (sa - sb)) / 8;
      if (Math.abs(tmp) > 1) return null;
      const p = snap(mod2pi(TAU - Math.acos(tmp)));
      const t = snap(mod2pi(a - Math.atan2(ca - cb, d - sa + sb) + 0.5 * p));
      const q = snap(mod2pi(a - b - t + p));
      return { word, r, t, p, q, turnAng: t + p + q, straight: 0 };
    }
    if (word === 'LRL') {
      const tmp = (6 - d * d + 2 * cAb + 2 * d * (sb - sa)) / 8;
      if (Math.abs(tmp) > 1) return null;
      const p = snap(mod2pi(TAU - Math.acos(tmp)));
      const t = snap(mod2pi(-a + Math.atan2(-ca + cb, d + sa - sb) + 0.5 * p));
      const q = snap(mod2pi(b - a - t + p));
      return { word, r, t, p, q, turnAng: t + p + q, straight: 0 };
    }
    return null;
  }

  function pathAltitudeDrop(cand, tp, extraCircles) {
    const turnRad = cand.turnAng + extraCircles * TAU;
    const tauTurn = tp.r * tp.tanGam * turnRad;
    const tauStr = cand.straight * tp.tanGamG;
    return { tau: tauTurn + tauStr, time: tauTurn / tp.sinkTurn + tauStr / tp.sinkStraight };
  }

  function planParafoil(opts) {
    const x0 = opts.x0, y0 = opts.y0, psi0 = opts.psi0, h0 = opts.h0;
    const vG = opts.vG !== undefined ? opts.vG : 12.0;
    const glideRatio = opts.glideRatio !== undefined ? opts.glideRatio : 3.0;
    const sigmaMaxDeg = opts.sigmaMaxDeg !== undefined ? opts.sigmaMaxDeg : 45.0;
    const windSpeed = opts.windSpeed !== undefined ? opts.windSpeed : 3.0;
    const windDirDeg = opts.windDirDeg !== undefined ? opts.windDirDeg : 180.0;

    const sigmaMax = sigmaMaxDeg * Math.PI / 180.0;
    const windRad = windDirDeg * Math.PI / 180.0;
    const wx = windSpeed * Math.cos(windRad);
    const wy = windSpeed * Math.sin(windRad);

    const tpMax = parafoilTurnParams(sigmaMax, vG, glideRatio);
    const tEstG = h0 / tpMax.sinkStraight;

    function evalWordSigma(w, sig, extraK) {
      const tp = parafoilTurnParams(sig, vG, glideRatio);
      let tFlt = tEstG, c = null, drop = null, converged = false;
      for (let it = 0; it < 30; it++) {
        c = dubinsWordAtRadius({ x: x0 + wx * tFlt, y: y0 + wy * tFlt, th: psi0 }, { x: 0, y: 0, th: 0 }, tp.r, w);
        if (!c) return null;
        drop = pathAltitudeDrop(c, tp, extraK);
        if (Math.abs(drop.time - tFlt) < 1e-10) { tFlt = drop.time; converged = true; break; }
        tFlt = drop.time;
      }
      if (!converged && Math.abs(drop.time - tFlt) > 1e-4) return null;
      return { f: drop.tau - h0, tau: drop.tau, cand: c, tp, tFlt, xw: x0 + wx * tFlt, yw: y0 + wy * tFlt };
    }

    const wordsOrder = ['RSR', 'LSL', 'RSL', 'LSR', 'LRL', 'RLR'];
    let minCand = null, minTau = Infinity, minXw0 = x0 + wx * tEstG, minYw0 = y0 + wy * tEstG;
    for (let i = 0; i < wordsOrder.length; i++) {
      const resMax = evalWordSigma(wordsOrder[i], sigmaMax, 0);
      if (!resMax) continue;
      if (resMax.tau < minTau) {
        minTau = resMax.tau;
        minCand = resMax.cand;
        minXw0 = resMax.xw;
        minYw0 = resMax.yw;
      }
    }

    const altCircle = TAU * tpMax.r * tpMax.tanGam;
    const altMargin = h0 - minTau;
    const eta = altMargin / altCircle;

    if (!minCand || altMargin < -1e-6) {
      return { feasible: false, altMargin, eta, minTau, minWord: minCand ? minCand.word : null, xw0: minXw0, yw0: minYw0, wx, wy, tpMax, minCand };
    }

    const searchWords = [minCand.word].concat(wordsOrder.filter((w) => w !== minCand.word));
    const kStart = Math.max(0, Math.floor(eta));
    const kRaw = kStart === 0 ? [0, 1] : [0, kStart, kStart - 1, kStart + 1];
    const seenK = [];
    kRaw.forEach((k) => { if (k >= 0 && seenK.indexOf(k) < 0) seenK.push(k); });

    let chosen = null;
    const sigLoGlobal = 1.5 * Math.PI / 180.0;

    for (let ki = 0; ki < seenK.length && !chosen; ki++) {
      const extraK = seenK[ki];
      for (let wi = 0; wi < searchWords.length && !chosen; wi++) {
        const w = searchWords[wi];
        const nScan = 80;
        let prevS = null, prevRes = null, found = null;
        for (let i = 0; i <= nScan; i++) {
          const s = sigmaMax * Math.pow(sigLoGlobal / sigmaMax, i / nScan);
          const res = evalWordSigma(w, s, extraK);
          const fval = res ? res.f : null;
          if (fval !== null && Math.abs(fval) < 1e-4) { found = { s, res }; break; }
          if (fval !== null && prevRes !== null) {
            const prevF = prevRes.f;
            const continuousBranch = Math.abs(res.cand.t - prevRes.cand.t) < 1.5
              && Math.abs(res.cand.q - prevRes.cand.q) < 1.5;
            if (continuousBranch && prevF * fval <= 0) {
              let lo = s, hi = prevS, flo = fval;
              for (let it = 0; it < 55; it++) {
                const mid = 0.5 * (lo + hi);
                const rm = evalWordSigma(w, mid, extraK);
                if (!rm) break;
                if (Math.abs(rm.f) < 1e-6 || Math.abs(hi - lo) < 1e-11) { found = { s: mid, res: rm }; break; }
                if (flo * rm.f <= 0) hi = mid;
                else { lo = mid; flo = rm.f; }
              }
              if (!found) {
                const rm = evalWordSigma(w, 0.5 * (lo + hi), extraK);
                if (rm && Math.abs(rm.f) < 1e-2) found = { s: 0.5 * (lo + hi), res: rm };
              }
              if (found) break;
            }
          }
          prevS = s; prevRes = res;
        }
        if (found) {
          chosen = {
            feasible: true,
            word: w,
            sigmaDeg: found.s * 180.0 / Math.PI,
            radius: found.res.tp.r,
            extraCircles: extraK,
            flightTime: found.res.tFlt,
            altMargin, eta, minTau,
            cand: found.res.cand,
            tp: found.res.tp,
            xw0: found.res.xw,
            yw0: found.res.yw,
            wx, wy, h0, x0, y0, psi0,
            tpMax, minCand,
          };
        }
      }
    }

    if (!chosen) {
      return { feasible: false, altMargin, eta, minTau, minWord: minCand ? minCand.word : null, xw0: minXw0, yw0: minYw0, wx, wy, tpMax, minCand };
    }
    return chosen;
  }

  function sampleParafoilTrajectory(plan, nPerSeg) {
    if (!plan || !plan.feasible) return [];
    const cand = plan.cand, tp = plan.tp, r = tp.r;
    const wx = plan.wx, wy = plan.wy, tTot = plan.flightTime;
    const baseN = nPerSeg || 32;

    const segs = [];
    if (plan.extraCircles > 0) segs.push({ kind: cand.word[0], hlen: plan.extraCircles * TAU * r, isTurn: true });
    const params = [cand.t, cand.p, cand.q];
    for (let i = 0; i < 3; i++) {
      if (params[i] > 1e-10) segs.push({ kind: cand.word[i], hlen: params[i] * r, isTurn: cand.word[i] !== 'S' });
    }

    let xw = plan.xw0, yw = plan.yw0, psi = plan.psi0, h = plan.h0, t = 0;
    const pts = [{ t, x: xw - wx * tTot, y: yw - wy * tTot, xw, yw, h, psi: mod2pi(psi) }];

    for (let si = 0; si < segs.length; si++) {
      const sg = segs[si];
      const n = Math.max(6, Math.floor(baseN * Math.max(1.0, sg.hlen / (r * 1.5))));
      const ds = sg.hlen / n;
      const tanG = sg.isTurn ? tp.tanGam : tp.tanGamG;
      const sink = sg.isTurn ? tp.sinkTurn : tp.sinkStraight;
      const dh = ds * tanG;
      const dt = dh / sink;
      for (let m = 0; m < n; m++) {
        if (!sg.isTurn) {
          xw += ds * Math.cos(psi);
          yw += ds * Math.sin(psi);
        } else {
          const sgn = sg.kind === 'L' ? 1 : -1;
          const nxt = psi + sgn * ds / r;
          xw += sgn * r * (Math.sin(nxt) - Math.sin(psi));
          yw -= sgn * r * (Math.cos(nxt) - Math.cos(psi));
          psi = nxt;
        }
        h -= dh;
        t += dt;
        pts.push({ t, x: xw - wx * (tTot - t), y: yw - wy * (tTot - t), xw, yw, h: Math.max(0, h), psi: mod2pi(psi) });
      }
    }
    return pts;
  }

  global.ParafoilGuidance = {
    TAU,
    G_ACCEL,
    parafoilTurnParams,
    dubinsWordAtRadius,
    planParafoil,
    sampleParafoilTrajectory,
  };
})(typeof window !== 'undefined' ? window : globalThis);
