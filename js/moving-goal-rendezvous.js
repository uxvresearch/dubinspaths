// Speed-varying minimum-time rendezvous with a moving and maneuvering target.
// Follows Levin and DeLaurentis (JGCD, 2026) and Levin (Purdue Ph.D. thesis, 2025, Ch. 6):
// decoupled constant-curvature Dubins path + 7-arc axial speed profile + scalar residual root search.

const MovingGoalRendezvous = (() => {
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  const TWO_PI = 2 * Math.PI;
  const EPS = 1e-9;

  // Integrate the target kinematics:
  //   xdot = v cos(th), ydot = v sin(th), thdot = aLat / v, vdot = aX
  function rk4Step(s, h, aX, aLat) {
    const f = (x, y, th, v) => {
      const vs = Math.max(v, 1e-3);
      return [vs * Math.cos(th), vs * Math.sin(th), aLat / vs, aX];
    };
    const k1 = f(s.x, s.y, s.th, s.v);
    const k2 = f(s.x + 0.5 * h * k1[0], s.y + 0.5 * h * k1[1], s.th + 0.5 * h * k1[2], s.v + 0.5 * h * k1[3]);
    const k3 = f(s.x + 0.5 * h * k2[0], s.y + 0.5 * h * k2[1], s.th + 0.5 * h * k2[2], s.v + 0.5 * h * k2[3]);
    const k4 = f(s.x + h * k3[0], s.y + h * k3[1], s.th + h * k3[2], s.v + h * k3[3]);
    return {
      t: s.t + h,
      x: s.x + (h / 6) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
      y: s.y + (h / 6) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
      th: s.th + (h / 6) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
      v: s.v + (h / 6) * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]),
    };
  }

  function targetState(t, target, maxStep = 0.05) {
    if (t <= 0) return { t: 0, x: target.x, y: target.y, th: target.th, v: target.v };
    if (Math.abs(target.aX) < EPS && Math.abs(target.aLat) < EPS) {
      return {
        t,
        x: target.x + target.v * Math.cos(target.th) * t,
        y: target.y + target.v * Math.sin(target.th) * t,
        th: target.th,
        v: target.v,
      };
    }
    const n = Math.max(1, Math.ceil(t / maxStep));
    const h = t / n;
    let s = { t: 0, x: target.x, y: target.y, th: target.th, v: target.v };
    for (let i = 0; i < n; i++) {
      if (s.v <= 1) break;
      s = rk4Step(s, h, target.aX, target.aLat);
    }
    return s;
  }

  function sampleTarget(tEnd, target, n = 200) {
    const pts = [{ t: 0, x: target.x, y: target.y, th: target.th, v: target.v }];
    if (tEnd <= 0 || n <= 0) return pts;
    const dt = tEnd / n;
    const sub = Math.max(1, Math.ceil(dt / 0.05));
    const h = dt / sub;
    let s = pts[0];
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < sub; j++) {
        if (s.v <= 1) break;
        s = rk4Step(s, h, target.aX, target.aLat);
      }
      pts.push(s);
    }
    return pts;
  }

  // 7-arc axial speed profile compatible with a constant-radius Dubins path (Sec. 6.3, Eqs. 6.25-6.32).
  // Returns null if Vref > Vmax or minimum arclength d_x1 + d_x7 exceeds total path length dlat.
  function axialSpeedProfile(word, segs, v0, vf, vMax, aXMin, aXMax) {
    const [d1, d2, d3] = segs;
    const dlat = d1 + d2 + d3;
    const vRef = Math.max(v0, vf);
    if (vRef > vMax + 1e-6 || v0 <= 0 || vf <= 0 || aXMax <= 0 || aXMin >= 0) return null;

    // Arc 1: accelerate v0 -> vRef at aXMax; Arc 7: decelerate vRef -> vf at aXMin
    const dx1 = vRef > v0 ? (vRef * vRef - v0 * v0) / (2 * aXMax) : 0;
    const dx7 = vf < vRef ? (vf * vf - vRef * vRef) / (2 * aXMin) : 0;

    // Minimum required arclength (Eq. 6.26)
    if (dx1 + dx7 > dlat + 1e-7) return null;

    // Holding arcs 2 and 6 on the turn segments (Eqs. 6.27-6.28)
    let dx2 = 0, dx6 = 0;
    if (v0 <= vf) {
      dx2 = Math.max(d1 - dx1, 0);
      const ddx6 = Math.max(dx1 - d1 - d2, 0);
      dx6 = Math.max(d3 - ddx6, 0);
    } else {
      dx6 = Math.max(d3 - dx7, 0);
      const ddx2 = Math.max(dx7 - d3 - d2, 0);
      dx2 = Math.max(d1 - ddx2, 0);
    }

    // Remaining arclength on the middle segment (Eq. 6.29)
    const dz = Math.max(0, dlat - dx1 - dx2 - dx6 - dx7);
    const isCSC = word[1] === 'S';

    let vPeak = vRef, dx3 = 0, dx4 = 0, dx5 = 0;
    if (isCSC && dz > 1e-9 && vMax > vRef + 1e-9) {
      // Zoom up to vPeak <= vMax and brake back to vRef before the final turn (Eqs. 6.30-6.31)
      const dx3Bar = (-aXMin * dz) / (aXMax - aXMin);
      const vf3Bar = Math.sqrt(Math.max(vRef * vRef, vRef * vRef + 2 * dx3Bar * aXMax));
      vPeak = Math.min(vMax, vf3Bar);
      dx3 = Math.max(0, (vPeak * vPeak - vRef * vRef) / (2 * aXMax));
      dx5 = Math.max(0, (vRef * vRef - vPeak * vPeak) / (2 * aXMin));
      dx4 = Math.max(0, dz - dx3 - dx5);
    } else {
      // CCC paths (or no room / no speed headroom to zoom): cruise at vRef
      dx4 = dz;
    }

    const raw = [
      [1, dx1, v0, vRef, aXMax],
      [2, dx2, vRef, vRef, 0],
      [3, dx3, vRef, vPeak, aXMax],
      [4, dx4, vPeak, vPeak, 0],
      [5, dx5, vPeak, vRef, aXMin],
      [6, dx6, vRef, vRef, 0],
      [7, dx7, vRef, vf, aXMin],
    ];

    const arcs = [];
    let tCum = 0, dCum = 0;
    const activeArcs = [];
    for (const [index, d, va, vb, ax] of raw) {
      const dt = d > 1e-9 ? (2 * d) / (va + vb) : 0;
      arcs.push({ index, d, v0: va, vf: vb, ax, dt, t0: tCum, t1: tCum + dt, d0: dCum, d1: dCum + d });
      if (d > 1e-4) activeArcs.push(index);
      tCum += dt;
      dCum += d;
    }

    return { tf: tCum, vRef, vPeak, dlat, dz: isCSC ? dz : 0, arcs, activeArcs };
  }

  // Evaluate all 6 Dubins candidates and their 7-arc travel times for a target pose at guessed time tHat.
  function evalAtState(start, tgt, params) {
    const vRef = Math.max(start.v, tgt.v);
    if (vRef > params.vMax + 1e-6 || tgt.v <= 1 || params.aLatMax <= 0) {
      return { r: NaN, vRef, byWord: {}, best: null };
    }
    const r = (vRef * vRef) / params.aLatMax;
    const dx = tgt.x - start.x;
    const dy = tgt.y - start.y;
    const D = Math.hypot(dx, dy) / r;
    const theta = Math.atan2(dy, dx);
    const alpha = DubinsCore.mod2pi(start.th - theta);
    const beta = DubinsCore.mod2pi(tgt.th - theta);
    const cands = DubinsCore.candidates(alpha, beta, D);

    const byWord = {};
    let best = null;
    for (const word of WORDS) {
      const tpq = cands[word];
      if (!tpq) continue;
      const segs = [tpq[0] * r, tpq[1] * r, tpq[2] * r];
      const profile = axialSpeedProfile(word, segs, start.v, tgt.v, params.vMax, params.aXMin, params.aXMax);
      if (!profile) continue;
      const entry = { word, tpq, segs, r, profile, tf: profile.tf };
      byWord[word] = entry;
      if (!best || entry.tf < best.tf) best = entry;
    }
    return { r, vRef, byWord, best };
  }

  // Refine a single word's residual eps_w(tHat) = tHat - t_{f,w}(tHat) = 0 on [tA, tB].
  function bisectWord(word, start, target, sA, tA, tB, eA, params) {
    let lo = tA, hi = tB, sLo = sA, eLo = eA;
    for (let iter = 0; iter < 42; iter++) {
      const mid = 0.5 * (lo + hi);
      const sMid = advanceTarget(sLo, mid - lo, target);
      const ev = evalAtState(start, sMid, params);
      const cand = ev.byWord[word];
      if (!cand) return null;
      const eMid = mid - cand.tf;
      if ((eLo <= 0 && eMid <= 0) || (eLo >= 0 && eMid >= 0)) {
        lo = mid; sLo = sMid; eLo = eMid;
      } else {
        hi = mid;
      }
      if (hi - lo < 1e-8) break;
    }
    const tRoot = 0.5 * (lo + hi);
    const sRoot = advanceTarget(sLo, tRoot - lo, target);
    const ev = evalAtState(start, sRoot, params);
    const cand = ev.byWord[word];
    if (!cand || Math.abs(tRoot - cand.tf) > 1e-3) return null;
    return {
      t: tRoot,
      word,
      r: cand.r,
      tpq: cand.tpq,
      segs: cand.segs,
      profile: cand.profile,
      start: { ...start },
      targetAtMeet: sRoot,
      residual: tRoot - cand.tf,
    };
  }

  function advanceTarget(s0, dt, target) {
    if (dt <= 0) return s0;
    const sub = Math.max(1, Math.ceil(dt / 0.05));
    const h = dt / sub;
    let s = s0;
    for (let i = 0; i < sub; i++) {
      if (s.v <= 1) break;
      s = rk4Step(s, h, target.aX, target.aLat);
    }
    return s;
  }

  // Scan tHat in [dt, tMax] to find the earliest continuous rendezvous root and build residual curves.
  function solve(start, target, params, tMax = 200, dt = 0.25) {
    const steps = Math.floor(tMax / dt);
    let sPrev = { t: 0, x: target.x, y: target.y, th: target.th, v: target.v };
    let evPrev = null;
    let bestRoot = null;
    let firstJump = null;
    const curve = [];
    const jumpThreshold = 5 * dt;

    for (let i = 1; i <= steps; i++) {
      const t = i * dt;
      const sCur = advanceTarget(sPrev, dt, target);
      if (sCur.v <= 2 || sCur.v > params.vMax + 1e-6) {
        if (sCur.v <= 2) break;
      }
      const evCur = evalAtState(start, sCur, params);

      // Record curve point for plotting
      const row = { t, epsMin: evCur.best ? t - evCur.best.tf : null, byWord: {} };
      for (const w of WORDS) {
        if (evCur.byWord[w]) row.byWord[w] = t - evCur.byWord[w].tf;
      }
      curve.push(row);

      if (evPrev) {
        // Check combined residual jump across zero (like Example 2 of Levin Ch. 6)
        if (!firstJump && evPrev.best && evCur.best) {
          const e0 = (t - dt) - evPrev.best.tf;
          const e1 = t - evCur.best.tf;
          if (e0 < 0 && e1 > 0 && Math.abs(evCur.best.tf - evPrev.best.tf) >= jumpThreshold) {
            firstJump = { t, eBefore: e0, eAfter: e1, wordBefore: evPrev.best.word, wordAfter: evCur.best.word };
          }
        }
        // Check each word's continuous sign change (Eq. 6.33)
        for (const w of WORDS) {
          const c0 = evPrev.byWord[w];
          const c1 = evCur.byWord[w];
          if (!c0 || !c1) continue;
          const e0 = (t - dt) - c0.tf;
          const e1 = t - c1.tf;
          if (((e0 <= 0 && e1 >= 0) || (e0 >= 0 && e1 <= 0)) && Math.abs(c1.tf - c0.tf) < jumpThreshold) {
            const root = bisectWord(w, start, target, sPrev, t - dt, t, e0, params);
            if (root && (!bestRoot || root.t < bestRoot.t)) {
              bestRoot = root;
            }
          }
        }
      }

      sPrev = sCur;
      evPrev = evCur;
    }

    return {
      solution: bestRoot,
      jump: firstJump,
      curve,
      tMax,
    };
  }

  // Evaluate exact vehicle pose at arc length s along a 3-segment Dubins path.
  function poseAtArclength(start, word, segs, r, s) {
    const types = { L: 1, S: 0, R: -1 };
    let rem = Math.max(0, Math.min(s, segs[0] + segs[1] + segs[2]));
    let x = start.x, y = start.y, th = start.th;
    for (let i = 0; i < 3; i++) {
      const letter = word[i];
      const len = segs[i];
      const take = i === 2 ? rem : Math.min(rem, len);
      const sgn = types[letter];
      if (letter === 'S') {
        x += take * Math.cos(th);
        y += take * Math.sin(th);
      } else {
        const dth = (sgn / r) * take;
        x += r * (Math.sin(th + dth) - Math.sin(th)) * sgn;
        y += r * (-Math.cos(th + dth) + Math.cos(th)) * sgn;
        th += dth;
      }
      if (rem <= len + 1e-9 || i === 2) {
        return { x, y, th, kappa: sgn / r, segIndex: i };
      }
      rem -= len;
    }
    return { x, y, th, kappa: 0, segIndex: 2 };
  }

  // Exact analytical state along the solved 7-arc speed-varying trajectory at time t in [0, sol.t].
  function stateAtTime(sol, t) {
    const tc = Math.max(0, Math.min(t, sol.t));
    const arcs = sol.profile.arcs;
    let arc = arcs[arcs.length - 1];
    for (let i = 0; i < arcs.length; i++) {
      if (arcs[i].dt > 0 && tc <= arcs[i].t1 + 1e-9) {
        arc = arcs[i];
        break;
      }
    }
    const tau = Math.max(0, Math.min(tc - arc.t0, arc.dt));
    const v = arc.v0 + arc.ax * tau;
    const d = arc.d0 + arc.v0 * tau + 0.5 * arc.ax * tau * tau;
    const pose = poseAtArclength(sol.start, sol.word, sol.segs, sol.r, d);
    return {
      t: tc,
      d,
      v,
      ax: arc.ax,
      x: pose.x,
      y: pose.y,
      th: pose.th,
      kappa: pose.kappa,
      aLat: pose.kappa * v * v,
      arcIndex: arc.index,
      segIndex: pose.segIndex,
    };
  }

  function sampleTrajectory(sol, n = 360) {
    const pts = [];
    for (let i = 0; i <= n; i++) {
      pts.push(stateAtTime(sol, (sol.t * i) / n));
    }
    return pts;
  }

  return {
    WORDS,
    targetState,
    sampleTarget,
    axialSpeedProfile,
    evalAtState,
    solve,
    poseAtArclength,
    stateAtTime,
    sampleTrajectory,
  };
})();
