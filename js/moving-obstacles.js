// Time-optimal paths for a rectangular simple car among moving obstacles
// using the time-dependent Hamilton-Jacobi-Bellman formulation of
// C. Parkinson and M. Ceccia (ACC 2022, arXiv:2111.09951).

(function (global) {
  'use strict';

  const TAU = 2 * Math.PI;
  const CONTROLS = [
    [-1, -1],
    [-1, 0],
    [-1, 1],
    [1, -1],
    [1, 0],
    [1, 1],
    [0, 0],
  ];

  function mod2pi(a) {
    return ((a % TAU) + TAU) % TAU;
  }

  function wrapPi(a) {
    return (((a + Math.PI) % TAU) + TAU) % TAU - Math.PI;
  }

  function nearestInt(v) {
    return Math.floor(v + 0.5);
  }

  function rectHitsBox(x, y, th, d, rHalf, x0, x1, y0, y1) {
    const ct = Math.cos(th), st = Math.sin(th);
    const ac = Math.abs(ct), as = Math.abs(st);
    const hx = d * ac + rHalf * as;
    const hy = d * as + rHalf * ac;
    if (x + hx < x0 || x - hx > x1 || y + hy < y0 || y - hy > y1) return false;
    const bx = 0.5 * (x0 + x1) - x;
    const by = 0.5 * (y0 + y1) - y;
    const ex = 0.5 * (x1 - x0);
    const ey = 0.5 * (y1 - y0);
    if (Math.abs(bx * ct + by * st) > d + ex * ac + ey * as) return false;
    if (Math.abs(-bx * st + by * ct) > rHalf + ex * as + ey * ac) return false;
    return true;
  }

  function pointInSector(px, py, r1, r2, a0, span) {
    const rSq = px * px + py * py;
    if (rSq < r1 * r1 || rSq > r2 * r2) return false;
    const ang = mod2pi(Math.atan2(py, px) - a0);
    return ang <= span;
  }

  function scenarioObstacles(scenario, t, speed) {
    const sp = speed === undefined ? 1.0 : speed;
    if (scenario === 'sectors') {
      const w = 0.6 * sp;
      return {
        kind: 'sectors',
        items: [
          { r1: 0.28, r2: 0.43, a0: 0.55 * Math.PI + w * t, span: 0.42 * Math.PI, color: '#0b5394' },
          { r1: 0.28, r2: 0.43, a0: 1.55 * Math.PI + w * t, span: 0.42 * Math.PI, color: '#0b5394' },
          { r1: 0.55, r2: 0.70, a0: 0.05 * Math.PI + 3.0 * w * t, span: 0.42 * Math.PI, color: '#1c1c1c' },
          { r1: 0.55, r2: 0.70, a0: 1.05 * Math.PI + 3.0 * w * t, span: 0.42 * Math.PI, color: '#1c1c1c' },
        ],
      };
    }
    if (scenario === 'doorways') {
      const w = 1.1 * sp;
      const halfW = 0.04, gapH = 0.60;
      const walls = [
        { xc: -0.45, ph: 0.0 },
        { xc: 0.0, ph: Math.PI },
        { xc: 0.45, ph: 0.0 },
      ];
      const items = [];
      for (let m = 0; m < walls.length; m++) {
        const xc = walls[m].xc, ph = walls[m].ph;
        const yc = 0.48 * Math.sin(w * t + ph);
        const lo = yc - 0.5 * gapH, hi = yc + 0.5 * gapH;
        const dir = Math.cos(w * t + ph) >= 0 ? 1 : -1;
        if (lo > -1.0) items.push({ x0: xc - halfW, x1: xc + halfW, y0: -1.0, y1: lo, role: 'bar', dir });
        if (hi < 1.0) items.push({ x0: xc - halfW, x1: xc + halfW, y0: hi, y1: 1.0, role: 'bar', dir });
      }
      return { kind: 'boxes', items };
    }
    if (scenario === 'lane') {
      const vObs = 0.36 * sp;
      const items = [
        { x0: -1.0, x1: -0.58, y0: -1.0, y1: 1.0, role: 'wall' },
        { x0: 0.58, x1: 1.0, y0: -1.0, y1: 1.0, role: 'wall' },
      ];
      const yStarts = [0.05, -0.78];
      for (let m = 0; m < yStarts.length; m++) {
        const yc = yStarts[m] + vObs * t;
        items.push({ x0: 0.17, x1: 0.33, y0: yc - 0.14, y1: yc + 0.14, role: 'car' });
      }
      return { kind: 'boxes', items };
    }
    return { kind: 'none', items: [] };
  }

  function collides(x, y, th, d, rHalf, obs) {
    if (obs.kind === 'none') return false;
    const items = obs.items;
    if (obs.kind === 'boxes') {
      for (let m = 0; m < items.length; m++) {
        const b = items[m];
        if (rectHitsBox(x, y, th, d, rHalf, b.x0, b.x1, b.y0, b.y1)) return true;
      }
      return false;
    }
    if (obs.kind === 'sectors') {
      const rCar = Math.hypot(d, rHalf);
      const rPt = Math.hypot(x, y);
      if (rPt + rCar < 0.28 || rPt - rCar > 0.70) return false;
      const ct = Math.cos(th), st = Math.sin(th);
      const dx = d * ct, dy = d * st;
      const rx = -rHalf * st, ry = rHalf * ct;
      const ptsX = [x, x + dx + rx, x + dx - rx, x - dx + rx, x - dx - rx, x + dx, x - dx, x + rx, x - rx];
      const ptsY = [y, y + dy + ry, y + dy - ry, y - dy + ry, y - dy - ry, y + dy, y - dy, y + ry, y - ry];
      for (let p = 0; p < 9; p++) {
        const px = ptsX[p], py = ptsY[p];
        const rSq = px * px + py * py;
        if (rSq < 0.28 * 0.28 || rSq > 0.70 * 0.70) continue;
        const ang = Math.atan2(py, px);
        for (let m = 0; m < items.length; m++) {
          const s = items[m];
          if (rSq < s.r1 * s.r1 || rSq > s.r2 * s.r2) continue;
          if (mod2pi(ang - s.a0) <= s.span) return true;
        }
      }
      return false;
    }
    return false;
  }

  function solveHJB(opts) {
    const goal = opts.goal;
    const scenario = opts.scenario || 'sectors';
    const nx = opts.nx || 31;
    const ny = opts.ny || 31;
    const nth = opts.nth || 24;
    const W = opts.W !== undefined ? opts.W : 4.0;
    const d = opts.d !== undefined ? opts.d : 0.07;
    const rHalf = opts.rHalf !== undefined ? opts.rHalf : 0.04;
    const T = opts.T !== undefined ? opts.T : 5.0;
    const speed = opts.speed !== undefined ? opts.speed : 1.0;
    const cflSafety = opts.cflSafety !== undefined ? opts.cflSafety : 0.95;

    const dx = 2.0 / (nx - 1);
    const dy = 2.0 / (ny - 1);
    const dth = TAU / nth;
    const cflRate = (1.0 + W * d) / dx + (1.0 + W * d) / dy + W / dth;
    const dtMax = cflSafety / cflRate;
    const nt = Math.ceil(T / dtMax);
    const dt = T / nt;
    const cap = 2.0 * T;

    const ig = Math.max(1, Math.min(nx - 2, nearestInt((goal.x + 1.0) / dx)));
    const jg = Math.max(1, Math.min(ny - 2, nearestInt((goal.y + 1.0) / dy)));
    const kg = nearestInt(mod2pi(goal.th) / dth) % nth;
    const goalIdx = (ig * ny + jg) * nth + kg;

    const strideI = ny * nth;
    const c0Arr = new Float64Array(nth * 7);
    const axArr = new Float64Array(nth * 7);
    const ayArr = new Float64Array(nth * 7);
    const atArr = new Float64Array(nth * 7);
    const oiArr = new Int32Array(nth * 7);
    const ojArr = new Int32Array(nth * 7);
    const okArr = new Int32Array(nth * 7);

    for (let k = 0; k < nth; k++) {
      const th = k * dth;
      const ct = Math.cos(th), st = Math.sin(th);
      for (let c = 0; c < 7; c++) {
        const v = CONTROLS[c][0], w = CONTROLS[c][1];
        const aVal = v * ct - w * W * d * st;
        const bVal = v * st + w * W * d * ct;
        const ax = dt * Math.abs(aVal) / dx;
        const ay = dt * Math.abs(bVal) / dy;
        const at = dt * Math.abs(w) * W / dth;
        const ci = k * 7 + c;
        c0Arr[ci] = 1.0 - ax - ay - at;
        axArr[ci] = ax;
        ayArr[ci] = ay;
        atArr[ci] = at;
        oiArr[ci] = (aVal > 0 ? 1 : (aVal < 0 ? -1 : 0)) * strideI;
        ojArr[ci] = (bVal > 0 ? 1 : (bVal < 0 ? -1 : 0)) * nth;
        const dk = w > 0 ? 1 : (w < 0 ? -1 : 0);
        okArr[ci] = ((k + dk + nth) % nth) - k;
      }
    }

    const size = nx * ny * nth;
    const xs = new Float64Array(nx);
    const ys = new Float64Array(ny);
    const ths = new Float64Array(nth);
    for (let i = 0; i < nx; i++) xs[i] = -1.0 + i * dx;
    for (let j = 0; j < ny; j++) ys[j] = -1.0 + j * dy;
    for (let k = 0; k < nth; k++) ths[k] = k * dth;
    const rCar = Math.hypot(d, rHalf);

    const uSlices = new Array(nt + 1);
    let uNext = new Float64Array(size);
    uNext.fill(cap);
    uNext[goalIdx] = 0.0;
    uSlices[nt] = uNext;

    for (let n = nt - 1; n >= 0; n--) {
      const t = n * dt;
      const obs = scenarioObstacles(scenario, t, speed);
      const kind = obs.kind, items = obs.items;
      const uCur = new Float64Array(size);
      uCur.fill(cap);

      for (let i = 1; i < nx - 1; i++) {
        const x = xs[i];
        const bi = i * strideI;
        for (let j = 1; j < ny - 1; j++) {
          const y = ys[j];
          const bij = bi + j * nth;
          let mightHit = false;
          if (kind === 'boxes') {
            for (let m = 0; m < items.length; m++) {
              const b = items[m];
              if (x + rCar >= b.x0 && x - rCar <= b.x1 && y + rCar >= b.y0 && y - rCar <= b.y1) {
                mightHit = true;
                break;
              }
            }
          } else if (kind === 'sectors') {
            const rp = Math.hypot(x, y);
            if (rp + rCar >= 0.28 && rp - rCar <= 0.70) mightHit = true;
          }

          for (let k = 0; k < nth; k++) {
            const idx = bij + k;
            if (mightHit && collides(x, y, ths[k], d, rHalf, obs)) continue;
            let best = cap;
            const us = uNext[idx];
            const kb = k * 7;
            for (let c = 0; c < 7; c++) {
              const ci = kb + c;
              let val = dt + c0Arr[ci] * us;
              if (axArr[ci]) val += axArr[ci] * uNext[idx + oiArr[ci]];
              if (ayArr[ci]) val += ayArr[ci] * uNext[idx + ojArr[ci]];
              if (atArr[ci]) val += atArr[ci] * uNext[idx + okArr[ci]];
              if (val < best) best = val;
            }
            uCur[idx] = best;
          }
        }
      }
      if (!collides(xs[ig], ys[jg], ths[kg], d, rHalf, obs)) {
        uCur[goalIdx] = 0.0;
      }
      uSlices[n] = uCur;
      uNext = uCur;
    }

    return {
      u: uSlices,
      nx, ny, nth, nt,
      dx, dy, dth, dt,
      T, cap, W, d, rHalf,
      scenario, speed,
      goalGrid: { x: xs[ig], y: ys[jg], th: ths[kg] },
    };
  }

  function interpolateU(sol, x, y, th, t) {
    const cap = sol.cap;
    if (x <= -1.0 || x >= 1.0 || y <= -1.0 || y >= 1.0 || t < 0.0 || t > sol.T) return cap;
    const nx = sol.nx, ny = sol.ny, nth = sol.nth, nt = sol.nt;
    const fx = (x + 1.0) / sol.dx;
    const fy = (y + 1.0) / sol.dy;
    const ft = mod2pi(th) / sol.dth;
    const fn = t / sol.dt;

    const i0 = Math.min(nx - 2, Math.max(0, Math.floor(fx)));
    const j0 = Math.min(ny - 2, Math.max(0, Math.floor(fy)));
    const kFloor = Math.floor(ft);
    const k0 = ((kFloor % nth) + nth) % nth;
    const k1 = (k0 + 1) % nth;
    const n0 = Math.min(nt - 1, Math.max(0, Math.floor(fn)));

    const tx = fx - i0, ty = fy - j0, tk = ft - kFloor, tn = fn - n0;
    const i1 = i0 + 1, j1 = j0 + 1;
    const b00 = (i0 * ny + j0) * nth;
    const b01 = (i0 * ny + j1) * nth;
    const b10 = (i1 * ny + j0) * nth;
    const b11 = (i1 * ny + j1) * nth;

    function trilin(sl) {
      const c00 = sl[b00 + k0] * (1.0 - tk) + sl[b00 + k1] * tk;
      const c01 = sl[b01 + k0] * (1.0 - tk) + sl[b01 + k1] * tk;
      const c10 = sl[b10 + k0] * (1.0 - tk) + sl[b10 + k1] * tk;
      const c11 = sl[b11 + k0] * (1.0 - tk) + sl[b11 + k1] * tk;
      const c0 = c00 * (1.0 - ty) + c01 * ty;
      const c1 = c10 * (1.0 - ty) + c11 * ty;
      return c0 * (1.0 - tx) + c1 * tx;
    }

    const u0 = trilin(sol.u[n0]);
    const u1 = trilin(sol.u[n0 + 1]);
    return u0 * (1.0 - tn) + u1 * tn;
  }

  function extractTrajectory(sol, start, delta) {
    const W = sol.W, d = sol.d, rHalf = sol.rHalf;
    const T = sol.T, cap = sol.cap;
    const scenario = sol.scenario, speed = sol.speed;
    const gx = sol.goalGrid.x, gy = sol.goalGrid.y, gth = sol.goalGrid.th;
    const stepSize = delta !== undefined ? delta : sol.dt;
    const posTol = 1.35 * Math.max(sol.dx, sol.dy);
    const angTol = 1.35 * sol.dth;

    let x = start.x, y = start.y, th = mod2pi(start.th);
    let t = 0.0;
    const u0 = interpolateU(sol, x, y, th, 0.0);
    const obs0 = scenarioObstacles(scenario, 0.0, speed);
    if (collides(x, y, th, d, rHalf, obs0)) {
      return {
        reached: false,
        travelTime: 0.0,
        hjbValue: cap,
        waitTime: 0.0,
        reverseTime: 0.0,
        states: [{ t: 0.0, x, y, th, v: 0, w: 0 }],
      };
    }

    const states = [{ t: 0.0, x, y, th, v: 0, w: 0 }];
    let waitTime = 0.0, reverseTime = 0.0, reached = false;

    while (t < T - 1e-9) {
      if (Math.hypot(x - gx, y - gy) <= posTol && Math.abs(wrapPi(th - gth)) <= angTol) {
        reached = true;
        break;
      }
      const step = Math.min(stepSize, T - t);
      const tNext = t + step;
      const obsNext = scenarioObstacles(scenario, tNext, speed);
      const ct = Math.cos(th), st = Math.sin(th);
      let bestVal = cap + 1.0;
      let bestNext = null;

      for (let c = 0; c < 7; c++) {
        const v = CONTROLS[c][0], w = CONTROLS[c][1];
        const nxP = x + step * (v * ct - w * W * d * st);
        const nyP = y + step * (v * st + w * W * d * ct);
        const nthP = mod2pi(th + step * w * W);
        if (nxP <= -1.0 || nxP >= 1.0 || nyP <= -1.0 || nyP >= 1.0) continue;
        if (collides(nxP, nyP, nthP, d, rHalf, obsNext)) continue;
        const val = interpolateU(sol, nxP, nyP, nthP, tNext);
        if (val < bestVal) {
          bestVal = val;
          bestNext = { x: nxP, y: nyP, th: nthP, v, w };
        }
      }
      if (!bestNext) break;
      x = bestNext.x; y = bestNext.y; th = bestNext.th;
      t = tNext;
      if (bestNext.v === 0) waitTime += step;
      else if (bestNext.v < 0) reverseTime += step;
      states.push({ t, x, y, th, v: bestNext.v, w: bestNext.w });
    }

    if (!reached && Math.hypot(x - gx, y - gy) <= posTol && Math.abs(wrapPi(th - gth)) <= angTol) {
      reached = true;
    }

    return {
      reached,
      travelTime: t,
      hjbValue: u0,
      waitTime,
      reverseTime,
      states,
    };
  }

  global.MovingObstacles = {
    TAU,
    CONTROLS,
    mod2pi,
    wrapPi,
    rectHitsBox,
    scenarioObstacles,
    collides,
    solveHJB,
    interpolateU,
    extractTrajectory,
  };
})(typeof window !== 'undefined' ? window : globalThis);
