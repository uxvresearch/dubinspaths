// Dynamic Traveling Repairperson Problem (DTRP) for a Dubins vehicle
// (K. Savla, E. Frazzoli, and F. Bullo, IEEE TAC 2008, doi:10.1109/TAC.2008.925814).

(function (global) {
  'use strict';

  const TAU = 2 * Math.PI;

  function mod2pi(a) {
    return ((a % TAU) + TAU) % TAU;
  }

  function snap(a) {
    return TAU - a < 1e-7 ? 0.0 : a;
  }

  function createRng(seed) {
    let state = (seed >>> 0);
    return function random() {
      state = (state + 0x6D2B79F5) >>> 0;
      let t = state;
      t = Math.imul(t ^ (t >>> 15), t | 1) >>> 0;
      t = (t ^ ((t + Math.imul(t ^ (t >>> 7), t | 61)) >>> 0)) >>> 0;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296.0;
    };
  }

  function dubins2D(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const dist = Math.hypot(dx, dy);
    const d = dist / r;
    if (d < 1e-7 && Math.abs(mod2pi(p1.th - p0.th)) < 1e-7) {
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

  function dubinsFreeHeading(p0, target, r) {
    let best = null;
    const dirs = [{ sgn: 1, w: 'L' }, { sgn: -1, w: 'R' }];
    for (let di = 0; di < 2; di++) {
      const sgn = dirs[di].sgn, w1 = dirs[di].w;
      const cx = p0.x - sgn * r * Math.sin(p0.th);
      const cy = p0.y + sgn * r * Math.cos(p0.th);
      const dx = target.x - cx, dy = target.y - cy;
      const d = Math.hypot(dx, dy);
      if (d >= r - 1e-9) {
        const dEff = Math.max(r, d);
        const straight = Math.sqrt(Math.max(0, dEff * dEff - r * r));
        const angC = Math.atan2(dy, dx);
        const thEnd = mod2pi(angC + sgn * Math.asin(Math.min(1, r / dEff)));
        const arc = snap(mod2pi(sgn * (thEnd - p0.th)));
        const length = r * arc + straight;
        if (!best || length < best.length) {
          best = { word: w1 + 'S' + w1, t: arc, p: straight / r, q: 0, length, r, endTh: thEnd };
        }
      } else {
        let bestTh = 0, bestLen = Infinity;
        const nScan = 24;
        for (let k = 0; k < nScan; k++) {
          const thTry = TAU * k / nScan;
          const cand = dubins2D(p0, { x: target.x, y: target.y, th: thTry }, r);
          if (cand && cand.length < bestLen) {
            bestLen = cand.length;
            bestTh = thTry;
          }
        }
        // Golden-section refinement around best heading
        const phi = 0.6180339887498949;
        let lo = bestTh - TAU / nScan, hi = bestTh + TAU / nScan;
        let x1 = hi - phi * (hi - lo), x2 = lo + phi * (hi - lo);
        let f1 = dubins2D(p0, { x: target.x, y: target.y, th: mod2pi(x1) }, r).length;
        let f2 = dubins2D(p0, { x: target.x, y: target.y, th: mod2pi(x2) }, r).length;
        for (let it = 0; it < 16; it++) {
          if (f1 < f2) {
            hi = x2; x2 = x1; f2 = f1;
            x1 = hi - phi * (hi - lo);
            f1 = dubins2D(p0, { x: target.x, y: target.y, th: mod2pi(x1) }, r).length;
          } else {
            lo = x1; x1 = x2; f1 = f2;
            x2 = lo + phi * (hi - lo);
            f2 = dubins2D(p0, { x: target.x, y: target.y, th: mod2pi(x2) }, r).length;
          }
        }
        const thOpt = mod2pi(0.5 * (lo + hi));
        const candOpt = dubins2D(p0, { x: target.x, y: target.y, th: thOpt }, r);
        if (candOpt && (!best || candOpt.length < best.length)) {
          candOpt.endTh = thOpt;
          best = candOpt;
        }
      }
    }
    return best;
  }

  function sampleDubins(p0, path, step) {
    const dsTarget = step || 0.15;
    let x = p0.x, y = p0.y, th = p0.th;
    const r = path.r;
    const pts = [{ x, y, th: mod2pi(th) }];
    const params = [path.t, path.p, path.q];
    for (let i = 0; i < 3; i++) {
      const letter = path.word[i];
      const seg = params[i] * r;
      if (seg <= 1e-10) continue;
      const n = Math.max(1, Math.ceil(seg / dsTarget));
      const ds = seg / n;
      for (let m = 0; m < n; m++) {
        if (letter === 'S') {
          x += ds * Math.cos(th);
          y += ds * Math.sin(th);
        } else {
          const sgn = letter === 'L' ? 1 : -1;
          const nxt = th + sgn * ds / r;
          x += sgn * r * (Math.sin(nxt) - Math.sin(th));
          y -= sgn * r * (Math.cos(nxt) - Math.cos(th));
          th = nxt;
        }
        pts.push({ x, y, th: mod2pi(th) });
      }
    }
    return pts;
  }

  function poseAtDistance(p0, path, s) {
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

  function beadGeometry(rho, ell) {
    const ellC = Math.max(1e-6, Math.min(4.0 * rho, ell));
    const ratio = ellC / (4.0 * rho);
    const w = 4.0 * rho * (1.0 - Math.sqrt(Math.max(0, 1.0 - ratio * ratio)));
    return { w, area: 0.5 * ellC * w };
  }

  function beadTilingParams(W, H, rho, lam) {
    const turnFactor = 1.0 + (7.0 / 3.0) * Math.PI * rho / W;
    const cBta = ((7.0 - Math.sqrt(17.0)) / 4.0) / turnFactor;
    let ell = Math.min(cBta / Math.max(lam, 1e-6), 4.0 * rho);
    ell = Math.max(ell, Math.min(0.5 * rho, W / 8.0));
    const bg = beadGeometry(rho, ell);
    const nCols = Math.max(1, Math.ceil(W / ell));
    const rowH = Math.max(bg.w, H / 12.0);
    const nRows = Math.max(1, Math.ceil(H / rowH));
    return {
      ell,
      w: bg.w,
      area: bg.area,
      cBta,
      nCols,
      nRows,
      colW: W / nCols,
      rowH: H / nRows,
      lowerBound: (81.0 / 64.0) * rho * W * H * lam * lam,
      upperBound: 70.5 * rho * W * H * (turnFactor ** 3) * lam * lam,
    };
  }

  function generatePoissonArrivals(W, H, lam, horizon, seed) {
    const rng = createRng(seed || 42);
    let t = 0;
    const arrivals = [];
    let id = 0;
    while (true) {
      const u = Math.max(1e-12, rng());
      t += -Math.log(u) / lam;
      if (t > horizon) break;
      arrivals.push({ id: id++, tArr: t, x: rng() * W, y: rng() * H });
    }
    return arrivals;
  }

  function simulate(opts) {
    const W = opts.W !== undefined ? opts.W : 10.0;
    const H = opts.H !== undefined ? opts.H : 8.0;
    const rho = opts.rho !== undefined ? opts.rho : 1.0;
    const lam = opts.lam !== undefined ? opts.lam : 0.35;
    const horizon = opts.horizon !== undefined ? opts.horizon : 60.0;
    const policy = opts.policy || 'bta';
    const seed = opts.seed !== undefined ? opts.seed : 42;

    const arrivals = generatePoissonArrivals(W, H, lam, horizon, seed);
    const bt = beadTilingParams(W, H, rho, lam);
    const nCols = bt.nCols, nRows = bt.nRows, colW = bt.colW, rowH = bt.rowH;

    const cells = [];
    for (let rI = 0; rI < nRows; rI++) {
      const yc = (rI + 0.5) * rowH;
      if (rI % 2 === 0) {
        for (let cI = 0; cI < nCols; cI++) {
          cells.push({ rI, cI, cx: (cI + 0.5) * colW, cy: yc, th: 0.0 });
        }
      } else {
        for (let cI = nCols - 1; cI >= 0; cI--) {
          cells.push({ rI, cI, cx: (cI + 0.5) * colW, cy: yc, th: Math.PI });
        }
      }
    }

    let pose = { x: 0.5 * colW, y: 0.5 * rowH, th: 0.0 };
    let t = 0.0, nextArr = 0, cellPtr = 0;
    let queue = [];
    const served = [];
    const segments = [];

    function enqueueUpTo(now) {
      while (nextArr < arrivals.length && arrivals[nextArr].tArr <= now + 1e-12) {
        queue.push({ ...arrivals[nextArr] });
        nextArr++;
      }
    }

    enqueueUpTo(0);
    let stepCount = 0;
    while (t < horizon - 1e-9 && stepCount < 4000) {
      stepCount++;
      enqueueUpTo(t);

      if (policy === 'bta') {
        if (!queue.length) {
          if (nextArr < arrivals.length) {
            const dtWait = Math.min(horizon, arrivals[nextArr].tArr) - t;
            if (dtWait <= 1e-9) { t = arrivals[nextArr].tArr; continue; }
            const path = { word: 'LSL', t: dtWait / rho, p: 0, q: 0, length: dtWait, r: rho };
            const pts = sampleDubins(pose, path, Math.max(0.2, dtWait / 8.0));
            segments.push({ t0: t, t1: t + dtWait, p0: pose, path, targetId: -1 });
            t += dtWait;
            pose = pts[pts.length - 1];
            continue;
          } else {
            break;
          }
        }
        let chosenIdx = -1, chosenTh = 0, chosenTgt = null;
        for (let offset = 0; offset < cells.length; offset++) {
          const idxC = (cellPtr + offset) % cells.length;
          const cell = cells[idxC];
          const x0 = cell.cI * colW, x1 = (cell.cI + 1) * colW;
          const y0 = cell.rI * rowH, y1 = (cell.rI + 1) * rowH;
          const inCell = queue.filter((q) => q.x >= x0 - 1e-9 && q.x <= x1 + 1e-9 && q.y >= y0 - 1e-9 && q.y <= y1 + 1e-9);
          if (inCell.length) {
            inCell.sort((a, b) => a.tArr - b.tArr);
            chosenIdx = idxC;
            chosenTh = cell.th;
            chosenTgt = inCell[0];
            break;
          }
        }
        const dest = { x: chosenTgt.x, y: chosenTgt.y, th: chosenTh };
        const path = dubins2D(pose, dest, rho);
        const tNext = t + path.length;
        segments.push({ t0: t, t1: tNext, p0: pose, path, targetId: chosenTgt.id });
        t = tNext;
        pose = dest;
        queue = queue.filter((q) => q.id !== chosenTgt.id);
        served.push({ id: chosenTgt.id, tArr: chosenTgt.tArr, tSrv: t, wait: t - chosenTgt.tArr, x: chosenTgt.x, y: chosenTgt.y });
        cellPtr = (chosenIdx + 1) % cells.length;
      } else {
        if (!queue.length) {
          if (nextArr < arrivals.length) {
            const dtWait = Math.min(horizon, arrivals[nextArr].tArr) - t;
            if (dtWait <= 1e-9) { t = arrivals[nextArr].tArr; continue; }
            const path = { word: 'LSL', t: dtWait / rho, p: 0, q: 0, length: dtWait, r: rho };
            const pts = sampleDubins(pose, path, Math.max(0.2, dtWait / 8.0));
            segments.push({ t0: t, t1: t + dtWait, p0: pose, path, targetId: -1 });
            t += dtWait;
            pose = pts[pts.length - 1];
            continue;
          } else {
            break;
          }
        }
        let tgt, path;
        if (policy === 'fcfs') {
          tgt = queue.reduce((a, b) => (a.tArr <= b.tArr ? a : b));
          path = dubinsFreeHeading(pose, tgt, rho);
        } else {
          let best = null;
          for (let i = 0; i < queue.length; i++) {
            const cand = dubinsFreeHeading(pose, queue[i], rho);
            if (!best || cand.length < best.path.length) best = { tgt: queue[i], path: cand };
          }
          tgt = best.tgt; path = best.path;
        }
        const tNext = t + path.length;
        segments.push({ t0: t, t1: tNext, p0: pose, path, targetId: tgt.id });
        t = tNext;
        pose = { x: tgt.x, y: tgt.y, th: path.endTh };
        queue = queue.filter((q) => q.id !== tgt.id);
        served.push({ id: tgt.id, tArr: tgt.tArr, tSrv: t, wait: t - tgt.tArr, x: tgt.x, y: tgt.y });
      }
    }

    enqueueUpTo(horizon);
    const meanWait = served.length ? served.reduce((acc, s) => acc + s.wait, 0) / served.length : 0;
    return { policy, bead: bt, arrivals, served, remaining: queue.length, meanWait, segments, W, H, rho, lam, horizon };
  }

  global.DynamicRouting = {
    TAU,
    mod2pi,
    beadGeometry,
    beadTilingParams,
    dubins2D,
    dubinsFreeHeading,
    sampleDubins,
    poseAtDistance,
    simulate,
  };
})(typeof window !== 'undefined' ? window : globalThis);
