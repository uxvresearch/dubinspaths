// Sharpness-continuous (SC) Dubins-like paths for a wheeled vehicle with
// bounded steering angle, steering rate, and steering acceleration. No DOM access.
//
// Method: R. Oliveira, P. F. Lima, M. Cirillo, J. Martensson, and B. Wahlberg,
// "Trajectory Generation using Sharpness Continuous Dubins-like Paths with
// Applications in Control of Heavy-Duty Vehicles," 2018 European Control
// Conference (ECC), pp. 935-940, 2018, doi:10.23919/ECC.2018.8550279
// (arXiv:1801.08995). Written for dubinspaths.com.

const SharpnessContinuous = (() => {
  const TAU = 2 * Math.PI;
  const NODES = [
    -0.906179845938664,
    -0.5384693101056831,
    0,
    0.5384693101056831,
    0.906179845938664,
  ];
  const WEIGHTS = [
    0.23692688505618908,
    0.47862867049936647,
    0.5688888888888889,
    0.47862867049936647,
    0.23692688505618908,
  ];
  const PHI_G = (Math.sqrt(5) - 1) / 2;

  const mod2pi = (a) => ((a % TAU) + TAU) % TAU;
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
  const maxCurvature = (wheelbase, phiMax) => Math.tan(phiMax) / wheelbase;

  function quad(f, n) {
    let total = 0;
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < 5; j++) {
        total += WEIGHTS[j] * f((i + 0.5 + 0.5 * NODES[j]) / n);
      }
    }
    return total / (2 * n);
  }

  function maxAbsOnUnit(fn, grid = 200) {
    const vals = new Array(grid + 1);
    for (let i = 0; i <= grid; i++) vals[i] = Math.abs(fn(i / grid));
    let best = Math.max(vals[0], vals[grid]);
    for (let i = 1; i < grid; i++) {
      if (vals[i] >= vals[i - 1] && vals[i] >= vals[i + 1]) {
        let lo = (i - 1) / grid;
        let hi = (i + 1) / grid;
        let x1 = hi - PHI_G * (hi - lo);
        let x2 = lo + PHI_G * (hi - lo);
        let f1 = Math.abs(fn(x1));
        let f2 = Math.abs(fn(x2));
        for (let iter = 0; iter < 45; iter++) {
          if (f1 >= f2) {
            hi = x2; x2 = x1; f2 = f1;
            x1 = hi - PHI_G * (hi - lo);
            f1 = Math.abs(fn(x1));
          } else {
            lo = x1; x1 = x2; f1 = f2;
            x2 = lo + PHI_G * (hi - lo);
            f2 = Math.abs(fn(x2));
          }
        }
        if (f1 > best) best = f1;
        if (f2 > best) best = f2;
      }
    }
    return best;
  }

  function cubicTransitionLength(ki, kf, wheelbase, speed, phiDotMax, phiDdotMax) {
    const dk = kf - ki;
    if (Math.abs(dk) < 1e-12) return { sf: 0, limiting: 'none' };
    const L = wheelbase;

    const g1 = (u) => {
      const k = ki + dk * (3 * u * u - 2 * u * u * u);
      const kp = 6 * dk * u * (1 - u);
      return (L * kp) / (1 + (L * k) * (L * k));
    };

    const g2 = (u) => {
      const k = ki + dk * (3 * u * u - 2 * u * u * u);
      const kp = 6 * dk * u * (1 - u);
      const kpp = 6 * dk * (1 - 2 * u);
      const denom = 1 + (L * k) * (L * k);
      return (L * kpp) / denom - (2 * L * L * L * k * kp * kp) / (denom * denom);
    };

    const peakG1 = maxAbsOnUnit(g1);
    const peakG2 = maxAbsOnUnit(g2);
    const sfRate = (speed * peakG1) / phiDotMax;
    const sfAcc = speed * Math.sqrt(peakG2 / phiDdotMax);
    if (sfAcc >= sfRate) return { sf: sfAcc, limiting: 'accel' };
    return { sf: sfRate, limiting: 'rate' };
  }

  function evalCubic(ki, kf, sf, s) {
    if (sf <= 1e-12) return { k: ki, alpha: 0, kpp: 0 };
    const u = Math.max(0, Math.min(1, s / sf));
    const dk = kf - ki;
    const k = ki + dk * (3 * u * u - 2 * u * u * u);
    const alpha = (6 * dk / sf) * u * (1 - u);
    const kpp = (6 * dk / (sf * sf)) * (1 - 2 * u);
    return { k, alpha, kpp };
  }

  function steeringKinematics(k, alpha, kpp, wheelbase, speed) {
    const L = wheelbase;
    const phi = Math.atan(L * k);
    const denom = 1 + (L * k) * (L * k);
    const phiDot = (speed * L * alpha) / denom;
    const phiDdot = (speed * speed) * (
      (L * kpp) / denom - (2 * L * L * L * k * alpha * alpha) / (denom * denom)
    );
    return { phi, phiDot, phiDdot };
  }

  function advanceCubic(pose, ki, kf, sf, gear = 1) {
    if (sf <= 1e-12) return { x: pose.x, y: pose.y, th: pose.th };
    const dk = kf - ki;
    const th = (u) => pose.th + gear * sf * (ki * u + dk * (u * u * u - 0.5 * u * u * u * u));
    const turn = sf * (Math.abs(ki) + Math.abs(kf));
    const n = Math.max(4, 2 + Math.floor(turn / 0.25));
    const dx = gear * sf * quad((u) => Math.cos(th(u)), n);
    const dy = gear * sf * quad((u) => Math.sin(th(u)), n);
    return { x: pose.x + dx, y: pose.y + dy, th: th(1) };
  }

  function advanceArc(pose, k, length, gear = 1) {
    if (length <= 1e-12) return { x: pose.x, y: pose.y, th: pose.th };
    if (Math.abs(k) < 1e-12) {
      return {
        x: pose.x + gear * length * Math.cos(pose.th),
        y: pose.y + gear * length * Math.sin(pose.th),
        th: pose.th,
      };
    }
    const th1 = pose.th + gear * k * length;
    const dx = (Math.sin(th1) - Math.sin(pose.th)) / k;
    const dy = (-Math.cos(th1) + Math.cos(pose.th)) / k;
    return { x: pose.x + dx, y: pose.y + dy, th: th1 };
  }

  function startTurn(qs, steer, gear, params) {
    const L = params.wheelbase;
    const v = params.speed;
    const kmax = maxCurvature(L, params.phiMax);
    const kArc = steer * kmax;
    const R = 1 / kmax;

    const t12 = cubicTransitionLength(qs.k, kArc, L, v, params.phiDotMax, params.phiDdotMax);
    const q2 = advanceCubic(qs, qs.k, kArc, t12.sf, gear);
    const xc = q2.x - steer * R * Math.sin(q2.th);
    const yc = q2.y + steer * R * Math.cos(q2.th);

    const t34 = cubicTransitionLength(kArc, 0, L, v, params.phiDotMax, params.phiDdotMax);
    const q4 = advanceCubic({ x: 0, y: 0, th: 0 }, kArc, 0, t34.sf, gear);
    const vx = q4.x;
    const vy = q4.y - steer * R;
    const r = Math.hypot(vx, vy);
    const psi = Math.atan2(vy, vx);
    const eta = q4.th - psi;
    const mu = wrap(psi + (gear * steer) * (Math.PI / 2) - (gear === 1 ? q4.th : q4.th + Math.PI));

    return {
      steer, gear, winding: gear * steer,
      s12: t12.sf, lim12: t12.limiting, q2,
      xc, yc,
      s34: t34.sf, lim34: t34.limiting, dth34: q4.th,
      r, eta, mu: Math.abs(mu),
      kInit: qs.k, kArc,
    };
  }

  function goalTurn(qg, steer, gear, params) {
    const L = params.wheelbase;
    const v = params.speed;
    const kmax = maxCurvature(L, params.phiMax);
    const kArc = steer * kmax;
    const R = 1 / kmax;

    const t34 = cubicTransitionLength(kArc, qg.k, L, v, params.phiDotMax, params.phiDdotMax);
    const q3 = advanceCubic(qg, qg.k, kArc, t34.sf, -gear);
    const xc = q3.x - steer * R * Math.sin(q3.th);
    const yc = q3.y + steer * R * Math.cos(q3.th);

    const t12 = cubicTransitionLength(0, kArc, L, v, params.phiDotMax, params.phiDdotMax);
    const qb = advanceCubic({ x: 0, y: 0, th: 0 }, kArc, 0, t12.sf, -gear);
    const vx = qb.x;
    const vy = qb.y - steer * R;
    const r = Math.hypot(vx, vy);
    const psi = Math.atan2(vy, vx);
    const eta = qb.th - psi;
    const mu = wrap(psi - (gear * steer) * (Math.PI / 2) - (gear === 1 ? qb.th : qb.th + Math.PI));

    return {
      steer, gear, winding: gear * steer,
      s12: t12.sf, lim12: t12.limiting, dth12: -qb.th, q3,
      xc, yc,
      s34: t34.sf, lim34: t34.limiting,
      r, eta, mu: Math.abs(mu),
      kArc, kGoal: qg.k,
    };
  }

  function wordLabel(st, gt, lineGear, signed) {
    const s1 = st.steer > 0 ? 'L' : 'R';
    const s2 = gt.steer > 0 ? 'L' : 'R';
    if (!signed) return s1 + 'S' + s2;
    const g1 = st.gear > 0 ? '+' : '-';
    const gm = lineGear > 0 ? '+' : '-';
    const g2 = gt.gear > 0 ? '+' : '-';
    return `${s1}${g1} S${gm} ${s2}${g2}`;
  }

  function connectTurns(st, gt, kmax, lineGear, signedLabel = false) {
    const dx = gt.xc - st.xc;
    const dy = gt.yc - st.yc;
    const D = Math.hypot(dx, dy);
    const C = gt.r * Math.sin(gt.eta) - st.r * Math.sin(st.eta);

    let phiC = 0;
    let alpha0 = 0;
    if (D < 1e-12) {
      if (Math.abs(C) > 1e-9) return null;
    } else {
      if (Math.abs(C) > D + 1e-12) return null;
      phiC = Math.atan2(dy, dx);
      alpha0 = Math.asin(Math.max(-1, Math.min(1, C / D)));
    }

    const rad = Math.sqrt(Math.max(0, D * D - C * C));
    const cosDiff = gt.r * Math.cos(gt.eta) - st.r * Math.cos(st.eta);
    let th, lineLen;
    if (lineGear === 1) {
      th = phiC - alpha0;
      lineLen = rad + cosDiff;
    } else {
      th = phiC - Math.PI + alpha0;
      lineLen = -(-rad + cosDiff);
    }

    if (lineLen < -1e-9) return null;
    lineLen = Math.max(0, lineLen);

    let d1 = mod2pi(st.winding * (th - st.dth34 - st.q2.th));
    if (d1 > TAU - 1e-9) d1 = 0;
    const s23_1 = d1 / kmax;

    let d2 = mod2pi(gt.winding * (gt.q3.th - (th + gt.dth12)));
    if (d2 > TAU - 1e-9) d2 = 0;
    const s23_2 = d2 / kmax;

    const psi1 = th - st.eta;
    const psi2 = th - gt.eta;
    const qa = { x: st.xc + st.r * Math.cos(psi1), y: st.yc + st.r * Math.sin(psi1), th };
    const qb = { x: gt.xc + gt.r * Math.cos(psi2), y: gt.yc + gt.r * Math.sin(psi2), th };

    const segments = [
      { kind: 'cubic', len: st.s12, ki: st.kInit, kf: st.kArc, gear: st.gear },
      { kind: 'arc', len: s23_1, ki: st.kArc, kf: st.kArc, gear: st.gear },
      { kind: 'cubic', len: st.s34, ki: st.kArc, kf: 0, gear: st.gear },
      { kind: 'line', len: lineLen, ki: 0, kf: 0, gear: lineGear },
      { kind: 'cubic', len: gt.s12, ki: 0, kf: gt.kArc, gear: gt.gear },
      { kind: 'arc', len: s23_2, ki: gt.kArc, kf: gt.kArc, gear: gt.gear },
      { kind: 'cubic', len: gt.s34, ki: gt.kArc, kf: gt.kGoal, gear: gt.gear },
    ];
    const length = segments.reduce((acc, s) => acc + s.len, 0);
    const reversals = (st.gear !== lineGear ? 1 : 0) + (lineGear !== gt.gear ? 1 : 0);
    const lims = [st.lim12, st.lim34, gt.lim12, gt.lim34];
    const limiting = lims.includes('accel') ? 'accel' : (lims.includes('rate') ? 'rate' : 'none');

    return {
      word: wordLabel(st, gt, lineGear, signedLabel),
      length,
      segments,
      qa,
      qb,
      circles: {
        start: { xc: st.xc, yc: st.yc, r: st.r, mu: st.mu },
        goal: { xc: gt.xc, yc: gt.yc, r: gt.r, mu: gt.mu },
      },
      reversals,
      limiting,
    };
  }

  function candidates(qs, qg, params, allowReverse = false) {
    const kmax = maxCurvature(params.wheelbase, params.phiMax);
    const gears = allowReverse ? [1, -1] : [1];
    const startTurns = [];
    const goalTurns = [];
    for (const gear of gears) {
      for (const steer of [1, -1]) {
        startTurns.push(startTurn(qs, steer, gear, params));
        goalTurns.push(goalTurn(qg, steer, gear, params));
      }
    }

    const out = [];
    for (const st of startTurns) {
      for (const gt of goalTurns) {
        if (st.gear === gt.gear) {
          const cand = connectTurns(st, gt, kmax, st.gear, allowReverse);
          if (cand) out.push(cand);
        } else {
          let best = null;
          for (const gm of [1, -1]) {
            const cand = connectTurns(st, gt, kmax, gm, true);
            if (cand && (!best || cand.length < best.length - 1e-11)) best = cand;
          }
          if (best) out.push(best);
        }
      }
    }
    out.sort((a, b) => {
      const d = Math.round(a.length * 1e10) - Math.round(b.length * 1e10);
      return d !== 0 ? d : a.word.localeCompare(b.word);
    });
    return out;
  }

  function shortestPath(qs, qg, params, allowReverse = false) {
    const cands = candidates(qs, qg, params, allowReverse);
    return cands.length ? cands[0] : null;
  }

  function samplePath(qs, segments, params, step = 0.25) {
    const L = params.wheelbase;
    const v = params.speed;
    let pose = { x: qs.x, y: qs.y, th: qs.th };
    let sAcc = 0;
    const pts = [];
    const transitions = [];

    const push = (p, sVal, k, alpha, kpp, gear) => {
      const kin = steeringKinematics(k, alpha, kpp, L, v);
      pts.push({
        x: p.x, y: p.y, th: p.th, s: sVal,
        k, alpha,
        phi: kin.phi, phiDot: kin.phiDot, phiDdot: kin.phiDdot,
        gear, rev: gear < 0,
      });
    };

    let firstGear = 1;
    for (const seg of segments) {
      if (seg.len > 1e-12) { firstGear = seg.gear; break; }
    }
    push(pose, 0, qs.k, 0, 0, firstGear);

    for (const seg of segments) {
      const slen = seg.len;
      if (slen <= 1e-12) continue;
      const { kind, ki, kf, gear } = seg;
      let n = Math.max(1, Math.ceil(slen / step));
      if (kind === 'cubic') n = Math.max(n, 20);
      const h = slen / n;
      if (sAcc > 1e-12) {
        transitions.push({ x: pose.x, y: pose.y, s: sAcc, kind });
      }
      const segStart = { ...pose };
      for (let i = 1; i <= n; i++) {
        const localS = i * h;
        let kVal, aVal, kppVal;
        if (kind === 'cubic') {
          const u0 = (i - 1) / n;
          const u1 = i / n;
          const dk = kf - ki;
          const thLocal = (t) => {
            const u = u0 + t * (u1 - u0);
            return segStart.th + gear * slen * (ki * u + dk * (u * u * u - 0.5 * u * u * u * u));
          };
          const dx = gear * h * quad((t) => Math.cos(thLocal(t)), 2);
          const dy = gear * h * quad((t) => Math.sin(thLocal(t)), 2);
          pose = { x: pose.x + dx, y: pose.y + dy, th: thLocal(1) };
          const ev = evalCubic(ki, kf, slen, localS);
          kVal = ev.k; aVal = ev.alpha; kppVal = ev.kpp;
        } else {
          pose = advanceArc(pose, ki, h, gear);
          kVal = ki; aVal = 0; kppVal = 0;
        }
        sAcc += h;
        push(pose, sAcc, kVal, aVal, kppVal, gear);
      }
    }
    return { points: pts, transitions };
  }

  return {
    mod2pi,
    wrap,
    maxCurvature,
    cubicTransitionLength,
    evalCubic,
    steeringKinematics,
    advanceCubic,
    advanceArc,
    startTurn,
    goalTurn,
    connectTurns,
    candidates,
    shortestPath,
    samplePath,
  };
})();

if (typeof module !== 'undefined') module.exports = SharpnessContinuous;
