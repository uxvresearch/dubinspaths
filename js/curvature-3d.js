// Shortest 3D paths with a prescribed curvature bound (3D Markov-Dubins).
// Method: H. J. Sussmann, "Shortest 3-dimensional paths with a prescribed
// curvature bound," Proc. 34th IEEE CDC, 1995, pp. 3306-3312,
// doi:10.1109/CDC.1995.478997.
// Uses CSC3D (js/csc-3d.js, Baez, Navkar, and Becker, ICRA 2024) for 3D CSC

const Curvature3D = (() => {
  const TAU = 2 * Math.PI;
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
  const norm = a => Math.sqrt(dot(a, a));
  const mod2pi = a => ((a % TAU) + TAU) % TAU;

  function nonplanarity(goalPos, goalDir) {
    const s = norm(goalDir);
    const vx = goalDir[0] / s, vy = goalDir[1] / s;
    return Math.abs(goalPos[0] * vy - goalPos[1] * vx);
  }

  function sussmannCounterexample(t = 0.7, r = 1.0) {
    const w = Math.PI / t;
    const th = Math.sqrt(w * w - 1);
    const xi = 2 / (w * w);
    const xj = (th * th * Math.PI) / (w * w * w);
    const xk = (th * Math.PI) / (w * w * w);
    const yi = 0;
    const yj = (th * th - 1) / (w * w);
    const yk = (2 * th) / (w * w);
    return {
      goal: [xi * r, -xk * r, xj * r],
      dir: [yi, -yk, yj],
      helixLength: t * r,
    };
  }

  function constantTorsionPose(tau = 0.6, length = 2.0, r = 1.0, alpha = 0.4) {
    const vx = Math.cos(alpha), vy = Math.sin(alpha);
    const lam = [-tau * vx, -tau * vy, tau * tau];
    const res = integrateHelicoid(alpha, lam, length / r, 160, 0.10);
    return {
      goal: res.x.map(a => a * r),
      dir: res.y,
    };
  }

  // Adaptive RK4 integration of Sussmann Eq. (20) on [0, L] for r = 1.
  function integrateHelicoid(alpha, lam, L, baseSteps = 40, rateK = 0.22) {
    if (!(L > 1e-7 && L <= 25.0)) return null;
    const vx = Math.cos(alpha), vy = Math.sin(alpha);
    const lx = lam[0], ly = lam[1], lz = lam[2];
    const C = lx * vx + ly * vy;
    let x0 = 0, x1 = 0, x2 = 0;
    let y0 = 0, y1 = 0, y2 = 1;
    let s = 0, minW = 1, nsteps = 0;
    const hMax = L / baseSteps;

    while (s < L - 1e-13) {
      if (++nsteps > 2500) return null;
      let w0 = vx - (x1 * lz - x2 * ly);
      let w1 = vy - (x2 * lx - x0 * lz);
      let w2 = -(x0 * ly - x1 * lx);
      let nw = Math.sqrt(w0 * w0 + w1 * w1 + w2 * w2);
      if (!(nw >= 1e-11)) return null;
      if (nw < minW) minW = nw;
      const rate = Math.max(1, Math.abs(C) / (nw * nw), 1 / Math.max(nw, 1e-6));
      let h = Math.min(hMax, rateK / rate, L - s);
      if (h < 1e-8) h = Math.min(1e-8, L - s);

      let inw = 1 / nw;
      let u0 = w0 * inw, u1 = w1 * inw, u2 = w2 * inw;
      const k1x0 = y0, k1x1 = y1, k1x2 = y2;
      const k1y0 = y1 * u2 - y2 * u1, k1y1 = y2 * u0 - y0 * u2, k1y2 = y0 * u1 - y1 * u0;

      let tx0 = x0 + 0.5 * h * k1x0, tx1 = x1 + 0.5 * h * k1x1, tx2 = x2 + 0.5 * h * k1x2;
      let ty0 = y0 + 0.5 * h * k1y0, ty1 = y1 + 0.5 * h * k1y1, ty2 = y2 + 0.5 * h * k1y2;
      w0 = vx - (tx1 * lz - tx2 * ly);
      w1 = vy - (tx2 * lx - tx0 * lz);
      w2 = -(tx0 * ly - tx1 * lx);
      nw = Math.sqrt(w0 * w0 + w1 * w1 + w2 * w2);
      if (!(nw >= 1e-12)) return null;
      inw = 1 / nw; u0 = w0 * inw; u1 = w1 * inw; u2 = w2 * inw;
      const k2x0 = ty0, k2x1 = ty1, k2x2 = ty2;
      const k2y0 = ty1 * u2 - ty2 * u1, k2y1 = ty2 * u0 - ty0 * u2, k2y2 = ty0 * u1 - ty1 * u0;

      tx0 = x0 + 0.5 * h * k2x0; tx1 = x1 + 0.5 * h * k2x1; tx2 = x2 + 0.5 * h * k2x2;
      ty0 = y0 + 0.5 * h * k2y0; ty1 = y1 + 0.5 * h * k2y1; ty2 = y2 + 0.5 * h * k2y2;
      w0 = vx - (tx1 * lz - tx2 * ly);
      w1 = vy - (tx2 * lx - tx0 * lz);
      w2 = -(tx0 * ly - tx1 * lx);
      nw = Math.sqrt(w0 * w0 + w1 * w1 + w2 * w2);
      if (!(nw >= 1e-12)) return null;
      inw = 1 / nw; u0 = w0 * inw; u1 = w1 * inw; u2 = w2 * inw;
      const k3x0 = ty0, k3x1 = ty1, k3x2 = ty2;
      const k3y0 = ty1 * u2 - ty2 * u1, k3y1 = ty2 * u0 - ty0 * u2, k3y2 = ty0 * u1 - ty1 * u0;

      tx0 = x0 + h * k3x0; tx1 = x1 + h * k3x1; tx2 = x2 + h * k3x2;
      ty0 = y0 + h * k3y0; ty1 = y1 + h * k3y1; ty2 = y2 + h * k3y2;
      w0 = vx - (tx1 * lz - tx2 * ly);
      w1 = vy - (tx2 * lx - tx0 * lz);
      w2 = -(tx0 * ly - tx1 * lx);
      nw = Math.sqrt(w0 * w0 + w1 * w1 + w2 * w2);
      if (!(nw >= 1e-12)) return null;
      if (nw < minW) minW = nw;
      inw = 1 / nw; u0 = w0 * inw; u1 = w1 * inw; u2 = w2 * inw;
      const k4x0 = ty0, k4x1 = ty1, k4x2 = ty2;
      const k4y0 = ty1 * u2 - ty2 * u1, k4y1 = ty2 * u0 - ty0 * u2, k4y2 = ty0 * u1 - ty1 * u0;

      const c6 = h / 6;
      x0 += c6 * (k1x0 + 2 * k2x0 + 2 * k3x0 + k4x0);
      x1 += c6 * (k1x1 + 2 * k2x1 + 2 * k3x1 + k4x1);
      x2 += c6 * (k1x2 + 2 * k2x2 + 2 * k3x2 + k4x2);
      y0 += c6 * (k1y0 + 2 * k2y0 + 2 * k3y0 + k4y0);
      y1 += c6 * (k1y1 + 2 * k2y1 + 2 * k3y1 + k4y1);
      y2 += c6 * (k1y2 + 2 * k2y2 + 2 * k3y2 + k4y2);
      const ny = Math.sqrt(y0 * y0 + y1 * y1 + y2 * y2);
      y0 /= ny; y1 /= ny; y2 /= ny;
      s += h;
    }

    const w0 = vx - (x1 * lz - x2 * ly);
    const w1 = vy - (x2 * lx - x0 * lz);
    const w2 = -(x0 * ly - x1 * lx);
    const nw = Math.sqrt(w0 * w0 + w1 * w1 + w2 * w2);
    if (!(nw >= 1e-12)) return null;
    const inw = 1 / nw;
    const u0 = w0 * inw, u1 = w1 * inw, u2 = w2 * inw;
    return {
      x: [x0, x1, x2],
      y: [y0, y1, y2],
      dL: [y0, y1, y2, y1 * u2 - y2 * u1, y2 * u0 - y0 * u2, y0 * u1 - y1 * u0],
      minW,
    };
  }

  function solve5x5(A, b) {
    const M = A.map((row, i) => [...row, b[i]]);
    for (let k = 0; k < 5; k++) {
      let piv = k;
      for (let i = k + 1; i < 5; i++) {
        if (Math.abs(M[i][k]) > Math.abs(M[piv][k])) piv = i;
      }
      if (Math.abs(M[piv][k]) < 1e-18) return null;
      if (piv !== k) [M[k], M[piv]] = [M[piv], M[k]];
      for (let i = k + 1; i < 5; i++) {
        const f = M[i][k] / M[k][k];
        for (let j = k; j < 6; j++) M[i][j] -= f * M[k][j];
      }
    }
    const x = [0, 0, 0, 0, 0];
    for (let i = 4; i >= 0; i--) {
      let sum = 0;
      for (let j = i + 1; j < 5; j++) sum += M[i][j] * x[j];
      x[i] = (M[i][5] - sum) / M[i][i];
    }
    return x;
  }

  function lmShoot(xg, yg, seed, baseSteps = 40, maxIter = 38) {
    let p = seed.slice();
    let res = integrateHelicoid(p[0], [p[1], p[2], p[3]], p[4], baseSteps, 0.22);
    if (!res) return null;
    const residual = r => [
      r.x[0] - xg[0], r.x[1] - xg[1], r.x[2] - xg[2],
      r.y[0] - yg[0], r.y[1] - yg[1], r.y[2] - yg[2],
    ];
    let e = residual(res);
    let err = Math.hypot(...e);
    let dL = res.dL;
    let damping = 1e-3;

    for (let it = 0; it < maxIter && err >= 1e-9; it++) {
      const J = new Array(5);
      let ok = true;
      for (let k = 0; k < 4; k++) {
        const eps = 1e-6 * Math.max(1, Math.abs(p[k]));
        const p2 = p.slice();
        p2[k] += eps;
        const r2 = integrateHelicoid(p2[0], [p2[1], p2[2], p2[3]], p2[4], baseSteps, 0.22);
        if (!r2) { ok = false; break; }
        const e2 = residual(r2);
        J[k] = e2.map((v, i) => (v - e[i]) / eps);
      }
      if (!ok) break;
      J[4] = dL;
      const A = Array.from({ length: 5 }, (_, i) =>
        Array.from({ length: 5 }, (_, j) => {
          let s = i === j ? damping : 0;
          for (let m = 0; m < 6; m++) s += J[i][m] * J[j][m];
          return s;
        }));
      const g = Array.from({ length: 5 }, (_, i) => {
        let s = 0;
        for (let m = 0; m < 6; m++) s -= J[i][m] * e[m];
        return s;
      });
      let step = solve5x5(A, g);
      if (!step) {
        damping *= 10;
        if (damping > 1e8) break;
        continue;
      }
      const sn = Math.hypot(...step);
      if (sn > 1.8) step = step.map(v => v * 1.8 / sn);
      const pn = p.map((v, k) => v + step[k]);
      if (pn[4] <= 1e-5) pn[4] = 0.5 * p[4];
      const rn = integrateHelicoid(pn[0], [pn[1], pn[2], pn[3]], pn[4], baseSteps, 0.22);
      if (rn) {
        const en = residual(rn);
        const errN = Math.hypot(...en);
        if (errN < err) {
          p = pn; e = en; err = errN; dL = rn.dL;
          damping = Math.max(damping * 0.25, 1e-12);
          continue;
        }
      }
      damping *= 10;
      if (damping > 1e8) break;
    }

    if (!(err <= 1e-5)) return null;

    // Polish at finer adaptive resolution
    res = integrateHelicoid(p[0], [p[1], p[2], p[3]], p[4], 96, 0.10);
    if (!res) return null;
    e = residual(res);
    err = Math.hypot(...e);
    dL = res.dL;
    damping = 1e-7;
    for (let it = 0; it < 8 && err >= 1e-11; it++) {
      const J = new Array(5);
      let ok = true;
      for (let k = 0; k < 4; k++) {
        const eps = 1e-7 * Math.max(1, Math.abs(p[k]));
        const p2 = p.slice();
        p2[k] += eps;
        const r2 = integrateHelicoid(p2[0], [p2[1], p2[2], p2[3]], p2[4], 96, 0.10);
        if (!r2) { ok = false; break; }
        const e2 = residual(r2);
        J[k] = e2.map((v, i) => (v - e[i]) / eps);
      }
      if (!ok) break;
      J[4] = dL;
      const A = Array.from({ length: 5 }, (_, i) =>
        Array.from({ length: 5 }, (_, j) => {
          let s = i === j ? damping : 0;
          for (let m = 0; m < 6; m++) s += J[i][m] * J[j][m];
          return s;
        }));
      const g = Array.from({ length: 5 }, (_, i) => {
        let s = 0;
        for (let m = 0; m < 6; m++) s -= J[i][m] * e[m];
        return s;
      });
      const step = solve5x5(A, g);
      if (!step) break;
      const pn = p.map((v, k) => v + step[k]);
      const rn = integrateHelicoid(pn[0], [pn[1], pn[2], pn[3]], pn[4], 96, 0.10);
      if (!rn) { damping *= 10; continue; }
      const en = residual(rn);
      const errN = Math.hypot(...en);
      if (errN < err) {
        p = pn; e = en; err = errN; dL = rn.dL;
        damping = Math.max(damping * 0.2, 1e-13);
      } else {
        damping *= 10;
      }
    }

    // Independent verification at doubled resolution
    const rv = integrateHelicoid(p[0], [p[1], p[2], p[3]], p[4], 192, 0.06);
    if (!rv) return null;
    const errV = Math.hypot(...residual(rv));
    if (!(errV <= 1e-6)) return null;

    const alpha = mod2pi(p[0] + Math.PI) - Math.PI;
    const V = [Math.cos(alpha), Math.sin(alpha), 0];
    const lam = [p[1], p[2], p[3]];
    const C = dot(lam, V);
    let nu = 1 - p[3];
    if (nu < -1e-6 || Math.abs(C) < 1e-5) return null;
    nu = Math.max(0, nu);
    const zeta = 2 * nu / Math.sqrt(Math.abs(C));
    return {
      type: 'H',
      alpha,
      lam,
      L_unit: p[4],
      C,
      nu,
      zeta,
      minW: rv.minW,
      error: errV,
    };
  }

  // Planar 2D CCC (LRL and RLR) with middle arc in [pi, 2*pi).
  function dubinsCCC2D(zG, uG, thG) {
    const d = Math.hypot(zG, uG);
    if (d >= 4 - 1e-9) return [];
    const base = Math.atan2(uG, zG);
    const a = mod2pi(-base), b = mod2pi(thG - base);
    const sa = Math.sin(a), sb = Math.sin(b), ca = Math.cos(a), cb = Math.cos(b);
    const out = [];
    let c = (6 - d * d + 2 * Math.cos(a - b) + 2 * d * (sa - sb)) / 8;
    if (Math.abs(c) <= 1) {
      const p = mod2pi(TAU - Math.acos(Math.max(-1, Math.min(1, c))));
      if (p >= Math.PI - 1e-7 && p < TAU - 1e-7) {
        const t = mod2pi(a - Math.atan2(ca - cb, d - sa + sb) + 0.5 * p);
        const q = mod2pi(a - b - t + p);
        out.push({ word: 'RLR', segs: [t, p, q] });
      }
    }
    c = (6 - d * d + 2 * Math.cos(a - b) + 2 * d * (-sa + sb)) / 8;
    if (Math.abs(c) <= 1) {
      const p = mod2pi(TAU - Math.acos(Math.max(-1, Math.min(1, c))));
      if (p >= Math.PI - 1e-7 && p < TAU - 1e-7) {
        const t = mod2pi(-a - Math.atan2(ca - cb, d + sa - sb) + 0.5 * p);
        const q = mod2pi(mod2pi(b) - a - t + p);
        out.push({ word: 'LRL', segs: [t, p, q] });
      }
    }
    return out;
  }

  function evalPlanarCCC2D(word, segs, s) {
    let z = 0, u = 0, th = 0, rem = s;
    for (let i = 0; i < 3 && rem > 0; i++) {
      const dt = Math.min(rem, segs[i]);
      if (dt > 0) {
        const sgn = word[i] === 'L' ? 1 : -1;
        const th2 = th + sgn * dt;
        z += sgn * (Math.sin(th2) - Math.sin(th));
        u += sgn * (Math.cos(th) - Math.cos(th2));
        th = th2;
      }
      rem -= dt;
    }
    return { z, u, th };
  }

  function planarCCC(goalPos, goalDir, r = 1.0) {
    const x = goalPos.map(a => a / r);
    const s = norm(goalDir);
    const v = goalDir.map(a => a / s);
    if (Math.abs(x[0] * v[1] - x[1] * v[0]) > 1e-6) return [];
    const hx = Math.hypot(x[0], x[1]), hv = Math.hypot(v[0], v[1]);
    let phi = 0;
    if (hx >= hv && hx > 1e-9) phi = Math.atan2(x[1], x[0]);
    else if (hv > 1e-9) phi = Math.atan2(v[1], v[0]);
    const e1 = [Math.cos(phi), Math.sin(phi), 0];
    const uG = x[0] * e1[0] + x[1] * e1[1], zG = x[2];
    const yu = v[0] * e1[0] + v[1] * e1[1], yz = v[2];
    const thG = Math.atan2(yu, yz);
    const out = [];
    for (const cand of dubinsCCC2D(zG, uG, thG)) {
      const total = cand.segs[0] + cand.segs[1] + cand.segs[2];
      const end = evalPlanarCCC2D(cand.word, cand.segs, total);
      const xe = [end.u * e1[0], end.u * e1[1], end.z];
      const ve = [Math.sin(end.th) * e1[0], Math.sin(end.th) * e1[1], Math.cos(end.th)];
      const err = Math.hypot(
        xe[0] - x[0], xe[1] - x[1], xe[2] - x[2],
        ve[0] - v[0], ve[1] - v[1], ve[2] - v[2]
      );
      if (err > 1e-7) continue;
      out.push({
        type: 'CCC',
        word: cand.word,
        phi,
        segs: cand.segs.map(a => a * r),
        angles: cand.segs.slice(),
        length: total * r,
        error: err,
      });
    }
    out.sort((a, b) => a.length - b.length);
    return out;
  }

  function planarCCCSeeds(xg, yg) {
    const phis = [];
    if (Math.hypot(xg[0], xg[1]) > 1e-6) phis.push(Math.atan2(xg[1], xg[0]));
    if (Math.hypot(yg[0], yg[1]) > 1e-6) {
      const p2 = Math.atan2(yg[1], yg[0]);
      if (!phis.length || Math.abs(mod2pi(p2 - phis[0] + Math.PI) - Math.PI) > 1e-3) phis.push(p2);
    }
    if (!phis.length) phis.push(0);
    const seeds = [];
    for (const phi of phis) {
      const e1 = [Math.cos(phi), Math.sin(phi), 0];
      const uG = xg[0] * e1[0] + xg[1] * e1[1], zG = xg[2];
      const yu = yg[0] * e1[0] + yg[1] * e1[1], yz = yg[2];
      if (Math.hypot(yu, yz) < 1e-6) continue;
      const thG = Math.atan2(yu, yz);
      for (const { word, segs } of dubinsCCC2D(zG, uG, thG)) {
        const [t1, t2, t3] = segs;
        const am = 0.5 * t2;
        const denom = Math.cos(t1 - am) - Math.cos(am);
        if (Math.abs(denom) < 1e-5) continue;
        const A = 1 / denom;
        const phi0 = A * Math.cos(t1 - am);
        const phip0 = A * Math.sin(t1 - am);
        const alpha = word === 'LRL' ? phi - 0.5 * Math.PI : phi + 0.5 * Math.PI;
        const n0 = word === 'LRL' ? e1 : [-e1[0], -e1[1], 0];
        const V = [Math.cos(alpha), Math.sin(alpha), 0];
        for (const cPert of [-0.02, 0.02]) {
          seeds.push([alpha, phip0 * n0[0] + cPert * V[0], phip0 * n0[1] + cPert * V[1], phi0, t1 + t2 + t3]);
        }
      }
    }
    return seeds;
  }

  function helicoidalCandidates(goalPos, goalDir, r = 1.0, maxLength = null, fast = false) {
    const xg = goalPos.map(a => a / r);
    const s = norm(goalDir);
    const yg = goalDir.map(a => a / s);
    const d = norm(xg);
    const maxU = maxLength !== null ? maxLength / r : null;
    const angX = Math.hypot(xg[0], xg[1]) > 1e-6 ? Math.atan2(xg[1], xg[0]) - 0.5 * Math.PI : 0;
    const sN = xg[0] * yg[1] - xg[1] * yg[0];

    const L0 = Math.max(d * 1.05, 0.35);
    const LList = [L0];
    if (maxU !== null && maxU > L0 + 0.8) LList.push(Math.min(L0 + 1.6, 0.78 * maxU));

    const seeds = [];
    const nAng = fast ? 4 : 6;
    for (let k = 0; k < nAng; k++) {
      const a = angX + k * TAU / nAng;
      const ca = Math.cos(a), sa = Math.sin(a);
      for (const c of [-0.6, 0.6]) {
        for (const Ls of LList) seeds.push([a, -c * ca, -c * sa, c * c, Ls]);
      }
    }
    if (d < 2.4) {
      const sgn = sN >= 0 ? -1 : 1;
      for (let k = 0; k < 4; k++) {
        const a = angX + k * 0.5 * Math.PI;
        const ca = Math.cos(a), sa = Math.sin(a);
        seeds.push([a, sgn * 0.15 * ca, sgn * 0.15 * sa, -2.0, L0]);
      }
    }
    if (d < 3.9) seeds.push(...planarCCCSeeds(xg, yg));

    const sols = [];
    for (const sd of seeds) {
      const sol = lmShoot(xg, yg, sd, fast ? 36 : 40, fast ? 30 : 38);
      if (!sol) continue;
      if (maxU !== null && sol.L_unit > maxU * 1.35 + 1.5) continue;
      if (sols.some(q =>
        Math.abs(sol.L_unit - q.L_unit) < 1e-3 &&
        Math.abs(sol.C - q.C) < 5e-3 &&
        Math.abs(sol.nu - q.nu) < 5e-3
      )) continue;
      sol.length = sol.L_unit * r;
      sols.push(sol);
    }
    sols.sort((a, b) => a.length - b.length);
    return sols;
  }

  function solve(goalPos, goalDir, r = 1.0, fast = false) {
    const cscRes = CSC3D.solve(goalPos, goalDir, r);
    const cscList = cscRes.paths.map(p => ({
      type: 'CSC',
      psi1: p.psi[0],
      psi2: p.psi[1],
      phi1: p.phi[0],
      phi2: p.phi[1],
      d: p.d,
      length: p.length,
    }));
    const cccList = planarCCC(goalPos, goalDir, r);
    const nonH = cscList.concat(cccList);
    const bestCS = nonH.length ? Math.min(...nonH.map(p => p.length)) : null;
    const hList = helicoidalCandidates(goalPos, goalDir, r, bestCS, fast);
    const allPaths = hList.concat(cscList, cccList).sort((a, b) => a.length - b.length);
    return {
      paths: allPaths,
      shortest: allPaths[0] || null,
      bestH: hList[0] || null,
      bestCSC: cscList[0] || null,
      bestCCC: cccList[0] || null,
      nonplanarity: nonplanarity(goalPos, goalDir),
      degenerate: cscRes.degenerate,
      infinite: cscRes.infinite,
    };
  }

  function sample(path, r = 1.0, n = 240) {
    if (path.type === 'H') {
      const alpha = path.alpha, lam = path.lam, L = path.L_unit, C = path.C;
      const vx = Math.cos(alpha), vy = Math.sin(alpha);
      const lx = lam[0], ly = lam[1], lz = lam[2];
      let x0 = 0, x1 = 0, x2 = 0, y0 = 0, y1 = 0, y2 = 1, sCur = 0;
      const out = [];
      const f = (px0, px1, px2, py0, py1, py2) => {
        const ww0 = vx - (px1 * lz - px2 * ly);
        const ww1 = vy - (px2 * lx - px0 * lz);
        const ww2 = -(px0 * ly - px1 * lx);
        const inn = 1 / Math.sqrt(ww0 * ww0 + ww1 * ww1 + ww2 * ww2);
        const u0 = ww0 * inn, u1 = ww1 * inn, u2 = ww2 * inn;
        return [py0, py1, py2, py1 * u2 - py2 * u1, py2 * u0 - py0 * u2, py0 * u1 - py1 * u0];
      };
      for (let k = 0; k <= n; k++) {
        const target = L * k / n;
        while (sCur < target - 1e-13) {
          const w0 = vx - (x1 * lz - x2 * ly);
          const w1 = vy - (x2 * lx - x0 * lz);
          const w2 = -(x0 * ly - x1 * lx);
          const nw = Math.sqrt(w0 * w0 + w1 * w1 + w2 * w2);
          const rate = Math.max(1, Math.abs(C) / (nw * nw), 1 / Math.max(nw, 1e-6));
          let h = Math.min(target - sCur, 0.12 / rate);
          if (h < 1e-8) h = target - sCur;
          const k1 = f(x0, x1, x2, y0, y1, y2);
          const k2 = f(x0 + 0.5 * h * k1[0], x1 + 0.5 * h * k1[1], x2 + 0.5 * h * k1[2],
                       y0 + 0.5 * h * k1[3], y1 + 0.5 * h * k1[4], y2 + 0.5 * h * k1[5]);
          const k3 = f(x0 + 0.5 * h * k2[0], x1 + 0.5 * h * k2[1], x2 + 0.5 * h * k2[2],
                       y0 + 0.5 * h * k2[3], y1 + 0.5 * h * k2[4], y2 + 0.5 * h * k2[5]);
          const k4 = f(x0 + h * k3[0], x1 + h * k3[1], x2 + h * k3[2],
                       y0 + h * k3[3], y1 + h * k3[4], y2 + h * k3[5]);
          const c6 = h / 6;
          x0 += c6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
          x1 += c6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
          x2 += c6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]);
          y0 += c6 * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]);
          y1 += c6 * (k1[4] + 2 * k2[4] + 2 * k3[4] + k4[4]);
          y2 += c6 * (k1[5] + 2 * k2[5] + 2 * k3[5] + k4[5]);
          const ny = Math.sqrt(y0 * y0 + y1 * y1 + y2 * y2);
          y0 /= ny; y1 /= ny; y2 /= ny;
          sCur += h;
        }
        const w0 = vx - (x1 * lz - x2 * ly);
        const w1 = vy - (x2 * lx - x0 * lz);
        const w2 = -(x0 * ly - x1 * lx);
        const nw2 = w0 * w0 + w1 * w1 + w2 * w2;
        out.push({
          s: target * r,
          x: [x0 * r, x1 * r, x2 * r],
          v: [y0, y1, y2],
          kappa: 1 / r,
          tau: -C / (r * nw2),
        });
      }
      return out;
    }

    if (path.type === 'CCC') {
      const e1 = [Math.cos(path.phi), Math.sin(path.phi), 0];
      const segs = path.angles;
      const total = segs[0] + segs[1] + segs[2];
      const out = [];
      for (let k = 0; k <= n; k++) {
        const t = total * k / n;
        const q = evalPlanarCCC2D(path.word, segs, t);
        out.push({
          s: t * r,
          x: [q.u * e1[0] * r, q.u * e1[1] * r, q.z * r],
          v: [Math.sin(q.th) * e1[0], Math.sin(q.th) * e1[1], Math.cos(q.th)],
          kappa: 1 / r,
          tau: 0,
        });
      }
      return out;
    }

    // CSC
    const psi1 = path.psi1, psi2 = path.psi2, phi1 = path.phi1, phi2 = path.phi2;
    const d = path.d / r, total = psi1 + d + psi2;
    const n1 = [Math.cos(phi1), Math.sin(phi1), 0];
    const zAxis = [0, 0, 1];
    const s1 = Math.sin(psi1), c1 = Math.cos(psi1);
    const hVec = [s1 * n1[0], s1 * n1[1], c1];
    const m = [c1 * n1[0], c1 * n1[1], -s1];
    const side = cross(hVec, m);
    const n2 = [0, 1, 2].map(i => Math.cos(phi2) * m[i] + Math.sin(phi2) * side[i]);
    const out = [];
    for (let k = 0; k <= n; k++) {
      const t = total * k / n;
      const a = Math.min(t, psi1);
      const line = Math.min(Math.max(t - psi1, 0), d);
      const e = Math.max(t - psi1 - d, 0);
      const x = [0, 1, 2].map(i => (
        (1 - Math.cos(a)) * n1[i] + Math.sin(a) * zAxis[i] + line * hVec[i] +
        (1 - Math.cos(e)) * n2[i] + Math.sin(e) * hVec[i]
      ) * r);
      const v = e > 0
        ? [0, 1, 2].map(i => Math.sin(e) * n2[i] + Math.cos(e) * hVec[i])
        : [Math.sin(a) * n1[0], Math.sin(a) * n1[1], Math.cos(a)];
      const onLine = t > psi1 && t < psi1 + d;
      out.push({
        s: t * r,
        x,
        v,
        kappa: onLine ? 0 : 1 / r,
        tau: 0,
      });
    }
    return out;
  }

  return { solve, sample, nonplanarity, sussmannCounterexample, constantTorsionPose };
})();

if (typeof module !== 'undefined') module.exports = Curvature3D;
