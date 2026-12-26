// Planar maneuver automaton motion planner (no DOM access).
// Implements the maneuver automaton representation (trim trajectories,
// finite-time maneuvers, SE(2) symmetry invariance, and exact primitive
// chaining) and the randomized incremental tree planner (Algorithm D with
// exploration/optimization ordering, secondary milestones, and branch-and-bound
// pruning) from E. Frazzoli, M. A. Dahleh, and E. Feron, "Real-Time Motion
// Planning for Agile Autonomous Vehicles," Journal of Guidance, Control, and
// Dynamics, vol. 25, no. 1, pp. 116-129, 2002, doi:10.2514/2.4856.
// Written independently for dubinspaths.com from the paper.

const ManeuverAutomaton = (() => {
  const TWO_PI = 2 * Math.PI;
  const EPS = 1e-12;

  function mod2pi(a) {
    const m = ((a % TWO_PI) + TWO_PI) % TWO_PI;
    return TWO_PI - m < 1e-11 ? 0 : m;
  }

  function wrapPi(a) {
    let m = ((a + Math.PI) % TWO_PI + TWO_PI) % TWO_PI - Math.PI;
    if (m <= -Math.PI) m += TWO_PI;
    return m;
  }

  // Group composition and inverse in SE(2): g = {x, y, th}.
  function se2Compose(g1, g2) {
    const c = Math.cos(g1.th), s = Math.sin(g1.th);
    return {
      x: g1.x + c * g2.x - s * g2.y,
      y: g1.y + s * g2.x + c * g2.y,
      th: g1.th + g2.th,
    };
  }

  function se2Inv(g) {
    const c = Math.cos(g.th), s = Math.sin(g.th);
    return {
      x: -(c * g.x + s * g.y),
      y: s * g.x - c * g.y,
      th: -g.th,
    };
  }

  // Seeded PRNG (mulberry32) for repeatable randomized tree searches.
  function makeRng(seed) {
    let a = (seed >>> 0) || 1;
    return () => {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // 16-point Gauss-Legendre nodes and weights mapped to [0, 1].
  const GL8_X = [
    -0.9894009349916499, -0.9445750230732326, -0.8656312023878318, -0.7554044083550030,
    -0.6178762444026438, -0.4580167776572274, -0.2816035507792589, -0.0950125098376374,
  ];
  const GL8_W = [
    0.0271524594117541, 0.0622535239386479, 0.0951585116824928, 0.1246289712555339,
    0.1495959888165767, 0.1691565193950025, 0.1826034150449236, 0.1894506104550685,
  ];
  const GL16_T = [];
  const GL16_W = [];
  for (let i = 0; i < 8; i++) {
    GL16_T.push(0.5 * (1 + GL8_X[i]));
    GL16_W.push(0.5 * GL8_W[i]);
  }
  for (let i = 7; i >= 0; i--) {
    GL16_T.push(0.5 * (1 - GL8_X[i]));
    GL16_W.push(0.5 * GL8_W[i]);
  }

  // 4-point Gauss-Legendre on [0, 1] for fast, high-accuracy subinterval sampling.
  const GL4_T = [0.06943184420297371, 0.33000947820757187, 0.6699905217924281, 0.9305681557970262];
  const GL4_W = [0.17392742256872693, 0.3260725774312731, 0.3260725774312731, 0.17392742256872693];

  // Exact SE(2) displacement for coasting in trim (v, w) for duration tau >= 0.
  function trimDisp(v, w, tau) {
    if (Math.abs(w) < EPS) {
      return { x: v * tau, y: 0, th: 0 };
    }
    const dth = w * tau;
    const r = v / w;
    return {
      x: r * Math.sin(dth),
      y: r * (1 - Math.cos(dth)),
      th: dth,
    };
  }

  // Exact SE(2) displacement for a constant-(a, alpha) maneuver on [0, T].
  function maneuverDisp(v0, w0, v1, w1, T) {
    if (T <= 0) return { x: 0, y: 0, th: 0 };
    const a = (v1 - v0) / T;
    const al = (w1 - w0) / T;
    let dx = 0, dy = 0;
    for (let i = 0; i < 16; i++) {
      const t = GL16_T[i] * T;
      const wt = GL16_W[i] * T;
      const vt = v0 + a * t;
      const th = w0 * t + 0.5 * al * t * t;
      dx += wt * vt * Math.cos(th);
      dy += wt * vt * Math.sin(th);
    }
    return { x: dx, y: dy, th: 0.5 * (w0 + w1) * T };
  }

  // Integrate maneuver pose in body frame from t0 to t1 using 4-point GL.
  function maneuverStep(v0, w0, a, al, t0, t1) {
    const dt = t1 - t0;
    let dx = 0, dy = 0;
    for (let i = 0; i < 4; i++) {
      const t = t0 + GL4_T[i] * dt;
      const wt = GL4_W[i] * dt;
      const vt = v0 + a * t;
      const th = w0 * t + 0.5 * al * t * t;
      dx += wt * vt * Math.cos(th);
      dy += wt * vt * Math.sin(th);
    }
    return { dx, dy };
  }

  // Build the maneuver automaton M = (Q_T, Sigma) and precompute short chains.
  function buildLibrary(opts = {}) {
    const mode = opts.mode || 'two-speed';
    const vSlow = opts.vSlow !== undefined ? opts.vSlow : 1.0;
    const vFast = opts.vFast !== undefined ? opts.vFast : 2.0;
    const aLat = opts.aLat !== undefined ? opts.aLat : 1.0;
    const aMax = opts.aMax !== undefined ? opts.aMax : 1.5;
    const alphaMax = opts.alphaMax !== undefined ? opts.alphaMax : 2.0;

    let trims;
    if (mode === 'two-speed') {
      const w1 = aLat / vSlow;
      const w2 = aLat / vFast;
      trims = [
        { id: 0, name: 'SL', label: 'Slow left', v: vSlow, w: w1, row: 1, col: 0 },
        { id: 1, name: 'SS', label: 'Slow straight', v: vSlow, w: 0, row: 1, col: 1 },
        { id: 2, name: 'SR', label: 'Slow right', v: vSlow, w: -w1, row: 1, col: 2 },
        { id: 3, name: 'FL', label: 'Fast left', v: vFast, w: w2, row: 0, col: 0 },
        { id: 4, name: 'FS', label: 'Fast straight', v: vFast, w: 0, row: 0, col: 1 },
        { id: 5, name: 'FR', label: 'Fast right', v: vFast, w: -w2, row: 0, col: 2 },
      ];
    } else {
      const w1 = aLat / vSlow;
      trims = [
        { id: 0, name: 'L', label: 'Left turn', v: vSlow, w: w1, row: 0, col: 0 },
        { id: 1, name: 'S', label: 'Straight', v: vSlow, w: 0, row: 0, col: 1 },
        { id: 2, name: 'R', label: 'Right turn', v: vSlow, w: -w1, row: 0, col: 2 },
      ];
    }

    const n = trims.length;
    const maneuvers = [];
    const adj = Array.from({ length: n }, () => Array(n).fill(null));

    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) {
        if (i === j) continue;
        const qi = trims[i], qj = trims[j];
        // Same-speed left<->right is identically composed from L->S and S->R.
        if (Math.abs(qi.v - qj.v) < EPS && qi.w * qj.w < 0) continue;
        const T = Math.max(Math.abs(qj.v - qi.v) / aMax, Math.abs(qj.w - qi.w) / alphaMax);
        // Check lateral acceleration envelope v(t)|w(t)| <= aLat along the transition.
        let feasible = true;
        for (let k = 0; k <= 24; k++) {
          const s = k / 24;
          const vt = qi.v + s * (qj.v - qi.v);
          const wt = qi.w + s * (qj.w - qi.w);
          if (Math.abs(vt * wt) > aLat + 1e-8) {
            feasible = false;
            break;
          }
        }
        if (!feasible) continue;
        const a = (qj.v - qi.v) / T;
        const alpha = (qj.w - qi.w) / T;
        const disp = maneuverDisp(qi.v, qi.w, qj.v, qj.w, T);
        const arcLen = 0.5 * (qi.v + qj.v) * T;
        // Pre-sample body-frame polyline for fast collision checks and rendering.
        const nSub = Math.max(6, Math.ceil(arcLen / 0.08));
        const bodyPts = [{ x: 0, y: 0, th: 0, v: qi.v, w: qi.w, t: 0 }];
        let bx = 0, by = 0;
        for (let s = 1; s <= nSub; s++) {
          const t0 = ((s - 1) / nSub) * T;
          const t1 = (s / nSub) * T;
          const step = maneuverStep(qi.v, qi.w, a, alpha, t0, t1);
          bx += step.dx;
          by += step.dy;
          bodyPts.push({
            x: bx,
            y: by,
            th: qi.w * t1 + 0.5 * alpha * t1 * t1,
            v: qi.v + a * t1,
            w: qi.w + alpha * t1,
            t: t1,
          });
        }
        // Snap final sample to the 16-point GL displacement.
        bodyPts[nSub].x = disp.x;
        bodyPts[nSub].y = disp.y;
        bodyPts[nSub].th = disp.th;
        bodyPts[nSub].v = qj.v;
        bodyPts[nSub].w = qj.w;

        const m = {
          id: maneuvers.length,
          from: i,
          to: j,
          name: qi.name + '\u2192' + qj.name,
          v0: qi.v,
          w0: qi.w,
          v1: qj.v,
          w1: qj.w,
          a,
          alpha,
          T,
          arcLen,
          disp,
          bodyPts,
          maxStep: arcLen / nSub,
        };
        maneuvers.push(m);
        adj[i][j] = m;
      }
    }

    // Precompute shortest and near-shortest maneuver chains (0, 1, or 2 edges).
    const chains = Array.from({ length: n }, () => Array.from({ length: n }, () => []));
    for (let i = 0; i < n; i++) {
      chains[i][i] = [{ edges: [], T: 0, disp: { x: 0, y: 0, th: 0 } }];
      for (let j = 0; j < n; j++) {
        if (i === j) continue;
        const cands = [];
        if (adj[i][j]) {
          const m = adj[i][j];
          cands.push({ edges: [m], T: m.T, disp: m.disp });
        }
        for (let k = 0; k < n; k++) {
          if (k !== i && k !== j && adj[i][k] && adj[k][j]) {
            const m1 = adj[i][k], m2 = adj[k][j];
            // Include 2-edge chain if no direct edge exists, or for speed-change straights.
            if (!adj[i][j]) {
              cands.push({
                edges: [m1, m2],
                T: m1.T + m2.T,
                disp: se2Compose(m1.disp, m2.disp),
              });
            }
          }
        }
        cands.sort((c1, c2) => c1.T - c2.T);
        if (cands.length > 0) {
          const minT = cands[0].T;
          chains[i][j] = cands.filter((c) => c.T <= minT + 0.55);
        }
      }
    }

    const turns = trims.filter((q) => Math.abs(q.w) > EPS);
    const straights = trims.filter((q) => Math.abs(q.w) <= EPS);
    const vMax = Math.max(...trims.map((q) => q.v));

    // Precompute zero-coast "kick" maneuver pairs (straight -> turn -> straight)
    // used to achieve small heading/lateral adjustments without a full loop.
    const kicks = [];
    for (const qs1 of straights) {
      for (const qc of turns) {
        for (const mIn of chains[qs1.id][qc.id]) {
          for (const qs2 of straights) {
            for (const mOut of chains[qc.id][qs2.id]) {
              const disp = se2Compose(mIn.disp, mOut.disp);
              if (Math.abs(Math.sin(disp.th)) < 1e-6) continue;
              kicks.push({
                qs1: qs1.id,
                qc: qc.id,
                qs2: qs2.id,
                wSign: qc.w > 0 ? 1 : -1,
                edges: mIn.edges.concat(mOut.edges),
                T: mIn.T + mOut.T,
                disp,
              });
            }
          }
        }
      }
    }

    return { mode, vSlow, vFast, aLat, aMax, alphaMax, vMax, trims, turns, straights, maneuvers, adj, chains, kicks };
  }

  // ---------- Closed-form 3-DOF template solvers ----------

  function solveCSC(gS, gE, qa, qs, qb, M1, M2, Tfix) {
    const ra = qa.v / qa.w, rb = qb.v / qb.w, vs = qs.v;
    const cax = gS.x - ra * Math.sin(gS.th);
    const cay = gS.y + ra * Math.cos(gS.th);
    const cbx = gE.x - rb * Math.sin(gE.th);
    const cby = gE.y + rb * Math.cos(gE.th);

    const d1 = M1.disp.th, d2 = M2.disp.th;
    const c1 = Math.cos(-d1), s1 = Math.sin(-d1);
    const u1x = c1 * M1.disp.x - s1 * (M1.disp.y - ra);
    const u1y = s1 * M1.disp.x + c1 * (M1.disp.y - ra);
    const c2 = Math.cos(d2), s2 = Math.sin(d2);
    const u2x = s2 * rb - M2.disp.x;
    const u2y = -c2 * rb - M2.disp.y;

    const wx = u1x - u2x, wy = u1y - u2y;
    const dx = cbx - cax, dy = cby - cay;
    const D = Math.hypot(dx, dy);
    if (D < Math.abs(wy) - 1e-11) return null;

    const ratio = D > EPS ? Math.max(-1, Math.min(1, wy / D)) : 0;
    const ad = Math.atan2(dy, dx);
    const gam = Math.asin(ratio);
    const sa = qa.w > 0 ? 1 : -1;
    const sb = qb.w > 0 ? 1 : -1;
    const absWa = Math.abs(qa.w), absWb = Math.abs(qb.w);

    let best = null;
    for (let k = 0; k < 2; k++) {
      const diff = k === 0 ? gam : Math.PI - gam;
      const L = D * Math.cos(diff) - wx;
      if (L < -1e-9) continue;
      const Lc = L < 0 ? 0 : L;
      const psi = ad - diff;
      const th1 = psi - d1;
      const th2 = psi + d2;
      const ta = mod2pi(sa * (th1 - gS.th)) / absWa;
      const ts = Lc / vs;
      const tb = mod2pi(sb * (gE.th - th2)) / absWb;
      const cost = Tfix + ta + ts + tb;
      if (!best || cost < best.cost) best = { cost, t1: ta, t2: ts, t3: tb };
    }
    return best;
  }

  function solveCCC(gS, gE, qa, qc, qb, M1, M2, Tfix) {
    const ra = qa.v / qa.w, rc = qc.v / qc.w, rb = qb.v / qb.w;
    const cax = gS.x - ra * Math.sin(gS.th);
    const cay = gS.y + ra * Math.cos(gS.th);
    const cbx = gE.x - rb * Math.sin(gE.th);
    const cby = gE.y + rb * Math.cos(gE.th);

    const d1 = M1.disp.th, d2 = M2.disp.th;
    const v1x = M1.disp.x - Math.sin(d1) * rc;
    const v1y = M1.disp.y - ra + Math.cos(d1) * rc;
    const c2m = Math.cos(-d2), s2m = Math.sin(-d2);
    const v2x = -(c2m * M2.disp.x - s2m * (M2.disp.y - rc));
    const v2y = -rb - (s2m * M2.disp.x + c2m * (M2.disp.y - rc));

    const R1 = Math.hypot(v1x, v1y), R2 = Math.hypot(v2x, v2y);
    const dx = cbx - cax, dy = cby - cay;
    const D = Math.hypot(dx, dy);
    if (D < EPS || D > R1 + R2 + 1e-11 || D < Math.abs(R1 - R2) - 1e-11) return null;

    const cosA = Math.max(-1, Math.min(1, (D * D + R1 * R1 - R2 * R2) / (2 * D * R1)));
    const aOff = Math.acos(cosA);
    const base = Math.atan2(dy, dx);
    const ang1 = Math.atan2(v1y, v1x);
    const ang2 = Math.atan2(v2y, v2x);
    const sa = qa.w > 0 ? 1 : -1;
    const sc = qc.w > 0 ? 1 : -1;
    const sb = qb.w > 0 ? 1 : -1;
    const absWa = Math.abs(qa.w), absWc = Math.abs(qc.w), absWb = Math.abs(qb.w);

    let best = null;
    for (let sgn = -1; sgn <= 1; sgn += 2) {
      const angAC = base + sgn * aOff;
      const ccx = cax + R1 * Math.cos(angAC);
      const ccy = cay + R1 * Math.sin(angAC);
      const angBC = Math.atan2(ccy - cby, ccx - cbx);
      const th1 = angAC - ang1;
      const th2 = angBC - ang2;
      const ta = mod2pi(sa * (th1 - gS.th)) / absWa;
      const tc = mod2pi(sc * ((th2 - d2) - (th1 + d1))) / absWc;
      const tb = mod2pi(sb * (gE.th - th2)) / absWb;
      const cost = Tfix + ta + tc + tb;
      if (!best || cost < best.cost) best = { cost, t1: ta, t2: tc, t3: tb };
    }
    return best;
  }

  function solveSCS(gS, gE, qs1, qc, qs2, M1, M2, Tfix) {
    const d1 = M1.disp.th, d2 = M2.disp.th;
    const sc = qc.w > 0 ? 1 : -1;
    const tc = mod2pi(sc * ((gE.th - d2) - (gS.th + d1))) / Math.abs(qc.w);
    const mid = se2Compose(se2Compose(M1.disp, trimDisp(qc.v, qc.w, tc)), M2.disp);
    const c0 = Math.cos(gS.th), s0 = Math.sin(gS.th);
    const c1 = Math.cos(gE.th), s1 = Math.sin(gE.th);
    const mx = c0 * mid.x - s0 * mid.y;
    const my = s0 * mid.x + c0 * mid.y;
    const bx = gE.x - gS.x - mx;
    const by = gE.y - gS.y - my;
    const det = c0 * s1 - s0 * c1;
    let L1, L2;
    if (Math.abs(det) < 1e-8) {
      if (Math.abs(-s0 * bx + c0 * by) > 1e-6) return null;
      const proj = c0 * bx + s0 * by;
      if (c0 * c1 + s0 * s1 > 0) {
        if (proj < -1e-9) return null;
        const p = proj < 0 ? 0 : proj;
        if (qs1.v >= qs2.v) { L1 = p; L2 = 0; } else { L1 = 0; L2 = p; }
      } else {
        if (proj >= 0) { L1 = proj; L2 = 0; } else { L1 = 0; L2 = -proj; }
      }
    } else {
      L1 = (bx * s1 - by * c1) / det;
      L2 = (-bx * s0 + by * c0) / det;
      if (L1 < -1e-9 || L2 < -1e-9) return null;
      if (L1 < 0) L1 = 0;
      if (L2 < 0) L2 = 0;
    }
    const t1 = L1 / qs1.v, t2 = L2 / qs2.v;
    return { cost: Tfix + t1 + tc + t2, t1, t2: tc, t3: t2 };
  }

  function solveCCS(gS, gE, qa, qc, qs, M1, M2, Tfix) {
    const ra = qa.v / qa.w, rc = qc.v / qc.w, vs = qs.v;
    const cax = gS.x - ra * Math.sin(gS.th);
    const cay = gS.y + ra * Math.cos(gS.th);
    const d1 = M1.disp.th, d2 = M2.disp.th;
    const v1x = M1.disp.x - Math.sin(d1) * rc;
    const v1y = M1.disp.y - ra + Math.cos(d1) * rc;
    const R1 = Math.hypot(v1x, v1y);
    const ang1 = Math.atan2(v1y, v1x);

    const psi = gE.th;
    const c2m = Math.cos(-d2), s2m = Math.sin(-d2);
    const w2x = c2m * M2.disp.x - s2m * (M2.disp.y - rc);
    const w2y = s2m * M2.disp.x + c2m * (M2.disp.y - rc);
    const cp = Math.cos(psi), sp = Math.sin(psi);
    const gx = gE.x - cax, gy = gE.y - cay;
    const ex = cp * gx + sp * gy;
    const ey = -sp * gx + cp * gy;
    const cyLoc = ey - w2y;
    const disc = R1 * R1 - cyLoc * cyLoc;
    if (disc < -1e-10) return null;

    const sq = Math.sqrt(disc < 0 ? 0 : disc);
    const sa = qa.w > 0 ? 1 : -1;
    const sc = qc.w > 0 ? 1 : -1;
    const absWa = Math.abs(qa.w), absWc = Math.abs(qc.w);
    const th2 = psi - d2;

    let best = null;
    for (let sgn = -1; sgn <= 1; sgn += 2) {
      const cxLoc = sgn * sq;
      const L = ex - w2x - cxLoc;
      if (L < -1e-9) continue;
      const Lc = L < 0 ? 0 : L;
      const angAC = psi + Math.atan2(cyLoc, cxLoc);
      const th1 = angAC - ang1;
      const ta = mod2pi(sa * (th1 - gS.th)) / absWa;
      const tc = mod2pi(sc * (th2 - (th1 + d1))) / absWc;
      const ts = Lc / vs;
      const cost = Tfix + ta + tc + ts;
      if (!best || cost < best.cost) best = { cost, t1: ta, t2: tc, t3: ts };
    }
    return best;
  }

  function solveSCC(gS, gE, qs, qc, qb, M1, M2, Tfix) {
    const rc = qc.v / qc.w, rb = qb.v / qb.w, vs = qs.v;
    const cbx = gE.x - rb * Math.sin(gE.th);
    const cby = gE.y + rb * Math.cos(gE.th);
    const d1 = M1.disp.th, d2 = M2.disp.th;
    const c2m = Math.cos(-d2), s2m = Math.sin(-d2);
    const v2x = -(c2m * M2.disp.x - s2m * (M2.disp.y - rc));
    const v2y = -rb - (s2m * M2.disp.x + c2m * (M2.disp.y - rc));
    const R2 = Math.hypot(v2x, v2y);
    const ang2 = Math.atan2(v2y, v2x);

    const psi = gS.th;
    const w1x = M1.disp.x - Math.sin(d1) * rc;
    const w1y = M1.disp.y + Math.cos(d1) * rc;
    const cp = Math.cos(psi), sp = Math.sin(psi);
    const gx = gS.x - cbx, gy = gS.y - cby;
    const sx = cp * gx + sp * gy;
    const sy = -sp * gx + cp * gy;
    const cyLoc = sy + w1y;
    const disc = R2 * R2 - cyLoc * cyLoc;
    if (disc < -1e-10) return null;

    const sq = Math.sqrt(disc < 0 ? 0 : disc);
    const sc = qc.w > 0 ? 1 : -1;
    const sb = qb.w > 0 ? 1 : -1;
    const absWc = Math.abs(qc.w), absWb = Math.abs(qb.w);
    const th1 = psi + d1;

    let best = null;
    for (let sgn = -1; sgn <= 1; sgn += 2) {
      const cxLoc = sgn * sq;
      const L = cxLoc - sx - w1x;
      if (L < -1e-9) continue;
      const Lc = L < 0 ? 0 : L;
      const angBC = psi + Math.atan2(cyLoc, cxLoc);
      const th2 = angBC - ang2;
      const ts = Lc / vs;
      const tc = mod2pi(sc * ((th2 - d2) - th1)) / absWc;
      const tb = mod2pi(sb * (gE.th - th2)) / absWb;
      const cost = Tfix + ts + tc + tb;
      if (!best || cost < best.cost) best = { cost, t1: ts, t2: tc, t3: tb };
    }
    return best;
  }

  // Exact obstacle-free solver over all 0-, 1-, 2-, and 3-trim templates.
  // If costOnly is true, returns only the minimum time scalar J*(x0, xf).
  function solveObstacleFreeCore(g0, q0, gf, qf, lib, costOnly) {
    const gRel = se2Compose(se2Inv(g0), gf);
    const { trims, turns, straights, chains, kicks } = lib;
    let bestCost = Infinity;
    let bestPlan = null;

    function consider(cost, items) {
      if (cost < bestCost) {
        bestCost = cost;
        if (!costOnly) bestPlan = items;
      }
    }

    // 0) Direct maneuver chain (0 trims).
    for (const ch of chains[q0][qf]) {
      if (ch.T >= bestCost) continue;
      if (Math.hypot(ch.disp.x - gRel.x, ch.disp.y - gRel.y) < 1e-6 &&
          Math.abs(wrapPi(ch.disp.th - gRel.th)) < 1e-6) {
        consider(ch.T, costOnly ? null : [{ kind: 'C', edges: ch.edges }]);
      }
    }

    // 1a) Single straight (S).
    for (const qs of straights) {
      for (const pre of chains[q0][qs.id]) {
        const gS = pre.disp;
        const c0 = Math.cos(gS.th), s0 = Math.sin(gS.th);
        for (const suf of chains[qs.id][qf]) {
          const Tfix = pre.T + suf.T;
          if (Tfix >= bestCost) continue;
          const gE = se2Compose(gRel, se2Inv(suf.disp));
          if (Math.abs(wrapPi(gE.th - gS.th)) > 1e-6) continue;
          const dx = gE.x - gS.x, dy = gE.y - gS.y;
          if (Math.abs(-s0 * dx + c0 * dy) > 1e-6) continue;
          const L = c0 * dx + s0 * dy;
          if (L >= -1e-9) {
            const ts = (L < 0 ? 0 : L) / qs.v;
            consider(Tfix + ts, costOnly ? null : [
              { kind: 'C', edges: pre.edges },
              { kind: 'T', q: qs.id, tau: ts },
              { kind: 'C', edges: suf.edges },
            ]);
          }
        }
      }
    }

    // 1b) Single turn (C).
    for (const qc of turns) {
      const sc = qc.w > 0 ? 1 : -1;
      const absWc = Math.abs(qc.w);
      for (const pre of chains[q0][qc.id]) {
        const gS = pre.disp;
        for (const suf of chains[qc.id][qf]) {
          const Tfix = pre.T + suf.T;
          if (Tfix >= bestCost) continue;
          const gE = se2Compose(gRel, se2Inv(suf.disp));
          const tc = mod2pi(sc * (gE.th - gS.th)) / absWc;
          if (Tfix + tc >= bestCost) continue;
          const pred = se2Compose(gS, trimDisp(qc.v, qc.w, tc));
          if (Math.hypot(pred.x - gE.x, pred.y - gE.y) < 1e-6) {
            consider(Tfix + tc, costOnly ? null : [
              { kind: 'C', edges: pre.edges },
              { kind: 'T', q: qc.id, tau: tc },
              { kind: 'C', edges: suf.edges },
            ]);
          }
        }
      }
    }

    // 2a) CS (turn then straight).
    for (const qa of turns) {
      const sa = qa.w > 0 ? 1 : -1, absWa = Math.abs(qa.w);
      for (const pre of chains[q0][qa.id]) {
        const gS = pre.disp;
        for (const qs of straights) {
          for (const M1 of chains[qa.id][qs.id]) {
            for (const suf of chains[qs.id][qf]) {
              const Tfix = pre.T + M1.T + suf.T;
              if (Tfix >= bestCost) continue;
              const gE = se2Compose(gRel, se2Inv(suf.disp));
              const ta = mod2pi(sa * (gE.th - M1.disp.th - gS.th)) / absWa;
              if (Tfix + ta >= bestCost) continue;
              const p1 = se2Compose(se2Compose(gS, trimDisp(qa.v, qa.w, ta)), M1.disp);
              const c1 = Math.cos(p1.th), s1 = Math.sin(p1.th);
              const dx = gE.x - p1.x, dy = gE.y - p1.y;
              if (Math.abs(-s1 * dx + c1 * dy) > 1e-6) continue;
              const L = c1 * dx + s1 * dy;
              if (L >= -1e-9) {
                const ts = (L < 0 ? 0 : L) / qs.v;
                consider(Tfix + ta + ts, costOnly ? null : [
                  { kind: 'C', edges: pre.edges },
                  { kind: 'T', q: qa.id, tau: ta },
                  { kind: 'C', edges: M1.edges },
                  { kind: 'T', q: qs.id, tau: ts },
                  { kind: 'C', edges: suf.edges },
                ]);
              }
            }
          }
        }
      }
    }

    // 2b) SC (straight then turn).
    for (const qs of straights) {
      for (const pre of chains[q0][qs.id]) {
        const gS = pre.disp;
        const c0 = Math.cos(gS.th), s0 = Math.sin(gS.th);
        for (const qb of turns) {
          const sb = qb.w > 0 ? 1 : -1, absWb = Math.abs(qb.w);
          for (const M1 of chains[qs.id][qb.id]) {
            for (const suf of chains[qb.id][qf]) {
              const Tfix = pre.T + M1.T + suf.T;
              if (Tfix >= bestCost) continue;
              const gE = se2Compose(gRel, se2Inv(suf.disp));
              const tb = mod2pi(sb * (gE.th - (gS.th + M1.disp.th))) / absWb;
              if (Tfix + tb >= bestCost) continue;
              const tail = se2Compose(M1.disp, trimDisp(qb.v, qb.w, tb));
              const pEndS = se2Compose(gE, se2Inv(tail));
              const dx = pEndS.x - gS.x, dy = pEndS.y - gS.y;
              if (Math.abs(-s0 * dx + c0 * dy) > 1e-6) continue;
              const L = c0 * dx + s0 * dy;
              if (L >= -1e-9) {
                const ts = (L < 0 ? 0 : L) / qs.v;
                consider(Tfix + ts + tb, costOnly ? null : [
                  { kind: 'C', edges: pre.edges },
                  { kind: 'T', q: qs.id, tau: ts },
                  { kind: 'C', edges: M1.edges },
                  { kind: 'T', q: qb.id, tau: tb },
                  { kind: 'C', edges: suf.edges },
                ]);
              }
            }
          }
        }
      }
    }

    // 2c) CC (two turns).
    for (const qa of turns) {
      const ra = qa.v / qa.w, sa = qa.w > 0 ? 1 : -1, absWa = Math.abs(qa.w);
      for (const pre of chains[q0][qa.id]) {
        const gS = pre.disp;
        const cax = gS.x - ra * Math.sin(gS.th);
        const cay = gS.y + ra * Math.cos(gS.th);
        for (const qb of turns) {
          if (qb.id === qa.id) continue;
          const rb = qb.v / qb.w, sb = qb.w > 0 ? 1 : -1, absWb = Math.abs(qb.w);
          for (const M1 of chains[qa.id][qb.id]) {
            const d1 = M1.disp.th;
            const v1x = M1.disp.x - Math.sin(d1) * rb;
            const v1y = M1.disp.y - ra + Math.cos(d1) * rb;
            const R1 = Math.hypot(v1x, v1y);
            if (R1 < 1e-9) continue;
            const ang1 = Math.atan2(v1y, v1x);
            for (const suf of chains[qb.id][qf]) {
              const Tfix = pre.T + M1.T + suf.T;
              if (Tfix >= bestCost) continue;
              const gE = se2Compose(gRel, se2Inv(suf.disp));
              const cbx = gE.x - rb * Math.sin(gE.th);
              const cby = gE.y + rb * Math.cos(gE.th);
              const D = Math.hypot(cbx - cax, cby - cay);
              if (Math.abs(D - R1) < 1e-6) {
                const th1 = Math.atan2(cby - cay, cbx - cax) - ang1;
                const ta = mod2pi(sa * (th1 - gS.th)) / absWa;
                const tb = mod2pi(sb * (gE.th - (th1 + d1))) / absWb;
                consider(Tfix + ta + tb, costOnly ? null : [
                  { kind: 'C', edges: pre.edges },
                  { kind: 'T', q: qa.id, tau: ta },
                  { kind: 'C', edges: M1.edges },
                  { kind: 'T', q: qb.id, tau: tb },
                  { kind: 'C', edges: suf.edges },
                ]);
              }
            }
          }
        }
      }
    }

    // 2d) SS (collinear speed change).
    for (const qs1 of straights) {
      for (const pre of chains[q0][qs1.id]) {
        const gS = pre.disp;
        const c0 = Math.cos(gS.th), s0 = Math.sin(gS.th);
        for (const qs2 of straights) {
          if (qs1.id === qs2.id) continue;
          for (const M1 of chains[qs1.id][qs2.id]) {
            const pM = se2Compose(gS, M1.disp);
            for (const suf of chains[qs2.id][qf]) {
              const Tfix = pre.T + M1.T + suf.T;
              if (Tfix >= bestCost) continue;
              const gE = se2Compose(gRel, se2Inv(suf.disp));
              if (Math.abs(wrapPi(gE.th - pM.th)) > 1e-6) continue;
              const dx = gE.x - pM.x, dy = gE.y - pM.y;
              if (Math.abs(-s0 * dx + c0 * dy) > 1e-6) continue;
              const L = c0 * dx + s0 * dy;
              if (L >= -1e-9) {
                const Lc = L < 0 ? 0 : L;
                const t1 = qs1.v >= qs2.v ? Lc / qs1.v : 0;
                const t2 = qs1.v >= qs2.v ? 0 : Lc / qs2.v;
                consider(Tfix + t1 + t2, costOnly ? null : [
                  { kind: 'C', edges: pre.edges },
                  { kind: 'T', q: qs1.id, tau: t1 },
                  { kind: 'C', edges: M1.edges },
                  { kind: 'T', q: qs2.id, tau: t2 },
                  { kind: 'C', edges: suf.edges },
                ]);
              }
            }
          }
        }
      }
    }

    // 2e) CSS / SSC (turn + collinear speed-change straight) for multi-speed exactness.
    if (straights.length > 1) {
      for (const qa of turns) {
        const sa = qa.w > 0 ? 1 : -1, absWa = Math.abs(qa.w);
        for (const pre of chains[q0][qa.id]) {
          const gS = pre.disp;
          for (const qs1 of straights) {
            for (const M1 of chains[qa.id][qs1.id]) {
              for (const qs2 of straights) {
                if (qs2.id === qs1.id) continue;
                for (const M2 of chains[qs1.id][qs2.id]) {
                  for (const suf of chains[qs2.id][qf]) {
                    const Tfix = pre.T + M1.T + M2.T + suf.T;
                    if (Tfix >= bestCost) continue;
                    const gE = se2Compose(gRel, se2Inv(suf.disp));
                    const ta = mod2pi(sa * (gE.th - M2.disp.th - M1.disp.th - gS.th)) / absWa;
                    if (Tfix + ta >= bestCost) continue;
                    const p1 = se2Compose(se2Compose(se2Compose(gS, trimDisp(qa.v, qa.w, ta)), M1.disp), M2.disp);
                    const c1 = Math.cos(p1.th), s1 = Math.sin(p1.th);
                    const dx = gE.x - p1.x, dy = gE.y - p1.y;
                    if (Math.abs(-s1 * dx + c1 * dy) > 1e-6) continue;
                    const L = c1 * dx + s1 * dy;
                    if (L >= -1e-9) {
                      const Lc = L < 0 ? 0 : L;
                      const ts1 = qs1.v >= qs2.v ? Lc / qs1.v : 0;
                      const ts2 = qs1.v >= qs2.v ? 0 : Lc / qs2.v;
                      consider(Tfix + ta + ts1 + ts2, costOnly ? null : [
                        { kind: 'C', edges: pre.edges },
                        { kind: 'T', q: qa.id, tau: ta },
                        { kind: 'C', edges: M1.edges },
                        { kind: 'T', q: qs1.id, tau: ts1 },
                        { kind: 'C', edges: M2.edges },
                        { kind: 'T', q: qs2.id, tau: ts2 },
                        { kind: 'C', edges: suf.edges },
                      ]);
                    }
                  }
                }
              }
            }
          }
        }
      }
      for (const qs1 of straights) {
        for (const pre of chains[q0][qs1.id]) {
          const gS = pre.disp;
          const c0 = Math.cos(gS.th), s0 = Math.sin(gS.th);
          for (const qs2 of straights) {
            if (qs2.id === qs1.id) continue;
            for (const M1 of chains[qs1.id][qs2.id]) {
              for (const qb of turns) {
                const sb = qb.w > 0 ? 1 : -1, absWb = Math.abs(qb.w);
                for (const M2 of chains[qs2.id][qb.id]) {
                  for (const suf of chains[qb.id][qf]) {
                    const Tfix = pre.T + M1.T + M2.T + suf.T;
                    if (Tfix >= bestCost) continue;
                    const gE = se2Compose(gRel, se2Inv(suf.disp));
                    const tb = mod2pi(sb * (gE.th - (gS.th + M1.disp.th + M2.disp.th))) / absWb;
                    if (Tfix + tb >= bestCost) continue;
                    const tail = se2Compose(se2Compose(M1.disp, M2.disp), trimDisp(qb.v, qb.w, tb));
                    const pEndS = se2Compose(gE, se2Inv(tail));
                    const dx = pEndS.x - gS.x, dy = pEndS.y - gS.y;
                    if (Math.abs(-s0 * dx + c0 * dy) > 1e-6) continue;
                    const L = c0 * dx + s0 * dy;
                    if (L >= -1e-9) {
                      const Lc = L < 0 ? 0 : L;
                      const ts1 = qs1.v >= qs2.v ? Lc / qs1.v : 0;
                      const ts2 = qs1.v >= qs2.v ? 0 : Lc / qs2.v;
                      consider(Tfix + ts1 + ts2 + tb, costOnly ? null : [
                        { kind: 'C', edges: pre.edges },
                        { kind: 'T', q: qs1.id, tau: ts1 },
                        { kind: 'C', edges: M1.edges },
                        { kind: 'T', q: qs2.id, tau: ts2 },
                        { kind: 'C', edges: M2.edges },
                        { kind: 'T', q: qb.id, tau: tb },
                        { kind: 'C', edges: suf.edges },
                      ]);
                    }
                  }
                }
              }
            }
          }
        }
      }
    }

    // 3a) SCS (straight - turn - straight).
    for (const qs1 of straights) {
      for (const pre of chains[q0][qs1.id]) {
        const gS = pre.disp;
        for (const qc of turns) {
          for (const M1 of chains[qs1.id][qc.id]) {
            for (const qs2 of straights) {
              for (const M2 of chains[qc.id][qs2.id]) {
                for (const suf of chains[qs2.id][qf]) {
                  const Tfix = pre.T + M1.T + M2.T + suf.T;
                  if (Tfix >= bestCost) continue;
                  const gE = se2Compose(gRel, se2Inv(suf.disp));
                  const r = solveSCS(gS, gE, qs1, qc, qs2, M1, M2, Tfix);
                  if (r && r.cost < bestCost) {
                    consider(r.cost, costOnly ? null : [
                      { kind: 'C', edges: pre.edges },
                      { kind: 'T', q: qs1.id, tau: r.t1 },
                      { kind: 'C', edges: M1.edges },
                      { kind: 'T', q: qc.id, tau: r.t2 },
                      { kind: 'C', edges: M2.edges },
                      { kind: 'T', q: qs2.id, tau: r.t3 },
                      { kind: 'C', edges: suf.edges },
                    ]);
                  }
                }
              }
            }
          }
        }
      }
    }

    // 3b) CSC (turn - straight - turn).
    for (const qa of turns) {
      for (const pre of chains[q0][qa.id]) {
        const gS = pre.disp;
        for (const qs of straights) {
          for (const M1 of chains[qa.id][qs.id]) {
            for (const qb of turns) {
              for (const M2 of chains[qs.id][qb.id]) {
                for (const suf of chains[qb.id][qf]) {
                  const Tfix = pre.T + M1.T + M2.T + suf.T;
                  if (Tfix >= bestCost) continue;
                  const gE = se2Compose(gRel, se2Inv(suf.disp));
                  const r = solveCSC(gS, gE, qa, qs, qb, M1, M2, Tfix);
                  if (r && r.cost < bestCost) {
                    consider(r.cost, costOnly ? null : [
                      { kind: 'C', edges: pre.edges },
                      { kind: 'T', q: qa.id, tau: r.t1 },
                      { kind: 'C', edges: M1.edges },
                      { kind: 'T', q: qs.id, tau: r.t2 },
                      { kind: 'C', edges: M2.edges },
                      { kind: 'T', q: qb.id, tau: r.t3 },
                      { kind: 'C', edges: suf.edges },
                    ]);
                  }
                }
              }
            }
          }
        }
      }
    }

    // 3c) CCC (turn - turn - turn).
    for (const qa of turns) {
      for (const pre of chains[q0][qa.id]) {
        const gS = pre.disp;
        for (const qc of turns) {
          if (qc.id === qa.id) continue;
          for (const M1 of chains[qa.id][qc.id]) {
            for (const qb of turns) {
              if (qb.id === qc.id) continue;
              for (const M2 of chains[qc.id][qb.id]) {
                for (const suf of chains[qb.id][qf]) {
                  const Tfix = pre.T + M1.T + M2.T + suf.T;
                  if (Tfix >= bestCost) continue;
                  const gE = se2Compose(gRel, se2Inv(suf.disp));
                  const r = solveCCC(gS, gE, qa, qc, qb, M1, M2, Tfix);
                  if (r && r.cost < bestCost) {
                    consider(r.cost, costOnly ? null : [
                      { kind: 'C', edges: pre.edges },
                      { kind: 'T', q: qa.id, tau: r.t1 },
                      { kind: 'C', edges: M1.edges },
                      { kind: 'T', q: qc.id, tau: r.t2 },
                      { kind: 'C', edges: M2.edges },
                      { kind: 'T', q: qb.id, tau: r.t3 },
                      { kind: 'C', edges: suf.edges },
                    ]);
                  }
                }
              }
            }
          }
        }
      }
    }

    // 3d) CCS (turn - turn - straight).
    for (const qa of turns) {
      for (const pre of chains[q0][qa.id]) {
        const gS = pre.disp;
        for (const qc of turns) {
          if (qc.id === qa.id) continue;
          for (const M1 of chains[qa.id][qc.id]) {
            for (const qs of straights) {
              for (const M2 of chains[qc.id][qs.id]) {
                for (const suf of chains[qs.id][qf]) {
                  const Tfix = pre.T + M1.T + M2.T + suf.T;
                  if (Tfix >= bestCost) continue;
                  const gE = se2Compose(gRel, se2Inv(suf.disp));
                  const r = solveCCS(gS, gE, qa, qc, qs, M1, M2, Tfix);
                  if (r && r.cost < bestCost) {
                    consider(r.cost, costOnly ? null : [
                      { kind: 'C', edges: pre.edges },
                      { kind: 'T', q: qa.id, tau: r.t1 },
                      { kind: 'C', edges: M1.edges },
                      { kind: 'T', q: qc.id, tau: r.t2 },
                      { kind: 'C', edges: M2.edges },
                      { kind: 'T', q: qs.id, tau: r.t3 },
                      { kind: 'C', edges: suf.edges },
                    ]);
                  }
                }
              }
            }
          }
        }
      }
    }

    // 3e) SCC (straight - turn - turn).
    for (const qs of straights) {
      for (const pre of chains[q0][qs.id]) {
        const gS = pre.disp;
        for (const qc of turns) {
          for (const M1 of chains[qs.id][qc.id]) {
            for (const qb of turns) {
              if (qb.id === qc.id) continue;
              for (const M2 of chains[qc.id][qb.id]) {
                for (const suf of chains[qb.id][qf]) {
                  const Tfix = pre.T + M1.T + M2.T + suf.T;
                  if (Tfix >= bestCost) continue;
                  const gE = se2Compose(gRel, se2Inv(suf.disp));
                  const r = solveSCC(gS, gE, qs, qc, qb, M1, M2, Tfix);
                  if (r && r.cost < bestCost) {
                    consider(r.cost, costOnly ? null : [
                      { kind: 'C', edges: pre.edges },
                      { kind: 'T', q: qs.id, tau: r.t1 },
                      { kind: 'C', edges: M1.edges },
                      { kind: 'T', q: qc.id, tau: r.t2 },
                      { kind: 'C', edges: M2.edges },
                      { kind: 'T', q: qb.id, tau: r.t3 },
                      { kind: 'C', edges: suf.edges },
                    ]);
                  }
                }
              }
            }
          }
        }
      }
    }

    // 3f) S - kick - S - C (coast straight before a minimum-turn kick, then straight and turn).
    for (const K of kicks) {
      const qs1 = trims[K.qs1], qs2 = trims[K.qs2];
      const sinD = Math.sin(K.disp.th);
      for (const pre of chains[q0][K.qs1]) {
        const gS = pre.disp;
        const c0 = Math.cos(gS.th), s0 = Math.sin(gS.th);
        const thM = gS.th + K.disp.th;
        const cm = Math.cos(thM), sm = Math.sin(thM);
        const kx = c0 * K.disp.x - s0 * K.disp.y;
        const ky = s0 * K.disp.x + c0 * K.disp.y;
        for (const qb of turns) {
          const sb = qb.w > 0 ? 1 : -1, absWb = Math.abs(qb.w);
          for (const M2 of chains[K.qs2][qb.id]) {
            for (const suf of chains[qb.id][qf]) {
              const Tfix = pre.T + K.T + M2.T + suf.T;
              if (Tfix >= bestCost) continue;
              const gE = se2Compose(gRel, se2Inv(suf.disp));
              const tb = mod2pi(sb * (gE.th - (thM + M2.disp.th))) / absWb;
              if (Tfix + tb >= bestCost) continue;
              const tail = se2Compose(M2.disp, trimDisp(qb.v, qb.w, tb));
              const gEndS2 = se2Compose(gE, se2Inv(tail));
              const bx = gEndS2.x - gS.x - kx;
              const by = gEndS2.y - gS.y - ky;
              const L1 = (bx * sm - by * cm) / sinD;
              const L2 = (-bx * s0 + by * c0) / sinD;
              if (L1 >= -1e-9 && L2 >= -1e-9) {
                const t1 = (L1 < 0 ? 0 : L1) / qs1.v;
                const t2 = (L2 < 0 ? 0 : L2) / qs2.v;
                const cost = Tfix + t1 + t2 + tb;
                if (cost < bestCost) {
                  consider(cost, costOnly ? null : [
                    { kind: 'C', edges: pre.edges },
                    { kind: 'T', q: qs1.id, tau: t1 },
                    { kind: 'C', edges: K.edges },
                    { kind: 'T', q: qs2.id, tau: t2 },
                    { kind: 'C', edges: M2.edges },
                    { kind: 'T', q: qb.id, tau: tb },
                    { kind: 'C', edges: suf.edges },
                  ]);
                }
              }
            }
          }
        }
      }
    }

    // 3g) C - S - kick - S (turn, straight, minimum-turn kick, then straight into goal).
    for (const K of kicks) {
      const qs1 = trims[K.qs1], qs2 = trims[K.qs2];
      const sinD = Math.sin(K.disp.th);
      for (const suf of chains[K.qs2][qf]) {
        const gE = se2Compose(gRel, se2Inv(suf.disp));
        const ce = Math.cos(gE.th), se = Math.sin(gE.th);
        const thM = gE.th - K.disp.th;
        const cm = Math.cos(thM), sm = Math.sin(thM);
        const kx = cm * K.disp.x - sm * K.disp.y;
        const ky = sm * K.disp.x + cm * K.disp.y;
        for (const qa of turns) {
          const sa = qa.w > 0 ? 1 : -1, absWa = Math.abs(qa.w);
          for (const pre of chains[q0][qa.id]) {
            const gS = pre.disp;
            for (const M1 of chains[qa.id][K.qs1]) {
              const Tfix = pre.T + M1.T + K.T + suf.T;
              if (Tfix >= bestCost) continue;
              const ta = mod2pi(sa * ((thM - M1.disp.th) - gS.th)) / absWa;
              if (Tfix + ta >= bestCost) continue;
              const gStartS1 = se2Compose(se2Compose(gS, trimDisp(qa.v, qa.w, ta)), M1.disp);
              const bx = gE.x - gStartS1.x - kx;
              const by = gE.y - gStartS1.y - ky;
              const L1 = (bx * se - by * ce) / sinD;
              const L2 = (-bx * sm + by * cm) / sinD;
              if (L1 >= -1e-9 && L2 >= -1e-9) {
                const t1 = (L1 < 0 ? 0 : L1) / qs1.v;
                const t2 = (L2 < 0 ? 0 : L2) / qs2.v;
                const cost = Tfix + ta + t1 + t2;
                if (cost < bestCost) {
                  consider(cost, costOnly ? null : [
                    { kind: 'C', edges: pre.edges },
                    { kind: 'T', q: qa.id, tau: ta },
                    { kind: 'C', edges: M1.edges },
                    { kind: 'T', q: qs1.id, tau: t1 },
                    { kind: 'C', edges: K.edges },
                    { kind: 'T', q: qs2.id, tau: t2 },
                    { kind: 'C', edges: suf.edges },
                  ]);
                }
              }
            }
          }
        }
      }
    }

    // 3h) S - kickL - S - kickR - S (small parallel lane-change offset at matching heading).
    for (const K1 of kicks) {
      const qs1 = trims[K1.qs1], qsm = trims[K1.qs2];
      const sin1 = Math.sin(K1.disp.th), cos1 = Math.cos(K1.disp.th);
      for (const K2 of kicks) {
        if (K2.qs1 !== K1.qs2 || K2.wSign === K1.wSign) continue;
        if (Math.abs(wrapPi(K1.disp.th + K2.disp.th)) > 1e-6) continue;
        const qs2 = trims[K2.qs2];
        for (const pre of chains[q0][K1.qs1]) {
          const gS = pre.disp;
          const c0 = Math.cos(gS.th), s0 = Math.sin(gS.th);
          const thM = gS.th + K1.disp.th;
          const cm = Math.cos(thM), sm = Math.sin(thM);
          const k1x = c0 * K1.disp.x - s0 * K1.disp.y;
          const k1y = s0 * K1.disp.x + c0 * K1.disp.y;
          const k2x = cm * K2.disp.x - sm * K2.disp.y;
          const k2y = sm * K2.disp.x + cm * K2.disp.y;
          for (const suf of chains[K2.qs2][qf]) {
            const Tfix = pre.T + K1.T + K2.T + suf.T;
            if (Tfix >= bestCost) continue;
            const gE = se2Compose(gRel, se2Inv(suf.disp));
            if (Math.abs(wrapPi(gE.th - gS.th)) > 1e-6) continue;
            const bx = gE.x - gS.x - k1x - k2x;
            const by = gE.y - gS.y - k1y - k2y;
            const bPar = c0 * bx + s0 * by;
            const bPerp = -s0 * bx + c0 * by;
            const Lm = bPerp / sin1;
            if (Lm < -1e-9) continue;
            const Lmc = Lm < 0 ? 0 : Lm;
            const Ltot = bPar - Lmc * cos1;
            if (Ltot < -1e-9) continue;
            const Ltc = Ltot < 0 ? 0 : Ltot;
            const t1 = qs1.v >= qs2.v ? Ltc / qs1.v : 0;
            const t2 = qs1.v >= qs2.v ? 0 : Ltc / qs2.v;
            const tm = Lmc / qsm.v;
            const cost = Tfix + t1 + tm + t2;
            if (cost < bestCost) {
              consider(cost, costOnly ? null : [
                { kind: 'C', edges: pre.edges },
                { kind: 'T', q: qs1.id, tau: t1 },
                { kind: 'C', edges: K1.edges },
                { kind: 'T', q: qsm.id, tau: tm },
                { kind: 'C', edges: K2.edges },
                { kind: 'T', q: qs2.id, tau: t2 },
                { kind: 'C', edges: suf.edges },
              ]);
            }
          }
        }
      }
    }

    if (costOnly) return bestCost;
    if (!bestPlan) return null;

    // Realize world-frame segments from g0 and compress zero-duration trims.
    const segments = [];
    let g = { x: g0.x, y: g0.y, th: g0.th };
    let tCur = 0;
    let totalLen = 0;
    for (const item of bestPlan) {
      if (item.kind === 'C') {
        for (const m of item.edges) {
          const gNext = se2Compose(g, m.disp);
          segments.push({
            kind: 'maneuver',
            maneuver: m,
            fromId: m.from,
            toId: m.to,
            name: m.name,
            v0: m.v0,
            w0: m.w0,
            v1: m.v1,
            w1: m.w1,
            a: m.a,
            alpha: m.alpha,
            T: m.T,
            arcLen: m.arcLen,
            t0: tCur,
            t1: tCur + m.T,
            startPose: g,
            endPose: gNext,
          });
          g = gNext;
          tCur += m.T;
          totalLen += m.arcLen;
        }
      } else if (item.tau > 1e-9) {
        const q = trims[item.q];
        const d = trimDisp(q.v, q.w, item.tau);
        const gNext = se2Compose(g, d);
        const arcLen = q.v * item.tau;
        segments.push({
          kind: 'trim',
          trimId: q.id,
          name: q.name,
          v: q.v,
          w: q.w,
          T: item.tau,
          arcLen,
          t0: tCur,
          t1: tCur + item.tau,
          startPose: g,
          endPose: gNext,
        });
        g = gNext;
        tCur += item.tau;
        totalLen += arcLen;
      }
    }

    return summarizeSegments(segments, bestCost, totalLen, q0, qf);
  }

  function summarizeSegments(segments, totalTime, totalLen, q0, qf) {
    let nTrims = 0, nManeuvers = 0;
    for (const s of segments) {
      if (s.kind === 'trim') nTrims++; else nManeuvers++;
    }
    return {
      cost: totalTime,
      length: totalLen,
      segments,
      nTrims,
      nManeuvers,
      q0,
      qf,
    };
  }

  function planObstacleFree(g0, q0, gf, qf, lib) {
    return solveObstacleFreeCore(g0, q0, gf, qf, lib, false);
  }

  function costObstacleFree(g0, q0, gf, qf, lib) {
    return solveObstacleFreeCore(g0, q0, gf, qf, lib, true);
  }

  // ---------- Sampling and exact/conservative collision checks ----------

  function sampleSegment(seg, ds = 0.06) {
    const pts = [];
    if (seg.kind === 'trim') {
      const n = Math.max(2, Math.ceil(seg.arcLen / ds));
      for (let i = 0; i <= n; i++) {
        const tau = (i / n) * seg.T;
        const p = se2Compose(seg.startPose, trimDisp(seg.v, seg.w, tau));
        pts.push({ x: p.x, y: p.y, th: p.th, v: seg.v, w: seg.w, t: seg.t0 + tau, kind: 'trim', trimId: seg.trimId });
      }
    } else {
      const m = seg.maneuver;
      const c = Math.cos(seg.startPose.th), s = Math.sin(seg.startPose.th);
      const sx = seg.startPose.x, sy = seg.startPose.y, sth = seg.startPose.th;
      for (let i = 0; i < m.bodyPts.length; i++) {
        const bp = m.bodyPts[i];
        pts.push({
          x: sx + c * bp.x - s * bp.y,
          y: sy + s * bp.x + c * bp.y,
          th: sth + bp.th,
          v: bp.v,
          w: bp.w,
          t: seg.t0 + bp.t,
          kind: 'maneuver',
          fromId: seg.fromId,
          toId: seg.toId,
        });
      }
    }
    return pts;
  }

  function samplePath(segments, ds = 0.06) {
    const out = [];
    for (const seg of segments) {
      const pts = sampleSegment(seg, ds);
      if (out.length > 0 && pts.length > 0) pts.shift();
      for (const p of pts) out.push(p);
    }
    return out;
  }

  function pointFree(p, world) {
    const h = world.half;
    if (Math.abs(p.x) > h + 1e-9 || Math.abs(p.y) > h + 1e-9) return false;
    const cl = world.clearance || 0;
    for (const o of world.obstacles) {
      if (Math.hypot(p.x - o.x, p.y - o.y) < o.rad + cl) return false;
    }
    return true;
  }

  // Exact distance from point (px, py) to a trim segment (line or circular arc).
  function trimDistToPoint(seg, px, py) {
    const g = seg.startPose;
    if (Math.abs(seg.w) < EPS) {
      const ux = Math.cos(g.th), uy = Math.sin(g.th);
      const s = Math.max(0, Math.min(seg.arcLen, (px - g.x) * ux + (py - g.y) * uy));
      return Math.hypot(px - g.x - s * ux, py - g.y - s * uy);
    }
    const rSigned = seg.v / seg.w;
    const r = Math.abs(rSigned);
    const k = seg.w > 0 ? 1 : -1;
    const cx = g.x - rSigned * Math.sin(g.th);
    const cy = g.y + rSigned * Math.cos(g.th);
    const a0 = Math.atan2(g.y - cy, g.x - cx);
    const a = Math.atan2(py - cy, px - cx);
    const sweep = Math.abs(seg.w) * seg.T;
    if (sweep >= TWO_PI - 1e-9 || mod2pi(k * (a - a0)) <= sweep) {
      return Math.abs(Math.hypot(px - cx, py - cy) - r);
    }
    const e = seg.endPose;
    return Math.min(Math.hypot(px - g.x, py - g.y), Math.hypot(px - e.x, py - e.y));
  }

  function trimInsideBox(seg, half) {
    const g = seg.startPose, e = seg.endPose;
    if (Math.abs(g.x) > half + 1e-9 || Math.abs(g.y) > half + 1e-9) return false;
    if (Math.abs(e.x) > half + 1e-9 || Math.abs(e.y) > half + 1e-9) return false;
    if (Math.abs(seg.w) < EPS) return true;
    const rSigned = seg.v / seg.w;
    const r = Math.abs(rSigned);
    const k = seg.w > 0 ? 1 : -1;
    const cx = g.x - rSigned * Math.sin(g.th);
    const cy = g.y + rSigned * Math.cos(g.th);
    const a0 = Math.atan2(g.y - cy, g.x - cx);
    const sweep = Math.abs(seg.w) * seg.T;
    for (let i = 0; i < 4; i++) {
      const a = i * Math.PI * 0.5;
      if (sweep >= TWO_PI - 1e-9 || mod2pi(k * (a - a0)) <= sweep) {
        if (Math.abs(cx + r * Math.cos(a)) > half + 1e-9 || Math.abs(cy + r * Math.sin(a)) > half + 1e-9) {
          return false;
        }
      }
    }
    return true;
  }

  function segmentFree(seg, world) {
    const half = world.half;
    const cl = world.clearance || 0;
    if (seg.kind === 'trim') {
      if (!trimInsideBox(seg, half)) return false;
      for (const o of world.obstacles) {
        if (trimDistToPoint(seg, o.x, o.y) < o.rad + cl) return false;
      }
      return true;
    }
    // Maneuver: check pre-sampled body points transformed to world frame with conservative chord margin.
    const m = seg.maneuver;
    const c = Math.cos(seg.startPose.th), s = Math.sin(seg.startPose.th);
    const sx = seg.startPose.x, sy = seg.startPose.y;
    const margin = 0.5 * m.maxStep;
    const pts = m.bodyPts;
    for (let i = 0; i < pts.length; i++) {
      const bp = pts[i];
      const wx = sx + c * bp.x - s * bp.y;
      const wy = sy + s * bp.x + c * bp.y;
      if (Math.abs(wx) > half + 1e-9 || Math.abs(wy) > half + 1e-9) return false;
      for (const o of world.obstacles) {
        if (Math.hypot(wx - o.x, wy - o.y) < o.rad + cl + (i > 0 && i < pts.length - 1 ? 0.005 : 0)) {
          return false;
        }
        if (i > 0) {
          const bp0 = pts[i - 1];
          const px0 = sx + c * bp0.x - s * bp0.y;
          const py0 = sy + s * bp0.x + c * bp0.y;
          const ux = wx - px0, uy = wy - py0;
          const l2 = ux * ux + uy * uy;
          let t = 0;
          if (l2 > EPS) t = Math.max(0, Math.min(1, ((o.x - px0) * ux + (o.y - py0) * uy) / l2));
          if (Math.hypot(o.x - (px0 + t * ux), o.y - (py0 + t * uy)) < o.rad + cl + margin * 0.05) {
            return false;
          }
        }
      }
    }
    return true;
  }

  function pathFree(segments, world) {
    for (const seg of segments) {
      if (!segmentFree(seg, world)) return false;
    }
    return true;
  }

  // Split a trajectory at the midpoint of its longest trim segment (if >= minTrimT)
  // to form a secondary milestone strictly in SE(2) x Q_T (Frazzoli et al., Sec. III.F).
  function splitForSecondary(segments, minTrimT = 0.35) {
    let bestIdx = -1, bestT = minTrimT;
    for (let i = 0; i < segments.length; i++) {
      const s = segments[i];
      if (s.kind === 'trim' && s.T > bestT) {
        bestT = s.T;
        bestIdx = i;
      }
    }
    if (bestIdx < 0) return null;
    const s = segments[bestIdx];
    const halfT = 0.5 * s.T;
    const midPose = se2Compose(s.startPose, trimDisp(s.v, s.w, halfT));
    const halfLen = 0.5 * s.arcLen;

    const firstHalf = segments.slice(0, bestIdx);
    firstHalf.push({
      kind: 'trim',
      trimId: s.trimId,
      name: s.name,
      v: s.v,
      w: s.w,
      T: halfT,
      arcLen: halfLen,
      t0: s.t0,
      t1: s.t0 + halfT,
      startPose: s.startPose,
      endPose: midPose,
    });
    const secondHalf = [{
      kind: 'trim',
      trimId: s.trimId,
      name: s.name,
      v: s.v,
      w: s.w,
      T: halfT,
      arcLen: halfLen,
      t0: 0,
      t1: halfT,
      startPose: midPose,
      endPose: s.endPose,
    }];
    let tOff = halfT;
    for (let i = bestIdx + 1; i < segments.length; i++) {
      const seg = segments[i];
      secondHalf.push(Object.assign({}, seg, { t0: tOff, t1: tOff + seg.T }));
      tOff += seg.T;
    }

    let cost1 = 0, cost2 = 0;
    for (const x of firstHalf) cost1 += x.T;
    for (const x of secondHalf) cost2 += x.T;
    return {
      midPose,
      midTrim: s.trimId,
      firstSegs: firstHalf,
      firstCost: cost1,
      secondSegs: secondHalf,
      secondCost: cost2,
    };
  }

  // Merge contiguous segments and re-timestamp from t = 0.
  function concatSegments(segLists, q0, qf) {
    const out = [];
    let tCur = 0, len = 0;
    for (const list of segLists) {
      for (const seg of list) {
        if (seg.kind === 'trim' && out.length > 0) {
          const prev = out[out.length - 1];
          if (prev.kind === 'trim' && prev.trimId === seg.trimId) {
            prev.T += seg.T;
            prev.arcLen += seg.arcLen;
            prev.t1 += seg.T;
            prev.endPose = seg.endPose;
            tCur += seg.T;
            len += seg.arcLen;
            continue;
          }
        }
        const copy = Object.assign({}, seg, { t0: tCur, t1: tCur + seg.T });
        out.push(copy);
        tCur += seg.T;
        len += seg.arcLen;
      }
    }
    return summarizeSegments(out, tCur, len, q0, qf);
  }

  // ---------- Obstacle-avoiding planner: Frazzoli, Dahleh, Feron (2002), Alg. D ----------

  function planWithObstacles(start, goal, world, lib, opts = {}) {
    const maxIter = opts.maxIter !== undefined ? opts.maxIter : 140;
    const seed = opts.seed !== undefined ? opts.seed : 2002;
    const gStart = { x: start.x, y: start.y, th: start.th };
    const gGoal = { x: goal.x, y: goal.y, th: goal.th };
    const qStart = start.q;
    const qGoal = goal.q;

    if (!pointFree(gStart, world) || !pointFree(gGoal, world)) {
      return {
        solution: null,
        direct: false,
        blocked: true,
        treeNodes: [],
        treeEdges: [],
        iterations: 0,
        prunedCount: 0,
      };
    }

    // Step 1: Try the exact obstacle-free optimal maneuver sequence directly.
    const directSol = planObstacleFree(gStart, qStart, gGoal, qGoal, lib);
    if (directSol && pathFree(directSol.segments, world)) {
      return {
        solution: directSol,
        direct: true,
        blocked: false,
        treeNodes: [{ x: gStart.x, y: gStart.y, th: gStart.th, q: qStart, isPrimary: true, onGoal: true }],
        treeEdges: [],
        iterations: 0,
        prunedCount: 0,
      };
    }

    // Step 2: Randomized incremental tree search (Algorithm D, Sec. III).
    const rand = makeRng(seed);
    const root = {
      id: 0,
      g: gStart,
      q: qStart,
      parent: null,
      children: [],
      incomingSegs: [],
      edgeCost: 0,
      accCost: 0,
      lowerBound: directSol ? directSol.cost : Math.hypot(gGoal.x - gStart.x, gGoal.y - gStart.y) / lib.vMax,
      upperBound: Infinity,
      bestChild: null,
      goalSegs: null,
      goalCost: Infinity,
      isPrimary: true,
      alive: true,
    };

    const nodes = [root];
    let prunedCount = 0;
    let feasibleAtIter = -1;

    function pruneSubtree(node) {
      if (!node.alive) return;
      node.alive = false;
      prunedCount++;
      for (const ch of node.children) pruneSubtree(ch);
    }

    function updateCostAndPrune(node) {
      const toGoal = planObstacleFree(node.g, node.q, gGoal, qGoal, lib);
      if (!toGoal) return false;
      node.lowerBound = toGoal.cost;
      if (node.accCost + node.lowerBound >= root.upperBound) return false;
      if (!pathFree(toGoal.segments, world)) return false;

      node.goalSegs = toGoal.segments;
      node.goalCost = toGoal.cost;
      if (toGoal.cost < node.upperBound) {
        node.upperBound = toGoal.cost;
        node.bestChild = null;
      }
      // Algorithm 2: climb to root updating upper bounds.
      let cur = node;
      while (cur.parent) {
        const p = cur.parent;
        const cand = cur.upperBound + cur.edgeCost;
        if (cand < p.upperBound) {
          p.upperBound = cand;
          p.bestChild = cur;
          cur = p;
        } else {
          break;
        }
      }
      // Section III.H: prune provably suboptimal subtrees.
      if (root.upperBound < Infinity) {
        for (let i = 1; i < nodes.length; i++) {
          const nd = nodes[i];
          if (nd.alive && nd.accCost + nd.lowerBound >= root.upperBound - 1e-9) {
            pruneSubtree(nd);
          }
        }
      }
      return true;
    }

    const margin = Math.min(0.4, world.half * 0.1);
    const span = world.half - margin;
    const straightIds = lib.straights.map((q) => q.id);
    const allIds = lib.trims.map((q) => q.id);

    for (let iter = 1; iter <= maxIter; iter++) {
      // Sample a random collision-free milestone xr in C x Q_T.
      let xr = null;
      for (let tries = 0; tries < 25; tries++) {
        const x = (rand() * 2 - 1) * span;
        const y = (rand() * 2 - 1) * span;
        if (pointFree({ x, y }, world)) {
          const th = rand() * TWO_PI - Math.PI;
          const useStraight = rand() < 0.72;
          const pool = useStraight ? straightIds : allIds;
          const q = pool[Math.floor(rand() * pool.length)];
          xr = { g: { x, y, th }, q };
          break;
        }
      }
      if (!xr) continue;

      const hasSol = root.upperBound < Infinity;
      const lbToGoal = hasSol ? costObstacleFree(xr.g, xr.q, gGoal, qGoal, lib) : 0;

      // Sort alive tree nodes by exploration (J*) or optimization (accCost + J*) heuristic.
      const order = [];
      for (let i = 0; i < nodes.length; i++) {
        const nd = nodes[i];
        if (!nd.alive) continue;
        // Fast physical lower bound pre-filter once a solution exists.
        if (hasSol) {
          const physLb = Math.hypot(xr.g.x - nd.g.x, xr.g.y - nd.g.y) / lib.vMax;
          if (nd.accCost + physLb + lbToGoal >= root.upperBound - 1e-6) continue;
        }
        const dCost = costObstacleFree(nd.g, nd.q, xr.g, xr.q, lib);
        if (!Number.isFinite(dCost)) continue;
        if (hasSol && nd.accCost + dCost + lbToGoal >= root.upperBound - 1e-6) continue;
        order.push({ nd, key: hasSol ? nd.accCost + dCost : dCost });
      }
      order.sort((a, b) => a.key - b.key);

      // EXPAND-TREE (Algorithm 1): test sorted nodes until collision-free connection found.
      for (let k = 0; k < order.length; k++) {
        const parent = order[k].nd;
        const traj = planObstacleFree(parent.g, parent.q, xr.g, xr.q, lib);
        if (!traj || traj.segments.length === 0) continue;
        if (hasSol && parent.accCost + traj.cost + lbToGoal >= root.upperBound - 1e-6) continue;
        if (!pathFree(traj.segments, world)) continue;

        // Section III.F: split into secondary and primary milestones.
        const split = splitForSecondary(traj.segments, 0.45);
        const newlyAdded = [];
        let attachParent = parent;
        let finalSegs = traj.segments;
        let finalCost = traj.cost;

        if (split) {
          const secNode = {
            id: nodes.length,
            g: split.midPose,
            q: split.midTrim,
            parent: attachParent,
            children: [],
            incomingSegs: split.firstSegs,
            edgeCost: split.firstCost,
            accCost: attachParent.accCost + split.firstCost,
            lowerBound: costObstacleFree(split.midPose, split.midTrim, gGoal, qGoal, lib),
            upperBound: Infinity,
            bestChild: null,
            goalSegs: null,
            goalCost: Infinity,
            isPrimary: false,
            alive: true,
          };
          attachParent.children.push(secNode);
          nodes.push(secNode);
          newlyAdded.push(secNode);
          attachParent = secNode;
          finalSegs = split.secondSegs;
          finalCost = split.secondCost;
        }

        const priNode = {
          id: nodes.length,
          g: xr.g,
          q: xr.q,
          parent: attachParent,
          children: [],
          incomingSegs: finalSegs,
          edgeCost: finalCost,
          accCost: attachParent.accCost + finalCost,
          lowerBound: hasSol ? lbToGoal : costObstacleFree(xr.g, xr.q, gGoal, qGoal, lib),
          upperBound: Infinity,
          bestChild: null,
          goalSegs: null,
          goalCost: Infinity,
          isPrimary: true,
          alive: true,
        };
        attachParent.children.push(priNode);
        nodes.push(priNode);
        newlyAdded.push(priNode);

        for (const nd of newlyAdded) {
          if (nd.alive && updateCostAndPrune(nd) && feasibleAtIter < 0) {
            feasibleAtIter = iter;
          }
        }
        break;
      }
    }

    // Reconstruct best feasible maneuver sequence from root to goal.
    let solution = null;
    if (root.upperBound < Infinity) {
      const segLists = [];
      let cur = root;
      let guard = 0;
      while (cur && guard++ < nodes.length + 2) {
        if (cur.bestChild) {
          segLists.push(cur.bestChild.incomingSegs);
          cur = cur.bestChild;
        } else if (cur.goalSegs) {
          segLists.push(cur.goalSegs);
          break;
        } else {
          break;
        }
      }
      solution = concatSegments(segLists, qStart, qGoal);
    }

    const treeNodes = nodes.map((nd) => ({
      x: nd.g.x,
      y: nd.g.y,
      th: nd.g.th,
      q: nd.q,
      isPrimary: nd.isPrimary,
      alive: nd.alive,
      onGoal: nd.goalSegs !== null,
    }));
    const treeEdges = [];
    for (let i = 1; i < nodes.length; i++) {
      treeEdges.push({ segs: nodes[i].incomingSegs, alive: nodes[i].alive });
    }

    return {
      solution,
      direct: false,
      blocked: false,
      treeNodes,
      treeEdges,
      iterations: maxIter,
      feasibleAtIter,
      prunedCount,
    };
  }

  return {
    mod2pi,
    wrapPi,
    se2Compose,
    se2Inv,
    trimDisp,
    maneuverDisp,
    buildLibrary,
    planObstacleFree,
    costObstacleFree,
    sampleSegment,
    samplePath,
    pointFree,
    segmentFree,
    pathFree,
    planWithObstacles,
  };
})();
