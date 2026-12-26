// Convected Dubins visualizer: Dubins car in a steady, uniform wind,
// with optional continuous-curvature turn-straight-turn paths following
// L. Techy, C. A. Woolsey, and K. A. Morgansen, ICRA 2010.

const TechyWindCC = (() => {
  const TAU = 2 * Math.PI;
  const MAX_TURN = 4 * Math.PI; // Techy et al. (2010), Remark 3.2: at most 2 full revolutions per turn
  const mod2pi = (a) => { const m = ((a % TAU) + TAU) % TAU; return TAU - m < 1e-12 ? 0 : m; };
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

  // 8-point Gauss-Legendre nodes and weights on [-1, 1].
  const GL_X = [
    -0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498,
     0.1834346424956498,  0.5255324099163290,  0.7966664774136267,  0.9602898564975363,
  ];
  const GL_W = [
    0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620,
    0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763,
  ];

  function quad01(fn, panels) {
    let sum = 0;
    for (let i = 0; i < panels; i++) {
      for (let j = 0; j < 8; j++) {
        sum += GL_W[j] * fn((i + 0.5 + 0.5 * GL_X[j]) / panels);
      }
    }
    return sum / (2 * panels);
  }

  // Build turn-geometry parameters for airspeed Va = 1, radius r (wmax = 1/r),
  // and maximum turn acceleration smax = |d(omega)/dt|.
  function makeParams(r, smax) {
    const wmax = 1 / r;
    const t1 = wmax / smax;
    const dpsiSat = wmax * t1; // wmax^2 / smax
    const phi1 = 0.5 * dpsiSat;
    let c1 = 0, s1 = 0;
    if (dpsiSat <= MAX_TURN + 1e-9) {
      const panels = Math.max(2, Math.ceil(phi1 / 0.5));
      c1 = t1 * quad01((u) => Math.cos(phi1 * u * u), panels);
      s1 = t1 * quad01((u) => Math.sin(phi1 * u * u), panels);
    }
    return { r, wmax, smax, t1, dpsiSat, phi1, c1, s1 };
  }

  function turnDuration(theta, p) {
    if (theta <= 0) return 0;
    if (theta <= p.dpsiSat) return 2 * Math.sqrt(theta / p.smax);
    return theta / p.wmax + p.t1;
  }

  function thetaOfTime(t, p) {
    if (t <= 0) return 0;
    if (t <= 2 * p.t1) return 0.25 * p.smax * t * t;
    return p.wmax * (t - p.t1);
  }

  // Air-relative displacement (X, Y) of a left turn starting at heading 0
  // with total heading deflection theta >= 0.
  function canonicalTurnDisp(theta, p) {
    if (theta <= 1e-15) return [0, 0];
    if (theta <= p.dpsiSat) {
      const h = Math.sqrt(theta / p.smax);
      const half = 0.5 * theta;
      const panels = Math.max(2, Math.ceil(half / 0.5));
      const chord = 2 * h * quad01((u) => Math.cos(half * (1 - u * u)), panels);
      return [chord * Math.cos(half), chord * Math.sin(half)];
    }
    const ct = Math.cos(theta), st = Math.sin(theta);
    const X = p.c1 * (1 + ct) + p.s1 * st + p.r * (Math.sin(theta - p.phi1) - Math.sin(p.phi1));
    const Y = p.c1 * st + p.s1 * (1 - ct) + p.r * (Math.cos(p.phi1) - Math.cos(theta - p.phi1));
    return [X, Y];
  }

  function turnDispAir(psi0, d, theta, p) {
    const [X, Y] = canonicalTurnDisp(theta, p);
    const c0 = Math.cos(psi0), s0 = Math.sin(psi0);
    return [X * c0 - d * Y * s0, X * s0 + d * Y * c0];
  }

  // Continuity equations (15)-(17) of Techy, Woolsey, and Morgansen (2010).
  function evaluateTST(start, goal, wx, wy, d1, d2, thetaA, thetaB, p) {
    const tA = turnDuration(thetaA, p);
    const tB = turnDuration(thetaB, p);
    const [dx1, dy1] = turnDispAir(start.th, d1, thetaA, p);
    const xA = start.x + dx1 + wx * tA;
    const yA = start.y + dy1 + wy * tA;
    const psiS = start.th + d1 * thetaA;
    const [dx2, dy2] = turnDispAir(psiS, d2, thetaB, p);
    const xB = goal.x - dx2 - wx * tB;
    const yB = goal.y - dy2 - wy * tB;
    const vx = Math.cos(psiS) + wx;
    const vy = Math.sin(psiS) + wy;
    const rx = xB - xA, ry = yB - yA;
    const F = vy * rx - vx * ry;
    const tS = (vx * rx + vy * ry) / (vx * vx + vy * vy);
    return { F, tS, tA, tB, psiS, pA: { x: xA, y: yA }, pB: { x: xB, y: yB } };
  }

  // Solve all four turn-straight-turn words (LSL, RSR, LSR, RSL) across all
  // four saturation types (Types 1-4 in Section III of Techy et al., 2010).
  function solve(start, goal, r, smax, wx, wy) {
    if (!(r > 0 && smax > 0 && Math.hypot(wx, wy) < 1 - 1e-9)) return [];
    const p = makeParams(r, smax);
    const cands = [];

    function recordIfValid(d1, d2, thetaA, thetaB) {
      if (thetaA < -1e-12 || thetaB < -1e-12) return;
      const thA = Math.max(0, thetaA), thB = Math.max(0, thetaB);
      const ev = evaluateTST(start, goal, wx, wy, d1, d2, thA, thB, p);
      if (Math.abs(ev.F) < 1e-7 && ev.tS >= -1e-7) {
        const tS = Math.max(0, ev.tS);
        const T = ev.tA + tS + ev.tB;
        const word = (d1 > 0 ? 'L' : 'R') + 'S' + (d2 > 0 ? 'L' : 'R');
        const c1 = thA >= p.dpsiSat - 1e-12 ? 1 : 2;
        const c2 = thB >= p.dpsiSat - 1e-12 ? 1 : 2;
        const type = c1 === 1 && c2 === 1 ? 1 : c1 === 2 && c2 === 2 ? 2 : c1 === 1 ? 3 : 4;
        cands.push({
          word, d1, d2, thetaA: thA, thetaB: thB,
          tA: ev.tA, tS, tB: ev.tB, T,
          psiS: ev.psiS, pA: ev.pA, pB: ev.pB, type, res: Math.abs(ev.F),
        });
      }
    }

    function scanBranch(d1, d2, uLo, uHi, mapU, nSteps) {
      if (uHi <= uLo + 1e-14) {
        const [thA, thB] = mapU(uLo);
        recordIfValid(d1, d2, thA, thB);
        return;
      }
      for (const ue of [uLo, uHi]) {
        const [thA, thB] = mapU(ue);
        recordIfValid(d1, d2, thA, thB);
      }
      const evalF = (u) => {
        const [thA, thB] = mapU(u);
        return evaluateTST(start, goal, wx, wy, d1, d2, thA, thB, p).F;
      };
      const us = new Array(nSteps + 1);
      const fs = new Array(nSteps + 1);
      for (let i = 0; i <= nSteps; i++) {
        us[i] = uLo + (uHi - uLo) * (i / nSteps);
        fs[i] = evalF(us[i]);
      }
      for (let i = 0; i < nSteps; i++) {
        const fa = fs[i], fb = fs[i + 1];
        if (fa === 0) {
          const [thA, thB] = mapU(us[i]);
          recordIfValid(d1, d2, thA, thB);
        } else if ((fa > 0) !== (fb > 0)) {
          let a = us[i], b = us[i + 1], faLoc = fa;
          for (let it = 0; it < 56; it++) {
            const m = 0.5 * (a + b), fm = evalF(m);
            if (fm === 0 || b - a < 1e-14) { a = b = m; break; }
            if ((faLoc > 0) !== (fm > 0)) b = m;
            else { a = m; faLoc = fm; }
          }
          const [thA, thB] = mapU(0.5 * (a + b));
          recordIfValid(d1, d2, thA, thB);
        }
      }
      // Golden-section polish near local minima of |F| (without an adjacent sign change) to catch tangent roots.
      const gr = 0.5 * (Math.sqrt(5) - 1);
      const minGate = 0.25 * Math.max(1, Math.hypot(goal.x - start.x, goal.y - start.y));
      for (let i = 1; i < nSteps; i++) {
        if ((fs[i - 1] > 0) !== (fs[i] > 0) || (fs[i] > 0) !== (fs[i + 1] > 0)) continue;
        const af = Math.abs(fs[i]);
        if (af <= Math.abs(fs[i - 1]) && af <= Math.abs(fs[i + 1]) && af < minGate) {
          let a = us[i - 1], b = us[i + 1];
          let c = b - gr * (b - a), d = a + gr * (b - a);
          let fc = Math.abs(evalF(c)), fd = Math.abs(evalF(d));
          for (let it = 0; it < 48; it++) {
            if (fc < fd) { b = d; d = c; fd = fc; c = b - gr * (b - a); fc = Math.abs(evalF(c)); }
            else { a = c; c = d; fc = fd; d = a + gr * (b - a); fd = Math.abs(evalF(d)); }
          }
          const [thA, thB] = mapU(0.5 * (a + b));
          recordIfValid(d1, d2, thA, thB);
        }
      }
    }

    // Same-sense turns: LSL (+1, +1) and RSR (-1, -1).
    for (const d of [1, -1]) {
      const d0 = mod2pi(d * (goal.th - start.th));
      for (let m = 0; m < 4; m++) {
        const Theta = d0 + m * TAU;
        if (Theta > 2 * MAX_TURN + 1e-12) continue;
        if (Theta < 1e-12) { recordIfValid(d, d, 0, 0); continue; }
        const thAMin = Math.max(0, Theta - MAX_TURN);
        const thAMax = Math.min(Theta, MAX_TURN);
        if (thAMax < thAMin - 1e-12) continue;
        const uLo = Math.asin(Math.sqrt(Math.max(0, Math.min(1, thAMin / Theta))));
        const uHi = Math.asin(Math.sqrt(Math.max(0, Math.min(1, thAMax / Theta))));
        const steps = Math.min(220, Math.max(80, Math.ceil(Theta / 0.05)));
        scanBranch(d, d, uLo, uHi, (u) => {
          const su = Math.sin(u), cu = Math.cos(u);
          return [Theta * su * su, Theta * cu * cu];
        }, steps);
      }
    }

    // Opposite-sense turns: LSR (+1, -1) and RSL (-1, +1).
    for (const d1 of [1, -1]) {
      const d2 = -d1;
      const base = wrap(-d1 * (goal.th - start.th));
      for (let k = -2; k <= 2; k++) {
        const Dk = base + k * TAU;
        if (Math.abs(Dk) >= MAX_TURN - 1e-12) continue;
        if (Dk >= 0) {
          const tAMax = turnDuration(MAX_TURN - Dk, p);
          scanBranch(d1, d2, 0, tAMax, (t) => {
            const th = thetaOfTime(t, p);
            return [th, th + Dk];
          }, 180);
        } else {
          const tBMax = turnDuration(MAX_TURN + Dk, p);
          scanBranch(d1, d2, 0, tBMax, (t) => {
            const th = thetaOfTime(t, p);
            return [th - Dk, th];
          }, 180);
        }
      }
    }

    cands.sort((a, b) => a.T - b.T);
    return cands;
  }

  // Piecewise-constant angular acceleration segments [{dt, sigma}].
  function controlProfile(cand, r, smax) {
    const t1 = (1 / r) / smax;
    const segs = [];
    const addTurn = (d, dur) => {
      if (dur <= 1e-14) return;
      if (dur <= 2 * t1 + 1e-13) {
        const h = 0.5 * dur;
        segs.push({ dt: h, sigma: d * smax });
        segs.push({ dt: h, sigma: -d * smax });
      } else {
        segs.push({ dt: t1, sigma: d * smax });
        segs.push({ dt: dur - 2 * t1, sigma: 0 });
        segs.push({ dt: t1, sigma: -d * smax });
      }
    };
    addTurn(cand.d1, cand.tA);
    if (cand.tS > 1e-14) segs.push({ dt: cand.tS, sigma: 0 });
    addTurn(cand.d2, cand.tB);
    return segs;
  }

  // Exact advance over duration tau along a segment with constant sigma.
  function advanceSegment(st, wx, wy, sigma, tau) {
    if (tau <= 0) return { ...st };
    const th1 = st.th + st.omega * tau + 0.5 * sigma * tau * tau;
    const om1 = st.omega + sigma * tau;
    let dx, dy;
    if (Math.abs(sigma) < 1e-14) {
      if (Math.abs(st.omega) < 1e-14) {
        dx = (Math.cos(st.th) + wx) * tau;
        dy = (Math.sin(st.th) + wy) * tau;
      } else {
        dx = (Math.sin(th1) - Math.sin(st.th)) / st.omega + wx * tau;
        dy = (Math.cos(st.th) - Math.cos(th1)) / st.omega + wy * tau;
      }
    } else {
      const turn = Math.abs(st.omega * tau) + Math.abs(0.5 * sigma * tau * tau);
      const panels = Math.max(1, Math.ceil(turn / 0.5));
      dx = tau * quad01((u) => {
        const s = u * tau;
        return Math.cos(st.th + st.omega * s + 0.5 * sigma * s * s);
      }, panels) + wx * tau;
      dy = tau * quad01((u) => {
        const s = u * tau;
        return Math.sin(st.th + st.omega * s + 0.5 * sigma * s * s);
      }, panels) + wy * tau;
    }
    return { x: st.x + dx, y: st.y + dy, th: th1, omega: om1, t: st.t + tau };
  }

  // Sample ground-frame trajectory points {x, y, th, omega, t} including exact
  // segment-transition knots so turn-rate profiles have sharp corners.
  function samplePath(start, wx, wy, cand, r, smax, step = 0.04) {
    const segs = controlProfile(cand, r, smax);
    let cur = { x: start.x, y: start.y, th: start.th, omega: 0, t: 0 };
    const pts = [{ ...cur }];
    for (const seg of segs) {
      if (seg.dt <= 1e-14) continue;
      const n = Math.max(1, Math.ceil(seg.dt / step));
      const h = seg.dt / n;
      for (let i = 1; i <= n; i++) {
        pts.push(advanceSegment(cur, wx, wy, seg.sigma, i * h));
      }
      cur = pts[pts.length - 1];
    }
    return pts;
  }

  // Exact vehicle state {x, y, th, omega, t} at any time t in [0, T].
  function stateAt(start, wx, wy, cand, r, smax, tQuery) {
    const segs = controlProfile(cand, r, smax);
    let cur = { x: start.x, y: start.y, th: start.th, omega: 0, t: 0 };
    let rem = Math.max(0, Math.min(cand.T, tQuery));
    for (const seg of segs) {
      if (rem <= seg.dt) return advanceSegment(cur, wx, wy, seg.sigma, rem);
      cur = advanceSegment(cur, wx, wy, seg.sigma, seg.dt);
      rem -= seg.dt;
    }
    return cur;
  }

  return { solve, controlProfile, samplePath, stateAt, makeParams, turnDuration };
})();
if (typeof window !== 'undefined') window.TechyWindCC = TechyWindCC;

(function () {
  const canvas = document.getElementById('canvas');
  const ctx = canvas.getContext('2d');
  const radiusSlider = document.getElementById('radius');
  const radiusVal = document.getElementById('radius-val');
  const wordOut = document.getElementById('word-out');
  const lenOut = document.getElementById('len-out');
  const segOut = document.getElementById('seg-out');
  const resetBtn = document.getElementById('reset-btn');

  // World coordinates: origin center, +x right, +y up. World units ~ meters.
  const WORLD_HALF = 6; // world spans [-6,6] in both axes by default

  const ccModeEl = document.getElementById('cc-mode');
  const ccControlsEl = document.getElementById('cc-controls');
  const smaxSlider = document.getElementById('smax');
  const smaxVal = document.getElementById('smax-val');
  const ccShowTrochoidEl = document.getElementById('cc-show-trochoid');
  const ccAnimateEl = document.getElementById('cc-animate');
  const ccInfoOut = document.getElementById('cc-info-out');
  const ccChartWrap = document.getElementById('cc-chart-wrap');
  const ccChart = document.getElementById('cc-chart');
  const ccCtx = ccChart ? ccChart.getContext('2d') : null;

  const isCC = () => !!(ccModeEl && ccModeEl.checked);

  let state = {
    start: { x: -3, y: -1.5, th: 0.3 },
    goal: { x: 3, y: 2, th: Math.PI * 0.75 },
    r: 1.2,
    wx: 0.4,
    wy: 0,
    smax: smaxSlider ? parseFloat(smaxSlider.value) : 1.0,
  };

  let ccCache = null;
  let animRaf = 0;
  let animTime = 0;
  let animLast = 0;

  function syncCCUi() {
    const on = isCC();
    if (ccControlsEl) ccControlsEl.hidden = !on;
    if (ccInfoOut) ccInfoOut.hidden = !on;
    if (ccChartWrap) ccChartWrap.hidden = !on;
    if (!on) stopAnim();
  }

  function stopAnim() {
    if (animRaf) { cancelAnimationFrame(animRaf); animRaf = 0; }
  }

  function resizeCanvas() {
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    canvas.width = rect.width * dpr;
    canvas.height = rect.width * dpr; // square
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
  }

  function worldToScreen(x, y) {
    const rect = canvas.getBoundingClientRect();
    const s = rect.width / (2 * WORLD_HALF);
    return { x: rect.width / 2 + x * s, y: rect.width / 2 - y * s };
  }
  function screenToWorld(px, py) {
    const rect = canvas.getBoundingClientRect();
    const s = rect.width / (2 * WORLD_HALF);
    return { x: (px - rect.width / 2) / s, y: -(py - rect.width / 2) / s };
  }
  function worldScale() {
    const rect = canvas.getBoundingClientRect();
    return rect.width / (2 * WORLD_HALF);
  }

  function cssVar(name) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  }

  function drawGrid() {
    const rect = canvas.getBoundingClientRect();
    ctx.clearRect(0, 0, rect.width, rect.width);
    ctx.strokeStyle = cssVar('--panel-border') || 'rgba(255,255,255,0.1)';
    ctx.lineWidth = 1;
    for (let gx = -WORLD_HALF; gx <= WORLD_HALF; gx++) {
      const a = worldToScreen(gx, -WORLD_HALF);
      const b = worldToScreen(gx, WORLD_HALF);
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
    }
    for (let gy = -WORLD_HALF; gy <= WORLD_HALF; gy++) {
      const a = worldToScreen(-WORLD_HALF, gy);
      const b = worldToScreen(WORLD_HALF, gy);
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
    }
    // axes
    ctx.strokeStyle = cssVar('--ink-faint') || '#555';
    ctx.lineWidth = 1.2;
    const o1 = worldToScreen(-WORLD_HALF, 0), o2 = worldToScreen(WORLD_HALF, 0);
    ctx.beginPath(); ctx.moveTo(o1.x, o1.y); ctx.lineTo(o2.x, o2.y); ctx.stroke();
    const o3 = worldToScreen(0, -WORLD_HALF), o4 = worldToScreen(0, WORLD_HALF);
    ctx.beginPath(); ctx.moveTo(o3.x, o3.y); ctx.lineTo(o4.x, o4.y); ctx.stroke();
  }

  function drawCar(cfg, color, label) {
    const p = worldToScreen(cfg.x, cfg.y);
    const scale = worldScale();
    const len = 0.6 * scale;
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    // body
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.6, len * 0.42);
    ctx.lineTo(-len * 0.3, 0);
    ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    // heading handle (small circle at the tip, draggable to rotate)
    const handleDist = 0.95 * scale;
    const hx = p.x + handleDist * Math.cos(-cfg.th);
    const hy = p.y + handleDist * Math.sin(-cfg.th);
    ctx.beginPath();
    ctx.arc(hx, hy, 6, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.globalAlpha = 0.55;
    ctx.fill();
    ctx.globalAlpha = 1;

    ctx.fillStyle = cssVar('--ink') || '#fff';
    ctx.font = '600 15px var(--font-body), sans-serif';
    ctx.fillText(label, p.x + 10, p.y - 10);

    cfg._screen = p;
    cfg._handle = { x: hx, y: hy };
  }

  function drawPath(pts, color) {
    if (!pts.length) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = 3;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.beginPath();
    const p0 = worldToScreen(pts[0].x, pts[0].y);
    ctx.moveTo(p0.x, p0.y);
    for (let i = 1; i < pts.length; i++) {
      const p = worldToScreen(pts[i].x, pts[i].y);
      ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
  }

  // Convected Dubins: solve L_word(goal - wind*T) = T for the smallest T.
  function wordRes(T, k) {
    const s = state.start, g = state.goal, r = state.r;
    const dx = g.x - state.wx * T - s.x, dy = g.y - state.wy * T - s.y;
    const th = Math.atan2(dy, dx);
    const tpq = DubinsCore.candidates(DubinsCore.mod2pi(s.th - th), DubinsCore.mod2pi(g.th - th), Math.hypot(dx, dy) / r)[k];
    return tpq ? { f: (tpq[0] + tpq[1] + tpq[2]) * r - T, tpq } : null;
  }

  // One arc that reaches the goal, or null. L(T) jumps at such a time, so the
  // sign test below can miss it.
  function singleArc() {
    const s = state.start, g = state.goal, r = state.r;
    let best = null;
    for (const [sigma, word] of [[1, 'LSL'], [-1, 'RSR']]) {
      const a = DubinsCore.mod2pi(sigma * (g.th - s.th));
      const x = s.x + sigma * r * (Math.sin(g.th) - Math.sin(s.th)) + state.wx * r * a;
      const y = s.y - sigma * r * (Math.cos(g.th) - Math.cos(s.th)) + state.wy * r * a;
      if (a > 0 && Math.hypot(x - g.x, y - g.y) < 1e-9 * r && (!best || r * a < best.length)) {
        best = { word, length: r * a, tpq: [a, 0, 0] };
      }
    }
    return best;
  }

  function convectedPath() {
    const s = state.start, g = state.goal, step = 0.05;
    if (Math.hypot(g.x - s.x, g.y - s.y) < 1e-9 &&
        Math.abs(Math.atan2(Math.sin(g.th - s.th), Math.cos(g.th - s.th))) < 1e-6) {
      return { word: 'LSL', length: 0, tpq: [0, 0, 0] };
    }
    const words = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
    const arc = singleArc();
    const Tmax = (Math.hypot(g.x - s.x, g.y - s.y) + 8 * Math.PI * state.r) / (1 - Math.hypot(state.wx, state.wy));
    const prev = {};
    words.forEach(k => { const a = wordRes(0, k); prev[k] = a ? a.f : null; });
    for (let T = step; T < Tmax; T += step) {
      let best = null;
      for (const k of words) {
        const c = wordRes(T, k), a = prev[k];
        prev[k] = c ? c.f : null;
        if (!c || a === null || (c.f > 0) === (a > 0)) continue;
        let lo = T - step, hi = T;
        for (let i = 0; i < 50; i++) {
          const mid = (lo + hi) / 2, m = wordRes(mid, k);
          if (!m || (m.f > 0) !== (a > 0)) hi = mid; else lo = mid;
        }
        const e = wordRes(hi, k);
        if (e && Math.abs(e.f) < 1e-6 && (!best || hi < best.length)) best = { word: k, length: hi, tpq: e.tpq };
      }
      if (best) return arc && arc.length < best.length ? arc : best;
    }
    return arc;
  }

  // Ground position = air-relative position + wind * elapsed time.
  function drift(pts, T) {
    let total = 0;
    const s = [0];
    for (let i = 1; i < pts.length; i++) {
      const a = Math.abs(pts[i].th - pts[i - 1].th);
      total += a > 1e-12 ? state.r * a : Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
      s.push(total);
    }
    return pts.map((p, i) => ({ x: p.x + state.wx * s[i], y: p.y + state.wy * s[i], th: p.th }));
  }

  function drawField() {
    const W = Math.hypot(state.wx, state.wy);
    if (!document.getElementById('show-field').checked || W === 0) return;
    ctx.strokeStyle = cssVar('--accent2') || '#3fc1be';
    ctx.globalAlpha = 0.4;
    ctx.lineWidth = 1.5;
    const k = worldScale(), L = (0.25 + 0.7 * W) * k, ang = Math.atan2(-state.wy, state.wx);
    for (let x = -5.5; x <= 5.5; x++) {
      for (let y = -5.5; y <= 5.5; y++) {
        const p = worldToScreen(x, y);
        ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(ang);
        ctx.beginPath();
        ctx.moveTo(-L / 2, 0); ctx.lineTo(L / 2, 0);
        ctx.moveTo(L / 2 - 5, -3.5); ctx.lineTo(L / 2, 0); ctx.lineTo(L / 2 - 5, 3.5);
        ctx.stroke(); ctx.restore();
      }
    }
    ctx.globalAlpha = 1;
  }

  function drawDashedPath(pts, color) {
    if (!pts.length) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.8;
    ctx.setLineDash([6, 5]);
    ctx.lineJoin = 'round';
    ctx.beginPath();
    const p0 = worldToScreen(pts[0].x, pts[0].y);
    ctx.moveTo(p0.x, p0.y);
    for (let i = 1; i < pts.length; i++) {
      const p = worldToScreen(pts[i].x, pts[i].y);
      ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.restore();
  }

  function drawSwitchDot(pt, color) {
    const p = worldToScreen(pt.x, pt.y);
    ctx.save();
    ctx.beginPath();
    ctx.arc(p.x, p.y, 4, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = cssVar('--bg') || '#f5f2ea';
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.restore();
  }

  function drawVehicle(pose, color) {
    const p = worldToScreen(pose.x, pose.y);
    const scale = worldScale();
    const len = 0.55 * scale;
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-pose.th);
    ctx.fillStyle = color;
    ctx.strokeStyle = cssVar('--bg') || '#f5f2ea';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.55, len * 0.4);
    ctx.lineTo(-len * 0.25, 0);
    ctx.lineTo(-len * 0.55, -len * 0.4);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  function trochoidOmegaProfile(best, r) {
    const pts = [];
    let t = 0;
    best.word.split('').forEach((letter, i) => {
      const om = letter === 'L' ? 1 / r : letter === 'R' ? -1 / r : 0;
      const dt = best.tpq[i] * r;
      pts.push({ t, omega: om });
      t += dt;
      pts.push({ t, omega: om });
    });
    return pts;
  }

  function drawCCChart(cache, cursorT) {
    if (!ccChart || !ccCtx || !isCC()) return;
    const w = ccChart.clientWidth, h = ccChart.clientHeight;
    if (!(w > 0 && h > 0)) return;
    const dpr = window.devicePixelRatio || 1;
    ccChart.width = Math.round(w * dpr);
    ccChart.height = Math.round(h * dpr);
    ccCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ccCtx.clearRect(0, 0, w, h);

    const wmax = 1 / state.r;
    const lim = 1.35 * wmax;
    const tMax = Math.max(
      1e-3,
      cache.best ? cache.best.T : 0,
      (ccShowTrochoidEl && ccShowTrochoidEl.checked && cache.trochoid) ? cache.trochoid.length : 0
    );
    const padL = 52, padR = 14, padT = 22, padB = 22;
    const xOf = (t) => padL + (w - padL - padR) * (t / tMax);
    const yOf = (om) => {
      const mid = padT + (h - padT - padB) * 0.5;
      const half = (h - padT - padB) * 0.5;
      return mid - half * Math.max(-lim, Math.min(lim, om)) / lim;
    };

    ccCtx.font = '12px ui-monospace, Menlo, Consolas, monospace';
    ccCtx.fillStyle = cssVar('--ink-dim') || '#444';
    ccCtx.lineWidth = 1;
    const guides = [
      [0, '0', '#c9c3b5', []],
      [wmax, '+' + wmax.toFixed(2), '#888888', [3, 3]],
      [-wmax, '-' + wmax.toFixed(2), '#888888', [3, 3]],
    ];
    for (const [val, lbl, col, dash] of guides) {
      ccCtx.strokeStyle = col;
      ccCtx.setLineDash(dash);
      ccCtx.beginPath();
      ccCtx.moveTo(xOf(0), yOf(val));
      ccCtx.lineTo(xOf(tMax), yOf(val));
      ccCtx.stroke();
      ccCtx.fillText(lbl, 6, yOf(val) + 4);
    }

    if (ccShowTrochoidEl && ccShowTrochoidEl.checked && cache.trochoid) {
      const tp = trochoidOmegaProfile(cache.trochoid, state.r);
      ccCtx.strokeStyle = '#666666';
      ccCtx.lineWidth = 1.5;
      ccCtx.setLineDash([6, 5]);
      ccCtx.beginPath();
      tp.forEach((p, i) => (i ? ccCtx.lineTo(xOf(p.t), yOf(p.omega)) : ccCtx.moveTo(xOf(p.t), yOf(p.omega))));
      ccCtx.stroke();
    }

    const accent = cssVar('--accent') || '#a4450f';
    if (cache.pts && cache.pts.length) {
      ccCtx.strokeStyle = accent;
      ccCtx.lineWidth = 2.4;
      ccCtx.setLineDash([]);
      ccCtx.beginPath();
      cache.pts.forEach((p, i) => (i ? ccCtx.lineTo(xOf(p.t), yOf(p.omega)) : ccCtx.moveTo(xOf(p.t), yOf(p.omega))));
      ccCtx.stroke();
    } else {
      ccCtx.setLineDash([]);
      ccCtx.fillStyle = cssVar('--ink-faint') || '#666';
      const msg = 'No feasible continuous-curvature TST path';
      const mw = ccCtx.measureText(msg).width;
      ccCtx.fillText(msg, Math.max(padL, 0.5 * (padL + w - padR - mw)), yOf(0) - 8);
    }

    if (cursorT !== null && cache.best) {
      const st = TechyWindCC.stateAt(state.start, state.wx, state.wy, cache.best, state.r, state.smax, cursorT);
      const cx = xOf(st.t), cy = yOf(st.omega);
      ccCtx.strokeStyle = cssVar('--accent2') || '#0b5394';
      ccCtx.lineWidth = 1.2;
      ccCtx.setLineDash([3, 3]);
      ccCtx.beginPath(); ccCtx.moveTo(cx, padT); ccCtx.lineTo(cx, h - padB); ccCtx.stroke();
      ccCtx.setLineDash([]);
      ccCtx.fillStyle = cssVar('--accent2') || '#0b5394';
      ccCtx.beginPath(); ccCtx.arc(cx, cy, 4.5, 0, Math.PI * 2); ccCtx.fill();
    }

    ccCtx.setLineDash([]);
    ccCtx.fillStyle = cssVar('--ink') || '#1c1c1c';
    ccCtx.fillText('turn rate \u03c9(t) = \u03ba(t)', padL, 14);
    const tLabel = 't (0 to ' + tMax.toFixed(2) + ')';
    const tw = ccCtx.measureText(tLabel).width;
    ccCtx.fillText(tLabel, Math.max(padL, w - padR - tw), h - 6);
  }

  function renderCCScene(cache, cursorT) {
    drawGrid();
    drawField();
    const accent = cssVar('--accent') || '#e8792f';
    const accent2 = cssVar('--accent2') || '#3fc1be';
    if (ccShowTrochoidEl && ccShowTrochoidEl.checked && cache.trochoidPts) {
      drawDashedPath(cache.trochoidPts, '#666666');
    }
    if (cache.best && cache.pts) {
      drawPath(cache.pts, accent);
      if (cache.best.tA > 1e-4) drawSwitchDot(cache.best.pA, accent);
      if (cache.best.tB > 1e-4) drawSwitchDot(cache.best.pB, accent);
    }
    drawCar(state.start, accent2, 'start');
    drawCar(state.goal, accent, 'goal');
    if (cursorT !== null && cache.best) {
      const pose = TechyWindCC.stateAt(state.start, state.wx, state.wy, cache.best, state.r, state.smax, cursorT);
      drawVehicle(pose, '#2e6b30');
    }
    drawCCChart(cache, cursorT);
  }

  function animFrame(now) {
    if (!isCC() || !ccAnimateEl || !ccAnimateEl.checked || !ccCache || !ccCache.best) {
      animRaf = 0;
      return;
    }
    const dt = Math.min(0.05, Math.max(0, (now - animLast) / 1000));
    animLast = now;
    const T = ccCache.best.T;
    if (T > 1e-6) animTime = (animTime + dt * 1.5) % T;
    renderCCScene(ccCache, animTime);
    animRaf = requestAnimationFrame(animFrame);
  }

  function startAnimIfEnabled() {
    stopAnim();
    if (isCC() && ccAnimateEl && ccAnimateEl.checked && ccCache && ccCache.best) {
      animLast = performance.now();
      animRaf = requestAnimationFrame(animFrame);
    }
  }

  function draw() {
    syncCCUi();
    if (!isCC()) {
      ccCache = null;
      drawGrid();
      drawField();
      const best = convectedPath();
      const accent = cssVar('--accent') || '#e8792f';
      const accent2 = cssVar('--accent2') || '#3fc1be';

      if (best) {
        const pts = DubinsCore.samplePath(state.start, best.word, best.tpq, state.r, 0.03);
        drawPath(drift(pts, best.length), accent);
        wordOut.textContent = best.word;
        lenOut.textContent = best.length.toFixed(2) + ' time units';
        const letters = best.word.split('');
        segOut.textContent = letters
          .map((l, i) => `${l}:${(l === 'S' ? best.tpq[i] * state.r : best.tpq[i]).toFixed(2)}${l === 'S' ? '' : 'rad'}`)
          .join('  ');
      } else {
        wordOut.textContent = '--';
        lenOut.textContent = '--';
        segOut.textContent = '';
      }

      drawCar(state.start, accent2, 'start');
      drawCar(state.goal, accent, 'goal');
      return;
    }

    const cands = TechyWindCC.solve(state.start, state.goal, state.r, state.smax, state.wx, state.wy);
    const best = cands.length ? cands[0] : null;
    const trochoid = convectedPath();
    const trochoidPts = trochoid
      ? drift(DubinsCore.samplePath(state.start, trochoid.word, trochoid.tpq, state.r, 0.03), trochoid.length)
      : null;
    const pts = best ? TechyWindCC.samplePath(state.start, state.wx, state.wy, best, state.r, state.smax, 0.04) : null;
    ccCache = { best, pts, trochoid, trochoidPts };
    if (best && animTime > best.T) animTime = 0;

    if (best) {
      wordOut.textContent = best.word + ' (T' + best.type + ')';
      lenOut.textContent = best.T.toFixed(2) + ' time units';
      const letters = best.word.split('');
      segOut.textContent = `${letters[0]}:${best.tA.toFixed(2)}s  S:${best.tS.toFixed(2)}s  ${letters[2]}:${best.tB.toFixed(2)}s`;
      const wmax = 1 / state.r;
      const peakOm = Math.min(wmax, 0.5 * state.smax * Math.max(best.tA, best.tB));
      const troTxt = trochoid ? `trochoid: ${trochoid.word}, ${trochoid.length.toFixed(2)}` : 'trochoid: --';
      if (ccInfoOut) {
        ccInfoOut.innerHTML = `Type ${best.type} &middot; ${troTxt}<br>peak |&omega;|: ${peakOm.toFixed(2)} / ${wmax.toFixed(2)}<br>&omega;(0) = &omega;(T) = 0`;
      }
    } else {
      wordOut.textContent = '--';
      lenOut.textContent = '--';
      segOut.textContent = 'no turn-straight-turn path (increase separation or acceleration)';
      if (ccInfoOut) {
        ccInfoOut.textContent = trochoid ? `trochoid: ${trochoid.word}, ${trochoid.length.toFixed(2)}` : '';
      }
    }

    const showAnim = !!(ccAnimateEl && ccAnimateEl.checked && best);
    renderCCScene(ccCache, showAnim ? animTime : null);
    startAnimIfEnabled();
  }

  // ---------- dragging ----------
  let drag = null; // {which: 'start'|'goal', mode: 'move'|'rotate'}

  function pointerPos(evt) {
    const rect = canvas.getBoundingClientRect();
    const t = evt.touches ? evt.touches[0] : evt;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }

  function hitTest(pt) {
    const dHandleStart = Math.hypot(pt.x - state.start._handle.x, pt.y - state.start._handle.y);
    const dHandleGoal = Math.hypot(pt.x - state.goal._handle.x, pt.y - state.goal._handle.y);
    if (dHandleStart < 12) return { which: 'start', mode: 'rotate' };
    if (dHandleGoal < 12) return { which: 'goal', mode: 'rotate' };
    const dStart = Math.hypot(pt.x - state.start._screen.x, pt.y - state.start._screen.y);
    const dGoal = Math.hypot(pt.x - state.goal._screen.x, pt.y - state.goal._screen.y);
    const scale = worldScale();
    if (dStart < 0.7 * scale) return { which: 'start', mode: 'move' };
    if (dGoal < 0.7 * scale) return { which: 'goal', mode: 'move' };
    return null;
  }

  function onDown(evt) {
    const pt = pointerPos(evt);
    const hit = hitTest(pt);
    if (hit) {
      drag = hit;
      evt.preventDefault();
    }
  }
  function onMove(evt) {
    if (!drag) return;
    evt.preventDefault();
    const pt = pointerPos(evt);
    const w = screenToWorld(pt.x, pt.y);
    const cfg = state[drag.which];
    if (drag.mode === 'move') {
      cfg.x = w.x; cfg.y = w.y;
    } else {
      cfg.th = Math.atan2(w.y - cfg.y, w.x - cfg.x);
    }
    draw();
  }
  function onUp() { drag = null; }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);

  radiusSlider.addEventListener('input', () => {
    state.r = parseFloat(radiusSlider.value);
    radiusVal.textContent = state.r.toFixed(2);
    draw();
  });

  // Reset is handled in a single unified listener below after all controls are bound.

  const spd = document.getElementById('wind-speed'), dir = document.getElementById('wind-dir');
  function setWind() {
    const W = parseFloat(spd.value), a = parseFloat(dir.value) * Math.PI / 180;
    state.wx = W * Math.cos(a); state.wy = W * Math.sin(a);
    document.getElementById('wind-speed-val').textContent = W.toFixed(2);
    document.getElementById('wind-dir-val').textContent = dir.value + ' deg';
    draw();
  }
  spd.addEventListener('input', setWind);
  dir.addEventListener('input', setWind);
  document.getElementById('show-field').addEventListener('change', draw);
  if (ccModeEl) {
    ccModeEl.addEventListener('change', () => {
      animTime = 0;
      draw();
    });
  }
  if (smaxSlider) {
    smaxSlider.addEventListener('input', () => {
      state.smax = parseFloat(smaxSlider.value);
      if (smaxVal) smaxVal.textContent = state.smax.toFixed(2);
      draw();
    });
    if (smaxVal) smaxVal.textContent = state.smax.toFixed(2);
  }
  if (ccShowTrochoidEl) {
    ccShowTrochoidEl.addEventListener('change', () => {
      if (ccCache && isCC()) {
        const showAnim = !!(ccAnimateEl && ccAnimateEl.checked && ccCache.best);
        renderCCScene(ccCache, showAnim ? animTime : null);
      }
    });
  }
  if (ccAnimateEl) {
    ccAnimateEl.addEventListener('change', () => {
      animTime = 0;
      if (ccCache && isCC()) {
        renderCCScene(ccCache, ccAnimateEl.checked && ccCache.best ? animTime : null);
        startAnimIfEnabled();
      }
    });
  }
  resetBtn.addEventListener('click', () => {
    state.start = { x: -3, y: -1.5, th: 0.3 };
    state.goal = { x: 3, y: 2, th: Math.PI * 0.75 };
    state.r = 1.2;
    radiusSlider.value = state.r;
    radiusVal.textContent = state.r.toFixed(2);
    if (smaxSlider) {
      smaxSlider.value = smaxSlider.defaultValue;
      state.smax = parseFloat(smaxSlider.value);
      if (smaxVal) smaxVal.textContent = state.smax.toFixed(2);
    }
    if (ccShowTrochoidEl) ccShowTrochoidEl.checked = true;
    if (ccAnimateEl) ccAnimateEl.checked = false;
    stopAnim();
    animTime = 0;
    spd.value = 0.4; dir.value = 0; setWind();
  });
  window.addEventListener('resize', resizeCanvas);
  radiusVal.textContent = state.r.toFixed(2);
  resizeCanvas();
})();
