// Interactive visualizer for time-optimal paths among moving obstacles
// (Parkinson and Ceccia, ACC 2022, arXiv:2111.09951).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const HANDLE = 0.20;
  const CAR_D = 0.07;
  const CAR_R = 0.04;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');

  const PRESETS = {
    lane: {
      start: { x: -0.25, y: -0.68, th: 0.5 * Math.PI },
      goal: { x: 0.25, y: 0.68, th: 0.5 * Math.PI },
      T: 4.5,
    },
    doorways: {
      start: { x: -0.80, y: -0.75, th: 0.25 * Math.PI },
      goal: { x: 0.80, y: 0.80, th: 0.25 * Math.PI },
      T: 5.5,
    },
    none: {
      start: { x: -0.60, y: -0.50, th: 0.0 },
      goal: { x: 0.60, y: 0.50, th: 0.25 * Math.PI },
      T: 4.0,
    },
    sectors: {
      start: { x: -0.75, y: 0.75, th: -0.25 * Math.PI },
      goal: { x: 0.0, y: 0.0, th: Math.PI },
      T: 5.0,
    },
  };

  let start = { ...PRESETS.sectors.start };
  let goal = { ...PRESETS.sectors.goal };
  let sol = null;
  let traj = null;
  let solveMs = 0;
  let currentT = 0;
  let playing = false;
  let rafId = null;
  let lastFrame = 0;
  let drag = null;
  let lastHjbText = '';
  let lastCtrlText = '';

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / 2.0;
  const toScreen = (p) => ({ x: width() * 0.5 + p.x * scale(), y: width() * 0.5 - p.y * scale() });

  function getParams() {
    const scenario = $('scenario').value;
    const W = parseFloat($('wmax').value);
    const speed = parseFloat($('obs-speed').value);
    const gridParts = $('grid-res').value.split('x').map((s) => parseInt(s, 10));
    return {
      scenario,
      W,
      speed,
      nx: gridParts[0],
      ny: gridParts[1],
      nth: gridParts[2],
      T: PRESETS[scenario].T,
    };
  }

  function stateAtTime(t) {
    if (!traj || !traj.states.length) return { t: 0, x: start.x, y: start.y, th: start.th, v: 0, w: 0 };
    const st = traj.states;
    if (t <= st[0].t) return st[0];
    if (t >= st[st.length - 1].t) return st[st.length - 1];
    let lo = 0, hi = st.length - 1;
    while (lo + 1 < hi) {
      const mid = (lo + hi) >> 1;
      if (st[mid].t <= t) lo = mid;
      else hi = mid;
    }
    const a = st[lo], b = st[hi];
    const frac = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0;
    const dth = MovingObstacles.wrapPi(b.th - a.th);
    return {
      t,
      x: a.x + frac * (b.x - a.x),
      y: a.y + frac * (b.y - a.y),
      th: MovingObstacles.mod2pi(a.th + frac * dth),
      v: b.v,
      w: b.w,
    };
  }

  function drawCar(x, y, th, fill, stroke, alpha) {
    const p = toScreen({ x, y });
    const s = scale();
    ctx.save();
    ctx.globalAlpha = alpha === undefined ? 1 : alpha;
    ctx.translate(p.x, p.y);
    ctx.rotate(-th);
    const len = 2 * CAR_D * s;
    const wid = 2 * CAR_R * s;
    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.rect(-len * 0.5, -wid * 0.5, len, wid);
    ctx.fill();
    ctx.stroke();
    // Front heading notch
    ctx.fillStyle = stroke;
    ctx.beginPath();
    ctx.moveTo(len * 0.5, 0);
    ctx.lineTo(len * 0.18, -wid * 0.28);
    ctx.lineTo(len * 0.18, wid * 0.28);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawHeatmap(t) {
    if (!sol) return;
    const nx = sol.nx, ny = sol.ny, nth = sol.nth;
    const fn = Math.min(sol.nt, Math.max(0, Math.round(t / sol.dt)));
    const slice = sol.u[fn];
    const kIdx = Math.floor(MovingObstacles.mod2pi(start.th) / sol.dth + 0.5) % nth;
    const s = scale();
    const cellW = sol.dx * s + 0.6;
    const cellH = sol.dy * s + 0.6;
    const maxVal = sol.T;
    for (let i = 1; i < nx - 1; i++) {
      const wx = -1.0 + i * sol.dx;
      const sx = width() * 0.5 + wx * s - cellW * 0.5;
      for (let j = 1; j < ny - 1; j++) {
        const wy = -1.0 + j * sol.dy;
        const sy = width() * 0.5 - wy * s - cellH * 0.5;
        const val = slice[(i * ny + j) * nth + kIdx];
        if (val >= sol.cap * 0.99) continue;
        const frac = Math.min(1, Math.max(0, val / maxVal));
        const r = Math.round(235 - 50 * frac);
        const g = Math.round(240 - 95 * frac);
        const b = Math.round(215 - 120 * frac);
        ctx.fillStyle = `rgba(${r},${g},${b},0.38)`;
        ctx.fillRect(sx, sy, cellW, cellH);
      }
    }
  }

  function drawObstacles(scenario, t, speed) {
    const obs = MovingObstacles.scenarioObstacles(scenario, t, speed);
    const s = scale();
    const cx = width() * 0.5, cy = width() * 0.5;

    if (scenario === 'lane') {
      // Road surface and center dashed divider
      ctx.fillStyle = '#e6e2d8';
      ctx.fillRect(cx - 0.58 * s, 0, 1.16 * s, width());
      ctx.strokeStyle = '#c49a2a';
      ctx.lineWidth = 2;
      ctx.setLineDash([8, 7]);
      ctx.beginPath();
      ctx.moveTo(cx, 0);
      ctx.lineTo(cx, width());
      ctx.stroke();
      ctx.setLineDash([]);
    }

    if (obs.kind === 'sectors') {
      obs.items.forEach((sec) => {
        ctx.save();
        ctx.fillStyle = sec.color;
        ctx.globalAlpha = 0.78;
        ctx.beginPath();
        // Canvas y goes downward, so mathematical angle phi maps to -phi
        ctx.arc(cx, cy, sec.r2 * s, -sec.a0, -(sec.a0 + sec.span), true);
        ctx.arc(cx, cy, sec.r1 * s, -(sec.a0 + sec.span), -sec.a0, false);
        ctx.closePath();
        ctx.fill();
        ctx.restore();
      });
    } else if (obs.kind === 'boxes') {
      obs.items.forEach((b) => {
        const p0 = toScreen({ x: b.x0, y: b.y1 });
        const p1 = toScreen({ x: b.x1, y: b.y0 });
        if (b.role === 'car') {
          ctx.fillStyle = '#0b5394';
          ctx.strokeStyle = '#073763';
          ctx.lineWidth = 1.6;
        } else if (b.role === 'wall') {
          ctx.fillStyle = '#55524b';
          ctx.strokeStyle = '#33312d';
          ctx.lineWidth = 1;
        } else {
          ctx.fillStyle = '#242424';
          ctx.strokeStyle = '#111111';
          ctx.lineWidth = 1;
        }
        ctx.fillRect(p0.x, p0.y, p1.x - p0.x, p1.y - p0.y);
        ctx.strokeRect(p0.x, p0.y, p1.x - p0.x, p1.y - p0.y);
      });
    }
  }

  function handleOf(pose) {
    return { x: pose.x + HANDLE * Math.cos(pose.th), y: pose.y + HANDLE * Math.sin(pose.th) };
  }

  function drawPoseHandle(pose, color, label) {
    const p = toScreen(pose);
    const h = toScreen(handleOf(pose));
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(h.x, h.y);
    ctx.stroke();

    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(p.x, p.y, 5.5, 0, TAU);
    ctx.fill();

    ctx.beginPath();
    ctx.arc(h.x, h.y, 4, 0, TAU);
    ctx.fill();

    ctx.font = '600 13px serif';
    ctx.fillText(label, p.x + 8, p.y - 8);
  }

  function render() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    const params = getParams();

    // Background grid on [-1, 1]^2
    for (let g = -4; g <= 4; g++) {
      const val = g * 0.25;
      const p1 = toScreen({ x: val, y: -1 }), p2 = toScreen({ x: val, y: 1 });
      ctx.strokeStyle = g === 0 ? '#a8a296' : '#e2ddd2';
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
      const q1 = toScreen({ x: -1, y: val }), q2 = toScreen({ x: 1, y: val });
      ctx.beginPath(); ctx.moveTo(q1.x, q1.y); ctx.lineTo(q2.x, q2.y); ctx.stroke();
    }

    if ($('show-field').checked && sol) drawHeatmap(currentT);

    drawObstacles(params.scenario, currentT, params.speed);

    // Draw trajectory path
    if (traj && traj.states.length > 1) {
      for (let i = 1; i < traj.states.length; i++) {
        const a = traj.states[i - 1], b = traj.states[i];
        const pa = toScreen(a), pb = toScreen(b);
        if (b.v === 0) {
          ctx.fillStyle = '#2e6b30';
          ctx.beginPath();
          ctx.arc(pb.x, pb.y, 4, 0, TAU);
          ctx.fill();
        } else {
          ctx.strokeStyle = b.v > 0 ? '#a4450f' : '#0b5394';
          ctx.lineWidth = 3;
          ctx.lineCap = 'round';
          ctx.beginPath();
          ctx.moveTo(pa.x, pa.y);
          ctx.lineTo(pb.x, pb.y);
          ctx.stroke();
        }
      }
    }

    // Goal car outline
    drawCar(goal.x, goal.y, goal.th, 'rgba(116, 27, 71, 0.16)', '#741b47', 1);
    drawPoseHandle(goal, '#741b47', 'goal');
    drawPoseHandle(start, '#2e6b30', 'start');

    // Animated car at currentT
    const cur = stateAtTime(currentT);
    const carColor = cur.v < 0 ? '#4e8cc2' : (cur.v === 0 && currentT > 0 ? '#6ca86e' : '#d96b27');
    drawCar(cur.x, cur.y, cur.th, carColor, '#1c1c1c', 0.95);

    // Update readouts
    $('time-val').textContent = currentT.toFixed(2);
    if (traj) {
      $('len-out').textContent = traj.reached
        ? traj.travelTime.toFixed(3) + ' s'
        : 'not reached within T = ' + params.T.toFixed(1) + ' s';
      const hjbText = traj.hjbValue < sol.cap * 0.99
        ? traj.hjbValue.toFixed(3) + ' s'
        : '\\(\\infty\\)';
      if (hjbText !== lastHjbText) {
        lastHjbText = hjbText;
        $('hjb-out').textContent = hjbText;
      }
      $('wait-out').textContent = traj.waitTime.toFixed(2) + ' s (reverse: ' + traj.reverseTime.toFixed(2) + ' s)';
      const ctrlLabel = cur.v > 0 ? 'forward' : (cur.v < 0 ? 'reverse' : 'waiting');
      const turnLabel = cur.w > 0 ? 'left' : (cur.w < 0 ? 'right' : 'straight');
      const ctrlText = cur.v === 0
        ? 'waiting (\\(v = 0, \\omega = 0\\))'
        : `${ctrlLabel}, ${turnLabel} (\\(v = ${cur.v}, \\omega = ${cur.w}\\))`;
      if (ctrlText !== lastCtrlText) {
        lastCtrlText = ctrlText;
        $('ctrl-out').textContent = ctrlText;
      }
      $('solve-out').textContent = `${solveMs.toFixed(0)} ms (${sol.nx}\u00d7${sol.ny}\u00d7${sol.nth}, ${sol.nt} steps)`;
    }
  }

  function updateTrajectoryOnly() {
    if (!sol) return;
    traj = MovingObstacles.extractTrajectory(sol, start);
    const maxT = Math.max(0.1, traj.reached ? traj.travelTime : sol.T);
    const slider = $('time-slider');
    slider.max = maxT.toFixed(3);
    if (currentT > maxT) currentT = maxT;
    slider.value = currentT.toFixed(3);
    render();
  }

  function solveAll() {
    const params = getParams();
    $('wmax-val').textContent = params.W.toFixed(1);
    $('obs-speed-val').textContent = params.speed.toFixed(2) + '\u00d7';
    const t0 = performance.now();
    sol = MovingObstacles.solveHJB({
      goal,
      scenario: params.scenario,
      nx: params.nx,
      ny: params.ny,
      nth: params.nth,
      W: params.W,
      d: CAR_D,
      rHalf: CAR_R,
      T: params.T,
      speed: params.speed,
    });
    solveMs = performance.now() - t0;
    currentT = 0;
    updateTrajectoryOnly();
  }

  function stopAnim() {
    playing = false;
    if (rafId !== null) { cancelAnimationFrame(rafId); rafId = null; }
    $('play-btn').textContent = 'Animate';
  }

  function tick(ts) {
    if (!playing) return;
    const dt = lastFrame ? Math.min(0.05, (ts - lastFrame) / 1000) : 0;
    lastFrame = ts;
    const maxT = parseFloat($('time-slider').max);
    currentT += dt;
    if (currentT >= maxT) {
      currentT = maxT;
      $('time-slider').value = currentT.toFixed(3);
      render();
      stopAnim();
      return;
    }
    $('time-slider').value = currentT.toFixed(3);
    render();
    rafId = requestAnimationFrame(tick);
  }

  function togglePlay() {
    if (playing) {
      stopAnim();
    } else {
      const maxT = parseFloat($('time-slider').max);
      if (currentT >= maxT - 1e-3) currentT = 0;
      playing = true;
      lastFrame = 0;
      $('play-btn').textContent = 'Pause';
      rafId = requestAnimationFrame(tick);
    }
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (sol) render();
  }

  function pointerWorld(e) {
    const rect = canvas.getBoundingClientRect();
    const pt = e.touches ? e.touches[0] : e;
    return {
      x: (pt.clientX - rect.left - width() * 0.5) / scale(),
      y: (width() * 0.5 - (pt.clientY - rect.top)) / scale(),
    };
  }

  function near(a, b, px) {
    return Math.hypot(a.x - b.x, a.y - b.y) * scale() < px;
  }

  function onDown(e) {
    const q = pointerWorld(e);
    if (near(q, handleOf(start), 16)) drag = 'start-th';
    else if (near(q, start, 18)) drag = 'start-pos';
    else if (near(q, handleOf(goal), 16)) drag = 'goal-th';
    else if (near(q, goal, 18)) drag = 'goal-pos';
    if (drag) { stopAnim(); e.preventDefault(); }
  }

  function onMove(e) {
    if (!drag) return;
    e.preventDefault();
    const q = pointerWorld(e);
    const clamp = (v) => Math.max(-0.92, Math.min(0.92, v));
    if (drag === 'start-pos') {
      start.x = clamp(q.x);
      start.y = clamp(q.y);
      currentT = 0;
      updateTrajectoryOnly();
    } else if (drag === 'start-th') {
      start.th = MovingObstacles.mod2pi(Math.atan2(q.y - start.y, q.x - start.x));
      currentT = 0;
      updateTrajectoryOnly();
    } else if (drag === 'goal-pos') {
      goal.x = clamp(q.x);
      goal.y = clamp(q.y);
      render();
    } else if (drag === 'goal-th') {
      goal.th = MovingObstacles.mod2pi(Math.atan2(q.y - goal.y, q.x - goal.x));
      render();
    }
  }

  function onUp() {
    if (!drag) return;
    const wasGoal = drag === 'goal-pos' || drag === 'goal-th';
    drag = null;
    if (wasGoal) solveAll();
  }

  function loadScenario() {
    stopAnim();
    const sc = $('scenario').value;
    start = { ...PRESETS[sc].start };
    goal = { ...PRESETS[sc].goal };
    solveAll();
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  $('scenario').addEventListener('change', loadScenario);
  $('wmax').addEventListener('change', solveAll);
  $('wmax').addEventListener('input', () => { $('wmax-val').textContent = parseFloat($('wmax').value).toFixed(1); });
  $('obs-speed').addEventListener('change', solveAll);
  $('obs-speed').addEventListener('input', () => { $('obs-speed-val').textContent = parseFloat($('obs-speed').value).toFixed(2) + '\u00d7'; });
  $('grid-res').addEventListener('change', solveAll);
  $('show-field').addEventListener('change', render);
  $('time-slider').addEventListener('input', () => {
    stopAnim();
    currentT = parseFloat($('time-slider').value);
    render();
  });
  $('play-btn').addEventListener('click', togglePlay);
  $('reset-btn').addEventListener('click', () => {
    $('wmax').value = '4';
    $('obs-speed').value = '1';
    $('grid-res').value = '31x31x24';
    loadScenario();
  });

  resize();
  solveAll();
})();
