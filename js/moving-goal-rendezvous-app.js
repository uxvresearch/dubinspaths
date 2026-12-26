// Interactive visualizer for speed-varying minimum-time rendezvous with a moving target.

(function () {
  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI, DEG = Math.PI / 180, T_MAX = 200;

  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const speedPlot = $('speed-plot'), sctx = speedPlot.getContext('2d');
  const resPlot = $('residual-plot'), rctx = resPlot.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;

  // Presets (positions in meters, speeds in m/s, accelerations in m/s^2).
  // Preset 'ex1' uses Table 6.1 Example 1 of Levin (2025) with the 90% reference limits and zero wind.
  const PRESETS = {
    ex1: {
      start: { x: 0, y: 0, th: 0, v: 70 },
      target: { x: 0, y: 3500, th: 0, v: 85, aX: -0.1, aLat: -1.5 },
      params: { vMax: 100, aLatMax: 9.0, aXMax: 4.5, aXMin: -0.9 },
    },
    decel: {
      start: { x: 0, y: 0, th: 0, v: 110 },
      target: { x: 1500, y: 3500, th: 0, v: 80, aX: 0.0, aLat: -0.8 },
      params: { vMax: 130, aLatMax: 9.0, aXMax: 4.5, aXMin: -1.5 },
    },
    straight: {
      start: { x: 0, y: 0, th: 0, v: 75 },
      target: { x: 1000, y: 2500, th: 15 * DEG, v: 85, aX: 0.0, aLat: 0.0 },
      params: { vMax: 120, aLatMax: 9.0, aXMax: 4.0, aXMin: -1.5 },
    },
    reversal: {
      start: { x: 0, y: 0, th: 0, v: 80 },
      target: { x: -800, y: 1200, th: 170 * DEG, v: 70, aX: 0.0, aLat: 0.0 },
      params: { vMax: 120, aLatMax: 9.0, aXMax: 4.5, aXMin: -2.0 },
    },
  };

  let state, result = null, sol = null, vehPts = [], tgtPts = [];
  let view = { x: 2000, y: 1800, half: 2600 }, drag = null, clock = 0, last = null;

  function clonePreset(key) {
    const p = PRESETS[key];
    return {
      start: { ...p.start },
      target: { ...p.target },
      params: { ...p.params },
    };
  }

  const k = () => width() / (2 * view.half);
  const toScreen = (p) => ({
    x: width() / 2 + (p.x - view.x) * k(),
    y: width() / 2 - (p.y - view.y) * k(),
  });
  const handleOf = (pose) => {
    const len = 0.13 * view.half;
    return { x: pose.x + len * Math.cos(pose.th), y: pose.y + len * Math.sin(pose.th) };
  };

  function line(c, pts, color, lw, dashed) {
    if (pts.length < 2) return;
    c.strokeStyle = color; c.lineWidth = lw; c.lineCap = 'round'; c.lineJoin = 'round';
    c.setLineDash(dashed ? [6, 5] : []);
    c.beginPath();
    pts.forEach((p, i) => { if (i) c.lineTo(p.x, p.y); else c.moveTo(p.x, p.y); });
    c.stroke(); c.setLineDash([]);
  }
  const world = (pts, color, lw, dashed) => line(ctx, pts.map(toScreen), color, lw, dashed);

  function mark(at, color, text, th, below) {
    const p = toScreen(at);
    ctx.save(); ctx.translate(p.x, p.y); ctx.fillStyle = color; ctx.beginPath();
    if (th === undefined) ctx.arc(0, 0, 6, 0, TAU);
    else { ctx.rotate(-th); ctx.moveTo(13, 0); ctx.lineTo(-8, 7); ctx.lineTo(-4, 0); ctx.lineTo(-8, -7); }
    ctx.fill(); ctx.restore();
    if (text) {
      ctx.fillStyle = color; ctx.font = '600 14px serif';
      ctx.fillText(text, p.x + 10, p.y + (below ? 18 : -10));
    }
  }

  function fit() {
    const pts = [state.start, state.target, ...vehPts, ...tgtPts];
    const xs = pts.map((p) => p.x), ys = pts.map((p) => p.y);
    const x0 = Math.min(...xs), x1 = Math.max(...xs);
    const y0 = Math.min(...ys), y1 = Math.max(...ys);
    view = {
      x: (x0 + x1) / 2,
      y: (y0 + y1) / 2,
      half: Math.max(1200, 0.62 * Math.max(x1 - x0, y1 - y0) + 400),
    };
  }

  function render() {
    const w = width(), half = view.half;
    ctx.clearRect(0, 0, w, w);

    // Coordinate grid in meters (labeled in km)
    const step = half > 8000 ? 2000 : half > 3500 ? 1000 : 500;
    ctx.font = '12px serif';
    for (let g = Math.ceil((view.x - half) / step) * step; g <= view.x + half; g += step) {
      world([{ x: g, y: view.y - half }, { x: g, y: view.y + half }], g ? '#e2e2e2' : '#9a9a9a', 1);
      const sx = toScreen({ x: g, y: view.y - half }).x;
      ctx.fillStyle = '#777';
      ctx.fillText((g / 1000).toFixed(step < 1000 ? 1 : 0) + ' km', sx + 3, w - 6);
    }
    for (let g = Math.ceil((view.y - half) / step) * step; g <= view.y + half; g += step) {
      world([{ x: view.x - half, y: g }, { x: view.x + half, y: g }], g ? '#e2e2e2' : '#9a9a9a', 1);
      const sy = toScreen({ x: view.x - half, y: g }).y;
      if (sy > 16 && sy < w - 22) {
        ctx.fillStyle = '#777';
        ctx.fillText((g / 1000).toFixed(step < 1000 ? 1 : 0) + ' km', 6, sy - 4);
      }
    }

    // Initial turning circles of the solved turn radius
    if (sol) {
      for (const side of [1, -1]) {
        const cx = state.start.x - side * sol.r * Math.sin(state.start.th);
        const cy = state.start.y + side * sol.r * Math.cos(state.start.th);
        world(Array.from({ length: 73 }, (_, i) => ({
          x: cx + sol.r * Math.cos((i * TAU) / 72),
          y: cy + sol.r * Math.sin((i * TAU) / 72),
        })), '#bcb8ae', 1, true);
      }
    }

    // Target track
    world(tgtPts, '#2e6b30', 2, true);
    mark(state.target, '#2e6b30', 'target start', state.target.th);
    mark(handleOf(state.target), '#7aa97c');

    if (sol) {
      // Vehicle reference path
      world(vehPts, '#a4440f', 3);

      // Mark lateral segment transitions
      const s1 = sol.segs[0], s2 = sol.segs[0] + sol.segs[1];
      for (const s of [s1, s2]) {
        if (s > 1e-3 && s < sol.profile.dlat - 1e-3) {
          const p = MovingGoalRendezvous.poseAtArclength(sol.start, sol.word, sol.segs, sol.r, s);
          const sc = toScreen(p);
          ctx.fillStyle = '#faf8f2'; ctx.strokeStyle = '#a4440f'; ctx.lineWidth = 2;
          ctx.beginPath(); ctx.arc(sc.x, sc.y, 4, 0, TAU); ctx.fill(); ctx.stroke();
        }
      }

      mark(sol.targetAtMeet, '#a4440f', 'meeting', undefined, true);

      // Animated vehicle and target at time t
      const t = Math.min(clock, sol.t);
      const vt = MovingGoalRendezvous.stateAtTime(sol, t);
      const tt = MovingGoalRendezvous.targetState(t, state.target);
      mark(tt, '#2e6b30', '', tt.th);
      mark(vt, '#0b5394', '', vt.th);
    }

    mark(state.start, '#0b5394', 'start', state.start.th);
    mark(handleOf(state.start), '#7a9cc0');
  }

  // Speed profile V(t) vs time t (showing the active segments of the 7-arc profile).
  function drawSpeedPlot() {
    const w = speedPlot.clientWidth, h = speedPlot.clientHeight;
    sctx.clearRect(0, 0, w, h);
    const left = 52, right = 18, top = 16, bottom = 32;
    const pw = w - left - right, ph = h - top - bottom;

    if (!sol) {
      sctx.fillStyle = '#777'; sctx.font = '14px serif';
      sctx.fillText('No feasible rendezvous found in the scan window.', left + 10, top + ph / 2);
      return;
    }

    const tEnd = sol.t;
    const vLo = Math.max(0, Math.floor((Math.min(state.start.v, sol.targetAtMeet.v, state.target.v) - 15) / 10) * 10);
    const vHi = Math.ceil((Math.max(state.params.vMax, sol.profile.vPeak) + 10) / 10) * 10;
    const X = (t) => left + (pw * t) / (tEnd || 1);
    const Y = (v) => top + ph - (ph * (v - vLo)) / Math.max(1, vHi - vLo);

    // Grid
    const tStep = tEnd > 120 ? 20 : tEnd > 50 ? 10 : 5;
    const vStep = (vHi - vLo) > 100 ? 20 : 10;
    sctx.font = '12px serif'; sctx.fillStyle = '#555';
    for (let t = 0; t <= tEnd + 1e-6; t += tStep) {
      line(sctx, [{ x: X(t), y: top }, { x: X(t), y: top + ph }], '#e8e8e8', 1);
      sctx.fillText(String(Math.round(t)), X(t) - 6, h - bottom + 15);
    }
    for (let v = vLo; v <= vHi + 1e-6; v += vStep) {
      line(sctx, [{ x: left, y: Y(v) }, { x: left + pw, y: Y(v) }], '#e8e8e8', 1);
      sctx.fillText(String(Math.round(v)), 12, Y(v) + 4);
    }
    line(sctx, [{ x: left, y: top }, { x: left, y: top + ph }, { x: left + pw, y: top + ph }], '#666', 1.2);
    sctx.fillText('time (s)', left + pw / 2 - 20, h - 4);
    sctx.fillText('m/s', 12, top - 3);

    // Horizontal reference speeds: Vmax and Vref
    line(sctx, [{ x: left, y: Y(state.params.vMax) }, { x: left + pw, y: Y(state.params.vMax) }], '#999', 1.2, true);
    sctx.fillStyle = '#666';
    sctx.fillText('max speed', left + pw - 68, Y(state.params.vMax) - 5);

    line(sctx, [{ x: left, y: Y(sol.profile.vRef) }, { x: left + pw, y: Y(sol.profile.vRef) }], '#2b5d8a', 1.2, true);
    sctx.fillStyle = '#2b5d8a';
    sctx.fillText('turn limit', left + 6, Y(sol.profile.vRef) - 5);

    // Target speed V_T(t)
    const tSamples = Array.from({ length: 121 }, (_, i) => {
      const t = (tEnd * i) / 120;
      const st = MovingGoalRendezvous.targetState(t, state.target);
      return { x: X(t), y: Y(st.v) };
    });
    line(sctx, tSamples, '#2e6b30', 1.8, true);

    // Vehicle speed V(t)
    line(sctx, vehPts.map((p) => ({ x: X(p.t), y: Y(p.v) })), '#a4440f', 2.6);

    // Arc switch dots and arc numbers
    sol.profile.arcs.forEach((arc) => {
      if (arc.dt <= 1e-4) return;
      const xm = X(0.5 * (arc.t0 + arc.t1));
      const ym = Y(0.5 * (arc.v0 + arc.vf));
      sctx.fillStyle = '#a4440f';
      sctx.beginPath(); sctx.arc(X(arc.t0), Y(arc.v0), 3, 0, TAU); sctx.fill();
      if (arc.dt > tEnd * 0.045) {
        sctx.font = '600 11px serif';
        sctx.fillText(String(arc.index), xm - 3, Math.max(top + 12, ym - 7));
      }
    });

    // Current animation time cursor
    const tc = Math.min(clock, tEnd);
    line(sctx, [{ x: X(tc), y: top }, { x: X(tc), y: top + ph }], '#0b5394', 1.2);
    const cur = MovingGoalRendezvous.stateAtTime(sol, tc);
    sctx.fillStyle = '#0b5394';
    sctx.beginPath(); sctx.arc(X(tc), Y(cur.v), 4.5, 0, TAU); sctx.fill();
  }

  // Scalar residual plot eps(tHat) = tHat - t_f*(tHat) vs guessed time tHat (cf. Levin Fig. 6.3).
  function drawResidualPlot() {
    const w = resPlot.clientWidth, h = resPlot.clientHeight;
    rctx.clearRect(0, 0, w, h);
    const left = 52, right = 18, top = 14, bottom = 32;
    const pw = w - left - right, ph = h - top - bottom;
    if (!result || !result.curve.length) return;

    const tEnd = Math.min(T_MAX, sol ? Math.max(80, Math.ceil((sol.t * 1.8) / 20) * 20) : T_MAX);
    const rows = result.curve.filter((r) => r.t <= tEnd);
    const vals = rows.map((r) => r.epsMin).filter((v) => v !== null && Number.isFinite(v));
    if (!vals.length) {
      rctx.fillStyle = '#777'; rctx.font = '14px serif';
      rctx.fillText('No feasible candidate paths in this parameter range.', left + 10, top + ph / 2);
      return;
    }

    const eLo = Math.min(-20, Math.floor(Math.min(...vals) / 20) * 20);
    const eHi = Math.max(20, Math.ceil(Math.max(...vals) / 20) * 20);
    const X = (t) => left + (pw * t) / tEnd;
    const Y = (e) => top + ph - (ph * (e - eLo)) / Math.max(1, eHi - eLo);

    const tStep = tEnd > 120 ? 20 : 10;
    const eSpan = eHi - eLo;
    const eStep = eSpan > 200 ? 50 : eSpan > 80 ? 20 : 10;
    rctx.font = '12px serif'; rctx.fillStyle = '#555';
    for (let t = 0; t <= tEnd + 1e-6; t += tStep) {
      line(rctx, [{ x: X(t), y: top }, { x: X(t), y: top + ph }], '#e8e8e8', 1);
      rctx.fillText(String(Math.round(t)), X(t) - 6, h - bottom + 15);
    }
    for (let e = Math.ceil(eLo / eStep) * eStep; e <= eHi + 1e-6; e += eStep) {
      line(rctx, [{ x: left, y: Y(e) }, { x: left + pw, y: Y(e) }], '#e8e8e8', 1);
      rctx.fillText(String(Math.round(e)), 8, Y(e) + 4);
    }
    line(rctx, [{ x: left, y: top }, { x: left, y: top + ph }, { x: left + pw, y: top + ph }], '#666', 1.2);
    rctx.fillText('guessed meeting time (s)', left + pw / 2 - 58, h - 4);
    rctx.fillText('residual (s)', 4, top - 2);

    // Zero line
    line(rctx, [{ x: left, y: Y(0) }, { x: left + pw, y: Y(0) }], '#222', 1.2, true);

    const drawSeries = (getter, color, lw) => {
      rctx.strokeStyle = color; rctx.lineWidth = lw; rctx.beginPath();
      let prevV = null;
      rows.forEach((row) => {
        const v = getter(row);
        const ok = v !== null && v !== undefined && Number.isFinite(v) && v >= eLo - eSpan * 0.5 && v <= eHi + eSpan * 0.5;
        if (ok) {
          const yc = Math.max(top, Math.min(top + ph, Y(v)));
          if (prevV === null || Math.abs(v - prevV) > 8) rctx.moveTo(X(row.t), yc);
          else rctx.lineTo(X(row.t), yc);
        }
        prevV = ok ? v : null;
      });
      rctx.stroke();
    };

    MovingGoalRendezvous.WORDS.forEach((wName) => drawSeries((row) => row.byWord[wName], '#c79a80', 1.1));
    drawSeries((row) => row.epsMin, '#0b5394', 2.2);

    if (sol) {
      rctx.fillStyle = '#a4440f';
      rctx.beginPath(); rctx.arc(X(sol.t), Y(0), 5, 0, TAU); rctx.fill();
    }
  }

  function outputs() {
    if (!sol) {
      $('time-out').textContent = state.params.vMax < Math.max(state.start.v, state.target.v)
        ? 'infeasible (speed exceeds max)'
        : 'none up to ' + T_MAX + ' s';
      $('word-out').textContent = 'none';
      $('len-out').textContent = '–';
      $('rad-out').textContent = '–';
      $('peak-out').textContent = '–';
      $('vf-out').textContent = '–';
      $('arcs-out').textContent = '–';
      return;
    }
    $('time-out').textContent = sol.t.toFixed(2);
    $('word-out').textContent = sol.word;
    $('len-out').textContent = (sol.profile.dlat / 1000).toFixed(3);
    $('rad-out').textContent = String(Math.round(sol.r));
    $('peak-out').textContent = sol.profile.vPeak.toFixed(1);
    $('vf-out').textContent = sol.targetAtMeet.v.toFixed(1);
    $('arcs-out').textContent = sol.profile.activeArcs.join(', ');
  }

  function update() {
    result = MovingGoalRendezvous.solve(state.start, state.target, state.params, T_MAX, 0.25);
    sol = result.solution;
    vehPts = sol ? MovingGoalRendezvous.sampleTrajectory(sol, 300) : [];
    const tgtEnd = sol ? sol.t : 60;
    tgtPts = MovingGoalRendezvous.sampleTarget(tgtEnd, state.target, 160);
    clock = 0;
    if (drag === null) fit();
    render();
    drawSpeedPlot();
    drawResidualPlot();
    outputs();
  }

  function sync() {
    const set = (id, val, txt) => { $(id).value = val; $(id + '-val').textContent = txt; };
    set('v0', state.start.v, state.start.v.toFixed(0));
    set('vmax', state.params.vMax, state.params.vMax.toFixed(0));
    set('alat', state.params.aLatMax, state.params.aLatMax.toFixed(1));
    set('axmax', state.params.aXMax, state.params.aXMax.toFixed(1));
    set('axmin', Math.abs(state.params.aXMin), Math.abs(state.params.aXMin).toFixed(1));
    set('vt0', state.target.v, state.target.v.toFixed(0));
    set('atx', state.target.aX, state.target.aX.toFixed(2));
    set('atlat', state.target.aLat, state.target.aLat.toFixed(2));
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = Math.round(w * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    for (const [el, c] of [[speedPlot, sctx], [resPlot, rctx]]) {
      el.width = Math.round(el.clientWidth * dpr);
      el.height = Math.round(el.clientHeight * dpr);
      c.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    render(); drawSpeedPlot(); drawResidualPlot();
  }

  function frame(now) {
    if (sol && last !== null && drag === null && $('animate').checked) {
      clock += Math.min(0.05, (now - last) / 1000) * Math.max(4, sol.t / 6);
      if (clock > sol.t * 1.2) clock = 0;
      render();
      drawSpeedPlot();
    }
    last = now;
    requestAnimationFrame(frame);
  }

  const at = (e) => {
    const b = canvas.getBoundingClientRect();
    const t = e.touches ? e.touches[0] : e;
    return {
      x: view.x + (t.clientX - b.left - width() / 2) / k(),
      y: view.y + (width() / 2 - t.clientY + b.top) / k(),
    };
  };
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) * k() < 16;

  function down(e) {
    const p = at(e);
    drag = near(p, handleOf(state.start)) ? 'start-th'
      : near(p, state.start) ? 'start-pos'
      : near(p, handleOf(state.target)) ? 'target-th'
      : near(p, state.target) ? 'target-pos'
      : null;
    if (drag) e.preventDefault();
  }

  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e);
    const clamp = (v, c) => Math.max(c - view.half, Math.min(c + view.half, v));
    if (drag === 'start-th') state.start.th = Math.atan2(p.y - state.start.y, p.x - state.start.x);
    else if (drag === 'start-pos') { state.start.x = clamp(p.x, view.x); state.start.y = clamp(p.y, view.y); }
    else if (drag === 'target-th') state.target.th = Math.atan2(p.y - state.target.y, p.x - state.target.x);
    else if (drag === 'target-pos') { state.target.x = clamp(p.x, view.x); state.target.y = clamp(p.y, view.y); }
    $('preset').value = '';
    schedule();
  }

  function up() { if (drag !== null) { drag = null; update(); } }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);

  const sliders = {
    v0: (v) => { state.start.v = v; if (state.params.vMax < v) state.params.vMax = v; },
    vmax: (v) => { state.params.vMax = v; },
    alat: (v) => { state.params.aLatMax = v; },
    axmax: (v) => { state.params.aXMax = v; },
    axmin: (v) => { state.params.aXMin = -v; },
    vt0: (v) => { state.target.v = v; },
    atx: (v) => { state.target.aX = v; },
    atlat: (v) => { state.target.aLat = v; },
  };
  Object.entries(sliders).forEach(([id, apply]) => $(id).addEventListener('input', () => {
    apply(parseFloat($(id).value));
    $('preset').value = '';
    sync();
    schedule();
  }));

  $('preset').addEventListener('change', () => {
    if ($('preset').value) {
      state = clonePreset($('preset').value);
      sync();
      update();
    }
  });
  $('reset-btn').addEventListener('click', () => {
    $('preset').value = 'ex1';
    state = clonePreset('ex1');
    sync();
    update();
  });

  state = clonePreset('ex1');
  $('preset').value = 'ex1';
  sync();
  update();
  resize();
  requestAnimationFrame(frame);
})();
