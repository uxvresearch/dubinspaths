// Interactive canvas application for Dubins paths in heterogeneous media.
(() => {
  const HALF = 6;
  const $ = (id) => document.getElementById(id);

  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');

  const modeSel = $('mode-select');
  const presetSel = $('preset-select');
  const curPanel = $('curvature-controls');
  const spdPanel = $('speed-controls');
  const rLoEl = $('r-lo'), rUpEl = $('r-up');
  const vUpEl = $('v-up'), vLoEl = $('v-lo'), omegaEl = $('omega-max');
  const ybEl = $('y-bound');
  const showBaseEl = $('show-baseline');
  const showMarksEl = $('show-marks');
  const resetBtn = $('reset-btn');

  const DEFAULT_PRESET = {
    curvature: 'vertical-reflection',
    speed: 'refracted-crossing'
  };

  const state = {
    mode: 'curvature',
    presetId: DEFAULT_PRESET.curvature,
    start: { x: -1.4, y: 3.2, th: -Math.PI / 2 },
    goal: { x: 1.4, y: 3.2, th: Math.PI / 2 },
    rLo: 0.45,
    rUp: 3.0,
    vUp: 2.0,
    vLo: 1.0,
    omega: 1.0,
    yb: 0
  };

  let lastResult = null;
  let drag = null;

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (x, y) => ({ x: width() / 2 + x * scale(), y: width() / 2 - y * scale() });
  const toWorld = (px, py) => ({ x: (px - width() / 2) / scale(), y: (width() / 2 - py) / scale() });

  function populatePresets(mode, selectedId) {
    const list = HeterogeneousMedia.PRESETS[mode];
    presetSel.textContent = '';
    for (const p of list) {
      const opt = document.createElement('option');
      opt.value = p.id;
      opt.textContent = p.label;
      if (p.id === selectedId) opt.selected = true;
      presetSel.appendChild(opt);
    }
  }

  function applyPreset(mode, id) {
    const list = HeterogeneousMedia.PRESETS[mode];
    const p = list.find((item) => item.id === id) || list[0];
    state.mode = mode;
    state.presetId = p.id;
    state.start = { ...p.start };
    state.goal = { ...p.goal };
    state.yb = p.yb !== undefined ? p.yb : 0;
    if (mode === 'curvature') {
      state.rLo = p.rLo;
      state.rUp = p.rUp;
    } else {
      state.vUp = p.vUp;
      state.vLo = p.vLo;
      state.omega = p.omega;
    }
    syncUI();
    solveAndDraw();
  }

  function syncUI() {
    modeSel.value = state.mode;
    const isCurv = state.mode === 'curvature';
    curPanel.hidden = !isCurv;
    spdPanel.hidden = isCurv;

    rLoEl.value = state.rLo;
    rUpEl.value = state.rUp;
    vUpEl.value = state.vUp;
    vLoEl.value = state.vLo;
    omegaEl.value = state.omega;
    ybEl.value = state.yb;

    $('r-lo-val').textContent = state.rLo.toFixed(2);
    $('r-up-val').textContent = state.rUp.toFixed(2);
    $('v-up-val').textContent = state.vUp.toFixed(2);
    $('v-lo-val').textContent = state.vLo.toFixed(2);
    $('omega-max-val').textContent = state.omega.toFixed(2);
    $('y-bound-val').textContent = state.yb.toFixed(2);

    const modeHint = $('mode-hint');
    if (isCurv) {
      modeHint.textContent = 'H\u00e9riss\u00e9 and Pepy (2013): constant speed, position-varying minimum turning radius, minimum path length.';
    } else {
      modeHint.textContent = 'Sanfelice and Frazzoli (2008): constant turn-rate limit, region-varying forward speed, minimum travel time.';
    }
  }

  function readSliders() {
    state.rLo = parseFloat(rLoEl.value);
    state.rUp = parseFloat(rUpEl.value);
    state.vUp = parseFloat(vUpEl.value);
    state.vLo = parseFloat(vLoEl.value);
    state.omega = parseFloat(omegaEl.value);
    state.yb = parseFloat(ybEl.value);
    syncUI();
  }

  function drawPolyline(pts, color, lw, dash = []) {
    if (!pts || pts.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.setLineDash(dash);
    ctx.beginPath();
    const p0 = toScreen(pts[0].x, pts[0].y);
    ctx.moveTo(p0.x, p0.y);
    for (let i = 1; i < pts.length; i++) {
      const p = toScreen(pts[i].x, pts[i].y);
      ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.restore();
  }

  function drawRegionsAndGrid() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    ctx.fillStyle = '#faf8f2';
    ctx.fillRect(0, 0, w, w);

    const by = toScreen(0, state.yb).y;
    const isCurv = state.mode === 'curvature';

    // Shade the tighter-turn region (Mode 1) or slower region (Mode 2)
    if (isCurv) {
      if (Math.abs(state.rLo - state.rUp) > 1e-4) {
        ctx.fillStyle = 'rgba(11, 83, 148, 0.09)';
        if (state.rLo < state.rUp) ctx.fillRect(0, by, w, w - by);
        else ctx.fillRect(0, 0, w, by);
      }
    } else {
      if (Math.abs(state.vUp - state.vLo) > 1e-4) {
        ctx.fillStyle = 'rgba(110, 102, 90, 0.12)';
        if (state.vLo < state.vUp) ctx.fillRect(0, by, w, w - by);
        else ctx.fillRect(0, 0, w, by);
      }
    }

    // Coordinate grid
    for (let g = -HALF; g <= HALF; g++) {
      const col = g === 0 ? '#b8b2a4' : '#e2ddd0';
      drawPolyline([{ x: g, y: -HALF }, { x: g, y: HALF }], col, 1);
      drawPolyline([{ x: -HALF, y: g }, { x: HALF, y: g }], col, 1);
    }

    // Horizontal media boundary y = yb
    ctx.save();
    ctx.strokeStyle = '#4a4a4a';
    ctx.lineWidth = 1.8;
    ctx.setLineDash([7, 5]);
    ctx.beginPath();
    ctx.moveTo(0, by);
    ctx.lineTo(w, by);
    ctx.stroke();
    ctx.restore();

    // Region corner labels
    ctx.save();
    ctx.font = '13px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillStyle = '#444444';
    if (isCurv) {
      const upTag = state.rUp < state.rLo ? 'tight turns' : (state.rUp > state.rLo ? 'wide turns' : 'uniform');
      const loTag = state.rLo < state.rUp ? 'tight turns' : (state.rLo > state.rUp ? 'wide turns' : 'uniform');
      ctx.fillText(`upper (${upTag}): r = ${state.rUp.toFixed(2)}`, 10, 20);
      ctx.fillText(`lower (${loTag}): r = ${state.rLo.toFixed(2)}`, 10, w - 10);
    } else {
      const upTag = state.vUp > state.vLo ? 'faster' : (state.vUp < state.vLo ? 'slower' : 'uniform');
      const loTag = state.vLo > state.vUp ? 'faster' : (state.vLo < state.vUp ? 'slower' : 'uniform');
      ctx.fillText(`upper (${upTag}): v = ${state.vUp.toFixed(2)}, r = ${(state.vUp / state.omega).toFixed(2)}`, 10, 20);
      ctx.fillText(`lower (${loTag}): v = ${state.vLo.toFixed(2)}, r = ${(state.vLo / state.omega).toFixed(2)}`, 10, w - 10);
    }
    ctx.restore();
  }

  function drawPose(cfg, color, label) {
    const p = toScreen(cfg.x, cfg.y);
    const k = scale();
    const len = 0.56 * k;
    const h = 0.92 * k;

    // Heading stem & circular handle
    ctx.save();
    ctx.strokeStyle = color;
    ctx.globalAlpha = 0.45;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(p.x + h * Math.cos(cfg.th), p.y - h * Math.sin(cfg.th));
    ctx.stroke();

    ctx.fillStyle = color;
    ctx.globalAlpha = 0.6;
    ctx.beginPath();
    ctx.arc(p.x + h * Math.cos(cfg.th), p.y - h * Math.sin(cfg.th), 6, 0, 2 * Math.PI);
    ctx.fill();
    ctx.restore();

    // Vehicle arrow
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.58, len * 0.42);
    ctx.lineTo(-len * 0.28, 0);
    ctx.lineTo(-len * 0.58, -len * 0.42);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    ctx.save();
    ctx.fillStyle = '#1c1c1c';
    ctx.font = '600 15px "Source Serif 4", Georgia, serif';
    // Offset label opposite the heading handle when handle points up-right
    const lx = Math.cos(cfg.th) > 0.3 && Math.sin(cfg.th) > 0.1 ? p.x - 42 : p.x + 12;
    const ly = Math.sin(cfg.th) > 0.5 ? p.y + 20 : p.y - 12;
    ctx.fillText(label, lx, ly);
    ctx.restore();
  }

  function drawMarkers(sol) {
    if (!sol) return;
    if (showMarksEl.checked) {
      // Segment transitions (control switches)
      ctx.save();
      ctx.fillStyle = '#1c1c1c';
      for (let i = 1; i < sol.segs.length; i++) {
        const prev = sol.segs[i - 1], cur = sol.segs[i];
        if (prev.letter !== cur.letter) {
          const p = toScreen(cur.x0, cur.y0);
          ctx.beginPath();
          ctx.arc(p.x, p.y, 3.6, 0, 2 * Math.PI);
          ctx.fill();
        }
      }
      ctx.restore();
    }

    // Boundary crossing markers
    ctx.save();
    for (const c of sol.crossings) {
      const p = toScreen(c.x, c.y);
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = '#a4440f';
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.arc(p.x, p.y, 5.2, 0, 2 * Math.PI);
      ctx.fill();
      ctx.stroke();
    }
    ctx.restore();
  }

  function updateReadout(res) {
    const best = res && res.best;
    const base = res && res.baseline;
    const isCurv = state.mode === 'curvature';

    $('word-out').textContent = best ? `${best.cleanWord} (${best.word})` : '--';
    if (isCurv) {
      $('cost-label').textContent = 'path length:';
      $('cost-out').textContent = best ? best.length.toFixed(3) : '--';
      $('aux-row').hidden = true;
    } else {
      $('cost-label').textContent = 'travel time:';
      $('cost-out').textContent = best ? best.time.toFixed(3) : '--';
      $('aux-row').hidden = false;
      $('aux-out').textContent = best ? best.length.toFixed(3) : '--';
    }

    if (base && best) {
      const diff = base.cost - best.cost;
      const pct = base.cost > 1e-9 ? (100 * diff / base.cost) : 0;
      const tag = isCurv ? 'uniform-region' : (base.tag === 'csc-tangent' ? 'straight-crossing' : 'same-region');
      $('base-out').textContent = `${base.cost.toFixed(3)} (${tag}${pct > 0.05 ? `; shorter by ${pct.toFixed(1)}%` : ''})`;
    } else {
      $('base-out').textContent = 'none (matches baseline)';
    }

    if (!best) {
      $('cross-out').textContent = '--';
      return;
    }

    const nc = best.crossings.length;
    let info = `${nc} crossing${nc === 1 ? '' : 's'}`;
    if (isCurv && best.meta && best.meta.isReflection) {
      const aDeg = (best.meta.alpha * 180 / Math.PI).toFixed(1);
      const sDeg = (best.meta.thetaS * 180 / Math.PI).toFixed(1);
      info = `2 crossings (reflection, line ${aDeg} deg, crossing ${sDeg} deg)`;
    } else if (!isCurv && best.meta && best.meta.orthogonalCrossing) {
      info = '1 crossing (orthogonal straight segment, 0 deg from normal)';
    } else if (!isCurv && best.meta && best.meta.isRefraction && nc === 1) {
      const g1 = best.meta.incidenceDeg.toFixed(1);
      const g2 = best.meta.refractionDeg.toFixed(1);
      const gs = best.meta.crossingFromNormalDeg.toFixed(1);
      info = `1 crossing (refraction: ${g1} deg -> ${gs} deg -> ${g2} deg from normal)`;
    } else if (nc > 0) {
      const angs = best.crossings.map((c) => `${(c.th * 180 / Math.PI).toFixed(1)} deg`).join(', ');
      info = `${nc} crossing${nc === 1 ? '' : 's'} (heading ${angs})`;
    }
    $('cross-out').textContent = info;
  }

  function render() {
    drawRegionsAndGrid();
    if (lastResult) {
      if (showBaseEl.checked && lastResult.baseline) {
        drawPolyline(lastResult.baseline.points, '#2b5d8a', 2.2, [7, 5]);
      }
      if (lastResult.best) {
        drawPolyline(lastResult.best.points, '#a4440f', 3.2);
        drawMarkers(lastResult.best);
      }
    }
    drawPose(state.start, '#0b5394', 'start');
    drawPose(state.goal, '#a4440f', 'goal');
    updateReadout(lastResult);
  }

  function solveAndDraw() {
    lastResult = HeterogeneousMedia.solve(state);
    render();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    if (w <= 0) return;
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(w * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function pointerPos(e) {
    const rect = canvas.getBoundingClientRect();
    const t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }

  function onDown(e) {
    const pt = pointerPos(e);
    const k = scale();
    for (const [kind, reach] of [['rotate', 14], ['move', 0.68 * k]]) {
      for (const which of ['start', 'goal']) {
        const c = state[which];
        const p = toScreen(c.x, c.y);
        const h = kind === 'rotate' ? 0.92 * k : 0;
        const hx = p.x + h * Math.cos(c.th);
        const hy = p.y - h * Math.sin(c.th);
        if (Math.hypot(pt.x - hx, pt.y - hy) < reach) {
          drag = { which, kind };
          e.preventDefault();
          return;
        }
      }
    }
    // Allow dragging the horizontal boundary line directly
    const by = toScreen(0, state.yb).y;
    if (Math.abs(pt.y - by) < 9) {
      drag = { which: 'boundary', kind: 'boundary' };
      e.preventDefault();
    }
  }

  function onMove(e) {
    if (!drag) return;
    e.preventDefault();
    const pt = pointerPos(e);
    const wpt = toWorld(pt.x, pt.y);
    if (drag.kind === 'boundary') {
      state.yb = Math.max(-3, Math.min(3, Math.round(wpt.y * 20) / 20));
      syncUI();
      solveAndDraw();
      return;
    }
    const c = state[drag.which];
    if (drag.kind === 'move') {
      c.x = Math.max(-HALF + 0.2, Math.min(HALF - 0.2, wpt.x));
      c.y = Math.max(-HALF + 0.2, Math.min(HALF - 0.2, wpt.y));
    } else {
      c.th = Math.atan2(wpt.y - c.y, wpt.x - c.x);
    }
    solveAndDraw();
  }

  function onUp() { drag = null; }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  modeSel.addEventListener('change', () => {
    const nextMode = modeSel.value;
    const defId = DEFAULT_PRESET[nextMode];
    populatePresets(nextMode, defId);
    applyPreset(nextMode, defId);
  });

  presetSel.addEventListener('change', () => {
    applyPreset(state.mode, presetSel.value);
  });

  [rLoEl, rUpEl, vUpEl, vLoEl, omegaEl, ybEl].forEach((el) => {
    el.addEventListener('input', () => {
      readSliders();
      solveAndDraw();
    });
  });

  [showBaseEl, showMarksEl].forEach((el) => {
    el.addEventListener('change', render);
  });

  resetBtn.addEventListener('click', () => {
    applyPreset(state.mode, state.presetId);
  });

  // Expose minimal test handle on window for headless browser verification
  window.__heteroApp = {
    getState: () => ({ ...state, start: { ...state.start }, goal: { ...state.goal } }),
    getResult: () => lastResult,
    setMode: (mode, presetId) => {
      const pid = presetId || DEFAULT_PRESET[mode];
      populatePresets(mode, pid);
      applyPreset(mode, pid);
    },
    setPreset: (presetId) => {
      presetSel.value = presetId;
      applyPreset(state.mode, presetId);
    }
  };

  populatePresets(state.mode, state.presetId);
  applyPreset(state.mode, state.presetId);
  resize();
})();
