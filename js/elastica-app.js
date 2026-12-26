// Interactive visualizer for Euler-Mumford elastica paths solved with
// Mirebeau's Fast-Marching method, plus a curvature profile chart.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = Elastica.HALF;
  const TAU = 2 * Math.PI;
  const ORANGE = '#a4450f', BLUE = '#0b5394';

  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const chart = $('chart'), cc = chart.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (x, y) => ({ x: width() / 2 + x * k(), y: width() / 2 - y * k() });

  const GRIDS = {
    coarse: { Nxy: 31, Nth: 30 },
    medium: { Nxy: 45, Nth: 36 },
    fine:   { Nxy: 61, Nth: 48 }
  };
  const PREVIEW_GRID = { Nxy: 29, Nth: 24 };

  const defaultPreset = Elastica.PRESETS.find((p) => p.id === 's-curve') || Elastica.PRESETS[0];
  let currentPreset = defaultPreset;
  let state = {
    start: { ...defaultPreset.start },
    goal: { ...defaultPreset.goal },
    xi: defaultPreset.xi,
    obstacles: defaultPreset.obstacles.map((r) => ({ ...r }))
  };

  let field = null;
  let minGrid = null;
  let path = null;
  let drag = null;
  let refineTimer = null;

  // Populate preset selector in alphabetical order.
  const presetSel = $('preset');
  Elastica.PRESETS.forEach((p) => {
    const opt = document.createElement('option');
    opt.value = p.id;
    opt.textContent = p.name;
    if (p.id === defaultPreset.id) opt.selected = true;
    presetSel.appendChild(opt);
  });

  function selectedGrid() {
    return GRIDS[$('grid-res').value] || GRIDS.medium;
  }

  function solvePDE(usePreview) {
    const g = usePreview ? PREVIEW_GRID : selectedGrid();
    field = Elastica.solveField({
      start: state.start,
      xi: state.xi,
      Nxy: g.Nxy,
      Nth: g.Nth,
      half: HALF,
      obstacles: state.obstacles,
      eps: 0.1,
      K: 5,
      order: 2
    });
    minGrid = Elastica.minValueGrid(field);
    path = Elastica.extractPath(field, state.goal);
  }

  function updateGoalOnly() {
    if (!field) {
      solvePDE(false);
    } else {
      path = Elastica.extractPath(field, state.goal);
    }
    render();
  }

  function drawLine(pts, color, lw, dashed) {
    if (pts.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.setLineDash(dashed ? [6, 5] : []);
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const p = toScreen(pts[i].x, pts[i].y);
      if (i === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawLevelSets() {
    if (!$('show-field').checked || !field || !minGrid) return;
    const { Nxy, xmin, ymin, hx } = field;
    const { values, maxFinite } = minGrid;
    if (!(maxFinite > 0)) return;

    // Choose a clean contour spacing based on the field scale.
    const rawStep = maxFinite / 10;
    const mag = Math.pow(10, Math.floor(Math.log10(rawStep)));
    const norm = rawStep / mag;
    const step = (norm < 1.5 ? 1 : norm < 3.5 ? 2 : norm < 7.5 ? 5 : 10) * mag;

    // Smooth offscreen heatmap of min_theta U(x, y, theta) with zero cell-seam artifacts.
    const off = document.createElement('canvas');
    off.width = Nxy;
    off.height = Nxy;
    const octx = off.getContext('2d');
    const img = octx.createImageData(Nxy, Nxy);
    const data = img.data;
    const denom = maxFinite * 0.85;
    for (let iy = 0; iy < Nxy; iy++) {
      const row = Nxy - 1 - iy; // flip y for screen coordinates
      for (let ix = 0; ix < Nxy; ix++) {
        const v = values[iy * Nxy + ix];
        const p = (row * Nxy + ix) * 4;
        if (!Number.isFinite(v)) {
          data[p + 3] = 0;
          continue;
        }
        const t = Math.min(1, v / denom);
        data[p] = 11;
        data[p + 1] = 83;
        data[p + 2] = 148;
        data[p + 3] = Math.round((0.02 + 0.16 * t) * 255);
      }
    }
    octx.putImageData(img, 0, 0);
    const tl = toScreen(xmin, ymin + (Nxy - 1) * hx);
    const br = toScreen(xmin + (Nxy - 1) * hx, ymin);
    ctx.save();
    ctx.imageSmoothingEnabled = true;
    ctx.drawImage(off, tl.x, tl.y, br.x - tl.x, br.y - tl.y);
    ctx.restore();

    // Marching-squares iso-contours of min_theta U(x, y, theta).
    ctx.strokeStyle = 'rgba(11, 83, 148, 0.32)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    const maxLevel = Math.min(maxFinite, step * 18);
    for (let level = step; level < maxLevel; level += step) {
      for (let iy = 0; iy < Nxy - 1; iy++) {
        const y0 = ymin + iy * hx, y1 = y0 + hx;
        for (let ix = 0; ix < Nxy - 1; ix++) {
          const v00 = values[iy * Nxy + ix];
          const v10 = values[iy * Nxy + ix + 1];
          const v01 = values[(iy + 1) * Nxy + ix];
          const v11 = values[(iy + 1) * Nxy + ix + 1];
          if (!Number.isFinite(v00) || !Number.isFinite(v10) ||
              !Number.isFinite(v01) || !Number.isFinite(v11)) continue;
          const b0 = v00 >= level ? 1 : 0;
          const b1 = v10 >= level ? 2 : 0;
          const b2 = v11 >= level ? 4 : 0;
          const b3 = v01 >= level ? 8 : 0;
          const code = b0 | b1 | b2 | b3;
          if (code === 0 || code === 15) continue;

          const x0 = xmin + ix * hx, x1 = x0 + hx;
          const pts = [];
          const interp = (va, vb, xa, ya, xb, yb) => {
            const frac = (level - va) / (vb - va);
            return toScreen(xa + frac * (xb - xa), ya + frac * (yb - ya));
          };
          if ((b0 > 0) !== (b1 > 0)) pts.push(interp(v00, v10, x0, y0, x1, y0));
          if ((b1 > 0) !== (b2 > 0)) pts.push(interp(v10, v11, x1, y0, x1, y1));
          if ((b2 > 0) !== (b3 > 0)) pts.push(interp(v11, v01, x1, y1, x0, y1));
          if ((b3 > 0) !== (b0 > 0)) pts.push(interp(v01, v00, x0, y1, x0, y0));
          if (pts.length >= 2) {
            ctx.moveTo(pts[0].x, pts[0].y);
            ctx.lineTo(pts[1].x, pts[1].y);
          }
          if (pts.length === 4) {
            ctx.moveTo(pts[2].x, pts[2].y);
            ctx.lineTo(pts[3].x, pts[3].y);
          }
        }
      }
    }
    ctx.stroke();
  }

  function drawGrid() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    drawLevelSets();
    for (let g = -HALF; g <= HALF; g++) {
      drawLine([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? 'rgba(180,175,165,0.5)' : '#888888', 1, false);
      drawLine([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? 'rgba(180,175,165,0.5)' : '#888888', 1, false);
    }
  }

  function drawObstacles() {
    for (const r of state.obstacles) {
      const p0 = toScreen(r.x0, r.y1);
      const p1 = toScreen(r.x1, r.y0);
      ctx.fillStyle = '#d8d3c8';
      ctx.strokeStyle = '#6b665c';
      ctx.lineWidth = 1.5;
      ctx.fillRect(p0.x, p0.y, p1.x - p0.x, p1.y - p0.y);
      ctx.strokeRect(p0.x, p0.y, p1.x - p0.x, p1.y - p0.y);
    }
  }

  function drawPose(cfg, color, label) {
    const p = toScreen(cfg.x, cfg.y), len = 0.6 * k(), h = 0.95 * k();
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.6, len * 0.42);
    ctx.lineTo(-len * 0.3, 0);
    ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    ctx.fillStyle = color;
    ctx.globalAlpha = 0.55;
    ctx.beginPath();
    ctx.arc(p.x + h * Math.cos(cfg.th), p.y - h * Math.sin(cfg.th), 6, 0, TAU);
    ctx.fill();
    ctx.globalAlpha = 1;

    ctx.fillStyle = '#1c1c1c';
    ctx.font = '600 15px serif';
    ctx.fillText(label, p.x + 10, p.y - 10);
  }

  function plotCurvature() {
    const w = chart.clientWidth, h = chart.clientHeight, dpr = window.devicePixelRatio || 1;
    if (w <= 0 || h <= 0) return;
    chart.width = w * dpr;
    chart.height = h * dpr;
    cc.setTransform(dpr, 0, 0, dpr, 0, 0);
    cc.clearRect(0, 0, w, h);

    const kRef = 1 / state.xi;
    const peak = path && path.reachable ? path.maxKappa : kRef;
    const lim = Math.max(1.5 * kRef, peak * 1.18);
    const S = path && path.reachable && path.length > 1e-6 ? path.length : 1;

    const x = (s) => 52 + (w - 64) * (s / S);
    const y = (kv) => h / 2 - 2 - (h / 2 - 22) * Math.max(-lim, Math.min(lim, kv)) / lim;

    cc.font = '12px serif';
    cc.fillStyle = '#1c1c1c';
    cc.lineWidth = 1;
    [[0, '0'], [kRef, '+' + kRef.toFixed(2)], [-kRef, (-kRef).toFixed(2)]].forEach(([kv, label]) => {
      cc.strokeStyle = kv ? '#888888' : '#cccccc';
      cc.setLineDash(kv ? [3, 3] : []);
      cc.beginPath();
      cc.moveTo(x(0), y(kv));
      cc.lineTo(x(S), y(kv));
      cc.stroke();
      cc.fillText(label, 6, y(kv) + 4);
    });
    cc.setLineDash([]);

    if (path && path.reachable && path.points.length > 1) {
      cc.strokeStyle = ORANGE;
      cc.lineWidth = 2.4;
      cc.beginPath();
      path.points.forEach((p, i) => {
        if (i === 0) cc.moveTo(x(p.s), y(p.k));
        else cc.lineTo(x(p.s), y(p.k));
      });
      cc.stroke();
    }

    cc.fillStyle = '#1c1c1c';
    cc.fillText('curvature (left +, right -)', 6, 13);
    cc.fillText('arc length (0 to ' + (path && path.reachable ? path.length.toFixed(2) : '--') + ')', Math.max(52, w - 160), h - 5);
  }

  function render() {
    drawGrid();
    drawObstacles();
    if (path && path.reachable) {
      drawLine(path.points, ORANGE, 3, false);
    }
    drawPose(state.start, BLUE, 'start');
    drawPose(state.goal, ORANGE, 'goal');

    $('xi-val').textContent = state.xi.toFixed(2);
    if (path && path.reachable) {
      $('cost-out').textContent = path.cost.toFixed(3);
      $('len-out').textContent = path.length.toFixed(3);
      $('bend-out').textContent = path.bending.toFixed(3);
      $('kmax-out').textContent = path.maxKappa.toFixed(3);
      $('pde-out').textContent = path.pdeValue.toFixed(3);
    } else {
      $('cost-out').textContent = 'blocked';
      $('len-out').textContent = '--';
      $('bend-out').textContent = '--';
      $('kmax-out').textContent = '--';
      $('pde-out').textContent = '--';
    }
    if (field) {
      $('grid-out').textContent = `${field.Nxy} x ${field.Nxy} x ${field.Nth} (${Math.round(field.solveTimeMs)} ms)`;
    }
    plotCurvature();
  }

  function scheduleRefine() {
    if (refineTimer) clearTimeout(refineTimer);
    refineTimer = setTimeout(() => {
      refineTimer = null;
      solvePDE(false);
      render();
    }, 90);
  }

  function fullUpdate(usePreview) {
    solvePDE(usePreview);
    render();
    if (usePreview) scheduleRefine();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function clampCoord(v) {
    return Math.max(-HALF + 0.15, Math.min(HALF - 0.15, v));
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }

  function down(e) {
    const pt = pointer(e);
    for (const [mode, reach] of [['rotate', 13], ['move', 0.72 * k()]]) {
      for (const which of ['goal', 'start']) {
        const c = state[which], p = toScreen(c.x, c.y), h = mode === 'rotate' ? 0.95 * k() : 0;
        if (Math.hypot(pt.x - p.x - h * Math.cos(c.th), pt.y - p.y + h * Math.sin(c.th)) < reach) {
          drag = { which, mode };
          e.preventDefault();
          return;
        }
      }
    }
  }

  let pending = false;
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const pt = pointer(e), c = state[drag.which];
    const x = (pt.x - width() / 2) / k(), y = (width() / 2 - pt.y) / k();
    if (drag.mode === 'move') {
      c.x = clampCoord(x);
      c.y = clampCoord(y);
    } else {
      c.th = Math.atan2(y - c.y, x - c.x);
    }
    if (!pending) {
      pending = true;
      requestAnimationFrame(() => {
        pending = false;
        if (drag && drag.which === 'goal') {
          updateGoalOnly();
        } else {
          fullUpdate(true);
        }
      });
    }
  }

  function up() {
    if (!drag) return;
    const wasStart = drag.which === 'start';
    drag = null;
    if (wasStart) {
      if (refineTimer) { clearTimeout(refineTimer); refineTimer = null; }
      fullUpdate(false);
    }
  }

  function applyPreset(preset) {
    currentPreset = preset;
    state = {
      start: { ...preset.start },
      goal: { ...preset.goal },
      xi: preset.xi,
      obstacles: preset.obstacles.map((r) => ({ ...r }))
    };
    $('xi').value = String(preset.xi);
    fullUpdate(false);
  }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);

  $('xi').addEventListener('input', () => {
    state.xi = parseFloat($('xi').value);
    fullUpdate(true);
  });
  $('xi').addEventListener('change', () => {
    state.xi = parseFloat($('xi').value);
    if (refineTimer) { clearTimeout(refineTimer); refineTimer = null; }
    fullUpdate(false);
  });
  $('grid-res').addEventListener('change', () => fullUpdate(false));
  $('show-field').addEventListener('change', render);
  presetSel.addEventListener('change', () => {
    const found = Elastica.PRESETS.find((p) => p.id === presetSel.value);
    if (found) applyPreset(found);
  });
  $('reset-btn').addEventListener('click', () => applyPreset(currentPreset));

  // Expose lightweight hooks for automated browser verification.
  window.ElasticaApp = {
    getState: () => state,
    getPath: () => path,
    getField: () => field,
    applyPresetById: (id) => {
      const found = Elastica.PRESETS.find((p) => p.id === id);
      if (found) {
        presetSel.value = id;
        applyPreset(found);
      }
    }
  };

  solvePDE(false);
  resize();
})();
