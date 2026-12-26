// Interactive visualizer for curves of minimax curvature
// (Kaya, Noakes, and Schrader, SIAM J. Control Optim., arXiv:2404.12574).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');

  const PRESETS = {
    'ex1-short': {
      start: { x: 0, y: 0, th: 0 },
      goal: { x: 1, y: 0, th: 0 },
      tf: 1.5,
      view: { cx: 0.5, cy: 0.0, half: 1.3 },
    },
    'ex1-mid': {
      start: { x: 0, y: 0, th: 0 },
      goal: { x: 1, y: 0, th: 0 },
      tf: 3.0,
      view: { cx: 0.5, cy: 0.0, half: 1.6 },
    },
    'ex1-loop': {
      start: { x: 0, y: 0, th: 0 },
      goal: { x: 1, y: 0, th: 0 },
      tf: 5.0,
      view: { cx: 0.5, cy: 0.5, half: 1.8 },
    },
    'ex2-60': {
      start: { x: -0.5, y: -Math.sqrt(3) / 2, th: -Math.PI / 6 },
      goal: { x: 0.5, y: -Math.sqrt(3) / 2, th: Math.PI / 6 },
      tf: Math.PI / 3 + TAU,
      view: { cx: 0.0, cy: -0.6, half: 2.6 },
    },
    'ex2-120': {
      start: { x: -Math.sqrt(3) / 2, y: -0.5, th: -Math.PI / 3 },
      goal: { x: Math.sqrt(3) / 2, y: -0.5, th: Math.PI / 3 },
      tf: (2 * Math.PI) / 3 + TAU,
      view: { cx: 0.0, cy: -0.4, half: 2.8 },
    },
    'ex2-300': {
      start: { x: -0.5, y: Math.sqrt(3) / 2, th: -(5 * Math.PI) / 6 },
      goal: { x: 0.5, y: Math.sqrt(3) / 2, th: (5 * Math.PI) / 6 },
      tf: (5 * Math.PI) / 3 + TAU,
      view: { cx: 0.0, cy: -0.5, half: 3.4 },
    },
    'ex3-08': {
      start: { x: 0, y: 0, th: -Math.PI / 3 },
      goal: { x: 0.4, y: 0.4, th: -Math.PI / 6 },
      tf: 0.8,
      view: { cx: 0.2, cy: 0.15, half: 0.9 },
    },
    'ex3-13': {
      start: { x: 0, y: 0, th: -Math.PI / 3 },
      goal: { x: 0.4, y: 0.4, th: -Math.PI / 6 },
      tf: 1.3,
      view: { cx: 0.2, cy: 0.15, half: 0.9 },
    },
    'ex3-20': {
      start: { x: 0, y: 0, th: -Math.PI / 3 },
      goal: { x: 0.4, y: 0.4, th: -Math.PI / 6 },
      tf: 2.0,
      view: { cx: 0.2, cy: 0.15, half: 1.1 },
    },
    'ex3-25': {
      start: { x: 0, y: 0, th: -Math.PI / 3 },
      goal: { x: 0.4, y: 0.4, th: -Math.PI / 6 },
      tf: 2.5,
      view: { cx: 0.2, cy: 0.15, half: 1.2 },
    },
  };

  let start = { ...PRESETS['ex3-13'].start };
  let goal = { ...PRESETS['ex3-13'].goal };
  let view = { ...PRESETS['ex3-13'].view };
  let tf = PRESETS['ex3-13'].tf;
  let candidates = [];
  let selectedIdx = 0;
  let dubinsRef = null;
  let drag = null;

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * view.half);
  const toScreen = (p) => ({
    x: width() * 0.5 + (p.x - view.cx) * scale(),
    y: width() * 0.5 - (p.y - view.cy) * scale(),
  });
  const handleLen = () => 0.14 * view.half;
  const handleOf = (pose) => ({
    x: pose.x + handleLen() * Math.cos(pose.th),
    y: pose.y + handleLen() * Math.sin(pose.th),
  });

  function drawPolyline(pts, color, lw, dash) {
    if (!pts.length) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const p = toScreen(pts[i]);
      if (i) ctx.lineTo(p.x, p.y);
      else ctx.moveTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawGrid() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    const step = view.half > 2.2 ? 1.0 : (view.half > 1.1 ? 0.5 : 0.25);
    const xMin = Math.floor((view.cx - view.half) / step) * step;
    const xMax = Math.ceil((view.cx + view.half) / step) * step;
    const yMin = Math.floor((view.cy - view.half) / step) * step;
    const yMax = Math.ceil((view.cy + view.half) / step) * step;

    for (let gx = xMin; gx <= xMax + 1e-9; gx += step) {
      const isAxis = Math.abs(gx) < 1e-9;
      drawPolyline([{ x: gx, y: yMin }, { x: gx, y: yMax }], isAxis ? '#a8a296' : '#e2ddd2', 1);
    }
    for (let gy = yMin; gy <= yMax + 1e-9; gy += step) {
      const isAxis = Math.abs(gy) < 1e-9;
      drawPolyline([{ x: xMin, y: gy }, { x: xMax, y: gy }], isAxis ? '#a8a296' : '#e2ddd2', 1);
    }
  }

  function drawPose(pose, color, label) {
    const p = toScreen(pose);
    const h = toScreen(handleOf(pose));
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(h.x, h.y);
    ctx.stroke();

    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(p.x, p.y, 6.5, 0, TAU);
    ctx.fill();

    ctx.beginPath();
    ctx.arc(h.x, h.y, 4.2, 0, TAU);
    ctx.fill();

    ctx.font = '600 14px serif';
    ctx.fillText(label, p.x + 9, p.y - 9);
  }

  function formatTypeLabel(cand) {
    if (cand.family === 'SOS') return cand.word + ' (OS loop)';
    if (cand.family === 'COC') return cand.word + ' (CO loop)';
    return cand.word;
  }

  function render() {
    drawGrid();

    const showCritical = $('show-critical').checked;
    const showDubins = $('show-dubins').checked;
    const step = Math.max(0.004, view.half * 0.012);

    if (showCritical) {
      const critColors = ['#0b5394', '#2e6b30', '#741b47', '#6b6b6b', '#8e6b23'];
      candidates.forEach((cand, idx) => {
        if (idx === selectedIdx) return;
        const pts = MinimaxCurvature.sampleCurve(start, cand.curvature, cand.segments, step);
        drawPolyline(pts, critColors[idx % critColors.length], 1.8, [5, 5]);
      });
    }

    if (showDubins && dubinsRef) {
      const dPts = MinimaxCurvature.sampleCurve(start, dubinsRef.curvature, dubinsRef.segments, step);
      drawPolyline(dPts, '#555555', 2.0, [8, 4]);
    }

    const active = candidates[selectedIdx] || null;
    if (active) {
      const pts = MinimaxCurvature.sampleCurve(start, active.curvature, active.segments, step);
      drawPolyline(pts, '#a4450f', 3.4);

      // Mark switching points between segments
      let cur = { ...start };
      for (let i = 0; i < active.segments.length - 1; i++) {
        cur = MinimaxCurvature.integrateSegments(cur, active.curvature, [active.segments[i]]);
        const sp = toScreen(cur);
        ctx.fillStyle = '#faf8f2';
        ctx.strokeStyle = '#a4450f';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, 4.5, 0, TAU);
        ctx.fill();
        ctx.stroke();
      }
    }

    drawPose(start, '#0b5394', 'start');
    drawPose(goal, '#741b47', 'goal');
  }

  function rebuildCandidateList() {
    const list = $('cand-list');
    list.innerHTML = '';
    candidates.slice(0, 10).forEach((cand, idx) => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'btn ' + (idx === selectedIdx ? '' : 'secondary');
      btn.style.cssText = 'display:flex;justify-content:space-between;width:100%;margin-bottom:4px;padding:5px 8px;font-size:0.84rem;text-align:left;';
      const tag = idx === 0 ? ' (min)' : '';
      btn.innerHTML = `<span>${formatTypeLabel(cand)}${tag}</span><span class="mono">a = ${cand.curvature.toFixed(4)}</span>`;
      btn.addEventListener('click', () => {
        selectedIdx = idx;
        updateReadouts();
        rebuildCandidateList();
        render();
      });
      list.appendChild(btn);
    });
  }

  function updateReadouts() {
    const dist = Math.hypot(goal.x - start.x, goal.y - start.y);
    $('tf-val').textContent = tf.toFixed(3);
    const active = candidates[selectedIdx] || null;
    if (!active) {
      $('curv-out').textContent = 'no feasible curve';
      $('rad-out').textContent = '\u2013';
      $('word-out').textContent = '\u2013';
      $('seg-out').textContent = '\u2013';
      $('dubins-out').textContent = '\u2013';
      return;
    }
    $('curv-out').textContent = active.curvature.toFixed(6);
    $('rad-out').textContent = active.radius.toFixed(6);
    $('word-out').textContent = formatTypeLabel(active);
    $('seg-out').textContent = active.segments.map((s) => `${s.kind}: ${s.length.toFixed(4)}`).join(', ');
    if (dubinsRef) {
      const diff = tf - dubinsRef.length;
      const note = diff > 1e-4 ? ' (shorter than \\(t_f\\))' : ' (matches \\(t_f\\))';
      $('dubins-out').textContent = `${dubinsRef.length.toFixed(4)} (${dubinsRef.word})${note}`;
    } else {
      $('dubins-out').textContent = '\u2013';
    }
    $('dist-out').textContent = dist.toFixed(4);
  }

  function syncSliderRange() {
    const dist = Math.hypot(goal.x - start.x, goal.y - start.y);
    const minTf = Math.max(0.05, dist + 0.04);
    const maxTf = Math.max(minTf + 6.0, Math.ceil(tf + 2.0));
    const slider = $('tf-slider');
    slider.min = minTf.toFixed(3);
    slider.max = maxTf.toFixed(3);
    if (tf < minTf) tf = minTf;
    slider.value = tf.toFixed(4);
  }

  function solveAndRender() {
    syncSliderRange();
    const gridN = drag ? 700 : 1800;
    candidates = MinimaxCurvature.solve(start, goal, tf, gridN);
    selectedIdx = 0;
    dubinsRef = candidates.length
      ? MinimaxCurvature.shortestDubins(start, goal, candidates[0].radius)
      : null;
    updateReadouts();
    rebuildCandidateList();
    render();
  }

  function loadPreset(key) {
    const p = PRESETS[key];
    start = { ...p.start };
    goal = { ...p.goal };
    view = { ...p.view };
    tf = p.tf;
    solveAndRender();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function pointerWorld(e) {
    const rect = canvas.getBoundingClientRect();
    const pt = e.touches ? e.touches[0] : e;
    return {
      x: view.cx + (pt.clientX - rect.left - width() * 0.5) / scale(),
      y: view.cy + (width() * 0.5 - (pt.clientY - rect.top)) / scale(),
    };
  }

  function near(a, b, px) {
    return Math.hypot(a.x - b.x, a.y - b.y) * scale() < px;
  }

  let pending = false;
  function scheduleSolve() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; solveAndRender(); });
  }

  function onDown(e) {
    const q = pointerWorld(e);
    if (near(q, handleOf(start), 16)) drag = 'start-th';
    else if (near(q, start, 18)) drag = 'start-pos';
    else if (near(q, handleOf(goal), 16)) drag = 'goal-th';
    else if (near(q, goal, 18)) drag = 'goal-pos';
    if (drag) e.preventDefault();
  }

  function onMove(e) {
    if (!drag) return;
    e.preventDefault();
    const q = pointerWorld(e);
    const clampX = (v) => Math.max(view.cx - view.half * 0.92, Math.min(view.cx + view.half * 0.92, v));
    const clampY = (v) => Math.max(view.cy - view.half * 0.92, Math.min(view.cy + view.half * 0.92, v));
    if (drag === 'start-pos') { start.x = clampX(q.x); start.y = clampY(q.y); }
    else if (drag === 'start-th') { start.th = MinimaxCurvature.mod2pi(Math.atan2(q.y - start.y, q.x - start.x)); }
    else if (drag === 'goal-pos') { goal.x = clampX(q.x); goal.y = clampY(q.y); }
    else if (drag === 'goal-th') { goal.th = MinimaxCurvature.mod2pi(Math.atan2(q.y - goal.y, q.x - goal.x)); }
    scheduleSolve();
  }

  function onUp() {
    if (!drag) return;
    drag = null;
    solveAndRender();
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  $('preset').addEventListener('change', () => loadPreset($('preset').value));
  $('tf-slider').addEventListener('input', () => {
    tf = parseFloat($('tf-slider').value);
    scheduleSolve();
  });
  $('show-critical').addEventListener('change', render);
  $('show-dubins').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => loadPreset($('preset').value));

  resize();
  loadPreset($('preset').value);
})();
