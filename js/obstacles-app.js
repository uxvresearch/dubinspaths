// Page interface for Dubins paths among obstacles.
(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const chart = $('chart');
  const HALF = 6;

  const defaults = () => ({
    start: { x: -4.5, y: -3.5, th: 0 },
    goal: { x: 4.5, y: 3.5, th: 0 },
    obstacles: [[-1.8, -1.4, 1.3], [1, 0.8, 1.5], [2.4, -2.4, 1.2], [-2.6, 2.4, 1.2], [0, -4.4, 1], [4.4, 0.4, 0.9]]
      .map(([x, y, rad]) => ({ x, y, rad })),
  });
  let scene = defaults(), selected = null, seed = 1, planner = null, hybrid = null, frame = 0, elapsed = 0;

  const params = () => ({
    method: $('method').value,
    r: parseFloat($('radius').value),
    eta: parseFloat($('eta').value),
    clearance: parseFloat($('clearance').value),
    iterations: parseInt($('iterations').value, 10),
  });
  const world = () => ({ obstacles: scene.obstacles, clearance: params().clearance, half: HALF });

  // ---------- planning ----------
  // Sampling planners run in short slices so that the page stays responsive.
  function replan() {
    cancelAnimationFrame(frame);
    const p = params();
    planner = null; hybrid = null; elapsed = 0;
    if (p.method === 'hybrid') {
      const t0 = performance.now();
      hybrid = Obstacles.hybridAstar(scene.start, scene.goal, world(), { r: p.r });
      elapsed = performance.now() - t0;
      draw();
      return;
    }
    planner = Obstacles.sampler(scene.start, scene.goal, world(), { method: p.method, r: p.r, eta: p.eta, seed });
    const run = () => {
      const t0 = performance.now();
      while (planner.ok && planner.iterations < p.iterations && performance.now() - t0 < 25) {
        planner.step(Math.min(5, p.iterations - planner.iterations));
      }
      elapsed += performance.now() - t0;
      draw();
      if (planner.ok && planner.iterations < p.iterations) frame = requestAnimationFrame(run);
    };
    run();
  }

  // ---------- drawing ----------
  const scale = () => canvas.getBoundingClientRect().width / (2 * HALF);
  const toScreen = (x, y) => ({ x: (x + HALF) * scale(), y: (HALF - y) * scale() });
  const cssVar = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

  function line(pts, color, width, alpha = 1) {
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.globalAlpha = alpha;
    ctx.lineJoin = 'round'; ctx.lineCap = 'round';
    ctx.beginPath();
    pts.forEach((p, i) => {
      const q = toScreen(p.x, p.y);
      if (i) ctx.lineTo(q.x, q.y); else ctx.moveTo(q.x, q.y);
    });
    ctx.stroke(); ctx.globalAlpha = 1;
  }

  function disc(x, y, rad, fill, alpha) {
    const q = toScreen(x, y);
    ctx.beginPath(); ctx.arc(q.x, q.y, rad * scale(), 0, 2 * Math.PI);
    ctx.fillStyle = fill; ctx.globalAlpha = alpha; ctx.fill(); ctx.globalAlpha = 1;
  }

  function drawCar(cfg, color, label) {
    const p = toScreen(cfg.x, cfg.y), len = 0.55 * scale();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th);
    ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.42); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.closePath(); ctx.fill(); ctx.restore();
    const h = { x: p.x + 0.95 * scale() * Math.cos(cfg.th), y: p.y - 0.95 * scale() * Math.sin(cfg.th) };
    ctx.beginPath(); ctx.arc(h.x, h.y, 6, 0, 2 * Math.PI);
    ctx.fillStyle = color; ctx.globalAlpha = 0.55; ctx.fill(); ctx.globalAlpha = 1;
    ctx.fillStyle = cssVar('--ink'); ctx.font = '600 15px serif';
    ctx.fillText(label, p.x + 10, p.y - 10);
    cfg._screen = p; cfg._handle = h;
  }

  function draw() {
    const w = canvas.getBoundingClientRect().width, p = params();
    ctx.clearRect(0, 0, w, w);
    for (let g = -HALF; g <= HALF; g++) {
      const color = g === 0 ? cssVar('--ink-faint') : cssVar('--panel-border');
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], color, 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], color, 1);
    }
    scene.obstacles.forEach((o) => {
      if (p.clearance > 0) disc(o.x, o.y, o.rad + p.clearance, '#888888', 0.18);
      disc(o.x, o.y, o.rad, o === selected ? '#555555' : '#888888', 0.6);
    });

    const nodes = planner ? planner.nodes : hybrid.nodes;
    if ($('show-tree').checked) {
      nodes.forEach((n) => {
        if (n.parent) line(Obstacles.samplePath(n.segs, p.r, 0.15), cssVar('--accent2'), 1, 0.35);
      });
    }
    const sol = planner ? planner.solution() : hybrid.solution;
    if (sol) line(Obstacles.samplePath(sol.segs, p.r, 0.04), cssVar('--accent'), 3.5);
    drawCar(scene.start, cssVar('--accent2'), 'start');
    drawCar(scene.goal, cssVar('--accent'), 'goal');

    const blocked = !Obstacles.pointFree(scene.start, world()) || !Obstacles.pointFree(scene.goal, world());
    $('word-out').textContent = sol ? sol.segs.filter((g) => g.len > 1e-6).length + ' segments' : 'none';
    $('len-out').textContent = sol ? sol.cost.toFixed(2) + ' length units' : (blocked ? 'start or goal is inside an obstacle' : 'no path found yet');
    $('seg-out').textContent = (planner ? planner.iterations + ' iterations, ' + nodes.length + ' tree nodes'
      : hybrid.expansions + ' node expansions') + ', ' + (elapsed / 1000).toFixed(2) + ' s';
    drawChart(p);
  }

  // Best path length against iteration number for the sampling planners.
  function drawChart(p) {
    const w = chart.getBoundingClientRect().width, h = 170, dpr = window.devicePixelRatio || 1;
    chart.width = w * dpr; chart.height = h * dpr;
    const c = chart.getContext('2d');
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.font = '12px serif'; c.fillStyle = '#444444';
    if (!planner) { c.fillText('The plot applies to the sampling-based planners.', 10, 20); return; }
    const found = planner.history.map((v, i) => [i + 1, v]).filter((q) => q[1] !== null);
    if (!found.length) { c.fillText('No path found yet.', 10, 20); return; }
    const hi = found[0][1], lo = found[found.length - 1][1];
    const top = hi + 0.05 * (hi - lo) + 0.2, bottom = lo - 0.05 * (hi - lo) - 0.2;
    const X = (i) => 42 + (w - 52) * i / p.iterations, Y = (v) => 10 + (h - 38) * (top - v) / (top - bottom);
    c.strokeStyle = '#888888'; c.beginPath(); c.moveTo(42, 10); c.lineTo(42, h - 28); c.lineTo(w - 10, h - 28); c.stroke();
    c.strokeStyle = cssVar('--accent'); c.lineWidth = 2; c.beginPath();
    found.forEach(([i, v], k) => (k ? c.lineTo(X(i), Y(v)) : c.moveTo(X(i), Y(v))));
    c.stroke();
    c.fillText(hi.toFixed(1), 8, Y(hi) + 4);
    if (hi - lo > 0.6) c.fillText(lo.toFixed(1), 8, Y(lo) + 4);
    c.fillText('0', 40, h - 14); c.fillText(String(p.iterations), w - 40, h - 14);
    c.fillText('iteration', w / 2 - 20, h - 8);
  }

  // ---------- dragging ----------
  let drag = null;
  function pointer(evt) {
    const rect = canvas.getBoundingClientRect(), t = evt.touches ? evt.touches[0] : evt;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  const toWorld = (pt) => ({ x: pt.x / scale() - HALF, y: HALF - pt.y / scale() });
  const obstacleAt = (w) => [...scene.obstacles].reverse().find((o) => Math.hypot(w.x - o.x, w.y - o.y) <= o.rad);

  function select(o) {
    selected = o || null;
    if (selected) $('obs-radius').value = selected.rad;
    $('obs-radius').disabled = $('remove-btn').disabled = !selected;
    $('obs-radius-val').textContent = selected ? selected.rad.toFixed(2) : 'none selected';
  }

  function onDown(evt) {
    const pt = pointer(evt), w = toWorld(pt);
    const near = (q, d) => Math.hypot(pt.x - q.x, pt.y - q.y) < d;
    for (const which of ['start', 'goal']) {
      if (near(scene[which]._handle, 12)) drag = { which, mode: 'rotate' };
      else if (near(scene[which]._screen, 0.6 * scale())) drag = { which, mode: 'move' };
      if (drag) break;
    }
    if (!drag) {
      const o = obstacleAt(w);
      select(o);
      if (o) drag = { mode: 'obstacle', o, dx: o.x - w.x, dy: o.y - w.y };
      draw();
    }
    if (drag) evt.preventDefault();
  }
  function onMove(evt) {
    if (!drag) return;
    evt.preventDefault();
    const w = toWorld(pointer(evt));
    const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    if (drag.mode === 'obstacle') {
      drag.o.x = clamp(w.x + drag.dx); drag.o.y = clamp(w.y + drag.dy);
    } else {
      const cfg = scene[drag.which];
      if (drag.mode === 'move') { cfg.x = clamp(w.x); cfg.y = clamp(w.y); } else cfg.th = Math.atan2(w.y - cfg.y, w.x - cfg.x);
    }
    replan();
  }
  const onUp = () => { drag = null; };

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);

  // ---------- controls ----------
  function labels() {
    const p = params();
    $('radius-val').textContent = p.r.toFixed(2);
    $('eta-val').textContent = p.eta.toFixed(1);
    $('clearance-val').textContent = p.clearance.toFixed(2);
    $('iterations-val').textContent = p.iterations;
    const hy = p.method === 'hybrid';
    $('eta').disabled = $('iterations').disabled = $('seed-btn').disabled = hy;
  }
  ['method', 'radius', 'eta', 'clearance', 'iterations'].forEach((id) => {
    $(id).addEventListener('input', () => { labels(); replan(); });
  });
  $('show-tree').addEventListener('change', draw);
  $('obs-radius').addEventListener('input', () => {
    if (!selected) return;
    selected.rad = parseFloat($('obs-radius').value);
    $('obs-radius-val').textContent = selected.rad.toFixed(2);
    replan();
  });
  $('add-btn').addEventListener('click', () => {
    const o = { x: 0, y: 0, rad: 0.8 };
    scene.obstacles.push(o); select(o); replan();
  });
  $('remove-btn').addEventListener('click', () => {
    scene.obstacles = scene.obstacles.filter((o) => o !== selected);
    select(null); replan();
  });
  $('seed-btn').addEventListener('click', () => { seed++; $('seed-val').textContent = seed; replan(); });
  $('reset-btn').addEventListener('click', () => {
    scene = defaults(); seed = 1; $('seed-val').textContent = seed;
    ['method', 'radius', 'eta', 'clearance', 'iterations'].forEach((id) => {
      const el = $(id);
      el.value = el.tagName === 'SELECT' ? 'rrtstar' : el.defaultValue;
    });
    select(null); labels(); replan();
  });

  function resize() {
    const w = canvas.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr; canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (planner || hybrid) draw();
  }
  window.addEventListener('resize', resize);
  labels(); select(null); resize(); replan();
})();
