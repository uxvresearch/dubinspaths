// Page interface for the tangent graph among circular obstacles.
(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const HALF = 6;

  const defaults = () => ({
    start: { x: -4.5, y: -3.5, th: 0 },
    goal: { x: 4.5, y: 3.5, th: 0 },
    obstacles: [[-1.8, -1.4, 1.3], [1, 0.8, 1.5], [2.4, -2.4, 1.2], [-2.6, 2.4, 1.2], [0, -4.4, 1], [4.4, 0.4, 0.9]]
      .map(([x, y, rad]) => ({ x, y, rad })),
  });
  let scene = defaults(), selected = null, result = null;

  const radius = () => parseFloat($('radius').value);
  const world = () => ({ obstacles: scene.obstacles, half: HALF });
  function replan() {
    result = TangentGraph.plan(scene.start, scene.goal, world(), radius());
    draw();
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
    const w = canvas.getBoundingClientRect().width;
    ctx.clearRect(0, 0, w, w);
    for (let g = -HALF; g <= HALF; g++) {
      const color = g === 0 ? cssVar('--ink-faint') : cssVar('--panel-border');
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], color, 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], color, 1);
    }
    scene.obstacles.forEach((o) => disc(o.x, o.y, o.rad, o === selected ? '#555555' : '#888888', 0.6));

    ctx.setLineDash([4, 4]); ctx.strokeStyle = cssVar('--ink-faint'); ctx.lineWidth = 1;
    [scene.start, scene.goal].forEach((cfg) => [1, -1].forEach((s) => {
      const c = TangentGraph.turnCircle(cfg, s, radius()), q = toScreen(c.x, c.y);
      ctx.beginPath(); ctx.arc(q.x, q.y, c.R * scale(), 0, 2 * Math.PI); ctx.stroke();
    }));
    ctx.setLineDash([]);

    if ($('show-graph').checked) {
      result.edges.forEach((e) => line(TangentGraph.samplePath(e.segs, 0.15), cssVar('--accent2'), 1, 0.35));
    }
    const path = result.path;
    if (path) line(TangentGraph.samplePath(path.segs, 0.04), cssVar('--accent'), 3.5);
    drawCar(scene.start, cssVar('--accent2'), 'start');
    drawCar(scene.goal, cssVar('--accent'), 'goal');

    const blocked = !TangentGraph.pointFree(scene.start, world()) || !TangentGraph.pointFree(scene.goal, world());
    $('word-out').textContent = path ? path.segs.length + ' segments' : 'none';
    $('len-out').textContent = path ? path.len.toFixed(2) + ' length units' : (blocked ? 'start or goal is inside an obstacle' : 'no path found in the graph');
    $('graph-out').textContent = result.nodes + ' nodes, ' + result.edges.length + ' edges';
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
  // Obstacle radii are raised to the turning radius when needed.
  function update() {
    const r = radius();
    $('radius-val').textContent = r.toFixed(2);
    scene.obstacles.forEach((o) => { o.rad = Math.max(o.base ?? (o.base = o.rad), r); });
    $('obs-radius').min = r;
    select(selected);
    replan();
  }
  $('radius').addEventListener('input', update);
  $('show-graph').addEventListener('change', draw);
  $('obs-radius').addEventListener('input', () => {
    if (!selected) return;
    selected.rad = selected.base = parseFloat($('obs-radius').value);
    $('obs-radius-val').textContent = selected.rad.toFixed(2);
    replan();
  });
  $('add-btn').addEventListener('click', () => {
    const o = { x: 0, y: 0, rad: Math.max(1, radius()), base: 1 };
    scene.obstacles.push(o); select(o); replan();
  });
  $('remove-btn').addEventListener('click', () => {
    scene.obstacles = scene.obstacles.filter((o) => o !== selected);
    select(null); replan();
  });
  $('reset-btn').addEventListener('click', () => {
    scene = defaults(); selected = null;
    $('radius').value = $('radius').defaultValue;
    update();
  });

  function resize() {
    const w = canvas.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr; canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (result) draw();
  }
  window.addEventListener('resize', resize);
  resize(); update();
})();
