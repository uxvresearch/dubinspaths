// Page interface for RRTX replanning with a Dubins vehicle.
(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const HALF = 6, SEED = 1;

  const defaults = () => ({
    start: { x: -4.5, y: -3.5, th: 0 },
    goal: { x: 4.5, y: 3.5, th: 0 },
    obstacles: [[-1.8, -1.4, 1.3], [1, 0.8, 1.5], [2.4, -2.4, 1.2], [-2.6, 2.4, 1.2]]
      .map(([x, y, rad]) => ({ x, y, rad })),
  });
  let scene = defaults(), selected = null, planner = null, sol = null, playing = true;
  // What has changed since the last frame.
  let rebuild = true, moved = false, dirty = true;

  const radius = () => parseFloat($('radius').value);
  const world = () => ({ obstacles: scene.obstacles, clearance: 0, half: HALF });

  function frame() {
    if (rebuild) {
      planner = RRTX.planner(scene.start, scene.goal, { r: radius(), seed: SEED, half: HALF, obstacles: scene.obstacles });
      rebuild = moved = false; dirty = true;
    }
    if (moved) { planner.setObstacles(scene.obstacles); moved = false; dirty = true; }
    if (playing && !planner.full) {
      const t0 = performance.now(), before = planner.samples;
      while (!planner.full && planner.samples - before < 20 && performance.now() - t0 < 15) planner.step(1);
      dirty = true;
    }
    if (dirty) { sol = planner.solution(); draw(); dirty = false; }
    requestAnimationFrame(frame);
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
    const w = canvas.getBoundingClientRect().width, r = radius();
    ctx.clearRect(0, 0, w, w);
    for (let g = -HALF; g <= HALF; g++) {
      const color = g === 0 ? cssVar('--ink-faint') : cssVar('--panel-border');
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], color, 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], color, 1);
    }
    scene.obstacles.forEach((o) => {
      const q = toScreen(o.x, o.y);
      ctx.beginPath(); ctx.arc(q.x, q.y, o.rad * scale(), 0, 2 * Math.PI);
      ctx.fillStyle = o === selected ? '#555555' : '#888888'; ctx.globalAlpha = 0.6; ctx.fill(); ctx.globalAlpha = 1;
    });
    let inTree = 0;
    const show = $('show-tree').checked, color = cssVar('--accent2');
    planner.nodes.forEach((n) => {
      if (!n.parent) return;
      inTree++;
      if (show) line(Obstacles.samplePath(n.parent.segs, r, 0.2), color, 1, 0.3);
    });
    if (sol) line(Obstacles.samplePath(sol.segs, r, 0.04), cssVar('--accent'), 3.5);
    drawCar(scene.start, cssVar('--accent2'), 'start');
    drawCar(scene.goal, cssVar('--accent'), 'goal');

    const blocked = !Obstacles.pointFree(scene.start, world()) || !Obstacles.pointFree(scene.goal, world());
    $('len-out').textContent = sol ? sol.cost.toFixed(2) + ' length units' : (blocked ? 'start or goal is inside an obstacle' : 'no path found yet');
    $('sample-out').textContent = planner.samples;
    $('node-out').textContent = inTree + 1;
    $('state-out').textContent = planner.full ? 'The node limit has been reached.' : '';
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
    dirty = true;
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
      moved = true;
      return;
    }
    const cfg = scene[drag.which];
    if (drag.mode === 'move') { cfg.x = clamp(w.x); cfg.y = clamp(w.y); } else cfg.th = Math.atan2(w.y - cfg.y, w.x - cfg.x);
    // The tree is rooted at the goal, so only a new goal requires a new tree.
    if (drag.which === 'goal') rebuild = true;
    else { planner.setStart(scene.start); dirty = true; }
  }
  const onUp = () => { drag = null; };

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);

  // ---------- controls ----------
  const label = () => { $('radius-val').textContent = radius().toFixed(2); };
  const setPlaying = (on) => { playing = on; $('play-btn').textContent = on ? 'Pause' : 'Play'; };
  $('play-btn').addEventListener('click', () => setPlaying(!playing));
  $('radius').addEventListener('input', () => { label(); rebuild = true; });
  $('show-tree').addEventListener('change', () => { dirty = true; });
  $('obs-radius').addEventListener('input', () => {
    if (!selected) return;
    selected.rad = parseFloat($('obs-radius').value);
    $('obs-radius-val').textContent = selected.rad.toFixed(2);
    moved = true;
  });
  $('add-btn').addEventListener('click', () => {
    const o = { x: 0, y: 0, rad: 0.8 };
    scene.obstacles.push(o); select(o); moved = true;
  });
  $('remove-btn').addEventListener('click', () => {
    scene.obstacles = scene.obstacles.filter((o) => o !== selected);
    select(null); moved = true;
  });
  $('reset-btn').addEventListener('click', () => {
    scene = defaults(); $('radius').value = $('radius').defaultValue;
    select(null); label(); setPlaying(true); rebuild = true;
  });

  function resize() {
    const w = canvas.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr; canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    dirty = true;
  }
  window.addEventListener('resize', resize);
  label(); select(null); resize(); frame();
})();
