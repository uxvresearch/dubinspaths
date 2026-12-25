// Visualizer for the terminal range and field-of-view constraints.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => ({ start: { x: -4, y: -2, th: 0 }, goal: { x: 2, y: 1 } });
  let state, sol = null, path = [], clock = 0, last = null, pending = false;

  function line(pts, color, lw) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round'; ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke();
  }

  function mark(cfg, color, text) {
    const p = toScreen(cfg), len = 0.45 * k();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-(cfg.th || 0)); ctx.fillStyle = color; ctx.beginPath();
    if (cfg.th === undefined) ctx.arc(0, 0, 7, 0, TAU);
    else { ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.45); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.45); }
    ctx.fill(); ctx.restore();
    if (text) { ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 10, p.y - 10); }
  }

  const handle = () => ({ x: state.start.x + 0.9 * Math.cos(state.start.th), y: state.start.y + 0.9 * Math.sin(state.start.th) });

  // Annular sector between the ranges dmin and dmax, from angle a0 to a1.
  function sector(c, a0, a1, color) {
    const p = toScreen(c);
    ctx.fillStyle = color; ctx.beginPath();
    ctx.arc(p.x, p.y, state.dmax * k(), -a0, -a1, true);
    ctx.arc(p.x, p.y, state.dmin * k(), -a1, -a0, false);
    ctx.fill();
  }

  function camera(q) {
    const axis = q.th + state.mount;
    sector(q, axis - state.fov / 2, axis + state.fov / 2, 'rgba(164, 69, 15, 0.22)');
  }

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    sector(state.goal, 0, TAU, 'rgba(46, 107, 48, 0.13)');
    mark(state.goal, '#2e6b30', 'point of interest');
    if (sol.length > 0) line(path, '#a4450f', 3);
    camera(sol.end);
    mark(sol.end, '#a4450f', 'end');
    if (sol.length > 0 && $('animate').checked) {
      const i = Math.min(path.length - 1, Math.floor(clock / sol.length * (path.length - 1)));
      camera(path[i]);
      mark(path[i], '#0b5394');
    }
    mark(state.start, '#0b5394', 'start');
    mark(handle(), '#7a9cc0');
    $('word-out').textContent = sol.word || 'none (start satisfies the constraints)';
    $('len-out').textContent = sol.length.toFixed(3);
  }

  function update() {
    sol = RangeFov.solve(state.start, state.goal, state.r, state);
    path = DubinsCore.samplePath(state.start, sol.path, sol.tpq, state.r, 0.05);
    clock = 0; render();
  }

  // At most one solve per animation frame while dragging.
  function request() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function frame(now) {
    if (sol.length > 0 && last !== null && $('animate').checked) {
      clock += Math.min(0.05, (now - last) / 1000) * 2;
      if (clock > sol.length + 1.5) clock = 0;
      render();
    }
    last = now; requestAnimationFrame(frame);
  }

  function readInputs(changed) {
    // Keep the minimum range below the maximum range.
    if (parseFloat($('dmin').value) > parseFloat($('dmax').value)) {
      if (changed === 'dmax') $('dmin').value = $('dmax').value;
      else $('dmax').value = $('dmin').value;
    }
    document.querySelectorAll('input[data-key]').forEach((s) => {
      const key = s.dataset.key, value = parseFloat(s.value), degrees = key === 'fov' || key === 'mount';
      state[key] = degrees ? value * Math.PI / 180 : value;
      $(s.id + '-val').textContent = degrees ? String(value) : value.toFixed(2);
    });
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  let drag = null;
  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: (t.clientX - b.left - width() / 2) / k(), y: (width() / 2 - t.clientY + b.top) / k() }; };
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) < 0.4;
  function down(e) {
    const p = at(e);
    drag = near(p, handle()) ? 'turn' : near(p, state.start) ? 'start' : near(p, state.goal) ? 'goal' : null;
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), x = Math.max(-HALF, Math.min(HALF, p.x)), y = Math.max(-HALF, Math.min(HALF, p.y));
    if (drag === 'turn') state.start.th = Math.atan2(p.y - state.start.y, p.x - state.start.x);
    else Object.assign(state[drag], { x, y });
    request();
  }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);
  document.querySelectorAll('.controls input[type=range]').forEach((c) => c.addEventListener('input', () => { readInputs(c.id); request(); }));
  $('animate').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    document.querySelectorAll('input[type=range]').forEach((s) => { s.value = s.defaultValue; });
    Object.assign(state, init()); readInputs(); update();
  });

  state = init(); readInputs(); update(); resize(); requestAnimationFrame(frame);
})();
