// Visualizer for the shortest Dubins path onto a line.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => ({ start: { x: -3, y: -3, th: 2 }, goal: { x: 0, y: 2, th: 0.3 } });
  let state = init(), sol = null;

  function stroke(pts, color, lw) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke();
  }
  function arrow(cfg, color, text) {
    const p = toScreen(cfg), len = 0.45 * k();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th); ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.45); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.45);
    ctx.fill(); ctx.restore();
    ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 10, p.y - 10);
  }
  const handle = (c) => ({ x: c.x + 0.9 * Math.cos(c.th), y: c.y + 0.9 * Math.sin(c.th) });
  function dot(q) { const p = toScreen(q); ctx.fillStyle = '#999999'; ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, TAU); ctx.fill(); }

  function render() {
    const r = parseFloat($('radius').value);
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      stroke([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      stroke([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    stroke([PathToLine.pose(state.goal, -20), PathToLine.pose(state.goal, 20)], '#2e6b30', 2);
    if (sol) {
      stroke(DubinsCore.samplePath(state.start, sol.word, sol.tpq, r, 0.05), '#a4450f', 3);
      arrow(sol.end, '#a4450f', 'arrival');
    }
    arrow(state.goal, '#2e6b30', 'line');
    arrow(state.start, '#0b5394', 'start');
    dot(handle(state.start)); dot(handle(state.goal));
    $('word-out').textContent = sol ? sol.word : '--';
    $('len-out').textContent = sol ? sol.length.toFixed(3) : '--';
  }

  function update() {
    const r = parseFloat($('radius').value);
    $('radius-val').textContent = r.toFixed(2);
    sol = PathToLine.solve(state.start, state.goal, r); render();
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
    drag = null;
    for (const which of ['start', 'goal']) {
      if (near(p, handle(state[which]))) drag = { which, turn: true };
      else if (!drag && near(p, state[which])) drag = { which, turn: false };
    }
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), c = state[drag.which];
    if (drag.turn) c.th = Math.atan2(p.y - c.y, p.x - c.x);
    else { c.x = Math.max(-HALF, Math.min(HALF, p.x)); c.y = Math.max(-HALF, Math.min(HALF, p.y)); }
    update();
  }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', update);
  $('reset-btn').addEventListener('click', () => { $('radius').value = $('radius').defaultValue; state = init(); update(); });

  update(); resize();
})();
