// Visualizer for the weighted Markov-Dubins problem.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 5, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => ({ start: { x: 0, y: 0, th: 0 }, goal: { x: 0, y: 0, th: Math.PI } });
  const SLIDERS = ['rl', 'rr', 'mul', 'mur'];
  const val = (id) => parseFloat($(id).value);
  let state = init(), sol = null, plain = null, plainCost = 0;

  function stroke(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  // Points along a path, sampled segment by segment.
  function sample(p0, segs) {
    const pts = [p0];
    let p = p0;
    for (const [kind, v] of segs) {
      const n = kind === 'S' ? 1 : Math.ceil(v / 0.03);
      for (let i = 1; i <= n; i++) pts.push(WeightedDubins.advance(p, kind, v * i / n, val('rl'), val('rr')));
      p = pts[pts.length - 1];
    }
    return pts;
  }
  function arrow(cfg, color, text, dy) {
    const p = toScreen(cfg), len = 0.45 * k();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th); ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.45); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.45);
    ctx.fill(); ctx.restore();
    ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 10, p.y + dy);
  }
  const handle = (c) => ({ x: c.x + 0.9 * Math.cos(c.th), y: c.y + 0.9 * Math.sin(c.th) });
  function dot(q) { const p = toScreen(q); ctx.fillStyle = '#999999'; ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, TAU); ctx.fill(); }
  const describe = (segs) => segs.map(([kind, v]) =>
    kind + ' ' + (kind === 'S' ? v.toFixed(2) : '\\(' + (v * 180 / Math.PI).toFixed(1) + '^\\circ\\)')).join(', ');

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      stroke([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      stroke([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    if (plain) stroke(sample(state.start, plain.segs), '#666666', 1.5, [6, 5]);
    if (sol) stroke(sample(state.start, sol.segs), '#a4450f', 3);
    arrow(state.goal, '#2e6b30', 'goal', 18);
    arrow(state.start, '#0b5394', 'start', -10);
    dot(handle(state.start)); dot(handle(state.goal));
    $('word-out').textContent = sol ? sol.word : '--';
    $('segs-out').textContent = sol ? describe(sol.segs) : '--';
    $('len-out').textContent = sol ? sol.length.toFixed(3) : '--';
    $('cost-out').textContent = sol ? sol.cost.toFixed(3) : '--';
    $('plain-out').textContent = plain ? plain.word + ', cost ' + plainCost.toFixed(3) : '--';
  }

  function update() {
    const [rl, rr, mul, mur] = SLIDERS.map(val);
    SLIDERS.forEach((id) => { $(id + '-val').textContent = val(id).toFixed(2); });
    sol = WeightedDubins.solve(state.start, state.goal, rl, rr, mul, mur);
    // Path of least length, then its cost under the current penalties.
    plain = WeightedDubins.solve(state.start, state.goal, rl, rr, 0, 0);
    plainCost = plain ? plain.segs.reduce((c, [kind, v]) =>
      c + v * (kind === 'L' ? rl + mul : kind === 'R' ? rr + mur : 1), 0) : 0;
    render();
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
  SLIDERS.forEach((id) => $(id).addEventListener('input', update));
  $('reset-btn').addEventListener('click', () => {
    SLIDERS.forEach((id) => { $(id).value = $(id).defaultValue; });
    state = init(); update();
  });

  update(); resize();
})();
