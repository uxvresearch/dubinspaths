// Visualizer for the path of prescribed length.

(function () {
  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const strip = $('strip'), sctx = strip.getContext('2d');
  const pose = (x, y, th) => ({ x, y, th });
  const PRESETS = {
    ahead: [pose(-0.75, 0, 0), pose(0.75, 0, 0)],
    offset: [pose(-1, -0.4, 0.3), pose(1, 0.4, 0.3)],
    corner: [pose(-1, 1, 0), pose(1, -1, 0)],
    far: [pose(-3, -2, 1.2), pose(3, 1, -0.4)],
    loop: [pose(0, -1, 0), pose(0, -1, 0)],
  };
  const REASONS = {
    ccc: 'The shortest path consists of three turns.',
    turn: 'A turn of the shortest path is at least half a circle.',
    straight: 'The straight segment is at least \\(4r\\) long.',
    circles: 'A pair of turning circles has centers at least \\(4r\\) apart.',
    order: 'The limits of the missing interval overlap.',
  };
  let state, info, segs, short, half = 6, drag = null, excess = 3;

  const radius = () => parseFloat($('radius').value);
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * half);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  // range of L - lm covered by the slider and the bar
  const span = () => {
    const l2 = info.intervals.length > 1 ? info.intervals[1][0] - info.lm : 0;
    return Math.max(4 * Math.PI * radius(), l2 + TAU * radius());
  };

  function sample(start, list) {
    const out = [start];
    let p = start;
    for (const [kind, length, rho] of list) {
      const n = Math.max(1, Math.ceil(length / 0.05));
      for (let i = 1; i <= n; i++) out.push(CoopTiming.advance(p, [kind, length * i / n, rho]));
      p = out[out.length - 1];
    }
    return out;
  }

  function stroke(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  function arrow(cfg, color, text, below) {
    const p = toScreen(cfg), len = 0.075 * width();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th); ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.45); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.45);
    ctx.fill(); ctx.restore();
    ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 8, p.y + (below ? 20 : -10));
  }
  const handle = (c) => ({ x: c.x + 0.15 * half * Math.cos(c.th), y: c.y + 0.15 * half * Math.sin(c.th) });
  function dot(q) { const p = toScreen(q); ctx.fillStyle = '#999999'; ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, TAU); ctx.fill(); }

  function drawStrip() {
    const w = strip.getBoundingClientRect().width, h = 56, s = span();
    const x = (L) => 8 + (w - 16) * Math.min(1, Math.max(0, (L - info.lm) / s));
    sctx.clearRect(0, 0, w, h);
    sctx.fillStyle = '#e0b4b4'; sctx.fillRect(8, 14, w - 16, 18);
    sctx.fillStyle = '#2e6b30';
    for (const [lo, hi] of info.intervals) sctx.fillRect(x(lo), 14, Math.max(3, x(Math.min(hi, info.lm + s)) - x(lo)), 18);
    sctx.fillStyle = '#1c1c1c';
    sctx.fillRect(x(info.lm + excess) - 1, 8, 3, 30);
    sctx.font = '13px serif';
    const ticks = info.intervals.flat().filter(Number.isFinite);
    let last = -Infinity, row = 0;
    for (const L of [...new Set(ticks)]) {
      row = x(L) - last < 44 ? 1 - row : 0;
      last = x(L);
      sctx.fillText(L.toFixed(2), Math.min(w - 32, Math.max(0, x(L) - 14)), row ? 56 - 1 : 45);
    }
  }

  function render() {
    ctx.clearRect(0, 0, width(), width());
    const n = Math.ceil(half);
    for (let g = -n; g <= n; g++) {
      stroke([{ x: g, y: -n }, { x: g, y: n }], g ? '#dddddd' : '#888888', 1);
      stroke([{ x: -n, y: g }, { x: n, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    stroke(short, '#555555', 1.5, [6, 5]);
    if (segs) stroke(sample(state.start, segs), '#a4450f', 3);
    arrow(state.goal, '#2e6b30', 'goal', true);
    arrow(state.start, '#0b5394', 'start');
    dot(handle(state.start)); dot(handle(state.goal));
    drawStrip();
  }

  function update() {
    const r = radius();
    info = PrescribedLength.attainable(state.start, state.goal, r);
    excess = parseFloat($('length').value) / 1000 * span();
    const L = info.lm + excess;
    short = sample(state.start, PrescribedLength.shortest(state.start, state.goal, r).segs);
    segs = PrescribedLength.path(state.start, state.goal, r, L);
    if (!drag) {
      const pts = segs ? sample(state.start, segs).concat(short) : short;
      half = Math.max(4, 1.1 * Math.max(...pts.map((p) => Math.max(Math.abs(p.x), Math.abs(p.y)))));
    }
    $('radius-val').textContent = r.toFixed(2);
    $('length-val').textContent = L.toFixed(3);
    $('lm-out').textContent = info.lm.toFixed(3);
    $('set-out').textContent = '\\(' + info.intervals.map(([lo, hi]) => (lo === hi ? '\\{' + lo.toFixed(3) + '\\}'
      : '[' + lo.toFixed(3) + ', ' + (Number.isFinite(hi) ? hi.toFixed(3) + ']' : '\\infty)'))).join(' \\cup ') + '\\)';
    $('why-out').textContent = REASONS[info.reason] || 'An interval of lengths is missing.';
    $('path-out').textContent = segs ? 'path of length ' + L.toFixed(3)
      : PrescribedLength.isAttainable(info, L) ? 'the construction failed for this length' : 'no path has this length';
    render();
  }

  // set the slider so that the length is nearest to lm + e
  function setExcess(e) {
    $('length').value = Math.round(1000 * Math.min(1, Math.max(0, e / span())));
    update();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width(), sw = strip.getBoundingClientRect().width;
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    strip.width = sw * dpr; strip.height = 56 * dpr; sctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  const at = (e) => {
    const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: (t.clientX - b.left - width() / 2) / k(), y: (width() / 2 - t.clientY + b.top) / k() };
  };
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) < 0.07 * half;
  function down(e) {
    const p = at(e);
    drag = null;
    for (const which of ['goal', 'start']) {
      if (near(p, handle(state[which]))) { drag = { which, turn: true }; break; }
      if (near(p, state[which])) { drag = { which, turn: false }; break; }
    }
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), c = state[drag.which];
    if (drag.turn) c.th = Math.atan2(p.y - c.y, p.x - c.x);
    else { c.x = Math.max(-half, Math.min(half, p.x)); c.y = Math.max(-half, Math.min(half, p.y)); }
    update();
  }
  function up() { if (drag) { drag = null; update(); } }

  function load(name) {
    const [a, b] = PRESETS[name];
    state = { start: { ...a }, goal: { ...b } };
    $('length').value = $('length').defaultValue;
    update();
  }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  strip.addEventListener('click', (e) => {
    const b = strip.getBoundingClientRect();
    setExcess((e.clientX - b.left - 8) / (b.width - 16) * span());
  });
  $('radius').addEventListener('input', update);
  $('length').addEventListener('input', update);
  $('preset').addEventListener('change', () => load($('preset').value));
  $('reset-btn').addEventListener('click', () => { $('radius').value = $('radius').defaultValue; load($('preset').value); });

  load($('preset').value);
  resize();
})();
