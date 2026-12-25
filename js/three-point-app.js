// Visualizer for the shortest Dubins path through three points.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const COLORS = ['#0b5394', '#38761d', '#741b47', '#7f6000', '#134f5c', '#674ea7', '#783f04', '#555555'];
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const chart = $('chart'), cc = chart.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const deg = (a) => '\\(' + (a * 180 / Math.PI).toFixed(1) + '^\\circ\\)';

  function line(pts, color, lw, alpha) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.globalAlpha = alpha; ctx.lineCap = 'round';
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.globalAlpha = 1;
  }

  function grid() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1, 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1, 1);
    }
  }

  function label(p, text, color) {
    ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 10, p.y - 10);
  }

  function car(cfg, color, text) {
    const p = toScreen(cfg), len = 0.6 * k(), h = 0.95 * k();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th);
    ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.42); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.fill(); ctx.restore();
    ctx.fillStyle = color; ctx.globalAlpha = 0.55; ctx.beginPath();
    ctx.arc(p.x + h * Math.cos(cfg.th), p.y - h * Math.sin(cfg.th), 6, 0, TAU); ctx.fill();
    ctx.globalAlpha = 1;
    label(p, text, color);
  }

  function dot(point, color, text) {
    const p = toScreen(point);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, 7, 0, TAU); ctx.fill();
    label(p, text, color);
  }

  // Length against an angle in [0, 2 pi). curves: [{values, color}].
  function plot(curves, mark, xlabel) {
    const w = chart.clientWidth, h = chart.clientHeight, dpr = window.devicePixelRatio || 1;
    chart.width = w * dpr; chart.height = h * dpr;
    cc.setTransform(dpr, 0, 0, dpr, 0, 0);
    cc.clearRect(0, 0, w, h);
    const all = curves.flatMap((c) => c.values).filter((v) => v < Infinity);
    const lo = Math.min(...all), hi = Math.max(...all, lo + 1e-6);
    const x = (a) => 48 + (w - 58) * a / TAU, y = (v) => h - 22 - (h - 36) * (v - lo) / (hi - lo);
    cc.font = '12px serif'; cc.fillStyle = '#1c1c1c';
    cc.fillText(hi.toFixed(2), 6, y(hi) + 4); cc.fillText(lo.toFixed(2), 6, y(lo) + 4);
    cc.fillText('0\u00B0', x(0), h - 6); cc.fillText('360\u00B0', x(TAU) - 26, h - 6);
    cc.fillText(xlabel, w / 2 - 50, h - 6);
    cc.lineWidth = 1.5;
    curves.forEach((c) => {
      cc.strokeStyle = c.color; cc.beginPath();
      c.values.forEach((v, i) => {
        const a = x(i * TAU / c.values.length), prev = c.values[i - 1];
        // Jumps in length are not joined.
        if (!i || Math.abs(v - prev) > 1) cc.moveTo(a, y(v)); else cc.lineTo(a, y(v));
      });
      cc.stroke();
    });
    if (mark) { cc.fillStyle = '#a4450f'; cc.beginPath(); cc.arc(x(mark.a), y(mark.v), 4, 0, TAU); cc.fill(); }
  }

  const MARKERS = ['start', 'mid', 'goal'];
  const init = () => ({ start: { x: -4, y: -2, th: 1.57 }, mid: { x: 0.5, y: 2 }, goal: { x: 4, y: -1.5, th: -1.57 } });
  let state, sols = [], curve = [], picked = 0;
  const names = (s) => s.words[0] + ' + ' + s.words[1];
  const midPose = (th) => ({ x: state.mid.x, y: state.mid.y, th });
  const legs = (s) => [
    DubinsCore.samplePath(state.start, s.words[0], s.tpq[0], state.r, 0.05),
    DubinsCore.samplePath(midPose(s.heading), s.words[1], s.tpq[1], state.r, 0.05),
  ];
  const full = (s) => legs(s).flat();

  function render() {
    grid();
    const sel = sols[picked];
    if ($('show-all').checked) sols.slice(0, 12).forEach((s, i) => { if (i !== picked) line(full(s), COLORS[i % COLORS.length], 1.4, 0.55); });
    if (sel) {
      const [a, b] = legs(sel);
      line(a, '#a4450f', 3, 1); line(b, '#2e6b30', 3, 1);
      const p = toScreen(state.mid), h = 0.95 * k();
      ctx.strokeStyle = '#1c1c1c'; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(p.x, p.y);
      ctx.lineTo(p.x + h * Math.cos(sel.heading), p.y - h * Math.sin(sel.heading)); ctx.stroke();
    }
    car(state.start, '#0b5394', 'start'); car(state.goal, '#a4450f', 'end');
    dot(state.mid, '#1c1c1c', 'middle');
    $('word-out').textContent = sel ? names(sel) : '--';
    $('len-out').textContent = sel ? sel.length.toFixed(3) + ' units' : '--';
    $('angle-out').textContent = sel ? deg(sel.heading) : '--';
    $('arc-out').textContent = sel ? deg(sel.tpq[0][2]) + ' before, ' + deg(sel.tpq[1][0]) + ' after' : '--';
    plot([{ values: curve, color: '#0b5394' }], sel ? { a: sel.heading, v: sel.length } : null, 'middle heading');
  }

  function update() {
    sols = ThreePoint.candidates(state.start, state.mid, state.goal, state.r);
    const shortest = (p, q) => Math.min(...Object.values(PathToCircle.words(p, q, state.r)).map((w) => w.length));
    curve = Array.from({ length: 360 }, (_, i) => {
      const m = midPose(i * TAU / 360);
      return shortest(state.start, m) + shortest(m, state.goal);
    });
    picked = 0; list(names); render();
  }

  function list(names) {
    const box = $('cand-list');
    box.textContent = '';
    sols.slice(0, 12).forEach((s, i) => {
      const b = document.createElement('button');
      b.type = 'button'; b.className = 'btn secondary';
      b.style.cssText = 'display:flex;justify-content:space-between;gap:8px;width:100%;padding:2px 8px;font-family:var(--font-mono);font-size:0.75rem;'
        + (i === picked ? 'border-color:#a4450f;color:#a4450f;' : '');
      const name = document.createElement('span'), mark = document.createElement('span'), cost = document.createElement('span');
      mark.textContent = '\u25A0 ';
      mark.style.color = i === picked ? '#a4450f' : COLORS[i % COLORS.length];
      name.append(mark, names(s));
      cost.textContent = s.length.toFixed(3);
      b.append(name, cost);
      b.addEventListener('click', () => { picked = i; list(names); render(); });
      box.appendChild(b);
    });
  }

  function readSliders() {
    document.querySelectorAll('input[data-key]').forEach((s) => {
      state[s.dataset.key] = parseFloat(s.value);
      $(s.id + '-val').textContent = parseFloat(s.value).toFixed(2);
    });
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  let drag = null;
  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  function down(e) {
    const pt = pointer(e);
    for (const [mode, reach] of [['rotate', 12], ['move', 0.7 * k()]]) {
      for (const which of MARKERS) {
        const c = state[which], p = toScreen(c), h = mode === 'rotate' ? 0.95 * k() : 0;
        if (mode === 'rotate' && c.th === undefined) continue;
        if (Math.hypot(pt.x - p.x - h * Math.cos(c.th || 0), pt.y - p.y + h * Math.sin(c.th || 0)) < reach) {
          drag = { which, mode }; e.preventDefault(); return;
        }
      }
    }
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const pt = pointer(e), c = state[drag.which];
    const x = (pt.x - width() / 2) / k(), y = (width() / 2 - pt.y) / k();
    if (drag.mode === 'move') { c.x = Math.max(-HALF, Math.min(HALF, x)); c.y = Math.max(-HALF, Math.min(HALF, y)); }
    else c.th = Math.atan2(y - c.y, x - c.x);
    update();
  }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);
  document.querySelectorAll('input[data-key]').forEach((s) => s.addEventListener('input', () => { readSliders(); update(); }));
  document.querySelectorAll('.controls input[type=checkbox], .controls select').forEach((c) => c.addEventListener('change', update));
  $('reset-btn').addEventListener('click', () => {
    document.querySelectorAll('input[data-key]').forEach((s) => { s.value = s.defaultValue; });
    Object.assign(state, init()); readSliders(); update();
  });

  state = init(); readSliders(); update(); resize();
})();
