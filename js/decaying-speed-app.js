// Visualizer for the decaying-speed Dubins vehicle (decaying-speed.html).

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const plot = $('speed-canvas'), ptx = plot.getContext('2d');
  const D = window.DecayingSpeed;
  const COLORS = { LSL: '#0b5394', RSR: '#38761d', LSR: '#741b47', RSL: '#7f6000', LRL: '#134f5c', RLR: '#674ea7' };
  const MAP = [[68, 1, 84], [59, 82, 139], [33, 145, 140], [94, 201, 98], [222, 190, 20]];

  const speedColor = (v) => {
    const s = Math.max(0, Math.min(1, v)) * (MAP.length - 1), i = Math.min(MAP.length - 2, Math.floor(s)), f = s - i;
    return 'rgb(' + MAP[i].map((c, j) => Math.round(c + f * (MAP[i + 1][j] - c))).join(',') + ')';
  };

  const DEFAULT = () => ({
    start: { x: -3, y: -1.5, th: 0.3 }, goal: { x: 3, y: 2, th: 2.36 }, r: 1.2, k: 0.02, d: 0.06,
    view: { cx: 0, cy: 0, half: 6 },
  });
  // The three examples of Figs. 1 and 7: goal = (x, y, heading) with v0 = 50,
  // u_max = 1, k = 1, and delta = 3, scaled by the initial turn radius r.
  const EXAMPLES = {
    a: { goal: [0, -150, Math.PI], r: 1.6, view: { cx: 0, cy: 0, half: 7 } },
    b: { goal: [8, -25, 3 * Math.PI / 4], r: 2.4, view: { cx: 0.5, cy: -0.5, half: 7 } },
    c: { goal: [-600, 0, Math.PI / 2], r: 1, view: { cx: -5.5, cy: 0, half: 8 } },
  };

  let state = DEFAULT(), sols = [], ref = null, picked = null, drag = null, pending = false;
  const hidden = new Set();

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * state.view.half);
  const toScreen = (x, y) => ({ x: width() / 2 + (x - state.view.cx) * scale(), y: width() / 2 - (y - state.view.cy) * scale() });
  const toWorld = (px, py) => ({ x: state.view.cx + (px - width() / 2) / scale(), y: state.view.cy - (py - width() / 2) / scale() });
  const selected = () => sols.find((s) => s.word === picked && !hidden.has(s.word)) || sols.find((s) => !hidden.has(s.word));

  function polyline(pts, color, lw, dash) {
    if (pts.length < 2) return;
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q.x, q.y); i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function speedPath(pts, lw) {
    ctx.lineWidth = lw; ctx.lineCap = 'round';
    for (let i = 1; i < pts.length; i++) {
      const a = toScreen(pts[i - 1].x, pts[i - 1].y), b = toScreen(pts[i].x, pts[i].y);
      ctx.strokeStyle = speedColor((pts[i - 1].v + pts[i].v) / 2);
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
    }
  }

  function grid() {
    const { cx, cy, half } = state.view;
    ctx.clearRect(0, 0, width(), width());
    for (let g = Math.ceil(cx - half); g <= cx + half; g++) polyline([{ x: g, y: cy - half }, { x: g, y: cy + half }], g ? '#e3e3e3' : '#999999', 1);
    for (let g = Math.ceil(cy - half); g <= cy + half; g++) polyline([{ x: cx - half, y: g }, { x: cx + half, y: g }], g ? '#e3e3e3' : '#999999', 1);
  }

  // Sizes of the pose markers in pixels.
  const markerLength = () => width() / 22;
  const handle = (c) => {
    const p = toScreen(c.x, c.y), h = 1.6 * markerLength();
    return { x: p.x + h * Math.cos(c.th), y: p.y - h * Math.sin(c.th) };
  };
  function car(c, color, label) {
    const p = toScreen(c.x, c.y), L = markerLength(), h = handle(c);
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-c.th);
    ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(L, 0); ctx.lineTo(-L * 0.6, L * 0.42); ctx.lineTo(-L * 0.3, 0); ctx.lineTo(-L * 0.6, -L * 0.42);
    ctx.fill(); ctx.restore();
    ctx.fillStyle = color; ctx.globalAlpha = 0.55; ctx.beginPath(); ctx.arc(h.x, h.y, 6, 0, 2 * Math.PI); ctx.fill();
    ctx.globalAlpha = 1;
    ctx.fillStyle = '#1c1c1c'; ctx.font = '600 12px serif'; ctx.fillText(label, p.x + 10, p.y - 10);
  }

  // Elapsed time (units of 1/u_max) and speed at each sample of a path.
  function profile(pts) {
    let t = 0;
    return pts.map((q, i) => {
      if (i) {
        const p = pts[i - 1], sum = p.v + q.v;
        if (sum > 1e-6) t += 2 * Math.hypot(q.x - p.x, q.y - p.y) / state.r / sum;
      }
      return { t, v: q.v };
    });
  }

  function drawPlot() {
    const w = plot.getBoundingClientRect().width, h = plot.getBoundingClientRect().height;
    ptx.clearRect(0, 0, w, h);
    const curves = sols.filter((s) => !hidden.has(s.word)).map((s) => ({ s, p: profile(s.points), color: COLORS[s.word] }));
    if ($('show-ref').checked && ref) curves.push({ p: profile(ref.points), color: '#1c1c1c', dash: [6, 4] });
    const tmax = Math.max(1, ...curves.map((c) => c.p[c.p.length - 1].t));
    const X = (t) => 42 + (w - 54) * t / tmax, Y = (v) => 10 + (h - 44) * (1 - v);
    ptx.font = '12px serif'; ptx.fillStyle = '#444'; ptx.strokeStyle = '#e3e3e3'; ptx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      ptx.beginPath(); ptx.moveTo(X(0), Y(i / 4)); ptx.lineTo(X(tmax), Y(i / 4)); ptx.stroke();
      ptx.textAlign = 'right'; ptx.fillText((i / 4).toFixed(2), X(0) - 6, Y(i / 4) + 4);
      ptx.textAlign = 'center'; ptx.fillText((tmax * i / 4).toFixed(1), X(tmax * i / 4), h - 20);
    }
    ptx.fillText('time (1/u_max)', X(tmax / 2), h - 4);
    ptx.save(); ptx.translate(10, Y(0.5)); ptx.rotate(-Math.PI / 2); ptx.fillText('speed v/v0', 0, 0); ptx.restore();
    const sel = selected();
    curves.forEach((c) => {
      ptx.strokeStyle = c.color; ptx.lineWidth = c.s && c.s === sel ? 3 : 1.3; ptx.setLineDash(c.dash || []);
      ptx.beginPath();
      c.p.forEach((q, i) => (i ? ptx.lineTo(X(q.t), Y(q.v)) : ptx.moveTo(X(q.t), Y(q.v))));
      ptx.stroke();
    });
    ptx.setLineDash([]);
  }

  function render() {
    grid();
    const sel = selected();
    if ($('show-ref').checked && ref) {
      polyline(ref.rest, '#999999', 1.5, [2, 4]);
      polyline(ref.points, '#1c1c1c', 1.5, [7, 5]);
    }
    sols.forEach((s) => { if (s !== sel && !hidden.has(s.word)) polyline(s.points, COLORS[s.word], 1.3); });
    if (sel) speedPath(sel.points, 4);
    car(state.start, '#0b5394', 'start'); car(state.goal, '#a4450f', 'goal');

    $('word-out').textContent = sel ? sel.word : '--';
    $('len-out').textContent = sel ? sel.vf.toFixed(3) : '--';
    $('seg-out').textContent = sel
      ? sel.word.split('').map((l, i) => l + ': ' + (l === 'S' ? (sel.params[i] * state.r).toFixed(2) : sel.params[i].toFixed(2) + ' rad')).join(', ')
      : sols.length ? 'All candidates are hidden.' : 'No candidate reaches the goal.';
    $('ref-out').textContent = !ref ? '--' : ref.word + ', ' + (ref.feasible ? 'terminal speed ' + ref.vf.toFixed(3) : 'stops before the goal');
    drawPlot();
  }

  function list() {
    const box = $('cand-list'), sel = selected();
    box.textContent = '';
    D.WORDS.slice().sort((a, b) => {
      const va = sols.find((s) => s.word === a), vb = sols.find((s) => s.word === b);
      return (vb ? vb.vf : -1) - (va ? va.vf : -1);
    }).forEach((word) => {
      const s = sols.find((q) => q.word === word);
      const row = document.createElement('div'), tick = document.createElement('input'), b = document.createElement('button');
      row.style.cssText = 'display:flex;align-items:center;gap:6px;';
      tick.type = 'checkbox'; tick.checked = !!s && !hidden.has(word); tick.disabled = !s;
      tick.setAttribute('aria-label', 'show ' + word);
      tick.addEventListener('change', () => { tick.checked ? hidden.delete(word) : hidden.add(word); list(); render(); });
      b.type = 'button'; b.className = 'btn secondary'; b.disabled = !s;
      b.style.cssText = 'flex:1;display:flex;justify-content:space-between;padding:2px 8px;font-family:var(--font-mono);font-size:0.75rem;'
        + (s && s === sel ? 'border-color:#a4450f;color:#a4450f;' : '');
      const name = document.createElement('span'), value = document.createElement('span');
      name.textContent = word; name.style.color = s ? COLORS[word] : '#999999';
      value.textContent = s ? s.vf.toFixed(3) : 'none';
      b.append(name, value);
      b.addEventListener('click', () => { picked = word; hidden.delete(word); list(); render(); });
      row.append(tick, b); box.append(row);
    });
  }

  function solveNow() {
    pending = false;
    const opts = { k: state.k, d: state.d };
    sols = D.solve(state.start, state.goal, state.r, opts);
    ref = D.reference(state.start, state.goal, state.r, opts);
    list(); render();
  }
  const update = () => { if (!pending) { pending = true; requestAnimationFrame(solveNow); } };

  const SLIDERS = { radius: 'r', kbar: 'k', dbar: 'd' };
  function showSliders() {
    Object.entries(SLIDERS).forEach(([id, key]) => {
      $(id).value = state[key];
      $(id + '-val').textContent = state[key].toFixed(key === 'r' ? 2 : 3);
    });
  }
  Object.entries(SLIDERS).forEach(([id, key]) => $(id).addEventListener('input', () => {
    state[key] = parseFloat($(id).value); showSliders(); update();
  }));

  function load(next) { state = next; picked = null; hidden.clear(); showSliders(); update(); }
  $('reset-btn').addEventListener('click', () => load(DEFAULT()));
  Object.entries(EXAMPLES).forEach(([name, e]) => $('example-' + name).addEventListener('click', () => {
    const [x, y, th] = e.goal, s = e.r / 50;
    load({ start: { x: 0, y: 0, th: 0 }, goal: { x: x * s, y: y * s, th }, r: e.r, k: 0.02, d: 0.06, view: { ...e.view } });
  }));
  $('show-ref').addEventListener('change', render);
  $('all-on').addEventListener('click', () => { hidden.clear(); list(); render(); });
  $('only-best').addEventListener('click', () => {
    picked = null; hidden.clear();
    sols.slice(1).forEach((s) => hidden.add(s.word));
    list(); render();
  });

  const position = (e) => { const b = canvas.getBoundingClientRect(); return { x: e.clientX - b.left, y: e.clientY - b.top }; };
  canvas.addEventListener('pointerdown', (e) => {
    const p = position(e), near = (q, reach) => Math.hypot(p.x - q.x, p.y - q.y) < reach;
    for (const turn of [true, false]) {
      for (const c of [state.start, state.goal]) {
        if (!drag && near(turn ? handle(c) : toScreen(c.x, c.y), turn ? 12 : 22)) drag = { c, turn };
      }
    }
    if (drag) { picked = null; canvas.setPointerCapture(e.pointerId); e.preventDefault(); }
  });
  canvas.addEventListener('pointermove', (e) => {
    if (!drag) return;
    const p = position(e), w = toWorld(p.x, p.y), c = drag.c;
    if (drag.turn) c.th = Math.atan2(w.y - c.y, w.x - c.x);
    else { c.x = w.x; c.y = w.y; }
    update();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    [[canvas, ctx], [plot, ptx]].forEach(([c, x]) => {
      const b = c.getBoundingClientRect();
      c.width = b.width * dpr; c.height = b.height * dpr;
      x.setTransform(dpr, 0, 0, dpr, 0, 0);
    });
    render();
  }
  window.addEventListener('resize', resize);
  showSliders();
  resize();
  solveNow();
})();
