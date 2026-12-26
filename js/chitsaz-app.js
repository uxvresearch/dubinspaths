// Visualizer for the Dubins airplane page: a rotatable orthographic 3D view
// (or a top view) of the path and a plot of altitude against path length.
(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const profile = $('profile'), pctx = profile.getContext('2d');
  const DEG = Math.PI / 180;
  const COLORS = ['#0b5394', '#38761d', '#741b47', '#7f6000', '#134f5c', '#674ea7', '#783f04', '#555555'];
  const DEFAULTS = { gx: 4, gy: 2, gth: 90, th0: 0, dz: 2.4, r: 1, climb: 0.3 };
  const state = { ...DEFAULTS };
  const view = { az: -30 * DEG, el: 28 * DEG, top: false };
  let res = null, pick = 0, drag = null, frozen = null;

  const start = () => ({ x: -2, y: -1, z: 0, th: state.th0 * DEG });
  const goal = () => ({ x: state.gx, y: state.gy, z: state.dz, th: state.gth * DEG });

  function sample(segs) {
    const total = Chitsaz.pathLength(segs), n = Math.min(600, Math.max(2, Math.ceil(total / 0.05)));
    const p0 = start(), pts = [];
    for (let i = 0; i <= n; i++) {
      const s = total * i / n, p = Chitsaz.poseAt(p0, segs, s);
      pts.push({ x: p.x, y: p.y, z: total ? state.dz * s / total : 0, s });
    }
    return pts;
  }

  // Turn letters of the segments that have nonzero length.
  const letters = (segs) => segs.filter((s) => s[2] > 1e-6).map((s) => s[0]).join(' ') || 'S';

  function sizeCanvas(c, g, aspect) {
    const w = c.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1;
    c.width = w * dpr; c.height = w * aspect * dpr;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    return [w, w * aspect];
  }

  function rotate(p) {
    const a = view.top ? 0 : view.az, e = view.top ? 90 * DEG : view.el;
    const x1 = p.x * Math.cos(a) - p.y * Math.sin(a);
    const y1 = p.x * Math.sin(a) + p.y * Math.cos(a);
    return { u: x1, v: y1 * Math.sin(e) + p.z * Math.cos(e) };
  }

  // Scale and center that fit all drawn points in the canvas.
  function fit(points, w) {
    let u0 = Infinity, u1 = -Infinity, v0 = Infinity, v1 = -Infinity;
    for (let i = 0; i < points.length; i++) {
      const p = rotate(points[i]);
      if (p.u < u0) u0 = p.u;
      if (p.u > u1) u1 = p.u;
      if (p.v < v0) v0 = p.v;
      if (p.v > v1) v1 = p.v;
    }
    const k = 0.86 * w / Math.max(u1 - u0, v1 - v0, 6);
    return { k, cu: (u0 + u1) / 2, cv: (v0 + v1) / 2 };
  }

  let map = null;
  function toScreen(p) {
    const q = rotate(p);
    return { x: map.w / 2 + (q.u - map.cu) * map.k, y: map.w / 2 - (q.v - map.cv) * map.k };
  }

  function line(pts, color, lw, alpha, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.globalAlpha = alpha;
    ctx.setLineDash(dash || []); ctx.lineJoin = 'round';
    ctx.beginPath();
    pts.forEach((p, i) => {
      const q = toScreen(p);
      if (i) ctx.lineTo(q.x, q.y); else ctx.moveTo(q.x, q.y);
    });
    ctx.stroke();
    ctx.setLineDash([]); ctx.globalAlpha = 1;
  }

  function marker(cfg, color, label) {
    const L = 0.75;
    const tip = { x: cfg.x + L * Math.cos(cfg.th), y: cfg.y + L * Math.sin(cfg.th), z: cfg.z };
    line([cfg, tip], color, 3, 1);
    const p = toScreen(cfg), t = toScreen(tip);
    ctx.fillStyle = color;
    ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, 2 * Math.PI); ctx.fill();
    ctx.beginPath(); ctx.arc(t.x, t.y, 4, 0, 2 * Math.PI); ctx.fill();
    ctx.fillStyle = '#1c1c1c'; ctx.font = '600 15px Georgia, serif';
    ctx.fillText(label, p.x + 9, p.y - 9);
  }

  function ground(points) {
    const zf = Math.min(0, state.dz);
    let xmin = Infinity, xmax = -Infinity, ymin = Infinity, ymax = -Infinity;
    for (let i = 0; i < points.length; i++) {
      const p = points[i];
      if (p.x < xmin) xmin = p.x;
      if (p.x > xmax) xmax = p.x;
      if (p.y < ymin) ymin = p.y;
      if (p.y > ymax) ymax = p.y;
    }
    const x0 = Math.floor(xmin) - 1, x1 = Math.ceil(xmax) + 1;
    const y0 = Math.floor(ymin) - 1, y1 = Math.ceil(ymax) + 1;
    const step = Math.max(1, Math.ceil(Math.max(x1 - x0, y1 - y0) / 24));
    for (let x = x0; x <= x1; x += step) line([{ x, y: y0, z: zf }, { x, y: y1, z: zf }], '#dddddd', 1, 1);
    for (let y = y0; y <= y1; y += step) line([{ x: x0, y, z: zf }, { x: x1, y, z: zf }], '#dddddd', 1, 1);
  }

  function drawScene(paths) {
    const [w] = sizeCanvas(canvas, ctx, 1);
    const zf = Math.min(0, state.dz), s = start(), g = goal();
    const sel = paths[pick];
    const all = [s, g];
    paths.forEach((p) => p.forEach((q) => { all.push(q); all.push({ x: q.x, y: q.y, z: zf }); }));
    map = frozen || fit(all, w);
    map.w = w;
    ctx.clearRect(0, 0, w, w);
    ground(all);
    if ($('show-dubins').checked) {
      line(sample(res.base).map((p) => ({ x: p.x, y: p.y, z: zf })), '#a4450f', 2, 0.9, [7, 5]);
    }
    if ($('show-shadow').checked && !view.top) {
      line(sel.map((p) => ({ x: p.x, y: p.y, z: zf })), '#888888', 1.5, 0.8);
      const every = Math.max(1, Math.round(sel.length / 24));
      sel.forEach((p, i) => { if (i % every === 0) line([p, { x: p.x, y: p.y, z: zf }], '#999999', 1, 0.45); });
    }
    if ($('show-all').checked) {
      paths.forEach((p, i) => { if (i !== pick) line(p, COLORS[i % COLORS.length], 1.5, 0.35); });
    }
    line(sel, COLORS[pick % COLORS.length], 3.5, 1);
    marker(s, '#1c1c1c', 'start');
    marker(g, '#2e6b30', 'goal');
    if (!view.top) {
      // Axis triad in the lower left corner.
      const o = rotate({ x: 0, y: 0, z: 0 });
      [['x', 1, 0, 0], ['y', 0, 1, 0], ['z', 0, 0, 1]].forEach(([name, x, y, z]) => {
        const q = rotate({ x, y, z }), ax = 34 + (q.u - o.u) * 26, ay = w - 34 - (q.v - o.v) * 26;
        ctx.strokeStyle = '#555555'; ctx.lineWidth = 1.2;
        ctx.beginPath(); ctx.moveTo(34, w - 34); ctx.lineTo(ax, ay); ctx.stroke();
        ctx.fillStyle = '#555555'; ctx.font = '15px Georgia, serif'; ctx.fillText(name, ax + 3, ay);
      });
    }
  }

  function drawProfile(paths) {
    const [w, h] = sizeCanvas(profile, pctx, 0.34);
    const total = res.length, L = 46, R = 12, T = 12, B = 30;
    const lo = Math.min(0, state.dz), hi = Math.max(0, state.dz), span = Math.max(hi - lo, 0.5);
    const xmax = Math.max(total, res.h, 1);
    const X = (s) => L + (w - L - R) * s / xmax;
    const Y = (z) => h - B - (h - T - B) * (z - lo) / span;
    const seg = (a, b, c, d, color, dash, lw) => {
      pctx.strokeStyle = color; pctx.lineWidth = lw || 1; pctx.setLineDash(dash || []);
      pctx.beginPath(); pctx.moveTo(a, b); pctx.lineTo(c, d); pctx.stroke(); pctx.setLineDash([]);
    };
    pctx.clearRect(0, 0, w, h);
    seg(L, h - B, w - R, h - B, '#888888'); seg(L, T, L, h - B, '#888888');
    // Lower bound on length set by the climb limit, and the shortest Dubins length.
    seg(X(res.h), T, X(res.h), h - B, '#741b47', [3, 3]);
    seg(X(res.D), T, X(res.D), h - B, '#a4450f', [7, 5]);
    seg(X(0), Y(0), X(total), Y(state.dz), COLORS[pick % COLORS.length], [], 2.5);
    pctx.font = '15px Georgia, serif'; pctx.fillStyle = '#444444';
    pctx.fillText(state.dz.toFixed(2), 6, Y(state.dz) + 4);
    if (Math.abs(state.dz) > 0.2) pctx.fillText('0', 6, Y(0) + 4);
    pctx.fillText('horizontal path length (0 to ' + xmax.toFixed(2) + ')', L, h - 9);
    pctx.fillStyle = '#a4450f'; pctx.fillText('D', X(res.D) - 4, h - B + 12);
    pctx.fillStyle = '#741b47'; pctx.fillText('h', X(res.h) - 3, h - B + 22);
  }

  function draw() {
    const paths = res.solutions.map((s) => sample(s.segs));
    drawScene(paths);
    drawProfile(paths);
    const sel = res.solutions[pick];
    $('regime-out').textContent = res.regime + ' altitude';
    $('len-out').textContent = res.length.toFixed(3);
    $('word-out').textContent = letters(sel.segs);
    $('d-out').textContent = res.D.toFixed(3);
    $('h-out').textContent = res.h.toFixed(3);
    $('uz-out').textContent = (res.length ? res.h / res.length : 0).toFixed(3);
    $('status-out').textContent = res.status === 'optimal'
      ? 'Time-optimal (the length equals \\(\\max(D, h)\\)).'
      : 'No path of length \\(h\\) was found. The path shown is feasible and longer than \\(h\\). It is not shown to be optimal.';
  }

  function solve() {
    res = Chitsaz.solve(start(), goal(), state.r, state.climb);
    pick = 0;
    const list = $('solution');
    list.innerHTML = '';
    res.solutions.forEach((s, i) => {
      const o = document.createElement('option');
      o.value = i;
      o.textContent = `${i + 1}. ${s.label} (${letters(s.segs)})`;
      list.appendChild(o);
    });
    draw();
  }

  const SLIDERS = [['gx', 2], ['gy', 2], ['gth', 0], ['th0', 0], ['dz', 2], ['r', 2], ['climb', 2]];
  function syncSliders() {
    SLIDERS.forEach(([id, digits]) => {
      $(id).value = state[id];
      $(id + '-val').textContent = Number(state[id]).toFixed(digits);
    });
  }
  SLIDERS.forEach(([id, digits]) => {
    $(id).addEventListener('input', () => {
      state[id] = parseFloat($(id).value);
      $(id + '-val').textContent = state[id].toFixed(digits);
      solve();
    });
  });

  // Set the goal altitude so that h falls in the chosen regime.
  $('preset').addEventListener('change', () => {
    const kind = $('preset').value;
    if (!kind) return;
    const D = Chitsaz.pathLength(Chitsaz.shortest(start(), goal(), state.r));
    const h = { low: 0.6 * D, medium: D + Math.PI * state.r, high: D + 4.5 * Math.PI * state.r }[kind];
    state.dz = Math.round(h * state.climb * 100) / 100;
    $('dz').max = Math.max(8, Math.ceil(state.dz));
    $('dz').min = -$('dz').max;
    syncSliders(); solve();
  });

  $('solution').addEventListener('change', () => { pick = Number($('solution').value); draw(); });
  ['show-all', 'show-dubins', 'show-shadow'].forEach((id) => $(id).addEventListener('change', draw));
  $('view-3d').addEventListener('click', () => { view.top = false; view.az = -30 * DEG; view.el = 28 * DEG; draw(); });
  $('view-top').addEventListener('click', () => { view.top = true; draw(); });
  $('reset-btn').addEventListener('click', () => {
    Object.assign(state, DEFAULTS);
    $('preset').value = '';
    syncSliders(); solve();
  });

  function pointer(evt) {
    const rect = canvas.getBoundingClientRect(), t = evt.touches ? evt.touches[0] : evt;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  function onDown(evt) {
    const p = pointer(evt);
    if (view.top) {
      const g = goal();
      const tip = { x: g.x + 0.75 * Math.cos(g.th), y: g.y + 0.75 * Math.sin(g.th), z: g.z };
      const a = toScreen(g), b = toScreen(tip);
      if (Math.hypot(p.x - b.x, p.y - b.y) < 10) drag = { mode: 'turn' };
      else if (Math.hypot(p.x - a.x, p.y - a.y) < 14) drag = { mode: 'move' };
      else return;
      // Hold the scale fixed while the goal is dragged.
      frozen = { ...map };
    } else {
      drag = { mode: 'orbit', x: p.x, y: p.y, az: view.az, el: view.el };
    }
    evt.preventDefault();
  }
  function onMove(evt) {
    if (!drag) return;
    evt.preventDefault();
    const p = pointer(evt);
    if (drag.mode === 'orbit') {
      view.az = drag.az + (p.x - drag.x) * 0.01;
      view.el = Math.min(90 * DEG, Math.max(0, drag.el + (p.y - drag.y) * 0.01));
      draw();
      return;
    }
    // Top view: invert the screen mapping.
    const x = map.cu + (p.x - map.w / 2) / map.k, y = map.cv - (p.y - map.w / 2) / map.k;
    if (drag.mode === 'move') {
      state.gx = Math.round(Math.max(-6, Math.min(6, x)) * 100) / 100;
      state.gy = Math.round(Math.max(-6, Math.min(6, y)) * 100) / 100;
    } else {
      state.gth = Math.round(Math.atan2(y - state.gy, x - state.gx) / DEG);
    }
    syncSliders(); solve();
  }
  function onUp() {
    if (!drag) return;
    drag = null;
    if (frozen) { frozen = null; draw(); }
  }
  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', draw);

  syncSliders();
  solve();
})();
