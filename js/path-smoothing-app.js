// Visualizer for continuous-curvature path smoothing through draggable waypoints.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, MAX = 10;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const plot = $('curvature'), pctx = plot.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });

  const init = () => [{ x: -4.5, y: -2.5 }, { x: -2, y: 2 }, { x: 1, y: -1.5 }, { x: 3, y: 2.5 }, { x: 4.8, y: -1 }];
  let points = init(), drag = null;

  const radius = () => parseFloat($('radius').value);

  function line(pts, color, lw, dashed) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dashed ? [6, 5] : []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function dot(q, rad, color) {
    const p = toScreen(q);
    ctx.fillStyle = color;
    ctx.beginPath(); ctx.arc(p.x, p.y, rad, 0, 2 * Math.PI); ctx.fill();
  }

  function grid() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
  }

  // Curvature against arc length, with dashed lines at the bounds.
  function curvaturePlot(path, kappaMax, peak) {
    const w = plot.getBoundingClientRect().width, h = plot.getBoundingClientRect().height;
    const top = Math.max(kappaMax, Math.min(peak, 4 * kappaMax)) * 1.15;
    const length = path[path.length - 1].s;
    const X = (s) => 6 + (w - 12) * s / length, Y = (v) => h / 2 - (h / 2 - 6) * v / top;
    pctx.clearRect(0, 0, w, h);
    const stroke = (pts, color, lw, dashed) => {
      pctx.strokeStyle = color; pctx.lineWidth = lw; pctx.setLineDash(dashed ? [6, 5] : []);
      pctx.beginPath();
      pts.forEach(([s, v], i) => { if (i) pctx.lineTo(X(s), Y(v)); else pctx.moveTo(X(s), Y(v)); });
      pctx.stroke(); pctx.setLineDash([]);
    };
    stroke([[0, 0], [length, 0]], '#888888', 1);
    for (const b of [kappaMax, -kappaMax]) stroke([[0, b], [length, b]], '#0b5394', 1, true);
    stroke(path.map((q) => [q.s, q.kappa]), '#a4450f', 2);
  }

  function update() {
    const kappaMax = 1 / radius();
    const corners = PathSmoothing.smooth(points, kappaMax);
    const path = PathSmoothing.sample(points, corners);
    const over = (c) => c.kappa > kappaMax * (1 + 1e-9);
    const peak = Math.max(0, ...corners.map((c) => c.kappa));
    const count = corners.filter(over).length;

    grid();
    if ($('show-polyline').checked) line(points, '#555555', 1.4, true);
    line(path, '#a4450f', 3);
    corners.forEach((c, i) => {
      if (over(c)) line(path.filter((q) => q.corner === i), '#c00000', 4);
      if ($('show-control').checked && c.B) {
        for (const P of [c.B, c.E]) { line(P, '#0b5394', 1); P.forEach((q) => dot(q, 3, '#0b5394')); }
      }
    });
    points.forEach((q, i) => {
      dot(q, 10, '#1c1c1c');
      const p = toScreen(q);
      ctx.fillStyle = '#ffffff'; ctx.font = '12px sans-serif';
      ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
      ctx.fillText(String(i + 1), p.x, p.y);
    });
    curvaturePlot(path, kappaMax, peak);

    $('radius-val').textContent = radius().toFixed(2);
    $('length-out').textContent = path[path.length - 1].s.toFixed(3);
    $('bound-out').textContent = kappaMax.toFixed(3);
    $('peak-out').textContent = peak.toFixed(3);
    $('over-out').textContent = count;
    $('add-btn').disabled = points.length >= MAX;
    $('remove-btn').disabled = points.length <= 3;
  }

  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const box = plot.getBoundingClientRect();
    plot.width = box.width * dpr; plot.height = box.height * dpr;
    pctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    update();
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  function down(e) {
    const pt = pointer(e);
    const i = points.findIndex((q) => { const p = toScreen(q); return Math.hypot(pt.x - p.x, pt.y - p.y) < Math.max(14, 0.4 * k()); });
    if (i >= 0) { drag = i; e.preventDefault(); }
  }
  function move(e) {
    if (drag === null) return;
    e.preventDefault();
    const pt = pointer(e), clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    const q = { x: clamp((pt.x - width() / 2) / k()), y: clamp((width() / 2 - pt.y) / k()) };
    // Neighboring waypoints are kept distinct.
    if ([drag - 1, drag + 1].some((j) => points[j] && Math.hypot(points[j].x - q.x, points[j].y - q.y) < 0.1)) return;
    points[drag] = q;
    schedule();
  }
  function up() { drag = null; }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', schedule);
  $('show-polyline').addEventListener('change', update);
  $('show-control').addEventListener('change', update);
  // A new point is placed where it is farthest from the others.
  $('add-btn').addEventListener('click', () => {
    let best = null;
    for (let x = -5; x <= 5; x++) for (let y = -5; y <= 5; y++) {
      const d = Math.min(...points.map((p) => Math.hypot(p.x - x, p.y - y)));
      if (!best || d > best.d) best = { x, y, d };
    }
    points.push({ x: best.x, y: best.y }); update();
  });
  $('remove-btn').addEventListener('click', () => { points.pop(); update(); });
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    points = init(); update();
  });

  resize();
})();
