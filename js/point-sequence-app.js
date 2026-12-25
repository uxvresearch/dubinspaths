// Visualizer for the shortest Dubins path through a sequence of points.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI, MAX = 8, FAST = 8;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });

  const init = () => [{ x: -4.5, y: -2 }, { x: -1.5, y: 1.5 }, { x: 0.5, y: -1 }, { x: 2, y: 2.5 }, { x: 4.5, y: 0 }];
  let points = init(), result = null, drag = null;

  function line(pts, color, lw, dashed) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dashed ? [6, 5] : []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function grid() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
  }

  const r = () => parseFloat($('radius').value);
  const count = () => parseInt($('intervals').value, 10);

  function render() {
    grid();
    const { lower, upper } = result;
    if ($('show-lower').checked) {
      lower.legs.forEach((c, i) => line(FreeHeading.sample({ ...points[i], th: c.startHeading }, c.segments, r()), '#555555', 1.8, true));
    }
    const words = [];
    points.slice(1).forEach((q, i) => {
      const best = PointSequence.leg(points[i], q, upper.headings[i], upper.headings[i + 1], r());
      line(DubinsCore.samplePath({ ...points[i], th: upper.headings[i] }, best.word, best.tpq, r(), 0.05), '#a4450f', 3);
      words.push(best.word);
    });
    points.forEach((point, i) => {
      const p = toScreen(point), th = upper.headings[i];
      line([point, { x: point.x + 0.55 * Math.cos(th), y: point.y + 0.55 * Math.sin(th) }], '#0b5394', 2);
      ctx.fillStyle = '#0b5394'; ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, TAU); ctx.fill();
      ctx.font = '600 15px serif'; ctx.fillText(String(i + 1), p.x + 8, p.y - 8);
    });
    $('upper-out').textContent = upper.value.toFixed(3) + ' units';
    $('lower-out').textContent = lower.value.toFixed(3) + ' units';
    const gap = upper.value > 0 ? 100 * Math.max(0, upper.value - lower.value) / upper.value : 0;
    $('gap-out').textContent = gap.toFixed(2) + '%';
    $('words-out').textContent = words.join(', ');
    $('used-out').textContent = result.used;
  }

  // While a point is dragged, fewer intervals are used.
  function update() {
    const n = drag === null ? count() : Math.min(count(), FAST);
    result = { ...PointSequence.bounds(points, r(), n), used: n };
    $('radius-val').textContent = r().toFixed(2);
    $('add-btn').disabled = points.length >= MAX;
    $('remove-btn').disabled = points.length <= 2;
    render();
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
    if (result) render();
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
    points[drag] = { x: clamp((pt.x - width() / 2) / k()), y: clamp((width() / 2 - pt.y) / k()) };
    schedule();
  }
  function up() { if (drag !== null) { drag = null; schedule(); } }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', schedule);
  $('intervals').addEventListener('change', update);
  $('show-lower').addEventListener('change', render);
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
    $('intervals').value = '16';
    points = init(); update();
  });

  resize(); update();
})();
