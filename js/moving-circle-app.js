// Visualizer for the shortest path to a moving circle.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => ({ start: { x: -4, y: -2.5, th: 1.6 }, circle: { x: -0.5, y: 2.5 }, course: -0.35 });
  let state = init(), r = 1, v = 0.5, R = 1, sol = null, path = [], clock = 0, last = null, drag = null;

  const motion = () => ({ ...state.circle, course: state.course, v, R });

  function line(pts, color, lw, dashed) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dashed ? [6, 5] : []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function ring(c, color, dashed) {
    line(Array.from({ length: 121 }, (_, i) => ({ x: c.x + R * Math.cos(i * TAU / 120), y: c.y + R * Math.sin(i * TAU / 120) })), color, 2, dashed);
  }

  function dot(p, color, text) {
    const q = toScreen(p);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(q.x, q.y, 6, 0, TAU); ctx.fill();
    if (text) { ctx.font = '600 15px serif'; ctx.fillText(text, q.x + 9, q.y - 9); }
  }

  function car(cfg, color, text) {
    const p = toScreen(cfg), len = 0.45 * k();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th); ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.45); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.45);
    ctx.fill(); ctx.restore();
    if (text) { ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 10, p.y - 10); }
  }

  const headingHandle = () => ({ x: state.start.x + 0.9 * Math.cos(state.start.th), y: state.start.y + 0.9 * Math.sin(state.start.th) });
  // The arrow grows with the speed so that it can be grabbed outside the circle.
  const courseHandle = () => ({ x: state.circle.x + (0.8 + 2 * v) * Math.cos(state.course), y: state.circle.y + (0.8 + 2 * v) * Math.sin(state.course) });

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    ring(state.circle, '#2e6b30');
    line([state.circle, courseHandle()], '#2e6b30', 2);
    dot(courseHandle(), '#7fae80');
    dot(state.circle, '#2e6b30', 'center at t = 0');
    if (sol) {
      line([state.circle, sol.center], '#2e6b30', 1, true);
      ring(sol.center, '#a4450f', true);
      line(path, '#a4450f', 3);
      dot(path[path.length - 1], '#a4450f', 'arrival');
      const t = Math.min(clock, sol.t);
      if ($('animate').checked && sol.t > 0) {
        ring(MovingCircle.center(motion(), t), '#2e6b30', true);
        car(path[Math.round(t / sol.t * (path.length - 1))], '#0b5394');
      }
    }
    car(state.start, '#0b5394', 'start');
    dot(headingHandle(), '#7a9cc0');
  }

  function update() {
    $('radius-val').textContent = r.toFixed(2);
    $('size-val').textContent = R.toFixed(2);
    $('speed-val').textContent = v.toFixed(2);
    sol = MovingCircle.solve(state.start, motion(), r);
    path = sol ? MovingCircle.sample(state.start, sol.path, r) : [];
    $('word-out').textContent = sol ? sol.path.word || '(zero length)' : 'none found';
    $('len-out').textContent = sol ? sol.t.toFixed(3) : '--';
    $('note-out').textContent = !sol ? ''
      : sol.jump ? 'The time shown is a lower bound.'
      : sol.swept ? 'The circle passes over the start, so the earliest time is not guaranteed.' : '';
    clock = 0; render();
  }

  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function frame(now) {
    if (sol && last !== null && $('animate').checked) {
      clock += Math.min(0.05, (now - last) / 1000) * 2;
      if (clock > sol.t + 1.5) clock = 0;
      render();
    }
    last = now; requestAnimationFrame(frame);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: (t.clientX - b.left - width() / 2) / k(), y: (width() / 2 - t.clientY + b.top) / k() }; };
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) < 0.4;
  function down(e) {
    const p = at(e);
    drag = near(p, headingHandle()) ? 'turn' : near(p, courseHandle()) ? 'course'
      : near(p, state.start) ? 'start' : near(p, state.circle) ? 'circle' : null;
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), x = Math.max(-HALF, Math.min(HALF, p.x)), y = Math.max(-HALF, Math.min(HALF, p.y));
    if (drag === 'turn') state.start.th = Math.atan2(p.y - state.start.y, p.x - state.start.x);
    else if (drag === 'course') state.course = Math.atan2(p.y - state.circle.y, p.x - state.circle.x);
    else Object.assign(state[drag], { x, y });
    schedule();
  }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);

  function read() {
    r = parseFloat($('radius').value);
    R = parseFloat($('size').value);
    v = parseFloat($('speed').value);
  }
  ['radius', 'size', 'speed'].forEach((id) => $(id).addEventListener('input', () => { read(); schedule(); }));
  $('animate').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    ['radius', 'size', 'speed'].forEach((id) => { $(id).value = $(id).defaultValue; });
    state = init(); read(); update();
  });

  read(); resize(); update(); requestAnimationFrame(frame);
})();
