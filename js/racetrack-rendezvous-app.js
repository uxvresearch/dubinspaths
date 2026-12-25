// Visualizer for the rendezvous with a point moving on a racetrack.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 7, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => ({ start: { x: -4, y: -3.5, th: 0.5 }, center: { x: 0.5, y: 0.5 } });
  let state, sol = null, path = [], clock = 0, last = null;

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

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    const lap = Racetrack.lap(state);
    line(Array.from({ length: 241 }, (_, i) => Racetrack.pose(state, i * lap / 240)), '#2e6b30', 2);
    mark(state.center, '#2e6b30', 'center');
    mark(Racetrack.pointPose(state, 0), '#2e6b30', 'initial point');
    if (sol) {
      line(path, '#a4450f', 3);
      mark(sol.end, '#a4450f', 'rendezvous');
      const i = Math.min(path.length - 1, Math.floor(clock / sol.t * (path.length - 1)));
      const moving = Racetrack.pointPose(state, Math.min(clock, sol.t));
      mark({ x: moving.x, y: moving.y }, '#2e6b30');
      mark(path[i], '#0b5394');
    }
    mark(state.start, '#0b5394', 'start');
    mark(handle(), '#7a9cc0');
    $('word-out').textContent = sol ? sol.word : 'none found within the time limit';
    $('len-out').textContent = sol ? sol.t.toFixed(3) : '--';
  }

  function update() {
    sol = Racetrack.solve(state.start, state, state.r);
    path = sol ? DubinsCore.samplePath(state.start, sol.word, sol.tpq, state.r, 0.05) : [];
    clock = 0; render();
  }

  function frame(now) {
    if (sol && last !== null && $('animate').checked) {
      clock += Math.min(0.05, (now - last) / 1000) * 2;
      if (clock > sol.t + 1.5) clock = 0;
      render();
    }
    last = now; requestAnimationFrame(frame);
  }

  function readInputs() {
    document.querySelectorAll('input[type=range]').forEach((s) => {
      const value = parseFloat(s.value);
      if (s.dataset.key) state[s.dataset.key] = value;
      $(s.id + '-val').textContent = s.step === '1' ? String(value) : value.toFixed(2);
    });
    state.dir = Number($('direction').value);
    state.rot = parseFloat($('rotation').value) * Math.PI / 180;
    state.s0 = parseFloat($('phase').value) / 100 * Racetrack.lap(state);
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
    drag = near(p, handle()) ? 'turn' : near(p, state.start) ? 'start' : near(p, state.center) ? 'center' : null;
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), x = Math.max(-HALF, Math.min(HALF, p.x)), y = Math.max(-HALF, Math.min(HALF, p.y));
    if (drag === 'turn') state.start.th = Math.atan2(p.y - state.start.y, p.x - state.start.x);
    else Object.assign(state[drag], { x, y });
    update();
  }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);
  document.querySelectorAll('.controls input[type=range], .controls select').forEach((c) => c.addEventListener('input', () => { readInputs(); update(); }));
  $('reset-btn').addEventListener('click', () => {
    document.querySelectorAll('input[type=range]').forEach((s) => { s.value = s.defaultValue; });
    $('direction').value = '1'; Object.assign(state, init()); readInputs(); update();
  });

  state = init(); readInputs(); update(); resize(); requestAnimationFrame(frame);
})();
