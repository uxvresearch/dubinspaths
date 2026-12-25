// Visualizer for time-optimal differential drive trajectories.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => ({ start: { x: -3, y: -1, th: 2 }, goal: { x: 2, y: 1.5, th: 0.3 } });
  let state = init(), sol = null;

  function stroke(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  // Robot body of radius b with its two wheels and a heading mark.
  function robot(c, b, color, text) {
    const p = toScreen(c), R = b * k();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-c.th);
    ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(0, 0, R, 0, TAU); ctx.stroke();
    for (const side of [-1, 1]) ctx.fillRect(-0.4 * R, side * R - 3, 0.8 * R, 6);
    ctx.beginPath(); ctx.moveTo(R, 0); ctx.lineTo(R * 0.2, R * 0.4); ctx.lineTo(R * 0.2, -R * 0.4); ctx.fill();
    ctx.restore();
    if (text) { ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 10, p.y - 10); }
  }
  const handle = (c) => ({ x: c.x + 0.9 * Math.cos(c.th), y: c.y + 0.9 * Math.sin(c.th) });
  function dot(q) { const p = toScreen(q); ctx.fillStyle = '#999999'; ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, TAU); ctx.fill(); }
  const describe = ([kind, v]) => kind === 'T'
    ? (v > 0 ? 'left ' : 'right ') + '\\(' + (Math.abs(v) * 180 / Math.PI).toFixed(0) + '^\\circ\\)'
    : (v > 0 ? 'forward ' : 'backward ') + Math.abs(v).toFixed(2);

  function render() {
    const b = parseFloat($('width').value), f = parseFloat($('time').value);
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      stroke([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      stroke([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    let c = state.start;
    sol.segments.forEach(([kind, v]) => {
      if (kind === 'S') {
        const next = { x: c.x + v * Math.cos(c.th), y: c.y + v * Math.sin(c.th), th: c.th };
        stroke([c, next], v > 0 ? '#a4450f' : '#6a3d9a', 3, v > 0 ? [] : [8, 5]);
        c = next;
      } else {
        const p = toScreen(c);
        ctx.fillStyle = '#a4450f'; ctx.beginPath(); ctx.arc(p.x, p.y, 4, 0, TAU); ctx.fill();
        c = { x: c.x, y: c.y, th: c.th + v };
      }
    });
    robot(state.goal, b, '#2e6b30', 'goal');
    robot(state.start, b, '#0b5394', 'start');
    robot(DiffDrive.at(state.start, sol.segments, b, f * sol.time), b, '#a4450f');
    dot(handle(state.start)); dot(handle(state.goal));
    $('word-out').textContent = sol.segments.map(describe).join(', ') || 'no motion';
    $('len-out').textContent = sol.time.toFixed(3);
    $('time-val').textContent = (f * sol.time).toFixed(2);
  }

  function update() {
    const b = parseFloat($('width').value);
    $('width-val').textContent = b.toFixed(2);
    sol = DiffDrive.solve(state.start, state.goal, b); render();
  }
  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  let playing = null;
  function stop() { cancelAnimationFrame(playing); playing = null; $('play-btn').textContent = 'Play'; }
  function play() {
    if (playing) { stop(); return; }
    let last = null;
    if (parseFloat($('time').value) >= 1) $('time').value = 0;
    const step = (now) => {
      // one time unit of the trajectory per second
      const dt = last === null ? 0 : (now - last) / 1000; last = now;
      const f = Math.min(1, parseFloat($('time').value) + (sol.time > 0 ? dt / sol.time : 1));
      $('time').value = f; render();
      if (f < 1) playing = requestAnimationFrame(step); else stop();
    };
    $('play-btn').textContent = 'Pause';
    playing = requestAnimationFrame(step);
  }

  let drag = null;
  const at = (e) => { const r = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: (t.clientX - r.left - width() / 2) / k(), y: (width() / 2 - t.clientY + r.top) / k() }; };
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) < 0.4;
  function down(e) {
    const p = at(e);
    drag = null;
    for (const which of ['start', 'goal']) {
      if (near(p, handle(state[which]))) drag = { which, turn: true };
      else if (!drag && near(p, state[which])) drag = { which, turn: false };
    }
    if (drag) { stop(); e.preventDefault(); }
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
  $('width').addEventListener('input', () => { stop(); update(); });
  $('time').addEventListener('input', () => { stop(); render(); });
  $('play-btn').addEventListener('click', play);
  $('reset-btn').addEventListener('click', () => {
    stop(); $('width').value = $('width').defaultValue; $('time').value = $('time').defaultValue; state = init(); update();
  });

  update(); resize();
})();
