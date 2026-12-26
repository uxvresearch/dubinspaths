// Visualizer for conflict-based search with car-like vehicles.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const P = CarMapf.P;
  const COLORS = ['#0072b2', '#d55e00', '#009e73', '#cc79a7'];
  const pose = (x, y, deg) => ({ x, y, th: deg * Math.PI / 180 });
  const agent = (a, b) => ({ start: pose(...a), goal: pose(...b) });
  const PRESETS = {
    crossing: () => ({
      agents: [agent([4, 15, 0], [25, 15, 0]), agent([15, 4, 90], [15, 25, 90]), agent([26, 21, 180], [5, 21, 180])],
      obstacles: [],
    }),
    headon: () => ({
      agents: [agent([5, 15, 0], [24, 15, 0]), agent([25, 15, 180], [6, 15, 180])],
      obstacles: [{ x: 15, y: 22, r: 1 }, { x: 15, y: 8, r: 1 }],
    }),
    four: () => ({
      agents: [agent([4, 10, 0], [26, 20, 0]), agent([26, 20, 180], [4, 10, 180]),
        agent([4, 21, 0], [25, 7, 0]), agent([21, 26, -90], [11, 4, -90])],
      obstacles: [{ x: 15, y: 15, r: 2 }],
    }),
  };

  let world = PRESETS.crossing(), result = null, tau = null, drag = null, frame = null, last = 0;
  const size = () => canvas.getBoundingClientRect().width;
  const k = () => size() / P.size;
  const screen = (p) => ({ x: p.x * k(), y: size() - p.y * k() });
  const steps = () => (result && result.paths ? Math.max(...result.paths.map((p) => p.steps.length)) : 0);

  function solve() {
    stop();
    tau = null;
    result = CarMapf.solve(world.agents, world.obstacles, +$('delay').value);
    $('time').value = $('time').max;
    const ok = !!result.paths;
    $('status-out').textContent = ok ? 'conflict-free paths found' : result.reason;
    $('total-out').textContent = ok ? result.paths.reduce((a, p) => a + p.length, 0).toFixed(1) + ' m' : '–';
    $('make-out').textContent = ok ? steps() + ' time steps' : '–';
    $('node-out').textContent = result.nodes;
    $('veh-out').innerHTML = !ok ? '' : result.paths.map((p, i) =>
      `<div style="color:${COLORS[i]}">${i + 1}: ${p.length.toFixed(1)} m, arrives at step ${p.steps.length}</div>`).join('');
    draw();
  }

  function body(q, color, filled) {
    const p = screen(q), s = k();
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-q.th);
    ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.rect(-P.back * s, -P.width / 2 * s, (P.back + P.front) * s, P.width * s);
    if (filled) { ctx.globalAlpha = 0.45; ctx.fill(); ctx.globalAlpha = 1; }
    ctx.stroke();
    ctx.beginPath();                            // heading
    ctx.moveTo(0.4 * s, -0.5 * s); ctx.lineTo(1.4 * s, 0); ctx.lineTo(0.4 * s, 0.5 * s);
    ctx.stroke();
    ctx.restore();
  }

  const handleOf = (q) => screen({ x: q.x + 3 * Math.cos(q.th), y: q.y + 3 * Math.sin(q.th) });

  function draw() {
    const w = size();
    ctx.clearRect(0, 0, w, w);
    ctx.strokeStyle = '#dddddd'; ctx.lineWidth = 1;
    ctx.beginPath();
    for (let g = 0; g <= P.size; g += 5) {
      ctx.moveTo(g * k(), 0); ctx.lineTo(g * k(), w);
      ctx.moveTo(0, g * k()); ctx.lineTo(w, g * k());
    }
    ctx.stroke();
    ctx.fillStyle = '#888888';
    for (const o of world.obstacles) {
      const p = screen(o);
      ctx.beginPath(); ctx.arc(p.x, p.y, o.r * k(), 0, 2 * Math.PI); ctx.fill();
    }
    if (result && result.paths) {
      result.paths.forEach((path, i) => {
        ctx.strokeStyle = COLORS[i]; ctx.lineWidth = 2.2;
        const n = path.steps.length;
        for (let t = 0; t < n; t++) {
          ctx.setLineDash(path.steps[t].s < 0 ? [6, 5] : []);   // reverse is dashed
          ctx.beginPath();
          for (let j = 0; j <= 6; j++) {
            const p = screen(CarMapf.poseAt(path, Math.min(n, t + j / 6 * 0.99999)));
            if (j) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y);
          }
          ctx.stroke();
        }
        ctx.setLineDash([]);
      });
    }
    world.agents.forEach((a, i) => {
      for (const [q, name] of [[a.start, 'start '], [a.goal, 'goal ']]) {
        ctx.setLineDash(name === 'goal ' ? [4, 4] : []);
        body(q, COLORS[i], false);
        ctx.setLineDash([]);
        const h = handleOf(q), p = screen(q);
        ctx.fillStyle = COLORS[i];
        ctx.globalAlpha = 0.5; ctx.beginPath(); ctx.arc(h.x, h.y, 5, 0, 2 * Math.PI); ctx.fill(); ctx.globalAlpha = 1;
        ctx.font = '600 13px sans-serif';
        ctx.fillText(name + (i + 1), p.x - 18, p.y - 1.5 * k());
      }
    });
    if (result && result.paths && tau !== null) result.paths.forEach((p, i) => body(CarMapf.poseAt(p, tau), COLORS[i], true));
    $('time-val').textContent = result && result.paths ? (tau === null ? steps() : tau).toFixed(1) : '–';
  }

  function stop() {
    if (frame !== null) cancelAnimationFrame(frame);
    frame = null;
    $('play-btn').textContent = 'Play';
  }
  function tick(now) {
    tau = Math.min(steps(), tau + Math.min(0.1, (now - last) / 1000) * 3);
    last = now;
    $('time').value = Math.round(tau / steps() * $('time').max);
    draw();
    if (tau < steps()) frame = requestAnimationFrame(tick);
    else { frame = null; $('play-btn').textContent = 'Play'; }
  }
  $('play-btn').addEventListener('click', () => {
    if (frame !== null) { stop(); return; }
    if (!steps()) return;
    if (tau === null || tau >= steps()) tau = 0;
    $('play-btn').textContent = 'Pause';
    last = performance.now();
    frame = requestAnimationFrame(tick);
  });
  $('time').addEventListener('input', () => {
    if (!steps()) return;
    stop();
    tau = steps() * $('time').value / $('time').max;
    draw();
  });
  $('preset').addEventListener('change', () => { world = PRESETS[$('preset').value](); solve(); });
  $('delay').addEventListener('change', solve);
  $('reset-btn').addEventListener('click', () => {
    $('preset').value = 'crossing'; $('delay').value = '1';
    world = PRESETS.crossing(); solve();
  });

  // Dragging. The paths are computed when the marker is released.
  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  function down(e) {
    const pt = pointer(e), near = (p, d) => Math.hypot(pt.x - p.x, pt.y - p.y) < d;
    const poses = world.agents.flatMap((a) => [a.start, a.goal]);
    let q = poses.find((p) => near(handleOf(p), 10));
    if (q) drag = { q, rotate: true };
    else {
      q = poses.find((p) => near(screen(p), Math.max(14, 1.2 * k())))
        || world.obstacles.find((o) => near(screen(o), o.r * k()));
      if (q) drag = { q, rotate: false };
    }
    if (drag) { e.preventDefault(); stop(); result = null; tau = null; draw(); }
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const pt = pointer(e), x = pt.x / k(), y = (size() - pt.y) / k();
    const clamp = (v) => Math.max(0.5, Math.min(P.size - 0.5, v));
    if (drag.rotate) drag.q.th = Math.atan2(y - drag.q.y, x - drag.q.x);
    else { drag.q.x = clamp(x); drag.q.y = clamp(y); }
    draw();
  }
  function up() { if (drag) { drag = null; solve(); } }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = size();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
  }
  window.addEventListener('resize', resize);
  resize();
  solve();
})();
