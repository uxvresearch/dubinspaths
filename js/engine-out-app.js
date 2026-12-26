// Visualizer for the engine-out glide planner.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const prof = $('profile'), px = prof.getContext('2d');
  const XMIN = -3000, SPAN = 14000; // meters; the map is square
  const ac = EngineOut.aircraft();

  const initial = () => ({
    start: { x: 0, y: 0 },
    goal: { x: 7000, y: 1000 },
    hills: [
      { x: 3500, y: 300, w: 900, d: 2600 },
      { x: 5600, y: 2100, w: 1400, d: 900 },
      { x: 2300, y: -2700, w: 1500, d: 1100 },
    ],
  });
  let scene = initial(), result = null, drag = null, pending = false;

  const poly = (b) => [
    { x: b.x - b.w / 2, y: b.y - b.d / 2 }, { x: b.x + b.w / 2, y: b.y - b.d / 2 },
    { x: b.x + b.w / 2, y: b.y + b.d / 2 }, { x: b.x - b.w / 2, y: b.y + b.d / 2 }];
  const obstacles = () => scene.hills.map((b, i) => ({ poly: poly(b), h: +$('h' + (i + 1)).value }));
  const wind = () => {
    const w = +$('wind').value, a = +$('dir').value * Math.PI / 180;
    return { x: w * Math.cos(a), y: w * Math.sin(a) };
  };
  const z0 = () => +$('alt').value;
  const margin = () => +$('clearance').value;

  function fit(c, ctx2) {
    const dpr = window.devicePixelRatio || 1, r = c.getBoundingClientRect();
    c.width = r.width * dpr; c.height = r.height * dpr;
    ctx2.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx2.clearRect(0, 0, r.width, r.height);
    return r;
  }

  function line(c, pts, color, lw, dash) {
    c.strokeStyle = color; c.lineWidth = lw; c.setLineDash(dash || []); c.beginPath();
    pts.forEach((q, i) => (i ? c.lineTo(q[0], q[1]) : c.moveTo(q[0], q[1])));
    c.stroke(); c.setLineDash([]);
  }

  const scale = () => canvas.getBoundingClientRect().width / SPAN;
  const map = (p) => [(p.x - XMIN) * scale(), (SPAN / 2 - p.y) * scale()];

  function drawMap() {
    const r = fit(canvas, ctx), obs = obstacles();
    for (let g = -7000; g <= 11000; g += 1000) {
      line(ctx, [map({ x: g, y: -7000 }), map({ x: g, y: 7000 })], '#dddddd', 1);
      line(ctx, [map({ x: XMIN, y: g }), map({ x: XMIN + SPAN, y: g })], '#dddddd', 1);
    }
    // region reached by one straight glide
    const edge = [];
    for (let i = 0; i <= 360; i++) {
      const a = i * Math.PI / 180;
      const d = EngineOut.reach(ac, wind(), obs, margin(), scene.start, z0(), a);
      edge.push(map({ x: scene.start.x + d * Math.cos(a), y: scene.start.y + d * Math.sin(a) }));
    }
    ctx.fillStyle = 'rgba(11, 83, 148, 0.08)';
    ctx.beginPath(); edge.forEach((q, i) => (i ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]))); ctx.fill();
    line(ctx, edge, '#0b5394', 1, [4, 4]);
    obs.forEach((o, i) => {
      const pts = o.poly.map(map);
      ctx.fillStyle = 'rgba(85, 85, 85, 0.3)';
      ctx.beginPath(); pts.forEach((q, j) => (j ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]))); ctx.fill();
      line(ctx, [...pts, pts[0]], '#555555', 1.2);
      const c = map(scene.hills[i]);
      ctx.fillStyle = '#1c1c1c'; ctx.font = '12px serif'; ctx.fillText((i + 1) + ': ' + o.h + ' m', c[0] - 22, c[1] + 4);
    });
    if (result) line(ctx, result.path.map(map), '#a4450f', 3);
    const dot = (p, color, label) => {
      const q = map(p);
      ctx.fillStyle = color; ctx.beginPath(); ctx.arc(q[0], q[1], 7, 0, 2 * Math.PI); ctx.fill();
      ctx.font = '600 13px serif'; ctx.fillText(label, q[0] + 9, q[1] - 8);
    };
    dot(scene.start, '#2e6b30', 'engine out');
    dot(scene.goal, '#0b5394', 'landing site');
    // wind arrow
    const w = wind(), x = r.width - 45, y = 45;
    const tip = [x + w.x * 3, y - w.y * 3];
    line(ctx, [[x, y], tip], '#1c1c1c', 2);
    ctx.fillStyle = '#1c1c1c'; ctx.beginPath(); ctx.arc(tip[0], tip[1], 3, 0, 2 * Math.PI); ctx.fill();
    ctx.font = '12px serif'; ctx.fillText('wind', x - 14, y + 44);
  }

  // Altitude along the path, with the heights of the obstacles that lie below.
  function drawProfile(legs) {
    const r = fit(prof, px);
    px.font = '12px serif'; px.fillStyle = '#444444';
    if (!result) return;
    const total = legs.reduce((s, l) => s + l.length, 0) || 1, top = z0() * 1.08;
    const at = (d, z) => [44 + (r.width - 54) * d / total, r.height - 22 - (r.height - 32) * z / top];
    let d = 0;
    legs.forEach((l, i) => {
      const a = result.path[i], b = result.path[i + 1];
      for (const o of obstacles()) {
        const c = EngineOut.clip(a, b, o.poly);
        if (!c) continue;
        const p = at(d + c[0] * l.length, o.h), q = at(d + c[1] * l.length, 0);
        px.fillStyle = 'rgba(85, 85, 85, 0.3)'; px.fillRect(p[0], p[1], q[0] - p[0], q[1] - p[1]);
      }
      d += l.length;
    });
    let along = 0, lost = 0;
    const straight = [at(0, z0())], turned = [at(0, z0())];
    legs.forEach((l, i) => {
      lost += l.turnLoss;
      turned.push(at(along, result.path[i].z - lost));
      along += l.length;
      straight.push(at(along, result.path[i + 1].z));
      turned.push(at(along, result.path[i + 1].z - lost));
    });
    line(px, [at(0, top), at(0, 0), at(total, 0)], '#888888', 1);
    line(px, turned, '#555555', 1.5, [5, 4]);
    line(px, straight, '#a4450f', 2.5);
    px.fillStyle = '#444444';
    px.fillText(z0() + ' m', 4, at(0, z0())[1] + 4);
    px.fillText('0', 30, at(0, 0)[1] + 4);
    px.fillText('distance over the ground from 0 to ' + (total / 1000).toFixed(2) + ' km', 48, r.height - 5);
  }

  function readout(legs) {
    const out = $('readout');
    if (!result) {
      out.textContent = 'The landing site is not reachable from this altitude with straight glides.';
      return;
    }
    const last = result.path[result.path.length - 1];
    const turns = legs.reduce((s, l) => s + l.turnLoss, 0);
    const text = legs.map((l, i) => 'leg ' + (i + 1) + ': ' + (l.length / 1000).toFixed(2) + ' km, airspeed ' +
      l.v.toFixed(1) + ' m/s, loss ' + l.loss.toFixed(0) + ' m');
    text.push('arrival height: ' + last.z.toFixed(0) + ' m', 'turn estimate: ' + turns.toFixed(0) + ' m',
      'arrival height with turns: ' + (last.z - turns).toFixed(0) + ' m');
    // clearance check with the turn losses included
    let lost = 0, low = last.z - turns < 0;
    legs.forEach((l, i) => {
      lost += l.turnLoss;
      const a = result.path[i], b = result.path[i + 1];
      if (!EngineOut.clear(obstacles(), margin(), a, a.z - lost, b, l.loss)) low = true;
    });
    if (low) text.push('With the turn losses, this path violates a height limit.');
    out.textContent = text.join('\n');
  }

  function solve() {
    pending = false;
    for (const [id, unit] of [['alt', ' m'], ['wind', ' m/s'], ['dir', ' deg'], ['clearance', ' m'], ['h1', ' m'], ['h2', ' m'], ['h3', ' m']]) {
      $(id + '-val').textContent = $(id).value + unit;
    }
    $('use-clearance').textContent = margin() + ' m';
    result = EngineOut.plan(ac, wind(), obstacles(), margin(), scene.start, z0(), scene.goal, drag ? 150 : 600);
    const legs = result ? EngineOut.legs(ac, wind(), result.path) : [];
    drawMap(); drawProfile(legs); readout(legs);
  }

  function schedule() {
    if (pending) return;
    pending = true;
    setTimeout(solve, 16);
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: XMIN + (t.clientX - rect.left) / scale(), y: SPAN / 2 - (t.clientY - rect.top) / scale() };
  }
  function down(e) {
    const p = pointer(e), near = (q) => Math.hypot(p.x - q.x, p.y - q.y) * scale() < 16;
    drag = [scene.start, scene.goal].find(near) ||
      scene.hills.find((b) => Math.abs(p.x - b.x) < b.w / 2 && Math.abs(p.y - b.y) < b.d / 2) || null;
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = pointer(e), clamp = (v, a, b) => Math.round(Math.max(a, Math.min(b, v)) / 50) * 50;
    drag.x = clamp(p.x, XMIN, XMIN + SPAN);
    drag.y = clamp(p.y, -SPAN / 2, SPAN / 2);
    schedule();
  }
  function up() { if (drag) { drag = null; schedule(); } }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', schedule);
  for (const id of ['alt', 'wind', 'dir', 'clearance', 'h1', 'h2', 'h3']) $(id).addEventListener('input', schedule);
  $('reset-btn').addEventListener('click', () => {
    for (const id of ['alt', 'wind', 'dir', 'clearance', 'h1', 'h2', 'h3']) $(id).value = $(id).defaultValue;
    scene = initial(); schedule();
  });

  solve();
})();
