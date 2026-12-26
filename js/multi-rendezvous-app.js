// Visualizer for the rendezvous of several Dubins cars.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 8, TAU = 2 * Math.PI;
  const COLORS = ['#a4450f', '#0b5394', '#38761d', '#741b47', '#7f6000'];
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });

  const START = [
    { x: -6, y: -3, th: 0 }, { x: 5.5, y: -4, th: 2.4 }, { x: 1, y: 6, th: 3.4 },
    { x: -5.5, y: 4.5, th: -0.6 }, { x: 6.5, y: 2.5, th: 1.8 },
  ];
  let vehicles, dest, result = null, drag = null;

  const r = () => parseFloat($('radius').value);
  const count = () => parseInt($('count').value, 10);

  function line(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dash || []);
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
  function arrow(c, color) {
    const p = toScreen(c), len = 0.028 * width();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-c.th); ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.55); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.55);
    ctx.fill(); ctx.restore();
  }
  const handle = (c) => ({ x: c.x + 1.1 * Math.cos(c.th), y: c.y + 1.1 * Math.sin(c.th) });
  function dot(q, color, radius) {
    const p = toScreen(q);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, radius, 0, TAU); ctx.fill();
  }

  // Points of a path together with the arc length at each point.
  function sample(start, segs) {
    const out = [{ ...start, s: 0 }];
    let p = start, s = 0;
    for (const [kind, length, rho] of segs) {
      const n = Math.max(1, Math.ceil(length / 0.05));
      for (let i = 1; i <= n; i++) out.push({ ...CoopTiming.advance(p, [kind, length * i / n, rho]), s: s + length * i / n });
      p = out[out.length - 1]; s += length;
    }
    return out;
  }

  function render() {
    grid();
    const t = parseFloat($('time').value) / 1000 * result.time;
    vehicles.slice(0, count()).forEach((v, i) => {
      const color = COLORS[i], segs = result.paths[i];
      let now = v;
      if (segs) {
        const pts = sample(v, segs);
        line(pts, color, 2.5);
        now = pts.find((q) => q.s >= t - 1e-9) || pts[pts.length - 1];
      }
      line([v, handle(v)], '#999999', 1);
      dot(handle(v), '#999999', 5);
      arrow(v, color);
      if (t > 0) dot(now, color, 6);
      const p = toScreen(v);
      ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(String(i + 1), p.x + 8, p.y - 8);
      const th = result.headings[i];
      line([{ x: dest.x - 0.9 * Math.cos(th), y: dest.y - 0.9 * Math.sin(th) }, dest], color, 1.5, [4, 3]);
    });
    dot(dest, '#222222', 7);
    $('time-val').textContent = t.toFixed(2);
    $('time-out').textContent = result.time.toFixed(3) + ' units';
    $('phi-out').textContent = (result.phi * 360 / TAU).toFixed(1) + '°';
    $('table-out').innerHTML = result.paths.map((segs, i) =>
      `<div style="color:${COLORS[i]}">vehicle ${i + 1}: heading ${(result.headings[i] * 360 / TAU).toFixed(1)}&deg;, ` +
      `shortest ${result.shortest[i].toFixed(2)}` + (segs ? '' : ' (no path constructed)') + '</div>').join('');
    $('far-out').textContent = result.far ? 'yes' : 'no';
  }

  // While a marker is dragged, a coarser grid of rotations is used.
  function update() {
    result = Rendezvous.solve(vehicles.slice(0, count()).map((v) => ({ ...v })), dest, r(),
      { mode: $('mode').value, step: (drag === null ? 1 : 4) * Math.PI / 180 });
    $('radius-val').textContent = r().toFixed(2);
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

  function world(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    return { x: clamp((t.clientX - rect.left - width() / 2) / k()), y: clamp((width() / 2 - t.clientY + rect.top) / k()) };
  }
  function down(e) {
    const q = world(e), reach = Math.max(14 / k(), 0.4);
    const near = (p) => Math.hypot(q.x - p.x, q.y - p.y) < reach;
    let hit = near(dest) ? { dest: true } : null;
    for (let i = 0; i < count() && !hit; i++) {
      if (near(vehicles[i])) hit = { i };
      else if (near(handle(vehicles[i]))) hit = { i, turn: true };
    }
    if (hit) { drag = hit; e.preventDefault(); }
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const q = world(e);
    if (drag.dest) dest = q;
    else if (drag.turn) vehicles[drag.i].th = Math.atan2(q.y - vehicles[drag.i].y, q.x - vehicles[drag.i].x);
    else Object.assign(vehicles[drag.i], q);
    schedule();
  }
  function up() { if (drag) { drag = null; schedule(); } }

  function reset() {
    vehicles = START.map((v) => ({ ...v }));
    dest = { x: 0, y: 0 };
  }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', schedule);
  $('count').addEventListener('change', update);
  $('mode').addEventListener('change', update);
  $('time').addEventListener('input', render);
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    $('count').value = '3';
    $('mode').value = 'best';
    $('time').value = '0';
    reset(); update();
  });

  reset(); resize(); update();
})();
