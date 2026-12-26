// Visualizer for sailplane paths with a quadratic glide polar.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const hist = $('history'), hx = hist.getContext('2d');

  // goal is in units of the turn radius at the speed to fly
  let goal = { x: 0, y: 1 }, p = null, cands = [], dub = null, view = null, drag = false, pending = false;

  const radius = () => p.vStf / p.u;
  const heading = () => +$('th').value * Math.PI / 180;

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

  const chosen = () => cands[+$('cand').value] || cands[0];

  function labels() {
    $('x-val').textContent = goal.x.toFixed(2);
    $('y-val').textContent = goal.y.toFixed(2);
    $('x').value = goal.x;
    $('y').value = goal.y;
    $('th-val').textContent = $('th').value + ' deg';
    $('rate-val').textContent = $('rate').value + ' deg/s';
    $('use-rate').textContent = $('rate').value + ' deg/s';
    $('use-r').textContent = radius().toFixed(0) + ' m';
  }

  function draw() {
    const r = fit(canvas, ctx), R = radius();
    const path = chosen() ? SoaringPaths.sample(p, chosen()) : [];
    const dpts = DubinsCore.samplePath({ x: 0, y: 0, th: 0 }, dub.word, dub.tpq, dub.radius, dub.radius / 40);
    if (!drag || !view) {
      const all = [{ x: 0, y: 0 }, { x: goal.x, y: goal.y }, ...path.map((q) => ({ x: q.x / R, y: q.y / R })),
        ...dpts.map((q) => ({ x: q.x / R, y: q.y / R }))];
      const xs = all.map((q) => q.x), ys = all.map((q) => q.y);
      const span = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys), 3) * 1.15;
      view = { cx: (Math.max(...xs) + Math.min(...xs)) / 2, cy: (Math.max(...ys) + Math.min(...ys)) / 2, span };
    }
    const k = r.width / view.span;
    view.k = k;
    view.map = (x, y) => [r.width / 2 + (x - view.cx) * k, r.height / 2 - (y - view.cy) * k];
    for (let g = -20; g <= 20; g++) {
      line(ctx, [view.map(g, -20), view.map(g, 20)], g ? '#dddddd' : '#999999', 1);
      line(ctx, [view.map(-20, g), view.map(20, g)], g ? '#dddddd' : '#999999', 1);
    }
    line(ctx, dpts.map((q) => view.map(q.x / R, q.y / R)), '#555555', 1.8, [6, 5]);
    if (path.length) line(ctx, path.map((q) => view.map(q.x / R, q.y / R)), '#a4450f', 3);
    const arrow = (x, y, th, color) => {
      const a = view.map(x, y);
      line(ctx, [a, [a[0] + 26 * Math.cos(th), a[1] - 26 * Math.sin(th)]], color, 3);
      ctx.fillStyle = color; ctx.beginPath(); ctx.arc(a[0], a[1], 6, 0, 2 * Math.PI); ctx.fill();
    };
    arrow(0, 0, 0, '#2e6b30');
    arrow(goal.x, goal.y, heading(), '#0b5394');

    const h = fit(hist, hx);
    if (!path.length) return;
    const T = path[path.length - 1].t, half = (h.height - 40) / 2;
    const panel = (top, f, lo, hi, label, color, marks) => {
      const map = (t, v) => [48 + (h.width - 58) * t / T, top + half - half * (v - lo) / (hi - lo)];
      line(hx, [map(0, hi), map(0, lo), map(T, lo)], '#888888', 1);
      for (const m of marks) line(hx, [map(0, m), map(T, m)], '#888888', 1, [4, 4]);
      line(hx, path.map((q) => map(q.t, f(q))), color, 2);
      hx.font = '12px serif'; hx.fillStyle = '#444444';
      hx.fillText(label, 54, top + 10);
      for (const m of marks) hx.fillText(m.toFixed(0), 14, map(0, m)[1] + 4);
    };
    const d = 180 / Math.PI;
    panel(6, (q) => q.v * 3.6, 70, 112, 'speed (km/h)', '#0b5394', [p.vStall * 3.6, p.vStf * 3.6]);
    panel(half + 18, (q) => q.turn * d, -1.25 * p.u * d, 1.25 * p.u * d, 'turn rate (deg/s)', '#a4450f', [-p.u * d, p.u * d]);
    hx.fillStyle = '#444444';
    hx.fillText('time from 0 to ' + T.toFixed(1) + ' s', h.width - 130, h.height - 4);
  }

  function readout() {
    const c = chosen();
    $('class-out').textContent = c ? c.type + ' (' + SoaringPaths.word(c) + ')' : 'none';
    $('loss-out').textContent = c ? c.loss.toFixed(2) + ' m' : 'none';
    $('dubins-out').textContent = dub.loss.toFixed(2) + ' m (' + dub.word + ')';
    $('status').textContent = c ? '' : 'No candidate was found for this goal.';
  }

  function solve() {
    pending = false;
    p = SoaringPaths.sailplane(+$('rate').value * Math.PI / 180);
    const R = radius(), g = { x: goal.x * R, y: goal.y * R, th: heading() };
    cands = SoaringPaths.plan(p, g);
    dub = SoaringPaths.dubins(p, g);
    $('cand').replaceChildren(...cands.map((c, i) => new Option(
      c.type + ' ' + SoaringPaths.word(c) + ', ' + c.loss.toFixed(1) + ' m', i)));
    labels(); readout(); draw();
  }

  function schedule() {
    if (pending) return;
    pending = true;
    setTimeout(solve, 30);
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return [t.clientX - rect.left, t.clientY - rect.top, rect.width];
  }
  function down(e) {
    const [x, y] = pointer(e), g = view.map(goal.x, goal.y);
    if (Math.hypot(x - g[0], y - g[1]) < 22) { drag = true; e.preventDefault(); }
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const [x, y, w] = pointer(e), clamp = (v) => Math.max(-5, Math.min(5, Math.round(v * 20) / 20));
    goal = { x: clamp(view.cx + (x - w / 2) / view.k), y: clamp(view.cy - (y - w / 2) / view.k) };
    schedule();
  }
  function up() { if (drag) { drag = false; schedule(); } }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', draw);
  for (const id of ['x', 'y']) $(id).addEventListener('input', () => { goal[id] = +$(id).value; schedule(); });
  for (const id of ['th', 'rate']) $(id).addEventListener('input', schedule);
  $('cand').addEventListener('change', () => { readout(); draw(); });

  function preset(x, y, th) {
    $('rate').value = $('rate').defaultValue;
    goal = { x, y }; $('th').value = th; schedule();
  }
  $('fig6').addEventListener('click', () => preset(0, 1, 120));
  $('fig7').addEventListener('click', () => preset(-3, 4, 0));
  $('fig8').addEventListener('click', () => preset(0, 2, -45));

  solve();
})();
