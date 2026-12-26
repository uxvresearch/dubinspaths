// Visualizer for energy-optimal glider paths with speed and load factor controls.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const hist = $('history'), hx = hist.getContext('2d');
  const vn = $('vn'), vx = vn.getContext('2d');
  const VMAX = 2;

  let goal = { x: -2, y: 4 }, fam = null, famKey = '', result = null, drag = false, timer = null, view = null;

  const params = () => ({ ld: +$('ld').value, nmax: +$('nmax').value, vmin: +$('vmin').value });
  const heading = () => +$('th').value * Math.PI / 180;
  const target = () => ({ x: goal.x, y: goal.y, th: heading() });

  function labels() {
    $('x-val').textContent = goal.x.toFixed(2);
    $('y-val').textContent = goal.y.toFixed(2);
    $('th-val').textContent = $('th').value + ' deg';
    for (const id of ['ld', 'nmax', 'vmin']) $(id + '-val').textContent = $(id).value;
    $('use-ld').textContent = $('ld').value;
    $('use-nmax').textContent = $('nmax').value;
    $('use-vmin').textContent = $('vmin').value;
    $('x').value = goal.x;
    $('y').value = goal.y;
  }

  function fit(c, ctx2) {
    const dpr = window.devicePixelRatio || 1, r = c.getBoundingClientRect();
    c.width = r.width * dpr; c.height = r.height * dpr;
    ctx2.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx2.clearRect(0, 0, r.width, r.height);
    return r;
  }

  function line(c, pts, color, lw, dash) {
    c.strokeStyle = color; c.lineWidth = lw; c.setLineDash(dash || []); c.beginPath();
    pts.forEach((p, i) => (i ? c.lineTo(p[0], p[1]) : c.moveTo(p[0], p[1])));
    c.stroke(); c.setLineDash([]);
  }

  function dubinsPoints(d) {
    return DubinsCore.samplePath({ x: 0, y: 0, th: 0 }, d.word, d.tpq, d.radius, 0.05);
  }

  function drawPath() {
    const r = fit(canvas, ctx);
    if (!drag || !view) {
      const all = [{ x: 0, y: 0 }, goal];
      if (result) all.push(...result.points, ...result.dub);
      const xs = all.map((p) => p.x), ys = all.map((p) => p.y);
      const span = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys), 2) * 1.2;
      view = { cx: (Math.max(...xs) + Math.min(...xs)) / 2, cy: (Math.max(...ys) + Math.min(...ys)) / 2, span };
    }
    const k = r.width / view.span;
    view.map = (p) => [r.width / 2 + (p.x - view.cx) * k, r.height / 2 - (p.y - view.cy) * k];
    view.k = k;
    for (let g = -30; g <= 30; g++) {
      line(ctx, [view.map({ x: g, y: -30 }), view.map({ x: g, y: 30 })], g ? '#dddddd' : '#999999', 1);
      line(ctx, [view.map({ x: -30, y: g }), view.map({ x: 30, y: g })], g ? '#dddddd' : '#999999', 1);
    }
    if (result && !drag) {
      line(ctx, result.dub.map(view.map), '#555555', 1.8, [6, 5]);
      line(ctx, result.points.map(view.map), '#a4450f', 3);
    }
    const arrow = (p, th, color) => {
      const a = view.map(p), b = [a[0] + 26 * Math.cos(th), a[1] - 26 * Math.sin(th)];
      line(ctx, [a, b], color, 3);
      ctx.fillStyle = color; ctx.beginPath(); ctx.arc(a[0], a[1], 6, 0, 2 * Math.PI); ctx.fill();
    };
    arrow({ x: 0, y: 0 }, 0, '#2e6b30');
    arrow(goal, heading(), '#0b5394');
  }

  // Speed and load factor versus arc length.
  function drawHistory() {
    const r = fit(hist, hx);
    hx.font = '12px serif'; hx.fillStyle = '#444444';
    if (!result) return;
    const pts = result.points, S = pts[pts.length - 1].s, q = params();
    const panel = (top, height, key, lo, hi, label, color) => {
      const map = (s, v) => [42 + (r.width - 52) * s / S, top + height - height * (v - lo) / (hi - lo)];
      line(hx, [map(0, hi), map(0, lo), map(S, lo)], '#888888', 1);
      line(hx, pts.map((p) => map(p.s, p[key])), color, 2);
      hx.fillText(hi.toFixed(2), 6, top + 10);
      hx.fillText(lo.toFixed(2), 6, top + height);
      hx.fillText(label, 48, top + 10);
    };
    const h = (r.height - 40) / 2;
    panel(6, h, 'v', q.vmin, Math.max(1.05, Math.sqrt(q.nmax) * q.vmin), 'speed v', '#0b5394');
    panel(h + 18, h, 'n', 1, q.nmax, 'load factor n', '#a4450f');
    hx.fillStyle = '#444444';
    hx.fillText('arc length s from 0 to ' + S.toFixed(2), r.width - 170, r.height - 4);
  }

  // Controls of the path on the constraint set of Fig. 3.
  function drawVN() {
    const r = fit(vn, vx);
    const q = params(), p2 = 1 / (q.vmin * q.vmin);
    const map = (v, n) => [40 + (r.width - 52) * (v - 0.5) / (VMAX + 0.1 - 0.5),
      r.height - 28 - (r.height - 40) * (n - 0.9) / (q.nmax + 0.1 - 0.9)];
    const range = (a, b) => Array.from({ length: 41 }, (_, i) => a + (b - a) * i / 40);
    const vc = Math.sqrt(q.nmax / p2);
    line(vx, [...range(q.vmin, vc).map((v) => map(v, p2 * v * v)), map(VMAX, q.nmax), map(VMAX, 1), map(q.vmin, 1)], '#1c1c1c', 1.5);
    // extremal locus v^4 + n^2 = 2
    const vlim = Math.pow(2 / (1 + p2 * p2), 0.25);
    line(vx, range(vlim, 1).map((v) => map(v, Math.sqrt(2 - v ** 4))), '#555555', 1.5, [4, 4]);
    if (result) line(vx, result.points.map((p) => map(p.v, p.n)), '#a4450f', 4);
    vx.font = '12px serif'; vx.fillStyle = '#444444';
    vx.fillText('speed v', r.width - 56, r.height - 6);
    vx.fillText('n', 8, 16);
    for (const v of [q.vmin, 1, VMAX]) vx.fillText(v.toFixed(2), map(v, 1)[0] - 10, r.height - 10);
    for (const n of [1, q.nmax]) vx.fillText(n.toFixed(1), 10, map(0.5, n)[1] + 4);
  }

  function draw() { labels(); drawPath(); drawHistory(); drawVN(); }

  function solve() {
    const q = params(), key = JSON.stringify(q), goalNow = target();
    const m = GliderEnergy.model(q);
    if (key !== famKey) { fam = GliderEnergy.family(m, 22); famKey = key; }
    const sol = GliderEnergy.plan(fam, goalNow);
    const dub = GliderEnergy.dubins(m, goalNow);
    result = null;
    if (sol) {
      result = { sol, dub: dubinsPoints(dub), points: GliderEnergy.sample(m, sol, goalNow) };
      $('type-out').textContent = sol.type === 'extremal' ? 'single extremal' : 'turn, straight, turn';
      $('loss-out').textContent = sol.loss.toFixed(4);
      $('length-out').textContent = sol.length.toFixed(3);
      $('dubins-out').textContent = dub.loss.toFixed(4) + ' (' + dub.word + ', n = ' + dub.n.toFixed(2) + ')';
    } else {
      for (const id of ['type-out', 'loss-out', 'length-out', 'dubins-out']) $(id).textContent = 'none';
    }
    $('status').textContent = sol ? '' : 'No path was found for this goal.';
    draw();
  }

  function schedule() {
    $('status').textContent = 'Computing…';
    result = null;
    draw();
    clearTimeout(timer);
    timer = setTimeout(solve, 60);
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return [t.clientX - rect.left, t.clientY - rect.top];
  }
  function down(e) {
    const p = pointer(e), g = view.map(goal);
    if (Math.hypot(p[0] - g[0], p[1] - g[1]) < 22) { drag = true; result = null; e.preventDefault(); }
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = pointer(e), clamp = (v) => Math.max(-6, Math.min(6, Math.round(v * 20) / 20));
    goal = {
      x: clamp(view.cx + (p[0] - canvas.getBoundingClientRect().width / 2) / view.k),
      y: clamp(view.cy - (p[1] - canvas.getBoundingClientRect().height / 2) / view.k),
    };
    labels(); drawPath();
  }
  function up() { if (drag) { drag = false; schedule(); } }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', draw);

  for (const id of ['x', 'y', 'th', 'ld', 'nmax', 'vmin']) {
    $(id).addEventListener('input', () => {
      if (id === 'x' || id === 'y') goal[id] = +$(id).value;
      labels();
    });
    $(id).addEventListener('change', schedule);
  }

  function preset(x, y, th) {
    for (const id of ['ld', 'nmax', 'vmin']) $(id).value = $(id).defaultValue;
    goal = { x, y }; $('th').value = th; schedule();
  }
  $('fig9').addEventListener('click', () => preset(0, -0.5, 180));
  $('fig11').addEventListener('click', () => preset(-2, 4, -45));
  $('fig12').addEventListener('click', () => preset(1.1, 2, 0));

  draw();
  schedule();
})();
