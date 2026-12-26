// Visualizer for lower bounds with Dubins gates.

(function () {
  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI, DEG = Math.PI / 180;
  const X0 = -1, X1 = 17, Y0 = -1, Y1 = 10, YMIN = 0, YMAX = 9, MAX = 6;
  const START = { x: 0, y: 4.5 }, GOAL = { x: 16, y: 4.5 };
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const plot = $('history'), pctx = plot.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (X1 - X0);
  const toScreen = (p) => ({ x: (p.x - X0) * k(), y: (Y1 - p.y) * k() });

  const init = () => [{ x: 3.5, y: 5.2, radius: 1.8 }, { x: 6.5, y: 2.6, radius: 2 },
    { x: 9.5, y: 6, radius: 2.2 }, { x: 12.8, y: 3.6, radius: 1.8 }];
  let discs = init(), records = [], solver = null, shown = 0, follow = true, drag = null, timer = null, trivial = 0;

  const rho = () => parseFloat($('radius').value);
  const problem = () => ({
    start: { ...START, th: parseFloat($('start-heading').value) * DEG },
    goal: { ...GOAL, th: parseFloat($('goal-heading').value) * DEG },
    discs, r: rho(), yMin: YMIN, yMax: YMAX,
  });

  function line(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function dot(q, radius, color) {
    const p = toScreen(q);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, radius, 0, TAU); ctx.fill();
  }

  function pose(q, deg, name) {
    const th = deg * DEG, p = toScreen(q);
    line([q, { x: q.x + 0.7 * Math.cos(th), y: q.y + 0.7 * Math.sin(th) }], '#0b5394', 2.5);
    dot(q, 5, '#0b5394');
    ctx.font = '600 13px serif'; ctx.textAlign = 'center'; ctx.fillText(name, p.x, p.y + 18); ctx.textAlign = 'start';
  }

  function render() {
    const w = width(), h = w * (Y1 - Y0) / (X1 - X0);
    ctx.clearRect(0, 0, w, h);
    line([{ x: START.x, y: YMIN }, { x: GOAL.x, y: YMIN }], '#aaaaaa', 1);
    line([{ x: START.x, y: YMAX }, { x: GOAL.x, y: YMAX }], '#aaaaaa', 1);
    for (const d of discs) {
      const p = toScreen(d);
      ctx.fillStyle = '#bdb8ac'; ctx.beginPath(); ctx.arc(p.x, p.y, d.radius * k(), 0, TAU); ctx.fill();
    }
    const rec = records[shown];
    if (rec) {
      if ($('show-gates').checked) {
        for (const l of rec.lines) {
          for (const [y0, y1] of l.segments) {
            line([{ x: l.x, y: y0 }, { x: l.x, y: y1 }], '#3d7a4a', 1.4);
            for (const y of [y0, y1]) line([{ x: l.x - 0.12, y }, { x: l.x + 0.12, y }], '#3d7a4a', 1.4);
          }
        }
      }
      for (const leg of rec.legs) line(leg.pts, '#a4440f', 2.8);
      // A jump at a gate is drawn dotted between the arrival and departure points.
      for (const j of rec.jumps) {
        const a = { x: j.x, y: j.ya }, b = { x: j.x, y: j.yd };
        if (j.dy > 0.02) line([a, b], '#a4440f', 2, [2, 4]);
        if (j.dy > 0.02 || j.dth > 2 * DEG) {
          for (const [q, th] of [[a, j.tha], [b, j.thd]]) {
            line([q, { x: q.x + 0.5 * Math.cos(th), y: q.y + 0.5 * Math.sin(th) }], '#222222', 1.6);
            dot(q, 3, '#222222');
          }
        }
      }
    }
    pose(START, parseFloat($('start-heading').value), 'start');
    pose(GOAL, parseFloat($('goal-heading').value), 'goal');
  }

  function history() {
    const w = plot.clientWidth, h = plot.clientHeight;
    if (!w) return;
    pctx.clearRect(0, 0, w, h);
    const values = records.map((r) => r.value).filter(Number.isFinite);
    if (!values.length) return;
    const lo = Math.min(trivial, ...values), hi = Math.max(trivial + 0.1, ...values);
    const y = (v) => h - 16 - (v - lo) / (hi - lo) * (h - 32);
    const x = (i) => 6 + i / Math.max(1, records.length - 1) * (w - 12);
    pctx.strokeStyle = '#888888'; pctx.setLineDash([4, 4]); pctx.beginPath();
    pctx.moveTo(6, y(trivial)); pctx.lineTo(w - 6, y(trivial)); pctx.stroke(); pctx.setLineDash([]);
    pctx.strokeStyle = '#a4440f'; pctx.lineWidth = 2; pctx.beginPath();
    values.forEach((v, i) => { if (i) pctx.lineTo(x(i), y(v)); else pctx.moveTo(x(i), y(v)); });
    pctx.stroke(); pctx.lineWidth = 1;
    if (values[shown] !== undefined) {
      pctx.fillStyle = '#a4440f'; pctx.beginPath(); pctx.arc(x(shown), y(values[shown]), 4, 0, TAU); pctx.fill();
    }
    pctx.fillStyle = '#555555'; pctx.font = '11px sans-serif';
    pctx.fillText(hi.toFixed(2), 4, 11); pctx.fillText(lo.toFixed(2), 4, h - 3);
  }

  const text = (v) => (Number.isFinite(v) ? v.toFixed(3) + ' units' : 'none');

  function readout() {
    const rec = records[shown];
    $('iteration').max = Math.max(1, records.length);
    $('iteration').value = shown + 1;
    $('iteration-val').textContent = records.length ? (shown + 1) + ' of ' + records.length : '';
    $('trivial-out').textContent = text(trivial);
    $('value-out').textContent = rec ? text(rec.value) : '\u2013';
    const finite = records.map((r) => r.value).filter(Number.isFinite);
    const best = Math.max(trivial, ...finite);
    const blocked = records.some((r) => !Number.isFinite(r.value));
    $('best-out').textContent = blocked ? 'none' : text(best);
    $('gain-out').textContent = blocked || !records.length ? '\u2013' : (100 * (best - trivial) / trivial).toFixed(2) + '%';
    $('gates-out').textContent = rec ? rec.gates : '\u2013';
    $('cuts-out').textContent = rec && rec.cuts !== undefined ? rec.cuts : '\u2013';
    $('jumps-out').textContent = rec && rec.jumps.length
      ? Math.max(...rec.jumps.map((j) => j.dy)).toFixed(2) + ' units, ' + (Math.max(...rec.jumps.map((j) => j.dth)) / DEG).toFixed(1) + '\u00b0' : '\u2013';
    const last = records[records.length - 1];
    $('status-out').textContent = solver && !solver.done() ? 'computing' : last ? 'stopped: ' + last.status : '';
  }

  function draw() { render(); history(); readout(); }

  // One iteration is computed per frame so that the page stays responsive.
  function iterate() {
    timer = null;
    const rec = solver.step();
    if (rec) {
      records.push(rec);
      if (follow) shown = records.length - 1;
    }
    draw();
    if (!solver.done()) timer = setTimeout(iterate, 30);
  }

  function stop() { if (timer !== null) clearTimeout(timer); timer = null; }

  function restart() {
    stop();
    records = []; shown = 0; follow = true;
    const p = problem();
    trivial = DubinsCore.shortestPath(p.start, p.goal, p.r).length;
    solver = WaypointGates.solver(p);
    $('add-btn').disabled = discs.length >= MAX;
    $('remove-btn').disabled = discs.length <= 1;
    draw();
    timer = setTimeout(iterate, 30);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    for (const [c, context] of [[canvas, ctx], [plot, pctx]]) {
      const w = c.clientWidth, h = c === canvas ? w * (Y1 - Y0) / (X1 - X0) : c.clientHeight;
      c.width = w * dpr; c.height = h * dpr;
      context.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    if (solver) draw();
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: X0 + (t.clientX - rect.left) / k(), y: Y1 - (t.clientY - rect.top) / k() };
  }
  // A disc may not cover the start or the goal.
  function clear(q, radius) {
    let p = { x: Math.max(START.x, Math.min(GOAL.x, q.x)), y: Math.max(YMIN, Math.min(YMAX, q.y)) };
    for (const c of [START, GOAL]) {
      const d = Math.hypot(p.x - c.x, p.y - c.y), need = radius + 0.3;
      if (d < need) {
        const a = d > 1e-9 ? Math.atan2(p.y - c.y, p.x - c.x) : (c === START ? 0 : Math.PI);
        p = { x: c.x + need * Math.cos(a), y: c.y + need * Math.sin(a) };
      }
    }
    return p;
  }
  function down(e) {
    const q = pointer(e);
    for (let i = discs.length - 1; i >= 0; i--) {
      const d = discs[i];
      if (Math.hypot(q.x - d.x, q.y - d.y) < d.radius) {
        drag = { i, dx: d.x - q.x, dy: d.y - q.y };
        stop(); records = []; shown = 0; solver = null;
        e.preventDefault();
        return;
      }
    }
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const q = pointer(e), d = discs[drag.i];
    Object.assign(d, clear({ x: q.x + drag.dx, y: q.y + drag.dy }, d.radius));
    render();
  }
  function up() { if (drag) { drag = null; restart(); } }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  for (const id of ['radius', 'start-heading', 'goal-heading']) $(id).addEventListener('change', restart);
  $('show-gates').addEventListener('change', render);
  $('iteration').addEventListener('input', () => {
    shown = Math.max(0, Math.min(records.length - 1, $('iteration').value - 1));
    follow = shown === records.length - 1;
    draw();
  });
  // A new disc is placed where the free space around it is largest.
  $('add-btn').addEventListener('click', () => {
    let best = null;
    for (let x = 2; x <= 14; x += 0.5) for (let y = 1; y <= 8; y += 0.5) {
      const d = Math.min(...discs.map((c) => Math.hypot(c.x - x, c.y - y) - c.radius));
      if (!best || d > best.d) best = { x, y, d };
    }
    discs.push({ x: best.x, y: best.y, radius: 1.2 }); restart();
  });
  $('remove-btn').addEventListener('click', () => { discs.pop(); restart(); });
  $('reset-btn').addEventListener('click', () => {
    for (const id of ['radius', 'start-heading', 'goal-heading']) {
      const s = $(id);
      s.selectedIndex = Math.max(0, [...s.options].findIndex((o) => o.defaultSelected));
    }
    discs = init(); restart();
  });

  resize(); restart();
})();
