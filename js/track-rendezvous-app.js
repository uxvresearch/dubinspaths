// Visualizer for the rendezvous with a point moving on a known track.

(function () {
  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI, DEG = Math.PI / 180, T_MAX = 80, R3 = Math.sqrt(3);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const plot = $('plot'), pctx = plot.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;

  // Cases of Sec. 5.1 of the paper: start (0, 0), heading 90 degrees, r = 1.
  const CASES = {
    A: { x: 5, y: 2, vx: 0.55, vy: -0.55 },
    B: { x: 1.2, y: 0, vx: -0.1, vy: -0.1 },
    C: { x: -3, y: 0.8, vx: 0.15, vy: 0 },
    D: { x: -(R3 + 1) / 2, y: R3 / 2, vx: R3 / (4 * Math.PI), vy: 0 },
  };

  let state, sol = null, path = [], trk, view = { x: 0, y: 0, half: 5 }, drag = null, clock = 0, last = null;

  function fromCase(key) {
    const c = CASES[key];
    return {
      start: { x: 0, y: 0, th: Math.PI / 2 }, r: 1,
      kind: 'line', origin: { x: c.x, y: c.y }, speed: Math.hypot(c.vx, c.vy), angle: Math.atan2(c.vy, c.vx),
      size: 2, phase: 0, dir: 1,
    };
  }

  const k = () => width() / (2 * view.half);
  const toScreen = (p) => ({ x: width() / 2 + (p.x - view.x) * k(), y: width() / 2 - (p.y - view.y) * k() });
  const handle = () => {
    const len = 0.13 * view.half;
    return { x: state.start.x + len * Math.cos(state.start.th), y: state.start.y + len * Math.sin(state.start.th) };
  };

  function line(c, pts, color, lw, dashed) {
    c.strokeStyle = color; c.lineWidth = lw; c.lineCap = 'round';
    c.setLineDash(dashed ? [6, 5] : []); c.beginPath();
    pts.forEach((p, i) => { if (i) c.lineTo(p.x, p.y); else c.moveTo(p.x, p.y); });
    c.stroke(); c.setLineDash([]);
  }
  const world = (pts, color, lw, dashed) => line(ctx, pts.map(toScreen), color, lw, dashed);

  function mark(at, color, text, th, below) {
    const p = toScreen(at);
    ctx.save(); ctx.translate(p.x, p.y); ctx.fillStyle = color; ctx.beginPath();
    if (th === undefined) ctx.arc(0, 0, 6, 0, TAU);
    else { ctx.rotate(-th); ctx.moveTo(13, 0); ctx.lineTo(-8, 7); ctx.lineTo(-4, 0); ctx.lineTo(-8, -7); }
    ctx.fill(); ctx.restore();
    if (text) { ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 9, p.y + (below ? 18 : -9)); }
  }

  // Track to draw: one lap, the traveled wave, or the line across the view.
  function trackPoints() {
    const end = sol ? sol.t : T_MAX;
    let t0 = 0, t1 = trk.lap / state.speed;
    if (state.kind === 'line') { t1 = end; }
    else if (state.kind === 'wave') { t0 = -t1; t1 = Math.max(2 * t1, end); }
    return Array.from({ length: 401 }, (_, i) => trk.position(t0 + (t1 - t0) * i / 400));
  }

  function fit() {
    const pts = [state.start, state.origin, trk.position(0), ...path];
    const end = sol ? sol.t : 10;
    for (let i = 0; i <= 100; i++) pts.push(trk.position(end * i / 100));
    if (state.kind === 'circle' || state.kind === 'eight') pts.push(...trackPoints());
    const xs = pts.map((p) => p.x), ys = pts.map((p) => p.y);
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    view = { x: (x0 + x1) / 2, y: (y0 + y1) / 2, half: Math.max(3, 0.6 * Math.max(x1 - x0, y1 - y0) + 0.5) };
  }

  function render() {
    const w = width(), half = view.half;
    ctx.clearRect(0, 0, w, w);
    const step = half > 24 ? 5 : half > 10 ? 2 : 1;
    for (let g = Math.ceil((view.x - half) / step) * step; g <= view.x + half; g += step) {
      world([{ x: g, y: view.y - half }, { x: g, y: view.y + half }], g ? '#dddddd' : '#888888', 1);
    }
    for (let g = Math.ceil((view.y - half) / step) * step; g <= view.y + half; g += step) {
      world([{ x: view.x - half, y: g }, { x: view.x + half, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    // Initial turning circles.
    for (const side of [1, -1]) {
      const cx = state.start.x - side * state.r * Math.sin(state.start.th), cy = state.start.y + side * state.r * Math.cos(state.start.th);
      world(Array.from({ length: 73 }, (_, i) => ({ x: cx + state.r * Math.cos(i * TAU / 72), y: cy + state.r * Math.sin(i * TAU / 72) })), '#9a9a9a', 1, true);
    }
    world(trackPoints(), '#2e6b30', state.kind === 'line' ? 1.5 : 2, state.kind === 'line');
    if (state.kind !== 'line') mark(state.origin, '#8a8a8a', 'center');
    mark(trk.position(0), '#2e6b30', 'initial point');
    if (sol) {
      world(path, '#a4450f', 3);
      mark(sol.point, '#a4450f', 'meeting', undefined, true);
      const t = Math.min(clock, sol.t);
      mark(trk.position(t), '#2e6b30');
      const q = path[Math.round(t / (sol.t || 1) * (path.length - 1))];
      mark(q, '#0b5394', '', q.th);
    }
    mark(state.start, '#0b5394', 'start', state.start.th);
    mark(handle(), '#7a9cc0');
  }

  // Candidate path lengths to the position of the point as functions of t.
  function drawPlot() {
    const w = plot.clientWidth, h = plot.clientHeight;
    pctx.clearRect(0, 0, w, h);
    const end = Math.min(T_MAX, Math.max(12, sol ? 2 * sol.t : T_MAX));
    const left = 34, bottom = 28, top = 8, right = 8;
    const X = (t) => left + (w - left - right) * t / end, Y = (v) => h - bottom - (h - bottom - top) * v / end;
    const step = end > 40 ? 10 : end > 16 ? 5 : 2;
    pctx.font = '13px serif'; pctx.fillStyle = '#555555';
    for (let g = 0; g <= end; g += step) {
      line(pctx, [{ x: X(g), y: Y(0) }, { x: X(g), y: Y(end) }], '#e4e4e4', 1);
      line(pctx, [{ x: X(0), y: Y(g) }, { x: X(end), y: Y(g) }], '#e4e4e4', 1);
      pctx.fillText(String(g), X(g) - 4, h - bottom + 14);
      if (g) pctx.fillText(String(g), 8, Y(g) + 4);
    }
    pctx.fillText('time t', X(end / 2) - 16, h - 2);
    const samples = 900;
    const rows = Array.from({ length: samples + 1 }, (_, i) => TrackRendezvous.candidates(state.start, trk.position(end * i / samples), state.r));
    const curve = (values, color, lw) => {
      pctx.strokeStyle = color; pctx.lineWidth = lw; pctx.beginPath();
      let previous = null;
      values.forEach((v, i) => {
        const shown = v !== undefined && v <= end;
        if (shown) {
          if (previous === null || Math.abs(v - previous) > end / 40) pctx.moveTo(X(end * i / samples), Y(v));
          else pctx.lineTo(X(end * i / samples), Y(v));
        }
        previous = shown ? v : null;
      });
      pctx.stroke();
    };
    TrackRendezvous.WORDS.forEach((name) => curve(rows.map((row) => row[name] && row[name][0]), '#c79a80', 1.2));
    curve(rows.map((row) => Math.min(...Object.values(row).map((c) => c[0]))), '#0b5394', 2.2);
    line(pctx, [{ x: X(0), y: Y(0) }, { x: X(end), y: Y(end) }], '#222222', 1.2, true);
    if (sol) {
      pctx.fillStyle = '#a4450f'; pctx.beginPath(); pctx.arc(X(sol.t), Y(sol.t), 5, 0, TAU); pctx.fill();
    }
  }

  function outputs() {
    $('word-out').textContent = sol ? sol.name.replace(/[+-]/, '') : 'none';
    $('len-out').textContent = sol ? sol.t.toFixed(3) : 'none up to t = ' + T_MAX;
    let shortest = '';
    if (sol) {
      const all = Object.values(TrackRendezvous.candidates(state.start, sol.point, state.r)).map((c) => c[0]);
      shortest = Math.min(...all).toFixed(3);
    }
    $('short-out').textContent = shortest || 'none';
  }

  // While dragging, the view is held fixed.
  function update() {
    trk = TrackRendezvous.track(state);
    sol = TrackRendezvous.solve(state.start, trk, state.r, T_MAX);
    path = sol ? TrackRendezvous.samplePath(state.start, sol.name, sol.path, state.r) : [];
    clock = 0;
    if (drag === null) fit();
    render(); drawPlot(); outputs();
  }

  // Write the state to the controls and show those that apply to the track.
  function sync() {
    const set = (id, value, text) => { $(id).value = value; $(id + '-val').textContent = text; };
    set('radius', state.r, state.r.toFixed(2));
    set('speed', state.speed, state.speed.toFixed(3));
    const deg = Math.round(state.angle / DEG * 10) / 10;
    set('angle', deg, String(deg));
    set('size', state.size, state.size.toFixed(2));
    set('phase', Math.round(state.phase * 100), String(Math.round(state.phase * 100)));
    $('kind').value = state.kind;
    $('direction').value = String(state.dir);
    document.querySelectorAll('.closed-only').forEach((e) => { e.style.display = state.kind === 'line' ? 'none' : ''; });
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    plot.width = plot.clientWidth * dpr; plot.height = plot.clientHeight * dpr; pctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render(); drawPlot();
  }

  function frame(now) {
    if (sol && last !== null && drag === null && $('animate').checked) {
      // One pass takes about five seconds or less.
      clock += Math.min(0.05, (now - last) / 1000) * Math.max(1.5, sol.t / 5);
      if (clock > sol.t * 1.25) clock = 0;
      render();
    }
    last = now; requestAnimationFrame(frame);
  }

  const at = (e) => {
    const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: view.x + (t.clientX - b.left - width() / 2) / k(), y: view.y + (width() / 2 - t.clientY + b.top) / k() };
  };
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) * k() < 16;
  function down(e) {
    const p = at(e);
    const marker = state.kind === 'line' ? trk.position(0) : state.origin;
    drag = near(p, handle()) ? 'turn' : near(p, state.start) ? 'start' : near(p, marker) ? 'origin' : null;
    if (drag) e.preventDefault();
  }
  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), clamp = (v, c) => Math.max(c - view.half, Math.min(c + view.half, v));
    if (drag === 'turn') state.start.th = Math.atan2(p.y - state.start.y, p.x - state.start.x);
    else Object.assign(state[drag], { x: clamp(p.x, view.x), y: clamp(p.y, view.y) });
    $('case').value = '';
    schedule();
  }
  function up() { if (drag !== null) { drag = null; update(); } }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);

  const sliders = {
    radius: (v) => { state.r = v; }, speed: (v) => { state.speed = v; }, angle: (v) => { state.angle = v * DEG; },
    size: (v) => { state.size = v; }, phase: (v) => { state.phase = v / 100; },
  };
  Object.entries(sliders).forEach(([id, apply]) => $(id).addEventListener('input', () => {
    apply(parseFloat($(id).value)); $('case').value = ''; sync(); schedule();
  }));
  $('kind').addEventListener('change', () => {
    state.kind = $('kind').value;
    // A closed track or wave starts with its center above and left of the start.
    if (state.kind !== 'line') Object.assign(state, { origin: { x: state.start.x - 2, y: state.start.y + 3 }, speed: 0.5, angle: 0, size: 2 });
    $('case').value = ''; sync(); update();
  });
  $('direction').addEventListener('change', () => { state.dir = Number($('direction').value); $('case').value = ''; update(); });
  $('case').addEventListener('change', () => { if ($('case').value) { state = fromCase($('case').value); sync(); update(); } });
  $('reset-btn').addEventListener('click', () => { $('case').value = 'D'; state = fromCase('D'); sync(); update(); });

  state = fromCase('D'); $('case').value = 'D'; sync(); update(); resize(); requestAnimationFrame(frame);
})();
