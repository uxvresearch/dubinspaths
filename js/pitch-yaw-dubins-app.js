// Visualizer for 3D paths with separate pitch and yaw rate limits.

(function () {
  const $ = id => document.getElementById(id);
  const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const P = PitchYawDubins, D2R = Math.PI / 180;
  // Start at the origin; goal position relative to the start (m), angles (deg).
  // The positions and angles are those of instances in the paper.
  const PRESETS = {
    'add1': [180, 0, -5, 90, -5, 0, -90, -5, 15],
    'add2': [10, 80, 21, 90, -15, 0, 85, 20, 15],
    'long1': [300, -150, -100, 180, -5, 0, 0, -5, 15],
    'short1': [100, 180, -150, 100, -10, 0, 300, -10, 15],
    'short4': [200, 100, -300, 350, 0, 0, 150, 0, 15],
  };
  const KEYS = ['dx', 'dy', 'dz', 'h0', 'p0', 'w0', 'h1', 'p1', 'w1'];
  const view = $('canvas'), profile = $('profile'), select = $('solution');
  const DEFAULT_CAMERA = { az: -0.6, el: 0.55, zoom: 1 };
  let cam = { ...DEFAULT_CAMERA }, items = [], lim = null, ends = null, timer = null;

  function setup(canvas, aspect) {
    const w = canvas.getBoundingClientRect().width, h = w * aspect;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr;
    canvas.height = h * dpr;
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w, h };
  }

  function line(ctx, pts, color, width, dash) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function labels() {
    document.querySelectorAll('input[data-key]').forEach(i => { $(i.id + '-val').textContent = i.value + (i.dataset.unit || ''); });
  }

  function solve() {
    const v = {};
    document.querySelectorAll('input[data-key]').forEach(i => { v[i.dataset.key] = +i.value; });
    lim = { Rp: v.Rp, Ry: v.Ry };
    const start = P.config(0, 0, 0, v.h0 * D2R, v.p0 * D2R, v.w0 * D2R);
    const goal = P.config(v.dx, v.dy, v.dz, v.h1 * D2R, v.p1 * D2R, v.w1 * D2R);
    ends = [start, goal];
    const n = +$('samples').value;
    const found = P.solve(start, goal, lim, { n, m: n });
    items = found.map((c, i) => ({ ...c, shortest: i === 0 }));
    items.forEach(c => { c.points = P.sample(c, 2); });
    items.sort((a, b) => a.label.localeCompare(b.label));
    select.innerHTML = '';
    items.forEach((c, i) => select.add(new Option(`${c.label}: ${c.length.toFixed(1)} m${c.shortest ? ' (shortest)' : ''}`, i)));
    select.value = items.findIndex(c => c.shortest);
    $('message').textContent = items.length ? '' : 'No path was found for these values.';
    draw();
  }

  // The solver takes about a second, so it runs after the controls settle.
  function schedule() {
    clearTimeout(timer);
    $('message').textContent = 'Computing...';
    timer = setTimeout(solve, 60);
  }

  function draw() {
    const it = items[+select.value];
    $('word-out').textContent = it ? it.label : '--';
    $('len-out').textContent = it ? it.length.toFixed(2) + ' m' : '--';
    draw3d(it);
    drawProfile(it);
  }

  function draw3d(it) {
    const { ctx, w, h } = setup(view, 0.8);
    if (!it) return;
    const spheres = [];
    if ($('show-spheres').checked) {
      ends.forEach(e => P.TYPES.forEach(t => {
        const R = t.kind === 'p' ? lim.Rp : lim.Ry, a = t.kind === 'p' ? e.U : e.Y;
        const c = e.p.map((x, i) => x + t.sign * R * a[i]);
        // Great circle in the plane of the heading and the sphere center.
        spheres.push({
          color: t.kind === 'p' ? css('--accent2') : css('--ok'),
          pts: Array.from({ length: 49 }, (_, k) => {
            const q = k * Math.PI / 24;
            return c.map((x, i) => x + R * (Math.cos(q) * e.T[i] + Math.sin(q) * a[i]));
          }),
        });
      }));
    }
    const all = it.points.map(q => q.p).concat(spheres.flatMap(s => s.pts));
    const lo = [0, 1, 2].map(i => Math.min(...all.map(p => p[i])));
    const hi = [0, 1, 2].map(i => Math.max(...all.map(p => p[i])));
    const mid = lo.map((v, i) => (v + hi[i]) / 2);
    const size = Math.max(Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]), 1);
    const scale = cam.zoom * 0.95 * Math.min(w, h / 0.8) / size;
    const ca = Math.cos(cam.az), sa = Math.sin(cam.az), ce = Math.cos(cam.el), se = Math.sin(cam.el);
    const proj = p => {
      const u = p[0] - mid[0], v = p[1] - mid[1], t = p[2] - mid[2];
      return [w / 2 + scale * (u * ca - v * sa), h / 2 - scale * (t * ce + (u * sa + v * ca) * se)];
    };

    const raw = size / 8, mag = Math.pow(10, Math.floor(Math.log10(raw)));
    const d = mag * (raw / mag < 2 ? 2 : raw / mag < 5 ? 5 : 10);
    const x0 = Math.floor(lo[0] / d) * d, x1 = Math.ceil(hi[0] / d) * d;
    const y0 = Math.floor(lo[1] / d) * d, y1 = Math.ceil(hi[1] / d) * d;
    for (let x = x0; x <= x1 + d / 2; x += d) line(ctx, [proj([x, y0, lo[2]]), proj([x, y1, lo[2]])], css('--panel-border'), 1);
    for (let y = y0; y <= y1 + d / 2; y += d) line(ctx, [proj([x0, y, lo[2]]), proj([x1, y, lo[2]])], css('--panel-border'), 1);
    ctx.font = '15px serif';
    ctx.fillStyle = css('--ink-faint');
    for (const [name, v] of [['x', [d, 0, 0]], ['y', [0, d, 0]], ['z', [0, 0, d]]]) {
      const end = proj([x0 + v[0], y0 + v[1], lo[2] + v[2]]);
      line(ctx, [proj([x0, y0, lo[2]]), end], css('--ink'), 1.5);
      ctx.fillText(name, end[0] + 4, end[1] - 4);
    }
    ctx.fillText('grid spacing ' + +d.toPrecision(2) + ' m', 8, h - 8);

    spheres.forEach(s => { ctx.globalAlpha = 0.45; line(ctx, s.pts.map(proj), s.color, 1.2); ctx.globalAlpha = 1; });
    if ($('show-all').checked) items.forEach(q => { if (q !== it) line(ctx, q.points.map(p => proj(p.p)), css('--panel-border'), 1.2); });
    line(ctx, it.points.map(q => proj([q.p[0], q.p[1], lo[2]])), css('--ink-faint'), 1, [4, 3]);
    line(ctx, it.points.map(q => proj(q.p)), css('--accent'), 3);

    // Lateral direction Y (left of the vehicle), which shows the roll.
    const tick = 0.035 * size, stride = Math.max(1, Math.floor(it.points.length / 22));
    for (let i = 0; i < it.points.length; i += stride) {
      const q = it.points[i];
      line(ctx, [proj(q.p.map((x, j) => x - tick * q.Y[j])), proj(q.p.map((x, j) => x + tick * q.Y[j]))], css('--ink'), 1);
    }
    [[ends[0], css('--accent2'), 'start'], [ends[1], css('--ok'), 'goal']].forEach(([e, color, text]) => {
      const base = proj(e.p), tip = proj(e.p.map((x, j) => x + 0.09 * size * e.T[j]));
      const a = Math.atan2(tip[1] - base[1], tip[0] - base[0]);
      line(ctx, [base, tip], color, 2.5);
      line(ctx, [[tip[0] - 8 * Math.cos(a - 0.45), tip[1] - 8 * Math.sin(a - 0.45)], tip,
        [tip[0] - 8 * Math.cos(a + 0.45), tip[1] - 8 * Math.sin(a + 0.45)]], color, 2.5);
      ctx.fillStyle = color;
      ctx.beginPath(); ctx.arc(base[0], base[1], 4, 0, 2 * Math.PI); ctx.fill();
      ctx.fillText(text, base[0] + 8, base[1] + 14);
    });
  }

  function drawProfile(it) {
    const { ctx, w, h } = setup(profile, 0.55);
    if (!it) return;
    const x = 50, width = w - x - 8, height = h / 2 - 34, total = it.length;
    [['kg', lim.Ry, 'yaw curvature (1/m), dashed lines at the limits', 18, css('--accent')],
     ['kn', lim.Rp, 'pitch curvature (1/m), dashed lines at the limits', h / 2 + 12, css('--accent2')]]
      .forEach(([key, R, text, top, color]) => {
        const hi = 1.2 / R, X = s => x + width * s / total, Y = v => top + height * (hi - v) / (2 * hi);
        ctx.lineWidth = 1;
        ctx.strokeStyle = css('--panel-border');
        ctx.strokeRect(x, top, width, height);
        [1 / R, -1 / R].forEach(m => line(ctx, [[x, Y(m)], [x + width, Y(m)]], css('--ink-faint'), 1, [5, 4]));
        line(ctx, it.points.filter(q => q[key] !== undefined).map(q => [X(q.s), Y(q[key])]), color, 2);
        ctx.fillStyle = css('--ink-faint');
        ctx.font = '13px serif';
        ctx.fillText(text, x + 4, top - 4);
        ctx.textAlign = 'right';
        ctx.fillText((1 / R).toFixed(3), x - 4, Y(1 / R) + 4);
        ctx.fillText((-1 / R).toFixed(3), x - 4, Y(-1 / R) + 4);
        ctx.fillText('arc length ' + total.toFixed(1) + ' m', x + width, top + height + 13);
        ctx.textAlign = 'left';
      });
  }

  function applyPreset() {
    const v = PRESETS[$('preset').value];
    if (!v) return;
    KEYS.forEach((k, i) => { $(k).value = v[i]; });
    labels();
    schedule();
  }

  document.querySelectorAll('input[data-key]').forEach(i => {
    i.addEventListener('input', labels);
    i.addEventListener('change', schedule);
  });
  $('preset').addEventListener('change', applyPreset);
  $('samples').addEventListener('change', schedule);
  select.addEventListener('change', draw);
  $('show-all').addEventListener('change', draw);
  $('show-spheres').addEventListener('change', draw);
  $('reset-btn').addEventListener('click', () => {
    document.querySelectorAll('input[data-key]').forEach(i => { i.value = i.defaultValue; });
    $('preset').value = 'add2';
    cam = { ...DEFAULT_CAMERA };
    labels();
    schedule();
  });
  const setView = (az, el) => { cam.az = az; cam.el = el; draw(); };
  $('view-3d').addEventListener('click', () => setView(DEFAULT_CAMERA.az, DEFAULT_CAMERA.el));
  $('view-top').addEventListener('click', () => setView(0, Math.PI / 2));
  $('view-side').addEventListener('click', () => setView(0, 0));

  let last = null;
  view.addEventListener('pointerdown', e => { last = [e.clientX, e.clientY]; view.setPointerCapture(e.pointerId); });
  view.addEventListener('pointermove', e => {
    if (!last) return;
    cam.az += (e.clientX - last[0]) * 0.008;
    cam.el = Math.max(0, Math.min(Math.PI / 2, cam.el + (e.clientY - last[1]) * 0.008));
    last = [e.clientX, e.clientY];
    draw();
  });
  view.addEventListener('pointerup', () => { last = null; });
  view.addEventListener('pointercancel', () => { last = null; });
  view.addEventListener('wheel', e => {
    e.preventDefault();
    cam.zoom = Math.max(0.3, Math.min(5, cam.zoom * Math.exp(-e.deltaY * 0.001)));
    draw();
  }, { passive: false });
  window.addEventListener('resize', draw);
  labels();
  schedule();
})();
