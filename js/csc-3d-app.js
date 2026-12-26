// Visualizer for all CSC paths in 3D: rotatable orthographic view and path list.

(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('canvas'), DEG = Math.PI / 180;
  const VIEWS = { oblique: [-60, 25], top: [-90, 90], side: [-90, 0] };
  const PRESETS = {
    fig6: { goal: [2.64101, -1.78042, -0.371051], dir: [-0.323321, 0.729589, 0.602631] },
    planar: { goal: [3, 0, 2], dir: [1, 0, 0.5] },
    axis: { goal: [0, 0, 4], dir: [0, 0, -1] },
  };
  const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const val = id => parseFloat($(id).value);
  let az = -60, el = 25, goal = null, dir = null, result = null, drag = null, pending = false;

  const unit = v => v.map(a => a / Math.hypot(...v));

  function solve() {
    const r = val('rho');
    for (const id of ['gx', 'gy', 'gz', 'rho']) $(id + '-val').textContent = val(id).toFixed(2);
    for (const id of ['gaz', 'gel']) $(id + '-val').textContent = val(id).toFixed(1);
    result = CSC3D.solve(goal, dir, r);
    for (const p of result.paths) p.points = CSC3D.sample(p, r);
    const n = result.paths.length;
    $('count-out').textContent = n;
    $('message').textContent = result.infinite
      ? 'The goal is on the z axis with direction \\(\\pm z\\). Curved paths can be rotated about this axis, and at most four of each length are listed.'
      : '';
    const select = $('solution');
    select.innerHTML = '';
    result.paths.forEach((p, i) => select.add(new Option((i + 1) + ': length ' + p.length.toFixed(3), i)));
    show();
  }

  function show() {
    const p = result.paths[+$('solution').value];
    const deg = a => (a / DEG).toFixed(1) + '^\\circ';
    $('readout').textContent = p
      ? ['first arc: \\(\\psi_1 = ' + deg(p.psi[0]) + '\\), \\(\\phi_1 = ' + deg(p.phi[0]) + '\\)',
         'straight: \\(d = ' + p.d.toFixed(3) + '\\)',
         'second arc: \\(\\psi_2 = ' + deg(p.psi[1]) + '\\), \\(\\phi_2 = ' + deg(p.phi[1]) + '\\)',
         'length: ' + p.length.toFixed(3)].join('\n')
      : 'no path found';
    draw();
  }

  function setup() {
    const rect = canvas.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
    canvas.width = rect.width * dpr;
    canvas.height = rect.height * dpr;
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, rect.width, rect.height);
    ctx.font = '15px sans-serif';
    return { ctx, w: rect.width, h: rect.height };
  }

  function line(ctx, pts, color, width, dash) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function draw() {
    if (!result) return;
    const { ctx, w, h } = setup();
    const chosen = result.paths[+$('solution').value];
    const all = $('show-all').checked;
    const shown = (all ? result.paths : [chosen]).filter(Boolean);
    const pts = shown.flatMap(p => p.points.map(q => q.x)).concat([[0, 0, 0], goal]);
    const lo = [0, 1, 2].map(i => Math.min(...pts.map(p => p[i])));
    const hi = [0, 1, 2].map(i => Math.max(...pts.map(p => p[i])));
    const mid = lo.map((v, i) => (v + hi[i]) / 2);
    const radius = Math.max(1, 0.5 * Math.hypot(...hi.map((v, i) => v - lo[i])));
    const k = 0.46 * Math.min(w, h) / radius;
    const ca = Math.cos(az * DEG), sa = Math.sin(az * DEG), ce = Math.cos(el * DEG), se = Math.sin(el * DEG);
    const project = p => {
      const [x, y, z] = p.map((v, i) => v - mid[i]);
      return [w / 2 + k * (-sa * x + ca * y), h / 2 - k * (-se * (ca * x + sa * y) + ce * z)];
    };

    // ground grid and axes
    const floor = lo[2] - 0.5;
    const step = Math.pow(10, Math.floor(Math.log10(Math.max(hi[0] - lo[0], hi[1] - lo[1], 2) / 2)));
    const x0 = Math.floor(lo[0] / step) * step, x1 = Math.ceil(hi[0] / step) * step;
    const y0 = Math.floor(lo[1] / step) * step, y1 = Math.ceil(hi[1] / step) * step;
    for (let x = x0; x <= x1 + 1e-9; x += step) line(ctx, [project([x, y0, floor]), project([x, y1, floor])], '#e2e2e2', 1);
    for (let y = y0; y <= y1 + 1e-9; y += step) line(ctx, [project([x0, y, floor]), project([x1, y, floor])], '#e2e2e2', 1);
    ['x', 'y', 'z'].forEach((name, i) => {
      const end = [x0, y0, floor];
      end[i] += 2 * step;
      const q = project(end);
      line(ctx, [project([x0, y0, floor]), q], css('--ink-faint'), 1.3);
      ctx.fillStyle = css('--ink-faint');
      ctx.fillText(name, q[0] + 3, q[1] - 3);
    });
    ctx.fillText('grid spacing: ' + step, 8, h - 8);

    if (all) for (const p of result.paths) if (p !== chosen) line(ctx, p.points.map(q => project(q.x)), '#b0b0b0', 1.3);
    if (chosen) {
      line(ctx, chosen.points.map(q => project([q.x[0], q.x[1], floor])), '#9a9a9a', 1, [4, 3]);
      line(ctx, chosen.points.map(q => project(q.x)), css('--accent'), 3);
    }
    const length = 34 / k;
    for (const [x, v, color, label] of [[[0, 0, 0], [0, 0, 1], css('--accent2'), 'start'], [goal, dir, css('--ok'), 'goal']]) {
      const a = project(x), b = project(x.map((c, i) => c + length * v[i]));
      line(ctx, [a, b], color, 2.5);
      const t = Math.atan2(b[1] - a[1], b[0] - a[0]);
      line(ctx, [[b[0] - 8 * Math.cos(t - 0.45), b[1] - 8 * Math.sin(t - 0.45)], b,
                 [b[0] - 8 * Math.cos(t + 0.45), b[1] - 8 * Math.sin(t + 0.45)]], color, 2.5);
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(a[0], a[1], 4.5, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillText(label, a[0] + 7, a[1] + 16);
    }
  }

  // At most one solution per frame while a slider is moving.
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; solve(); });
  }

  function applyPreset() {
    const p = PRESETS[$('preset').value];
    if (!p) return;
    goal = p.goal.slice();
    dir = unit(p.dir);
    ['gx', 'gy', 'gz'].forEach((id, i) => { $(id).value = goal[i]; });
    $('gaz').value = Math.atan2(dir[1], dir[0]) / DEG;
    $('gel').value = Math.asin(dir[2]) / DEG;
    $('rho').value = 1;
    solve();
  }

  $('preset').addEventListener('change', applyPreset);
  ['gx', 'gy', 'gz'].forEach((id, i) => $(id).addEventListener('input', () => {
    $('preset').value = 'custom';
    goal[i] = val(id);
    schedule();
  }));
  for (const id of ['gaz', 'gel']) $(id).addEventListener('input', () => {
    $('preset').value = 'custom';
    const a = val('gaz') * DEG, e = val('gel') * DEG, c = Math.cos(e);
    // Exactly vertical at the ends of the elevation slider.
    dir = Math.abs(c) < 1e-9 ? [0, 0, Math.sign(e)] : [c * Math.cos(a), c * Math.sin(a), Math.sin(e)];
    schedule();
  });
  $('rho').addEventListener('input', () => { $('preset').value = 'custom'; schedule(); });
  $('solution').addEventListener('change', show);
  $('show-all').addEventListener('change', draw);
  $('view-select').addEventListener('change', () => { [az, el] = VIEWS[$('view-select').value]; draw(); });
  canvas.addEventListener('pointerdown', e => { drag = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    az -= 0.5 * (e.clientX - drag[0]);
    el = Math.max(-90, Math.min(90, el + 0.5 * (e.clientY - drag[1])));
    drag = [e.clientX, e.clientY];
    draw();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });
  window.addEventListener('resize', draw);

  applyPreset();
})();
