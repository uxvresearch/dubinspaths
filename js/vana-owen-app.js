// Vana-Owen visualizer: orthographic 3D view, altitude profile, and pitch profile.

(function () {
  const $ = (id) => document.getElementById(id);
  const view = $('canvas'), profile = $('profile'), pitchPlot = $('pitch-plot');
  const DEG = Math.PI / 180;
  const VIEWS = { oblique: [-60, 25], top: [-90, 90], side: [-90, 0] };
  // goal: x, y, z, yaw (deg), pitch (deg). Start is at the origin with zero yaw and pitch.
  const PRESETS = {
    low: [-5, 4, 4, -15, 0],
    medium: [4, -1, -5, -45, -15],
    high: [1, 4, 8, 150, -30],
  };
  const KEYS = ['gx', 'gy', 'gz', 'gyaw', 'gpitch'];
  const NAMES = { low: 'low altitude', medium: 'intermediate altitude', high: 'high altitude' };
  let az = -60, el = 25, main = null, first = null, drag = null;

  const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const val = (id) => parseFloat($(id).value);

  function setup(canvas) {
    const rect = canvas.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
    canvas.width = rect.width * dpr;
    canvas.height = rect.height * dpr;
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, rect.width, rect.height);
    ctx.font = '15px sans-serif';
    return { ctx, w: rect.width, h: rect.height };
  }

  const startState = () => ({ x: 0, y: 0, z: 0, pitch: val('spitch') * DEG, yaw: 0 });
  const goalState = () => ({ x: val('gx'), y: val('gy'), z: val('gz'), yaw: val('gyaw') * DEG, pitch: val('gpitch') * DEG });

  // Keep the start and goal pitch inside the pitch limit.
  function clampPitch() {
    const g = val('gmax');
    for (const id of ['spitch', 'gpitch']) {
      $(id).min = -g;
      $(id).max = g;
    }
  }

  function solveAll() {
    clampPitch();
    for (const id of KEYS.concat(['spitch', 'rho', 'gmax'])) $(id + '-val').textContent = $(id).value;
    const from = startState(), to = goalState();
    const opts = { rho: val('rho'), maxPitch: val('gmax') * DEG };
    const run = (extra) => {
      const p = VanaOwen.solve(from, to, Object.assign({}, opts, extra));
      if (p) p.pts = VanaOwen.sample(p, 600);
      return p;
    };
    main = run();
    first = $('show-first').checked ? run({ optimize: false }) : null;
    readout();
    draw();
  }

  function readout() {
    if (!main) {
      $('type-out').textContent = 'no path found';
      for (const id of ['len-out', 'rad-out']) $(id).textContent = '';
      return;
    }
    $('type-out').textContent = NAMES[main.category];
    $('len-out').textContent = 'length: ' + main.length.toFixed(3);
    let text = '\\(R_h = ' + main.R.toFixed(3) + '\\), \\(R_v = ' + main.rv.toFixed(3) + '\\)';
    if (main.phi) text += ', \\(\\phi = ' + (main.phi / DEG).toFixed(1) + '^\\circ\\)';
    if (main.turns) text += ', full turns = ' + main.turns;
    $('rad-out').textContent = text;
  }

  // Orthographic projection with azimuth az and elevation el (degrees).
  function projector(w, h) {
    const paths = [main, first].filter(Boolean);
    const all = paths.flatMap((p) => p.pts).concat([startState(), goalState()]);
    const lo = {}, hi = {};
    for (const k of ['x', 'y', 'z']) {
      lo[k] = Math.min(...all.map((p) => p[k]));
      hi[k] = Math.max(...all.map((p) => p[k]));
    }
    const c = { x: (lo.x + hi.x) / 2, y: (lo.y + hi.y) / 2, z: (lo.z + hi.z) / 2 };
    const radius = Math.max(1, 0.5 * Math.hypot(hi.x - lo.x, hi.y - lo.y, hi.z - lo.z));
    const k = 0.46 * Math.min(w, h) / radius;
    const ca = Math.cos(az * DEG), sa = Math.sin(az * DEG), ce = Math.cos(el * DEG), se = Math.sin(el * DEG);
    const project = (p) => {
      const x = p.x - c.x, y = p.y - c.y, z = p.z - c.z;
      const right = -sa * x + ca * y;
      const up = -se * (ca * x + sa * y) + ce * z;
      return [w / 2 + k * right, h / 2 - k * up];
    };
    return { project, lo, hi, k };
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

  // Arrow showing position, yaw, and pitch.
  function vehicle(ctx, project, s, color, label) {
    const len = 34 / projector.scale;
    const tip = {
      x: s.x + len * Math.cos(s.pitch) * Math.cos(s.yaw),
      y: s.y + len * Math.cos(s.pitch) * Math.sin(s.yaw),
      z: s.z + len * Math.sin(s.pitch),
    };
    const a = project(s), b = project(tip);
    line(ctx, [a, b], color, 2);
    const h = Math.atan2(b[1] - a[1], b[0] - a[0]);
    line(ctx, [[b[0] - 8 * Math.cos(h - 0.45), b[1] - 8 * Math.sin(h - 0.45)], b,
      [b[0] - 8 * Math.cos(h + 0.45), b[1] - 8 * Math.sin(h + 0.45)]], color, 2);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(a[0], a[1], 4.5, 0, 2 * Math.PI);
    ctx.fill();
    ctx.fillStyle = css('--ink');
    ctx.fillText(label, a[0] + 7, a[1] - 7);
  }

  function draw3d() {
    const { ctx, w, h } = setup(view);
    const { project, lo, hi, k } = projector(w, h);
    projector.scale = k;
    const floor = lo.z - 0.5, ground = (p) => ({ x: p.x, y: p.y, z: floor });
    // ground grid
    const step = Math.pow(10, Math.floor(Math.log10(Math.max(hi.x - lo.x, hi.y - lo.y, 2) / 2)));
    const x0 = Math.floor(lo.x / step) * step, x1 = Math.ceil(hi.x / step) * step;
    const y0 = Math.floor(lo.y / step) * step, y1 = Math.ceil(hi.y / step) * step;
    for (let x = x0; x <= x1 + 1e-9; x += step) line(ctx, [project({ x, y: y0, z: floor }), project({ x, y: y1, z: floor })], '#e2e2e2', 1);
    for (let y = y0; y <= y1 + 1e-9; y += step) line(ctx, [project({ x: x0, y, z: floor }), project({ x: x1, y, z: floor })], '#e2e2e2', 1);
    // axes at the grid corner
    const o = { x: x0, y: y0, z: floor };
    [['x', { x: x0 + 2 * step, y: y0, z: floor }], ['y', { x: x0, y: y0 + 2 * step, z: floor }], ['z', { x: x0, y: y0, z: floor + 2 * step }]]
      .forEach(([name, end]) => {
        const q = project(end);
        line(ctx, [project(o), q], css('--ink-faint'), 1.3);
        ctx.fillStyle = css('--ink-faint');
        ctx.fillText(name, q[0] + 3, q[1] - 3);
      });
    ctx.fillText('grid spacing: ' + step, 8, h - 8);

    if (main && $('show-ground').checked) {
      line(ctx, main.pts.map((p) => project(ground(p))), '#9a9a9a', 1.5);
      for (let i = 0; i < main.pts.length; i += 30) line(ctx, [project(main.pts[i]), project(ground(main.pts[i]))], '#d0d0d0', 1);
    }
    if (first) line(ctx, first.pts.map(project), '#8a8a8a', 1.5, [2, 4]);
    if (main) line(ctx, main.pts.map(project), css('--accent'), 3);
    vehicle(ctx, project, startState(), css('--accent2'), 'start');
    vehicle(ctx, project, goalState(), css('--accent'), 'goal');
  }

  // Line plot of get(point) against horizontal distance for the drawn paths.
  function plot(canvas, get, title, limits) {
    const { ctx, w, h } = setup(canvas);
    const curves = [[first, '#8a8a8a', 1.5, [2, 4]], [main, css('--accent'), 2.5]]
      .filter((c) => c[0]);
    if (!curves.length) return;
    const xs = curves.map((c) => c[0].pts[c[0].pts.length - 1].s);
    const ys = curves.flatMap((c) => c[0].pts.map(get)).concat(limits);
    const xmax = Math.max(...xs, 1e-6);
    let ymin = Math.min(...ys), ymax = Math.max(...ys);
    if (ymax - ymin < 1) { ymin -= 0.5; ymax += 0.5; }
    const L = 46, R = 10, T = 20, B = 22;
    const X = (s) => L + (w - L - R) * s / xmax;
    const Y = (v) => T + (h - T - B) * (ymax - v) / (ymax - ymin);
    line(ctx, [[L, T], [L, h - B], [w - R, h - B]], css('--panel-border'), 1);
    ctx.fillStyle = css('--ink-faint');
    ctx.fillText(title, L, 12);
    ctx.fillText(ymax.toFixed(1), 6, T + 8);
    ctx.fillText(ymin.toFixed(1), 6, h - B);
    ctx.fillText('horizontal distance (0 to ' + xmax.toFixed(1) + ')', L, h - 7);
    for (const v of limits) line(ctx, [[L, Y(v)], [w - R, Y(v)]], '#9a9a9a', 1, [4, 4]);
    for (const [p, color, width, dash] of curves) line(ctx, p.pts.map((q) => [X(q.s), Y(get(q))]), color, width, dash);
  }

  function draw() {
    draw3d();
    const g = val('gmax');
    plot(profile, (p) => p.z, 'altitude z', []);
    plot(pitchPlot, (p) => p.pitch / DEG, 'pitch (deg), dashed lines mark the limit', [-g, g]);
  }

  function applyPreset() {
    const p = PRESETS[$('preset').value];
    if (!p) return;
    $('rho').value = 1;
    $('gmax').value = 30;
    clampPitch();
    $('spitch').value = 0;
    KEYS.forEach((id, i) => { $(id).value = p[i]; });
    solveAll();
  }

  $('preset').addEventListener('change', applyPreset);
  $('view-select').addEventListener('change', () => {
    [az, el] = VIEWS[$('view-select').value];
    draw();
  });
  for (const id of KEYS.concat(['spitch', 'rho', 'gmax'])) {
    $(id).addEventListener('input', () => { $('preset').value = 'custom'; solveAll(); });
  }
  for (const id of ['show-first']) $(id).addEventListener('change', solveAll);
  $('show-ground').addEventListener('change', draw);

  view.addEventListener('pointerdown', (e) => {
    drag = [e.clientX, e.clientY];
    view.setPointerCapture(e.pointerId);
  });
  view.addEventListener('pointermove', (e) => {
    if (!drag) return;
    az -= 0.5 * (e.clientX - drag[0]);
    el = Math.max(-90, Math.min(90, el + 0.5 * (e.clientY - drag[1])));
    drag = [e.clientX, e.clientY];
    draw3d();
  });
  view.addEventListener('pointerup', () => { drag = null; });
  view.addEventListener('pointercancel', () => { drag = null; });
  window.addEventListener('resize', draw);

  applyPreset();
})();
