// Visualizer for simultaneous arrival with continuous-curvature paths.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const HALF = 9, TAU = 2 * Math.PI;
  const COLORS = ['#0072b2', '#d55e00', '#009e73', '#cc79a7'];
  const veh = (a, b) => ({ start: { x: a[0], y: a[1], th: a[2] }, goal: { x: b[0], y: b[1], th: b[2] } });
  const init = () => [
    veh([-7, 4, 0], [5, 2, 0]),
    veh([-4, -5, 1.5], [5, 0, 0]),
    veh([0, 6, -2], [5, -2, 0]),
    veh([-2, -7, 2.6], [5, -4, 0]),
  ];
  let all = init(), result = null, time = null, drag = null, frame = null, last = 0;

  const vehicles = () => all.slice(0, +$('n').value);
  const size = () => canvas.getBoundingClientRect().width;
  const k = () => size() / (2 * HALF);
  const screen = (p) => ({ x: size() / 2 + p.x * k(), y: size() / 2 - p.y * k() });

  function labels() {
    $('n-val').textContent = $('n').value;
    $('radius-val').textContent = (+$('radius').value).toFixed(2);
    $('sharp-val').textContent = (+$('sharp').value).toFixed(1);
    $('sep-val').textContent = (+$('sep').value).toFixed(1);
  }

  function solve() {
    stop();
    time = null;
    labels();
    result = SimArrival.plan(vehicles(), +$('radius').value, +$('sharp').value, +$('sep').value);
    $('time').value = $('time').max;
    const ok = !!result.paths;
    $('status-out').textContent = ok ? 'equal-length paths found' : result.reason;
    $('len-out').textContent = ok ? result.length.toFixed(3) : '–';
    $('min-out').textContent = ok ? result.separation.toFixed(2) : '–';
    $('veh-out').innerHTML = result.shortest.map((base, i) => {
      const p = ok && result.paths[i];
      const how = !p ? '' : p.side ? ', through a side point' : `, radius ${p.scale.toFixed(2)} ρ`;
      return `<div style="color:${COLORS[i]}">${i + 1}: shortest ${base.length.toFixed(2)}${how}</div>`;
    }).join('');
    draw();
  }

  function stroke(pts) {
    ctx.beginPath();
    pts.forEach((q, i) => { const p = screen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke();
  }

  function arrow(p, color) {
    const q = screen(p), L = 11;
    ctx.save();
    ctx.translate(q.x, q.y);
    ctx.rotate(-p.th);
    ctx.beginPath();
    ctx.moveTo(L, 0); ctx.lineTo(-L * 0.6, L * 0.55); ctx.lineTo(-L * 0.3, 0); ctx.lineTo(-L * 0.6, -L * 0.55);
    ctx.closePath();
    ctx.fillStyle = color; ctx.fill();
    ctx.restore();
  }

  const handleOf = (p) => {
    const q = screen(p);
    return { x: q.x + 24 * Math.cos(p.th), y: q.y - 24 * Math.sin(p.th) };
  };

  function draw() {
    const w = size();
    ctx.clearRect(0, 0, w, w);
    ctx.strokeStyle = '#dddddd'; ctx.lineWidth = 0.7;
    for (let g = -HALF; g <= HALF; g++) {
      stroke([{ x: g, y: -HALF }, { x: g, y: HALF }]);
      stroke([{ x: -HALF, y: g }, { x: HALF, y: g }]);
    }
    if (!result) return;
    vehicles().forEach((v, i) => {
      ctx.strokeStyle = COLORS[i];
      if ($('show-shortest').checked) {
        ctx.setLineDash([4, 5]); ctx.lineWidth = 1.2;
        stroke(Clothoid.sample(v.start, result.shortest[i].segments));
        ctx.setLineDash([]);
      }
      if (result.paths) { ctx.lineWidth = 2.5; stroke(Clothoid.sample(v.start, result.paths[i].segments)); }
    });
    vehicles().forEach((v, i) => {
      for (const [p, name] of [[v.start, 'start '], [v.goal, 'goal ']]) {
        arrow(p, COLORS[i]);
        const h = handleOf(p), q = screen(p);
        ctx.fillStyle = COLORS[i];
        ctx.globalAlpha = 0.5; ctx.beginPath(); ctx.arc(h.x, h.y, 5, 0, TAU); ctx.fill(); ctx.globalAlpha = 1;
        ctx.font = '600 14px sans-serif';
        ctx.fillText(name + (i + 1), q.x + 8, q.y - 9);
      }
    });
    if (result.paths && time !== null) {
      const n = result.paths[0].pts.length - 1, j = Math.round(time / result.length * n);
      result.paths.forEach((p, i) => {
        const q = p.pts[j], s = screen(q);
        arrow(q, COLORS[i]);
        ctx.strokeStyle = COLORS[i]; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.arc(s.x, s.y, +$('sep').value / 2 * k(), 0, TAU); ctx.stroke();
      });
    }
    $('time-val').textContent = result.paths ? (time === null ? result.length : time).toFixed(2) : '–';
  }

  function stop() {
    if (frame !== null) cancelAnimationFrame(frame);
    frame = null;
    $('play-btn').textContent = 'Play';
  }
  function tick(now) {
    const T = result.length;
    time = Math.min(T, time + Math.min(0.1, (now - last) / 1000) * T / 8);
    last = now;
    $('time').value = Math.round(time / T * $('time').max);
    draw();
    if (time < T) frame = requestAnimationFrame(tick);
    else { frame = null; $('play-btn').textContent = 'Play'; }
  }
  $('play-btn').addEventListener('click', () => {
    if (frame !== null) { stop(); return; }
    if (!result || !result.paths) return;
    if (time === null || time >= result.length) time = 0;
    $('play-btn').textContent = 'Pause';
    last = performance.now();
    frame = requestAnimationFrame(tick);
  });
  $('time').addEventListener('input', () => {
    if (!result || !result.paths) return;
    stop();
    time = result.length * $('time').value / $('time').max;
    draw();
  });
  for (const id of ['n', 'radius', 'sharp', 'sep']) {
    $(id).addEventListener('input', labels);
    $(id).addEventListener('change', solve);
  }
  $('show-shortest').addEventListener('change', draw);
  $('reset-btn').addEventListener('click', () => {
    for (const id of ['n', 'radius', 'sharp', 'sep']) $(id).value = $(id).defaultValue;
    all = init();
    solve();
  });

  // Dragging. The paths are computed when the marker is released.
  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  function down(e) {
    const pt = pointer(e), near = (p, d) => Math.hypot(pt.x - p.x, pt.y - p.y) < d;
    const poses = vehicles().flatMap((v) => [v.start, v.goal]);
    let p = poses.find((q) => near(handleOf(q), 10));
    if (p) drag = { p, rotate: true };
    else { p = poses.find((q) => near(screen(q), 18)); if (p) drag = { p, rotate: false }; }
    if (drag) { e.preventDefault(); stop(); result = null; time = null; preview(); }
  }
  function preview() {
    const base = vehicles().map((v) => SimArrival.shortest(v.start, v.goal, 1 / +$('radius').value, +$('sharp').value));
    result = { shortest: base };
    draw();
    result = null;
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const pt = pointer(e), x = (pt.x - size() / 2) / k(), y = (size() / 2 - pt.y) / k();
    const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    if (drag.rotate) drag.p.th = Math.atan2(y - drag.p.y, x - drag.p.x);
    else { drag.p.x = clamp(x); drag.p.y = clamp(y); }
    preview();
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
