// Cooperative timing visualizer.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const COLORS = ['#0072b2', '#d55e00', '#009e73', '#cc79a7', '#7a5195', '#8c6d1f'];
  const pose = (x, y, th) => ({ x, y, th });
  const veh = (a, b) => ({ start: pose(...a), goal: pose(...b) });

  // Six goals of the triangle formation in Sec. 4 of Chen, Wang, and Shi.
  const s3 = Math.sqrt(3);
  const GOALS = [[s3, 0], [0, 1], [-s3, 2], [-s3, 0], [-s3, -2], [0, -1]];
  const chen = (starts) => () => starts.map((s, i) => veh(s, [...GOALS[i], 0]));

  const PRESETS = {
    line: () => [
      veh([-7, 3, 0], [3, 1.5, 0]),
      veh([-5, -4, 1.5], [3, 0, 0]),
      veh([-1, 4, -2], [3, -1.5, 0]),
      veh([-2, -6, 2.6], [3, -3, 0]),
      veh([5, 5.5, -1.6], [3, 3, 0]),
      veh([-6, -1, 3.1], [3, -4.5, 0]),
    ],
    caseA: chen([[3.5313, -0.8619, 0.5305], [1.2238, 0.9698, 4.8689], [-3.5775, 1.3472, 1.6328],
      [1.6878, 0.9028, 2.5119], [2.9336, 0.0854, 5.4582], [1.1577, -0.0281, 5.1353]]),
    caseB: chen([[4.3627, -1.0457, 6.0141], [-2.3376, 0.2700, 0.2919], [2.1806, 3.3248, 5.0283],
      [-0.8038, 3.4410, 0.8915], [-4.5537, -1.3816, 2.6500], [1.5350, -0.2869, 5.7537]]),
    caseC: chen([[1.8829, 4.4956, 0.7477], [-0.9264, 0.0596, 3.1313], [-3.1202, 1.1104, 6.0302],
      [-4.4641, 1.4021, 0.5136], [1.6253, -3.9714, 3.9600], [-0.7889, -2.7028, 1.4063]]),
  };

  const state = {
    all: PRESETS.line(), n: 3, r: 1, vmin: 1, method: 'exact',
    time: null,            // playback time, null shows the whole paths
    result: null, sep: null,
    view: { x: 0, y: 0, half: 8 },
  };
  const vehicles = () => state.all.slice(0, state.n);

  const size = () => canvas.getBoundingClientRect().width;
  const scale = () => size() / (2 * state.view.half);
  const toScreen = (p) => ({
    x: size() / 2 + (p.x - state.view.x) * scale(),
    y: size() / 2 - (p.y - state.view.y) * scale(),
  });
  const toWorld = (p) => ({
    x: state.view.x + (p.x - size() / 2) / scale(),
    y: state.view.y - (p.y - size() / 2) / scale(),
  });
  const css = (name, fallback) => getComputedStyle(document.documentElement).getPropertyValue(name).trim() || fallback;

  // smallest distance between any two vehicles during the motion
  function separation(result) {
    let min = Infinity;
    const N = 600;
    for (let k = 0; k <= N; k++) {
      const pts = positions(result, result.T * k / N);
      for (let i = 0; i < pts.length; i++) {
        for (let j = i + 1; j < pts.length; j++) {
          const d = Math.hypot(pts[i].x - pts[j].x, pts[i].y - pts[j].y);
          if (d < min) min = d;
        }
      }
    }
    return min;
  }
  function positions(result, t) {
    return vehicles().map((v, i) => CoopTiming.poseAt(v.start, result.paths[i].segs, result.paths[i].speed * t));
  }

  function sample(p0, segs) {
    const pts = [p0];
    for (const [kind, length, rho] of segs) {
      const n = Math.max(1, Math.ceil(length / (kind === 'S' ? 0.5 : 0.08 * rho)));
      for (let k = 1; k <= n; k++) pts.push(CoopTiming.advance(p0, [kind, length * k / n, rho]));
      p0 = CoopTiming.advance(p0, [kind, length, rho]);
    }
    return pts;
  }

  // center the view on all of the paths
  function fitView() {
    if (!state.result) return;
    const pts = [];
    vehicles().forEach((v, i) => pts.push(v.goal, ...sample(v.start, state.result.paths[i].segs)));
    const xs = pts.map((p) => p.x), ys = pts.map((p) => p.y);
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    state.view = { x: (x0 + x1) / 2, y: (y0 + y1) / 2, half: Math.max(4, 0.58 * Math.max(x1 - x0, y1 - y0)) };
  }

  function solve() {
    state.result = CoopTiming.plan(vehicles(), state.r, state.vmin, state.method);
    state.sep = state.result ? separation(state.result) : null;
    state.time = null;
    stop();
    $('time').value = $('time').max;
    report();
  }

  function report() {
    const res = state.result;
    $('len-out').textContent = res ? res.T.toFixed(3) + ' time units' : 'no solution found';
    $('sep-out').textContent = res ? state.sep.toFixed(2) + ' length units' : '--';
    $('veh-out').innerHTML = !res ? '' : res.paths.map((p, i) => {
      const info = res.info[i];
      const gap = info.l1 === null ? ''
        : `<div style="color:var(--ink-faint)">no path with length in (${info.l1.toFixed(2)}, ${info.l2.toFixed(2)})</div>`;
      return `<div style="color:${COLORS[i]}">${i + 1}: shortest ${info.lm.toFixed(2)}, flown ${p.length.toFixed(2)}, speed ${p.speed.toFixed(2)}</div>${gap}`;
    }).join('');
  }

  function stroke(pts) {
    ctx.beginPath();
    pts.forEach((p, i) => {
      const q = toScreen(p);
      if (i) ctx.lineTo(q.x, q.y); else ctx.moveTo(q.x, q.y);
    });
    ctx.stroke();
  }

  function grid() {
    const w = size(), h = state.view.half;
    ctx.clearRect(0, 0, w, w);
    ctx.strokeStyle = css('--panel-border', '#ccc');
    ctx.lineWidth = 0.6;
    const step = h > 14 ? 5 : 1;
    for (let g = Math.ceil((state.view.x - h) / step) * step; g <= state.view.x + h; g += step) {
      stroke([{ x: g, y: state.view.y - h }, { x: g, y: state.view.y + h }]);
    }
    for (let g = Math.ceil((state.view.y - h) / step) * step; g <= state.view.y + h; g += step) {
      stroke([{ x: state.view.x - h, y: g }, { x: state.view.x + h, y: g }]);
    }
  }

  function arrow(p, th, color, filled) {
    const q = toScreen(p), L = 11;
    ctx.save();
    ctx.translate(q.x, q.y);
    ctx.rotate(-th);
    ctx.beginPath();
    ctx.moveTo(L, 0); ctx.lineTo(-L * 0.6, L * 0.55); ctx.lineTo(-L * 0.3, 0); ctx.lineTo(-L * 0.6, -L * 0.55);
    ctx.closePath();
    ctx.fillStyle = color; ctx.strokeStyle = color; ctx.lineWidth = 1.5;
    if (filled) ctx.fill(); else ctx.stroke();
    ctx.restore();
  }

  const handleOf = (p) => {
    const q = toScreen(p);
    return { x: q.x + 24 * Math.cos(p.th), y: q.y - 24 * Math.sin(p.th) };
  };

  function marker(p, color, filled, label) {
    arrow(p, p.th, color, filled);
    const h = handleOf(p);
    ctx.beginPath();
    ctx.arc(h.x, h.y, 5, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.globalAlpha = 0.5; ctx.fill(); ctx.globalAlpha = 1;
    const q = toScreen(p);
    ctx.fillStyle = color;
    ctx.font = '600 12px sans-serif';
    ctx.fillText(label, q.x + 8, q.y - 9);
  }

  function draw() {
    grid();
    const res = state.result;
    ctx.lineJoin = 'round';
    vehicles().forEach((v, i) => {
      if ($('show-shortest').checked) {
        ctx.save();
        ctx.setLineDash([4, 5]);
        ctx.strokeStyle = COLORS[i]; ctx.lineWidth = 1.2; ctx.globalAlpha = 0.8;
        stroke(sample(v.start, CoopTiming.shortest(v.start, v.goal, state.r).segs));
        ctx.restore();
      }
      if (res) {
        ctx.strokeStyle = COLORS[i]; ctx.lineWidth = 2.5;
        ctx.globalAlpha = state.time === null ? 1 : 0.35;
        stroke(sample(v.start, res.paths[i].segs));
        ctx.globalAlpha = 1;
      }
    });
    vehicles().forEach((v, i) => {
      marker(v.start, COLORS[i], false, 'start ' + (i + 1));
      marker(v.goal, COLORS[i], false, 'goal ' + (i + 1));
    });
    if (res && state.time !== null) positions(res, state.time).forEach((p, i) => arrow(p, p.th, COLORS[i], true));
    $('time-val').textContent = res ? (state.time === null ? res.T : state.time).toFixed(2) : '--';
  }

  // ---------- playback ----------
  let frame = null, last = 0;
  function stop() {
    if (frame !== null) cancelAnimationFrame(frame);
    frame = null;
    $('play-btn').textContent = 'Play';
  }
  function tick(now) {
    const T = state.result.T;
    state.time = Math.min(T, state.time + Math.min(0.1, (now - last) / 1000) * T / 8);
    last = now;
    $('time').value = Math.round(state.time / T * $('time').max);
    draw();
    if (state.time < T) frame = requestAnimationFrame(tick);
    else { frame = null; $('play-btn').textContent = 'Play'; }
  }
  $('play-btn').addEventListener('click', () => {
    if (frame !== null) { stop(); return; }
    if (!state.result) return;
    if (state.time === null || state.time >= state.result.T) state.time = 0;
    $('play-btn').textContent = 'Pause';
    last = performance.now();
    frame = requestAnimationFrame(tick);
  });
  $('time').addEventListener('input', () => {
    if (!state.result) return;
    stop();
    state.time = state.result.T * $('time').value / $('time').max;
    draw();
  });

  // ---------- controls ----------
  function refresh(fit) {
    solve();
    if (fit) fitView();
    draw();
  }
  let pending = null;                      // at most one solve per frame
  function schedule() {
    if (pending === null) pending = requestAnimationFrame(() => { pending = null; refresh(false); });
  }
  function labels() {
    $('n-val').textContent = state.n;
    $('radius-val').textContent = state.r.toFixed(2);
    $('vmin-val').textContent = state.vmin.toFixed(2);
  }
  $('n').addEventListener('input', () => { state.n = +$('n').value; labels(); refresh(true); });
  $('radius').addEventListener('input', () => { state.r = +$('radius').value; labels(); schedule(); });
  $('radius').addEventListener('change', () => refresh(true));
  $('vmin').addEventListener('input', () => { state.vmin = +$('vmin').value; labels(); schedule(); });
  $('vmin').addEventListener('change', () => refresh(true));
  $('method').addEventListener('change', () => { state.method = $('method').value; refresh(true); });
  $('show-shortest').addEventListener('change', draw);
  function load(name) {
    state.all = PRESETS[name]();
    state.r = 1;
    state.n = name === 'line' ? 3 : 6;
    $('radius').value = 1;
    $('n').value = state.n;
    labels();
    refresh(true);
  }
  $('preset').addEventListener('change', () => load($('preset').value));
  $('reset-btn').addEventListener('click', () => {
    state.vmin = 1; state.method = 'exact';
    $('vmin').value = 1; $('method').value = 'exact'; $('preset').value = 'line';
    load('line');
  });

  // ---------- dragging ----------
  let drag = null;
  function pointer(evt) {
    const rect = canvas.getBoundingClientRect();
    const t = evt.touches ? evt.touches[0] : evt;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  function hit(pt) {
    const list = vehicles().flatMap((v) => [v.start, v.goal]);
    const near = (q) => Math.hypot(pt.x - q.x, pt.y - q.y);
    for (const p of list) if (near(handleOf(p)) < 11) return { p, rotate: true };
    for (const p of list) if (near(toScreen(p)) < 18) return { p, rotate: false };
    return null;
  }
  function down(evt) {
    drag = hit(pointer(evt));
    if (drag) evt.preventDefault();
  }
  function move(evt) {
    if (!drag) return;
    evt.preventDefault();
    const w = toWorld(pointer(evt));
    if (drag.rotate) drag.p.th = Math.atan2(w.y - drag.p.y, w.x - drag.p.x);
    else { drag.p.x = w.x; drag.p.y = w.y; }
    schedule();
  }
  const up = () => { drag = null; };
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);

  function resize() {
    const w = size(), dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr;
    canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
  }
  window.addEventListener('resize', resize);
  labels();
  solve();
  fitView();
  resize();
})();
