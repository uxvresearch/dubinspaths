// Visualizer for multi-radius Dubins paths.

(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d'), H = 6;
  const COLORS = { LSL: '#a4450f', RSR: '#0b5394', LSR: '#2e6b30', RSL: '#6a3d9a' };
  const hidden = new Set();
  const initial = () => [{ x: -3, y: -1.5, th: 0.3 }, { x: 3, y: 2, th: 2.36 }];
  let [start, goal] = initial(), drag = null, size = 0;

  const scr = (x, y) => ({ x: size / 2 + x * size / (2 * H), y: size / 2 - y * size / (2 * H) });
  const world = p => ({ x: (p.x - size / 2) * 2 * H / size, y: -(p.y - size / 2) * 2 * H / size });

  function line(a, b) { ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke(); }

  function stroke(points) {
    ctx.beginPath();
    points.forEach((q, k) => { const p = scr(q.x, q.y); k ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y); });
    ctx.stroke();
  }

  function marker(c, label) {
    const p = scr(c.x, c.y), L = 0.55 * size / (2 * H);
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-c.th);
    ctx.fillStyle = '#1c1c1c';
    ctx.beginPath(); ctx.moveTo(L, 0); ctx.lineTo(-L * 0.6, L * 0.45); ctx.lineTo(-L * 0.6, -L * 0.45); ctx.fill();
    ctx.restore();
    const h = scr(c.x + 0.95 * Math.cos(c.th), c.y + 0.95 * Math.sin(c.th));
    ctx.beginPath(); ctx.arc(h.x, h.y, 6, 0, 7); ctx.fillStyle = '#888'; ctx.fill();
    ctx.fillStyle = '#1c1c1c'; ctx.fillText(label, p.x + 8, p.y - 10);
    c._p = p; c._h = h;
  }

  function draw() {
    const r = parseFloat($('radius').value);
    const options = { n: parseInt($('count').value, 10), accel: parseFloat($('accel').value), decel: parseFloat($('decel').value) };
    $('radius-val').textContent = r.toFixed(2);
    $('count-val').textContent = options.n;
    $('accel-val').textContent = '\\(' + options.accel.toFixed(1) + '\\ \\text{m/s}^2\\)';
    $('decel-val').textContent = '\\(' + options.decel.toFixed(1) + '\\ \\text{m/s}^2\\)';

    ctx.clearRect(0, 0, size, size);
    ctx.strokeStyle = '#e3e3e3'; ctx.lineWidth = 1;
    for (let g = -H; g <= H; g++) { line(scr(g, -H), scr(g, H)); line(scr(-H, g), scr(H, g)); }

    const res = MultiRadius.pageSolve(start, goal, r, options);
    const list = $('solutions');
    list.textContent = '';
    res.solutions.forEach((s, i) => {
      const lab = document.createElement('label'), box = document.createElement('input'), txt = document.createElement('span');
      box.type = 'checkbox'; box.checked = !hidden.has(s.word);
      box.addEventListener('change', () => { box.checked ? hidden.delete(s.word) : hidden.add(s.word); draw(); });
      txt.textContent = ' ' + s.word + ': ' + s.time.toFixed(2) + ' s' + (i === 0 ? ' (fastest)' : '');
      txt.style.color = COLORS[s.word]; txt.style.fontWeight = i === 0 ? '600' : '400';
      lab.style.display = 'block';
      lab.append(box, txt); list.append(lab);
    });
    // The fastest candidate is drawn last so that it is on top.
    res.solutions.map((s, i) => ({ s, i })).reverse().forEach(({ s, i }) => {
      if (hidden.has(s.word)) return;
      ctx.strokeStyle = COLORS[s.word]; ctx.lineWidth = i === 0 ? 4 : 1.5;
      stroke(s.points);
    });
    const base = res.baseline, best = res.solutions[0];
    if (base && $('show-base').checked) {
      ctx.strokeStyle = '#1c1c1c'; ctx.lineWidth = 1.5; ctx.setLineDash([6, 5]);
      stroke(base.points);
      ctx.setLineDash([]);
    }
    $('detail').textContent = best && base
      ? `radii ${best.r1.toFixed(1)} m and ${best.r2.toFixed(1)} m; speeds ${best.v1.toFixed(1)}, ${best.vp.toFixed(1)} (peak), ${best.v3.toFixed(1)} m/s; minimum-radius ${base.word} path ${base.time.toFixed(2)} s (ratio ${(base.time / best.time).toFixed(2)})`
      : '';
    ctx.font = '15px serif';
    marker(start, 'start'); marker(goal, 'goal');
  }

  function resize() {
    size = canvas.getBoundingClientRect().width;
    const d = window.devicePixelRatio || 1;
    canvas.width = canvas.height = size * d;
    ctx.setTransform(d, 0, 0, d, 0, 0);
    draw();
  }

  const pos = e => { const b = canvas.getBoundingClientRect(); return { x: e.clientX - b.left, y: e.clientY - b.top }; };
  canvas.addEventListener('pointerdown', e => {
    const p = pos(e), near = (q, d) => Math.hypot(p.x - q.x, p.y - q.y) < d;
    for (const c of [start, goal]) {
      if (near(c._h, 12)) drag = { c, turn: true };
      else if (near(c._p, 20)) drag = { c };
      if (drag) { canvas.setPointerCapture(e.pointerId); break; }
    }
  });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    const w = world(pos(e));
    if (drag.turn) drag.c.th = Math.atan2(w.y - drag.c.y, w.x - drag.c.x);
    else { drag.c.x = w.x; drag.c.y = w.y; }
    draw();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });

  ['radius', 'count', 'accel', 'decel', 'show-base'].forEach(id => $(id).addEventListener('input', draw));
  $('reset-btn').addEventListener('click', () => {
    [start, goal] = initial();
    $('radius').value = 1; $('count').value = 10; $('accel').value = 2.6; $('decel').value = 4;
    hidden.clear();
    draw();
  });
  window.addEventListener('resize', resize);
  resize();
})();
