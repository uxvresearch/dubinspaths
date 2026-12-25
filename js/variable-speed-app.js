// Visualization for variable-speed.html: candidate toggles, speed along the
// selected path, and a speed profile.

(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const profile = $('profile'), pctx = profile.getContext('2d');
  const planner = window.Planners.variable;
  planner.maxSolutions = 16;
  const H = 6, FAST = '#0b5394', SLOW = '#d9480f', OTHER = '#9a9a9a';
  const start = {}, goal = {};
  let hidden = new Set(), sols = [], drag = null, size = 0, pending = false;

  const scr = (x, y) => ({ x: size / 2 + x * size / (2 * H), y: size / 2 - y * size / (2 * H) });
  const world = p => ({ x: (p.x - size / 2) * 2 * H / size, y: -(p.y - size / 2) * 2 * H / size });

  function line(c, a, b) { c.beginPath(); c.moveTo(a.x, a.y); c.lineTo(b.x, b.y); c.stroke(); }

  function car(c, label) {
    const p = scr(c.x, c.y), L = 0.45 * size / (2 * H);
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-c.th);
    ctx.fillStyle = '#1c1c1c';
    ctx.beginPath(); ctx.moveTo(L, 0); ctx.lineTo(-L * 0.6, L * 0.45); ctx.lineTo(-L * 0.6, -L * 0.45); ctx.fill();
    ctx.restore();
    const h = scr(c.x + 0.95 * Math.cos(c.th), c.y + 0.95 * Math.sin(c.th));
    ctx.beginPath(); ctx.arc(h.x, h.y, 6, 0, 7); ctx.fillStyle = '#888'; ctx.fill();
    ctx.fillStyle = '#1c1c1c'; ctx.font = '13px serif'; ctx.fillText(label, p.x + 8, p.y - 10);
    c._p = p; c._h = h;
  }

  function path(pts) {
    ctx.beginPath();
    pts.forEach((q, i) => { const p = scr(q.x, q.y); i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y); });
    ctx.stroke();
  }

  // Selected path: color and width indicate the speed. The speed stored at
  // point i applies to the piece from point i to point i + 1.
  function speedPath(pts) {
    ctx.lineCap = 'round';
    let i = 0;
    while (i < pts.length - 1) {
      let j = i;
      while (j < pts.length - 1 && pts[j].v === pts[i].v) j++;
      const slow = pts[i].v < 1;
      ctx.strokeStyle = slow ? SLOW : FAST; ctx.lineWidth = slow ? 7 : 4;
      path(pts.slice(i, j + 1));
      i = j;
    }
  }

  // Open circles at the switching points.
  function switches(s, R) {
    let q = { ...start };
    const rho = planner.ratio;
    ctx.lineWidth = 1.5; ctx.strokeStyle = '#1c1c1c';
    s.segments.slice(0, -1).forEach(seg => {
      const pts = window.VariableSpeed.sample(q, [seg], R, rho, 0.5);
      q = pts[pts.length - 1];
      const p = scr(q.x, q.y);
      ctx.beginPath(); ctx.arc(p.x, p.y, 4, 0, 7); ctx.fillStyle = '#fff'; ctx.fill(); ctx.stroke();
    });
  }

  function drawProfile(s, R) {
    const w = profile.getBoundingClientRect().width, h = 110, d = window.devicePixelRatio || 1;
    profile.width = w * d; profile.height = h * d;
    pctx.setTransform(d, 0, 0, d, 0, 0);
    pctx.font = '12px serif'; pctx.fillStyle = '#1c1c1c';
    const x0 = 34, x1 = w - 8, y0 = h - 26, y1 = 12;
    const Y = v => y0 - v * (y0 - y1);
    pctx.strokeStyle = '#999'; pctx.lineWidth = 1;
    line(pctx, { x: x0, y: y0 }, { x: x1, y: y0 }); line(pctx, { x: x0, y: y0 }, { x: x0, y: y1 });
    pctx.fillText('speed', 2, 10); pctx.fillText('1', x0 - 10, Y(1) + 4); pctx.fillText('0', x0 - 10, y0 + 4);
    pctx.fillText('time', (x0 + x1) / 2 - 10, h - 4); pctx.fillText('0', x0, y0 + 14);
    if (!s) return;
    pctx.fillText(s.cost.toFixed(2), x1 - 30, y0 + 14);
    let t = 0;
    s.segments.forEach(seg => {
      const dur = seg.a * R, v = seg.type === 'C' ? planner.ratio : 1;
      const xa = x0 + (x1 - x0) * t / s.cost, xb = x0 + (x1 - x0) * (t + dur) / s.cost;
      pctx.strokeStyle = v < 1 ? SLOW : FAST; pctx.lineWidth = 3;
      line(pctx, { x: xa, y: Y(v) }, { x: xb, y: Y(v) });
      pctx.fillStyle = v < 1 ? SLOW : FAST;
      if (xb - xa > 9) pctx.fillText(seg.type, (xa + xb) / 2 - 4, Y(v) + (v > 0.85 ? 14 : -6));
      pctx.fillStyle = '#1c1c1c';
      t += dur;
    });
  }

  function compute() {
    sols = planner.solutions(start, goal, parseFloat($('radius').value), { x: 0, y: 0 });
  }

  function draw() {
    const R = parseFloat($('radius').value);
    ctx.clearRect(0, 0, size, size);
    ctx.strokeStyle = '#e3e3e3'; ctx.lineWidth = 1;
    for (let g = -H; g <= H; g++) { line(ctx, scr(g, -H), scr(g, H)); line(ctx, scr(-H, g), scr(H, g)); }
    const best = sols.find(s => !hidden.has(s.word));
    ctx.lineWidth = 1.2; ctx.strokeStyle = OTHER;
    if ($('show-others').checked) sols.forEach(s => { if (s !== best && !hidden.has(s.word)) path(s.points); });
    const full = sols.find(s => s.maxSpeed);
    if ($('show-dubins').checked && full) {
      ctx.setLineDash([6, 5]); ctx.strokeStyle = '#1c1c1c'; ctx.lineWidth = 1.6; path(full.points); ctx.setLineDash([]);
    }
    if (best) { speedPath(best.points); switches(best, R); }
    car(start, 'start'); car(goal, 'goal');

    drawProfile(best, R);
    $('word-out').textContent = best ? best.word : 'none';
    $('len-out').textContent = best ? best.cost.toFixed(3) : 'none';
    $('full-out').textContent = full ? full.cost.toFixed(3) : 'none';
  }

  function list() {
    const box = $('solutions');
    box.textContent = '';
    sols.forEach((s, i) => {
      const lab = document.createElement('label'), chk = document.createElement('input'), txt = document.createElement('span');
      chk.type = 'checkbox'; chk.checked = !hidden.has(s.word);
      chk.addEventListener('change', () => { chk.checked ? hidden.delete(s.word) : hidden.add(s.word); draw(); });
      txt.textContent = ' ' + s.word + ': ' + s.cost.toFixed(3) + (s.maxSpeed ? ' (max-speed Dubins)' : '');
      txt.style.fontWeight = i === 0 ? '600' : '400';
      lab.style.display = 'block';
      lab.append(chk, txt); box.append(lab);
    });
  }

  // At most one solve per animation frame while dragging.
  function update() {
    planner.ratio = parseFloat($('ratio').value);
    $('radius-val').textContent = parseFloat($('radius').value).toFixed(2);
    $('ratio-val').textContent = planner.ratio.toFixed(2);
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; compute(); list(); draw(); });
  }

  // The example of Sec. VIII of the paper: R = 1, vmin/vmax = 0.3, and a
  // terminal state (0, 2, 2 pi / 3) relative to the initial state (0, 0, 0).
  function preset() {
    Object.assign(start, { x: 0, y: -1, th: 0 });
    Object.assign(goal, { x: 0, y: 1, th: 2 * Math.PI / 3 });
    $('radius').value = 1; $('ratio').value = 0.3;
    hidden = new Set();
    update();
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
    update();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });
  ['radius', 'ratio'].forEach(id => $(id).addEventListener('input', update));
  ['show-others', 'show-dubins'].forEach(id => $(id).addEventListener('change', draw));
  $('all-on').addEventListener('click', () => { hidden.clear(); list(); draw(); });
  $('only-best').addEventListener('click', () => {
    hidden = new Set(sols.slice(1).map(s => s.word)); list(); draw();
  });
  $('example').addEventListener('click', preset);
  window.addEventListener('resize', resize);

  Object.assign(start, { x: 0, y: -1, th: 0 });
  Object.assign(goal, { x: 0, y: 1, th: 2 * Math.PI / 3 });
  resize();
  preset();
})();
