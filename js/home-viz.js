// Front-page visualization: planner selection and candidate-solution toggles.
(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d'), H = 6;
  const COLORS = ['#a4450f', '#0b5394', '#2e6b30', '#6a3d9a', '#b8860b', '#555555', '#c2185b', '#00838f'];
  const hidden = new Set();
  const start = { x: -3, y: -1.5, th: 0.3 }, goal = { x: 3, y: 2, th: 2.36 };
  let drag = null, size = 0;

  const sel = $('planner');
  Object.entries(window.Planners).forEach(([id, p]) => sel.add(new Option(p.label, id)));

  const scr = (x, y) => ({ x: size / 2 + x * size / (2 * H), y: size / 2 - y * size / (2 * H) });
  const world = (px, py) => ({ x: (px - size / 2) * 2 * H / size, y: -(py - size / 2) * 2 * H / size });
  const colorOf = word => {
    let h = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'].indexOf(word);
    if (h < 0) h = [...word].reduce((a, c) => a + c.charCodeAt(0), 0);
    return COLORS[h % COLORS.length];
  };

  function line(a, b) { ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke(); }

  function car(c, label) {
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
    const planner = window.Planners[sel.value], r = parseFloat($('radius').value);
    const W = planner.usesWind ? parseFloat($('wind-speed').value) : 0;
    const a = parseFloat($('wind-dir').value) * Math.PI / 180;
    const wind = { x: W * Math.cos(a), y: W * Math.sin(a) };
    $('wind-controls').style.display = planner.usesWind ? '' : 'none';
    $('radius-val').textContent = r.toFixed(2);
    $('wind-speed-val').textContent = parseFloat($('wind-speed').value).toFixed(2);
    $('wind-dir-val').textContent = $('wind-dir').value + ' deg';

    document.querySelectorAll('[data-ref]').forEach(e => { e.hidden = e.dataset.ref !== sel.value; });
    ctx.clearRect(0, 0, size, size);
    ctx.strokeStyle = '#e3e3e3'; ctx.lineWidth = 1;
    for (let g = -H; g <= H; g++) { line(scr(g, -H), scr(g, H)); line(scr(-H, g), scr(H, g)); }
    if (W > 0 && !planner.noField) {
      ctx.strokeStyle = '#6f93b8';
      for (let x = -5.5; x <= 5.5; x++) for (let y = -5.5; y <= 5.5; y++) {
        const L = 0.25 + 0.6 * W, u = Math.cos(a), v = Math.sin(a);
        const tip = scr(x + u * L / 2, y + v * L / 2);
        line(scr(x - u * L / 2, y - v * L / 2), tip);
        const barb = o => ({ x: tip.x - 6 * Math.cos(o - a), y: tip.y - 6 * Math.sin(o - a) });
        line(barb(0.5), tip); line(barb(-0.5), tip);
      }
    }

    const sols = planner.solutions(start, goal, r, wind);
    const list = $('solutions');
    list.textContent = '';
    sols.forEach((s, i) => {
      const lab = document.createElement('label'), box = document.createElement('input'), txt = document.createElement('span');
      box.type = 'checkbox'; box.checked = !hidden.has(s.word);
      box.addEventListener('change', () => { box.checked ? hidden.delete(s.word) : hidden.add(s.word); draw(); });
      txt.textContent = ' ' + s.word + ': ' + s.cost.toFixed(2) + (i === 0 ? ' (' + (window.Planners[sel.value].bestLabel || 'shortest') + ')' : '');
      txt.style.color = colorOf(s.word); txt.style.fontWeight = i === 0 ? '600' : '400';
      lab.style.display = 'block';
      lab.append(box, txt); list.append(lab);
    });
    // draw the shortest solution last so that it is on top
    sols.map((s, i) => ({ s, i })).reverse().forEach(({ s, i }) => {
      if (hidden.has(s.word)) return;
      ctx.strokeStyle = colorOf(s.word); ctx.lineWidth = i === 0 ? 4 : 1.5;
      ctx.beginPath();
      s.points.forEach((q, k) => { const p = scr(q.x, q.y); k ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y); });
      ctx.stroke();
    });
    ctx.font = '13px serif';
    car(start, 'start'); car(goal, 'goal');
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
    const p = pos(e), w = world(p.x, p.y);
    if (drag.turn) drag.c.th = Math.atan2(w.y - drag.c.y, w.x - drag.c.x);
    else { drag.c.x = w.x; drag.c.y = w.y; }
    draw();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });
  ['planner', 'radius', 'wind-speed', 'wind-dir'].forEach(id => $(id).addEventListener('input', draw));
  $('all-on').addEventListener('click', () => { hidden.clear(); draw(); });
  $('only-best').addEventListener('click', () => {
    const planner = window.Planners[sel.value];
    const W = planner.usesWind ? parseFloat($('wind-speed').value) : 0, a = parseFloat($('wind-dir').value) * Math.PI / 180;
    planner.solutions(start, goal, parseFloat($('radius').value), { x: W * Math.cos(a), y: W * Math.sin(a) })
      .forEach((s, i) => { i ? hidden.add(s.word) : hidden.delete(s.word); });
    draw();
  });
  window.addEventListener('resize', resize);
  resize();
})();
