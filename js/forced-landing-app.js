// Visualizer: the path word selected from the position of the landing point.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 4000, TAU = 2 * Math.PI, ORANGE = '#a4450f', BLUE = '#0b5394';
  const FILL = { LS: '#e3ecf5', RS: '#f5ead9', LR: '#e2efdc', RL: '#f0e0ec' };
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const toWorld = (p) => ({ x: (p.x - width() / 2) / k(), y: (width() / 2 - p.y) / k() });
  const deg = (a) => (a * 180 / Math.PI).toFixed(1) + ' deg';

  let goal = { x: 0, y: 1000 }, drag = false;
  const radius = () => parseFloat($('radius').value);
  const start = () => ({ x: 0, y: 0, th: parseFloat($('th').value) * Math.PI / 180 });

  function line(pts, color, lw, dashed) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dashed ? [6, 5] : []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function dot(q, color, radiusPx) {
    const p = toScreen(q);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, radiusPx, 0, TAU); ctx.fill();
  }

  function label(q, text) {
    const p = toScreen(q);
    ctx.fillStyle = '#444444'; ctx.font = '600 15px serif'; ctx.textAlign = 'center';
    ctx.fillText(text, p.x, p.y + 5); ctx.textAlign = 'start';
  }

  // Word of the selection rule on a grid of cells.
  function map(s, r) {
    const w = width(), cell = 4;
    for (let i = 0; i < w; i += cell) {
      for (let j = 0; j < w; j += cell) {
        const q = ForcedLanding.local(s, toWorld({ x: i + cell / 2, y: j + cell / 2 }));
        ctx.fillStyle = FILL[ForcedLanding.word(q.x, q.y, r)];
        ctx.fillRect(i, j, cell + 0.5, cell + 0.5);
      }
    }
    const at = (x, y) => ({ x: x * Math.cos(s.th) - y * Math.sin(s.th), y: x * Math.sin(s.th) + y * Math.cos(s.th) });
    label(at(-1800, 1500), 'LS'); label(at(-1800, -1500), 'RS');
    label(at(0, 1.45 * r), 'RL'); label(at(0, -1.45 * r), 'LR');
  }

  function update() {
    const s = start(), r = radius(), w = width();
    const sel = ForcedLanding.solve(s, goal, r);
    ctx.clearRect(0, 0, w, w);
    if ($('show-map').checked) map(s, r);
    for (let g = -HALF; g <= HALF; g += 1000) {
      const color = g ? 'rgba(0,0,0,0.08)' : 'rgba(0,0,0,0.3)';
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], color, 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], color, 1);
    }
    for (const d of [1, -1]) {
      const c = { x: -d * r * Math.sin(s.th), y: d * r * Math.cos(s.th) };
      const pts = [];
      for (let i = 0; i <= 120; i++) pts.push({ x: c.x + r * Math.cos(TAU * i / 120), y: c.y + r * Math.sin(TAU * i / 120) });
      line(pts, '#777777', 1.2, true);
      dot(c, '#777777', 3);
    }

    // Shortest candidate of each word, computed without the selection rule.
    const all = FreeHeading.candidates(s, goal, r);
    const best = ['LR', 'LS', 'RL', 'RS'].map((word) => [word, all.find((c) => c.word === word)]);
    if ($('show-all').checked) {
      best.forEach(([word, c]) => {
        if (c && word !== sel.word) line(FreeHeading.sample(s, c.segments, r, 30), '#666666', 1.4, true);
      });
    }
    line(FreeHeading.sample(s, sel.segments, r, 30), ORANGE, 3);
    line([s, { x: s.x + 450 * Math.cos(s.th), y: s.y + 450 * Math.sin(s.th) }], '#1c1c1c', 2.5);
    dot(s, '#1c1c1c', 6);
    line([goal, { x: goal.x + 350 * Math.cos(sel.heading), y: goal.y + 350 * Math.sin(sel.heading) }], BLUE, 2);
    dot(goal, BLUE, 7);

    $('radius-val').textContent = r.toFixed(0);
    $('th-val').textContent = $('th').value + ' deg';
    $('word-out').textContent = sel.word;
    $('len-out').textContent = sel.length.toFixed(1);
    $('seg-out').textContent = sel.segments.map(([kind, v]) => (kind === 'S' ? 'line ' : 'arc ' + kind + ' ') + v.toFixed(1)).join(', ');
    $('dl-out').textContent = sel.dL.toFixed(1);
    $('dr-out').textContent = sel.dR.toFixed(1);
    $('head-out').textContent = deg(sel.heading);
    $('cand-body').innerHTML = best.map(([word, c]) =>
      '<tr><td class="word">' + word + (word === sel.word ? ' (selected)' : '') + '</td><td>' +
      (c ? c.length.toFixed(1) : 'none') + '</td></tr>').join('');
  }

  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    update();
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  function place(e) {
    const q = toWorld(pointer(e)), clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    goal = { x: clamp(q.x), y: clamp(q.y) };
    schedule();
  }
  function down(e) {
    const pt = pointer(e), g = toScreen(goal);
    if (Math.hypot(pt.x - g.x, pt.y - g.y) < 18) { drag = true; e.preventDefault(); }
  }
  function move(e) { if (drag) { e.preventDefault(); place(e); } }
  function up() { drag = false; }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', schedule);
  $('th').addEventListener('input', schedule);
  $('show-map').addEventListener('change', update);
  $('show-all').addEventListener('change', update);
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    $('th').value = $('th').defaultValue;
    goal = { x: 0, y: 1000 };
    update();
  });

  resize();
})();
