// Visualizer for the shortest path in each homotopy class between two poses.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI, ACTIVE = '#a4450f', GOAL = '#38761d', START = '#0b5394';
  const COLORS = ['#674ea7', '#0b5394', '#555555', '#38761d', '#741b47', '#b08900'];
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const radius = () => parseFloat($('radius').value);

  // Start and goal of the examples, for the turning radius of each example.
  const EXAMPLES = {
    region: { r: 1, start: [-1.5, 0, 0], goal: [1.5, 0, 0] },
    arc: { r: 2, start: [-1.5, -1, 0], goal: [-1.5 + 2 * Math.sin(1.4), 1 - 2 * Math.cos(1.4), 1.4] },
    arcs: { r: 2, start: [-1.5, -0.6, 0], goal: [-1.5 + 4 * Math.sin(0.8), 3.4 - 4 * Math.cos(0.8), 0] },
    near: { r: 1, start: [0, 0, 0], goal: [0.5, -1.3, -Math.PI / 2] },
    far: { r: 1, start: [-3, -1, 0], goal: [3, 1, Math.PI / 2] },
  };
  const pose = ([x, y, th]) => ({ x, y, th });
  let start, goal, result, picked = null, drag = null;

  // A class is identified by its number and by which of the two classes it is.
  const key = (c) => c.n + c.part;

  function line(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function name(c) {
    if (c.part === 'only') return 'n = ' + c.n;
    if (result.kind === 'region') return 'n = ' + c.n + (c.part === 'first' ? ', inside \u03A9' : ', leaving \u03A9');
    return 'n = ' + c.n + (c.part === 'first' ? ', isolated path' : ', all others');
  }

  // Path word, with the number of full circles added at the start.
  function word(c) {
    if (!c.loops) return c.word;
    if (c.loopTurn === 'LR') return 'O(L) O(R) ' + c.word;
    return (c.loops > 1 ? c.loops + '\u00D7' : '') + 'O(' + c.loopTurn + ') ' + c.word;
  }

  function selected() {
    return result.classes.find((c) => key(c) === picked)
      || result.classes.find((c) => c.n === result.n0 && c.part !== 'second');
  }

  function render() {
    const w = width(), r = radius(), sel = selected();
    ctx.clearRect(0, 0, w, w);
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    if (result.omega && $('show-region').checked) {
      ctx.fillStyle = 'rgba(11, 83, 148, 0.16)';
      ctx.beginPath();
      result.omega.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
      ctx.closePath(); ctx.fill();
      line([...result.omega, result.omega[0]], '#0b5394', 1);
    }
    if ($('show-circles').checked) {
      [[start, START], [goal, GOAL]].forEach(([p, color]) => [1, -1].forEach((s) => {
        const c = toScreen({ x: p.x - s * r * Math.sin(p.th), y: p.y + s * r * Math.cos(p.th) });
        ctx.strokeStyle = color; ctx.lineWidth = 1; ctx.setLineDash([3, 4]);
        ctx.beginPath(); ctx.arc(c.x, c.y, r * k(), 0, TAU); ctx.stroke(); ctx.setLineDash([]);
      }));
    }
    if ($('show-all').checked) {
      result.classes.forEach((c, i) => { if (c !== sel) line(c.points, COLORS[i % COLORS.length], 1.4, [6, 5]); });
    }
    line(sel.points, ACTIVE, 3);
    [[start, START, 'start'], [goal, GOAL, 'goal']].forEach(([p, color, label]) => {
      const q = toScreen(p), h = toScreen({ x: p.x + 0.9 * Math.cos(p.th), y: p.y + 0.9 * Math.sin(p.th) });
      ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(q.x, q.y); ctx.lineTo(h.x, h.y); ctx.stroke();
      ctx.beginPath(); ctx.arc(q.x, q.y, 6, 0, TAU); ctx.fill();
      ctx.beginPath(); ctx.arc(h.x, h.y, 4, 0, TAU); ctx.fill();
      ctx.font = '600 14px serif'; ctx.fillText(label, q.x + 8, q.y + 17);
    });
  }

  function list() {
    const sel = selected(), box = $('class-list');
    box.textContent = '';
    result.classes.forEach((c, i) => {
      const b = document.createElement('button');
      b.type = 'button'; b.className = 'btn secondary';
      b.style.cssText = 'display:flex;justify-content:space-between;gap:8px;width:100%;padding:2px 8px;font-family:var(--font-mono);font-size:0.75rem;'
        + (c === sel ? 'border-color:' + ACTIVE + ';color:' + ACTIVE + ';' : '');
      const left = document.createElement('span'), mark = document.createElement('span'), cost = document.createElement('span');
      mark.textContent = '\u25A0 ';
      mark.style.color = c === sel ? ACTIVE : COLORS[i % COLORS.length];
      left.append(mark, name(c));
      cost.textContent = c.length.toFixed(3);
      b.append(left, cost);
      b.addEventListener('click', () => { picked = key(c); list(); render(); });
      box.appendChild(b);
    });
    const wrapped = Math.atan2(Math.sin(goal.th - start.th), Math.cos(goal.th - start.th));
    const degrees = Math.round((wrapped + TAU * sel.n) * 180 / Math.PI);
    $('word-out').textContent = word(sel);
    $('len-out').textContent = sel.length.toFixed(3) + ' units';
    $('turn-out').textContent = degrees + '\u00B0';
    const two = result.condition === 'D';
    $('cond-out').textContent = result.condition;
    $('note-out').textContent = two
      ? 'Two classes share n = ' + result.n0 + '.'
      : 'One class for each n.';
  }

  function update() {
    result = HomotopyClasses.analyze(start, goal, radius(), 2);
    $('radius-val').textContent = radius().toFixed(2);
    list(); render();
  }

  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function load(id) {
    const ex = EXAMPLES[id];
    $('radius').value = ex.r;
    start = pose(ex.start); goal = pose(ex.goal); picked = null;
    update();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (result) render();
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  function down(e) {
    const pt = pointer(e);
    for (const [mode, h, reach] of [['rotate', 0.9, 12], ['move', 0, Math.max(14, 0.5 * k())]]) {
      for (const p of [goal, start]) {
        const q = toScreen({ x: p.x + h * Math.cos(p.th), y: p.y + h * Math.sin(p.th) });
        if (Math.hypot(pt.x - q.x, pt.y - q.y) < reach) { drag = { p, mode }; e.preventDefault(); return; }
      }
    }
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const pt = pointer(e), p = drag.p, clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    const x = (pt.x - width() / 2) / k(), y = (width() / 2 - pt.y) / k();
    if (drag.mode === 'move') { p.x = clamp(x); p.y = clamp(y); }
    else p.th = Math.atan2(y - p.y, x - p.x);
    $('example').value = 'custom';
    schedule();
  }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', () => { $('example').value = 'custom'; schedule(); });
  $('example').addEventListener('change', () => { if (EXAMPLES[$('example').value]) load($('example').value); });
  ['show-all', 'show-region', 'show-circles'].forEach((id) => $(id).addEventListener('change', render));
  $('reset-btn').addEventListener('click', () => { $('example').value = 'region'; load('region'); });

  resize(); load('region');
})();
