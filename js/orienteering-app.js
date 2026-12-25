// Visualizer for the Dubins orienteering problem.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI, SCORES = [2, 1, 3, 2, 3, 1];
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const depot = { x: 0, y: 0, th: 0 };
  const init = () => [[-4, -1], [-1.5, -3.5], [2.5, -3], [4, 0.5], [1.5, 3.5], [-2.5, 2.5]].map(([x, y], i) => ({ x, y, score: SCORES[i] }));
  let targets = init(), sol = null;

  function line(pts, color, lw) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke();
  }

  function render() {
    const r = parseFloat($('radius').value);
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    if (sol) line(sol.legs.flatMap((l) => DubinsCore.samplePath(l.start, l.word, l.tpq, r, 0.05)), '#a4450f', 3);
    ctx.font = '600 15px serif';
    targets.forEach((c, i) => {
      const p = toScreen(c);
      ctx.fillStyle = sol && sol.order.includes(i) ? '#2e6b30' : '#999999';
      ctx.beginPath(); ctx.arc(p.x, p.y, 5 + 2.5 * c.score, 0, TAU); ctx.fill();
      ctx.fillText(String(c.score), p.x + 14, p.y - 10);
    });
    const d = toScreen(depot);
    ctx.fillStyle = '#0b5394'; ctx.fillRect(d.x - 7, d.y - 7, 14, 14); ctx.fillText('depot', d.x + 10, d.y - 10);
    $('score-out').textContent = sol ? sol.score + ' of ' + targets.reduce((s, t) => s + t.score, 0) : '...';
    $('len-out').textContent = sol ? sol.length.toFixed(2) : '...';
  }

  // Computed after a change is complete, since it takes a moment.
  function update() {
    $('radius-val').textContent = parseFloat($('radius').value).toFixed(2);
    $('budget-val').textContent = parseFloat($('budget').value).toFixed(1);
    sol = null; render();
    setTimeout(() => { sol = Orienteering.solve(depot, targets, parseFloat($('budget').value), parseFloat($('radius').value)); render(); }, 30);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  let drag = -1;
  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: (t.clientX - b.left - width() / 2) / k(), y: (width() / 2 - t.clientY + b.top) / k() }; };
  function down(e) {
    const p = at(e);
    drag = targets.findIndex((c) => Math.hypot(p.x - c.x, p.y - c.y) < 0.45);
    if (drag >= 0) e.preventDefault();
  }
  function move(e) {
    if (drag < 0) return;
    e.preventDefault();
    const p = at(e);
    Object.assign(targets[drag], { x: Math.max(-HALF, Math.min(HALF, p.x)), y: Math.max(-HALF, Math.min(HALF, p.y)) });
    sol = null; render();
  }
  function up() { if (drag >= 0) { drag = -1; update(); } }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  ['radius', 'budget'].forEach((id) => $(id).addEventListener('change', update));
  $('reset-btn').addEventListener('click', () => { $('radius').value = $('radius').defaultValue; $('budget').value = $('budget').defaultValue; targets = init(); update(); });

  resize(); update();
})();
