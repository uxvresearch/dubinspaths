// Visualizer for the Dubins TSP with disk neighborhoods.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => [{ x: -3.5, y: -2.5 }, { x: 3, y: -3 }, { x: 3.5, y: 2 }, { x: 0, y: 0.5 }, { x: -3, y: 3 }];
  let centers = init(), sol, plain, r, rho;

  function line(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  const tour = (s) => s.legs.flatMap((l) => DubinsCore.samplePath(l.start, l.word, l.tpq, r, 0.05));

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    if (plain && $('show-center').checked) line(tour(plain), '#7a9cc0', 1.5, [6, 5]);
    if (sol) line(tour(sol), '#a4450f', 3);
    centers.forEach((c, i) => {
      const p = toScreen(c);
      ctx.strokeStyle = '#2e6b30'; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(p.x, p.y, rho * k(), 0, TAU); ctx.stroke();
      ctx.fillStyle = '#2e6b30'; ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, TAU); ctx.fill();
      ctx.font = '600 15px serif'; ctx.fillText(String(i + 1), p.x + 9, p.y - 9);
    });
    if (sol) sol.poses.forEach((q) => { const p = toScreen(q); ctx.fillStyle = '#a4450f'; ctx.beginPath(); ctx.arc(p.x, p.y, 4, 0, TAU); ctx.fill(); });
    $('len-out').textContent = sol ? sol.length.toFixed(2) : '...';
    $('plain-out').textContent = plain ? plain.length.toFixed(2) : '...';
    $('order-out').textContent = sol ? sol.order.map((i) => i + 1).join(', ') : '...';
  }

  function read() {
    r = parseFloat($('radius').value); rho = parseFloat($('rho').value);
    $('radius-val').textContent = r.toFixed(2); $('rho-val').textContent = rho.toFixed(2);
  }

  // The tour is computed after a change is complete, since it takes a moment.
  function update() {
    read(); sol = plain = null; render();
    setTimeout(() => { sol = DTSPN.solve(centers, rho, r); plain = DTSPN.solve(centers, 0, r); render(); }, 30);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  let drag = -1;
  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: (t.clientX - b.left - width() / 2) / k(), y: (width() / 2 - t.clientY + b.top) / k() }; };
  function down(e) {
    const p = at(e);
    drag = centers.findIndex((c) => Math.hypot(p.x - c.x, p.y - c.y) < 0.45);
    if (drag >= 0) e.preventDefault();
  }
  function move(e) {
    if (drag < 0) return;
    e.preventDefault();
    const p = at(e);
    centers[drag] = { x: Math.max(-HALF, Math.min(HALF, p.x)), y: Math.max(-HALF, Math.min(HALF, p.y)) };
    sol = plain = null; render();
  }
  function up() { if (drag >= 0) { drag = -1; update(); } }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  ['radius', 'rho'].forEach((id) => { $(id).addEventListener('input', () => { read(); sol = plain = null; render(); }); $(id).addEventListener('change', update); });
  $('show-center').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => { $('radius').value = $('radius').defaultValue; $('rho').value = $('rho').defaultValue; centers = init(); update(); });

  read(); resize(); update();
})();
