// Visualizer for coverage of a polygonal region by a Dubins car.

(function () {
  const $ = (id) => document.getElementById(id);
  // World window and region limits, in length units.
  const VIEW = { x0: -2.5, x1: 14.5, y0: -2.5, y1: 10.5 };
  const BOX = { x0: 0, x1: 12, y0: 0, y1: 8 };
  const rect = (x0, y0, x1, y1) => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
  // Each preset is a list of rings. The rings listed in `move` can be dragged.
  const PRESETS = {
    hole: () => ({ rings: [rect(0, 0, 12, 8), rect(4, 2.5, 8, 5.5)], move: [1] }),
    islands: () => ({
      rings: [rect(0, 0, 12, 8),
        [[2, 4.5], [3.5, 3], [5, 4.5], [3.5, 6]],
        [[7, 1.5], [9.5, 2], [9, 4], [7.5, 3.5]]],
      move: [1, 2],
    }),
    separate: () => ({
      rings: [[[0, 0.5], [4.5, 0], [5, 6.5], [1, 7.5]], rect(7, 1.5, 12, 6)],
      move: [0, 1],
    }),
  };

  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (VIEW.x1 - VIEW.x0);
  const toScreen = (p) => ({ x: (p.x - VIEW.x0) * k(), y: (VIEW.y1 - p.y) * k() });
  const toWorld = (p) => ({ x: p.x / k() + VIEW.x0, y: VIEW.y1 - p.y / k() });

  let scene = PRESETS.hole(), seed = 1, drag = null, list = [], results = null;

  const rho = () => parseFloat($('radius').value);
  const phi = () => parseFloat($('sensor').value);

  function line(pts, color, lw, dashed) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    ctx.setLineDash(dashed ? [6, 5] : []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function trace(ring) {
    ring.forEach((v, i) => {
      const p = toScreen({ x: v[0], y: v[1] });
      if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y);
    });
    ctx.closePath();
  }

  function render() {
    const w = width(), h = w * (VIEW.y1 - VIEW.y0) / (VIEW.x1 - VIEW.x0);
    ctx.clearRect(0, 0, w, h);
    ctx.beginPath();
    scene.rings.forEach(trace);
    ctx.fillStyle = '#ece7da'; ctx.fill('evenodd');
    ctx.strokeStyle = '#555555'; ctx.lineWidth = 1.5; ctx.stroke();

    const current = results && results[$('graph').value];
    if ($('show-sensor').checked && current) {
      ctx.save();
      ctx.strokeStyle = 'rgba(11,83,148,0.16)'; ctx.lineWidth = 2 * phi() * k(); ctx.lineCap = 'round';
      list.forEach((p) => {
        const a = toScreen({ x: p.x, y: p.y0 }), b = toScreen({ x: p.x, y: p.y1 });
        ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y + 0.01); ctx.stroke();
      });
      ctx.restore();
    }
    if ($('show-cells').checked) {
      DubinsCoverage.decompose(scene.rings).forEach((cell) => {
        cell.pieces.forEach((piece, i) => {
          const at = (e, x) => e[0][1] + (e[1][1] - e[0][1]) * (x - e[0][0]) / (e[1][0] - e[0][0]);
          const side = (x) => line([{ x, y: at(piece.lo, x) }, { x, y: at(piece.hi, x) }], '#38761d', 2, true);
          if (i === 0) side(piece.xa);
          if (i === cell.pieces.length - 1) side(piece.xb);
        });
      });
    }
    if (!current) return;
    const pieces = DubinsCoverage.path(list, current, rho(), 0.05);
    pieces.forEach(({ turn }) => { if (turn.length) line(turn, '#a4440f', 1.6); });
    pieces.forEach(({ sweep: [a, b] }) => {
      line([a, b], '#0b5394', 3);
      // Arrow that shows the direction of travel.
      const m = toScreen({ x: a.x, y: (a.y + b.y) / 2 }), s = b.y >= a.y ? -1 : 1;
      if (Math.abs(b.y - a.y) < 0.1) return;
      ctx.fillStyle = '#0b5394'; ctx.beginPath();
      ctx.moveTo(m.x, m.y + 6 * s); ctx.lineTo(m.x - 5, m.y - 4 * s); ctx.lineTo(m.x + 5, m.y - 4 * s);
      ctx.fill();
    });
  }

  function readout() {
    for (const graph of ['complete', 'specified']) {
      const res = results && results[graph];
      $(graph + '-len').textContent = res ? res.length.toFixed(1) : '\u2013';
      $(graph + '-turn').textContent = res ? res.turnLength.toFixed(1) : '\u2013';
      $(graph + '-vertices').textContent = res ? res.vertices : '\u2013';
      $(graph + '-edges').textContent = res ? res.edges : '\u2013';
      $(graph + '-time').textContent = res && res.time !== null ? res.time.toFixed(0) + ' ms' : '\u2013';
    }
    $('count-out').textContent = list.length;
    $('cells-out').textContent = list.length ? list[list.length - 1].cell + 1 : 0;
  }

  // While a region is dragged, the tour search is shortened.
  function update() {
    $('radius-val').textContent = rho().toFixed(2);
    $('sensor-val').textContent = phi().toFixed(2);
    list = DubinsCoverage.passes(scene.rings, phi());
    const turn = DubinsCoverage.turns(list, rho());
    results = {};
    const names = drag ? [$('graph').value] : ['complete', 'specified'];
    for (const graph of names) {
      const t0 = performance.now();
      const res = DubinsCoverage.plan(list, rho(), { graph, seed, turn, kicks: drag ? 0 : 25 });
      res.time = drag ? null : performance.now() - t0;
      results[graph] = res;
    }
    readout();
    render();
  }

  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    setTimeout(() => { pending = false; update(); }, 30);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    canvas.style.aspectRatio = `${VIEW.x1 - VIEW.x0} / ${VIEW.y1 - VIEW.y0}`;
    const w = width(), h = w * (VIEW.y1 - VIEW.y0) / (VIEW.x1 - VIEW.x0);
    canvas.width = w * dpr; canvas.height = h * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function inside(p, ring) {
    let odd = false;
    ring.forEach((a, i) => {
      const b = ring[(i + 1) % ring.length];
      if ((a[1] > p.y) !== (b[1] > p.y) && p.x < a[0] + (b[0] - a[0]) * (p.y - a[1]) / (b[1] - a[1])) odd = !odd;
    });
    return odd;
  }

  // Bounding boxes must stay apart, which keeps the rings from overlapping.
  const bounds = (ring) => ({
    x0: Math.min(...ring.map((v) => v[0])), x1: Math.max(...ring.map((v) => v[0])),
    y0: Math.min(...ring.map((v) => v[1])), y1: Math.max(...ring.map((v) => v[1])),
  });
  const apart = (a, b) => a.x1 + 0.2 < b.x0 || b.x1 + 0.2 < a.x0 || a.y1 + 0.2 < b.y0 || b.y1 + 0.2 < a.y0;

  function pointer(e) {
    const box = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return toWorld({ x: t.clientX - box.left, y: t.clientY - box.top });
  }
  function down(e) {
    const p = pointer(e);
    const i = scene.move.find((j) => inside(p, scene.rings[j]));
    if (i === undefined) return;
    drag = { i, start: p, ring: scene.rings[i].map((v) => v.slice()) };
    e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = pointer(e), snap = (v) => Math.round(v * 4) / 4;
    const dx = snap(p.x - drag.start.x), dy = snap(p.y - drag.start.y);
    const ring = drag.ring.map((v) => [v[0] + dx, v[1] + dy]);
    const b = bounds(ring);
    // Holes stay inside the outer rectangle. Separate areas stay inside it too.
    const isHole = !scene.move.includes(0), gap = isHole ? 0.25 : 0;
    if (b.x0 < BOX.x0 + gap || b.x1 > BOX.x1 - gap || b.y0 < BOX.y0 + gap || b.y1 > BOX.y1 - gap) return;
    if (scene.move.some((j) => j !== drag.i && !apart(b, bounds(scene.rings[j])))) return;
    if (ring.every((v, n) => v[0] === scene.rings[drag.i][n][0] && v[1] === scene.rings[drag.i][n][1])) return;
    scene.rings[drag.i] = ring;
    schedule();
  }
  function up() { if (drag) { drag = null; schedule(); } }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', () => { $('radius-val').textContent = rho().toFixed(2); schedule(); });
  $('sensor').addEventListener('input', () => { $('sensor-val').textContent = phi().toFixed(2); schedule(); });
  $('region').addEventListener('change', () => { scene = PRESETS[$('region').value](); update(); });
  $('graph').addEventListener('change', render);
  $('show-cells').addEventListener('change', render);
  $('show-sensor').addEventListener('change', render);
  $('dirs-btn').addEventListener('click', () => { seed++; update(); });
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    $('sensor').value = $('sensor').defaultValue;
    $('region').value = 'hole';
    $('graph').value = 'specified';
    $('show-cells').checked = $('show-sensor').checked = true;
    scene = PRESETS.hole(); seed = 1; update();
  });

  resize(); update();
})();
