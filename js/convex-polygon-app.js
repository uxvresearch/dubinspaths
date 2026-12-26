// Visualizer for the shortest Dubins path inside a convex polygon.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI, HANDLE = 0.8;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });

  const points = (list) => list.map(([x, y]) => ({ x, y }));
  const SHAPES = {
    hexagon: points([[-4.6, -1.5], [-1.5, -4.2], [3.4, -3.6], [4.9, 0.4], [1.6, 3.9], [-2.8, 3.4]]),
    pentagon: points([[-3.6, -4], [3.2, -4.4], [4.8, 0.8], [0.4, 4.8], [-4.8, 1.4]]),
    quadrilateral: points([[-4.8, -2.6], [4.6, -3.4], [3.8, 2.8], [-4.2, 3.6]]),
  };
  const START = { x: 1.9, y: -1.7, th: 6.04 }, GOAL = { x: 0.45, y: -2.15, th: 2.44 };
  let poly, start, goal, path = null, open = null, drag = null;
  let reach = null, reachRaster = null, reachPct = null;
  const reachBuf = document.createElement('canvas');
  const REACH_N = 220;

  function buildReachRaster() {
    if (!reach) { reachRaster = null; reachPct = null; return; }
    reachBuf.width = REACH_N;
    reachBuf.height = REACH_N;
    const bctx = reachBuf.getContext('2d');
    const img = bctx.createImageData(REACH_N, REACH_N);
    const data = img.data;
    const grid = new Uint8Array(REACH_N * REACH_N);
    const E = reach.E, R = reach.R;
    let tot = 0, ok = 0;
    for (let py = 0; py < REACH_N; py++) {
      const wy = HALF - (py + 0.5) * (2 * HALF) / REACH_N;
      const sy = wy / R;
      for (let px = 0; px < REACH_N; px++) {
        const wx = -HALF + (px + 0.5) * (2 * HALF) / REACH_N;
        const sx = wx / R;
        let insideP = true;
        for (let i = 0; i < E.length; i++) {
          if (E[i].nx * sx + E[i].ny * sy > E[i].d + 1e-8) { insideP = false; break; }
        }
        if (!insideP) continue;
        tot++;
        const hit = ConvexPolygon.isPointReachable(reach, { x: wx, y: wy });
        const idx = py * REACH_N + px;
        grid[idx] = hit ? 2 : 1;
        if (hit) ok++;
      }
    }
    for (let py = 0; py < REACH_N; py++) {
      for (let px = 0; px < REACH_N; px++) {
        const idx = py * REACH_N + px;
        const v = grid[idx];
        if (!v) continue;
        let edge = false;
        if (v === 2) {
          if ((px > 0 && grid[idx - 1] === 1) || (px + 1 < REACH_N && grid[idx + 1] === 1)
            || (py > 0 && grid[idx - REACH_N] === 1) || (py + 1 < REACH_N && grid[idx + REACH_N] === 1)) {
            edge = true;
          }
        }
        const off = idx * 4;
        if (edge) {
          data[off] = 11; data[off + 1] = 83; data[off + 2] = 148; data[off + 3] = 180;
        } else if (v === 2) {
          data[off] = 11; data[off + 1] = 83; data[off + 2] = 148; data[off + 3] = 44;
        } else {
          data[off] = 164; data[off + 1] = 69; data[off + 2] = 15; data[off + 3] = 36;
        }
      }
    }
    bctx.putImageData(img, 0, 0);
    reachRaster = reachBuf;
    reachPct = tot ? (100 * ok / tot) : 0;
  }

  function load() {
    poly = SHAPES[$('shape').value].map((p) => ({ ...p }));
    start = { ...START };
    goal = { ...GOAL };
  }

  const r = () => parseFloat($('radius').value);

  function line(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function disc(point, color, radius) {
    const p = toScreen(point);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, radius, 0, TAU); ctx.fill();
  }

  const handle = (pose) => ({ x: pose.x + HANDLE * Math.cos(pose.th), y: pose.y + HANDLE * Math.sin(pose.th) });

  function pose(c, color, label) {
    line([c, handle(c)], color, 2.5);
    disc(c, color, 7);
    disc(handle(c), color, 4.5);
    const p = toScreen(c);
    ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(label, p.x + 9, p.y - 9);
  }

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    if ($('show-reach') && $('show-reach').checked && reachRaster) {
      ctx.save();
      ctx.beginPath();
      poly.forEach((v, i) => { const p = toScreen(v); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
      ctx.closePath();
      ctx.clip();
      ctx.drawImage(reachRaster, 0, 0, width(), width());
      ctx.restore();
    }
    line([...poly, poly[0]], '#2e6b30', 3);
    poly.forEach((v) => disc(v, '#2e6b30', 6));
    const R = r();
    // The two circles of minimum turning radius at each end.
    [start, goal].forEach((c) => [1, -1].forEach((s) => {
      const o = { x: c.x - s * R * Math.sin(c.th), y: c.y + s * R * Math.cos(c.th) };
      line(Array.from({ length: 73 }, (_, i) => ({ x: o.x + R * Math.cos(i * TAU / 72), y: o.y + R * Math.sin(i * TAU / 72) })),
        '#bbbbbb', 1, [4, 4]);
    }));
    if ($('show-open').checked && open) line(ConvexPolygon.sample(start, open.segments, R), '#555555', 1.8, [7, 5]);
    if (path) line(ConvexPolygon.sample(start, path.segments, R), '#a4450f', 3.5);
    pose(start, '#0b5394', 'start');
    pose(goal, '#741b47', 'goal');
  }

  // While an item is dragged, paths of type (B.iii) are left out.
  function update() {
    const R = r();
    $('radius-val').textContent = R.toFixed(2);
    path = ConvexPolygon.solve(poly, start, goal, R, { quick: drag !== null });
    open = ConvexPolygon.unbounded(start, goal, R);
    $('len-out').textContent = path ? path.length.toFixed(3) + ' units' : 'no path found';
    $('word-out').textContent = path ? path.segments.map((s) => s.type).join(' ') : '\u2013';
    $('count-out').textContent = path ? path.segments.length : '\u2013';
    $('open-out').textContent = open.length.toFixed(3) + ' units';
    const showReach = !!($('show-reach') && $('show-reach').checked);
    if ($('reach-out')) $('reach-out').hidden = !showReach;
    if (showReach) {
      reach = ConvexPolygon.reachableRegion(poly, start, R);
      buildReachRaster();
      $('reach-area').textContent = reachPct.toFixed(1) + '% of polygon';
      $('reach-goal').textContent = ConvexPolygon.isPointReachable(reach, goal) ? 'reachable' : 'unreachable';
    } else {
      reach = null;
      reachRaster = null;
      reachPct = null;
    }
    render();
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
    if (poly) render();
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), o = toScreen({ x: 0, y: 0 });
    return { x: (e.clientX - rect.left - o.x) / k(), y: (o.y - e.clientY + rect.top) / k() };
  }
  const near = (a, b, pixels) => Math.hypot(a.x - b.x, a.y - b.y) * k() < pixels;

  // Index of the wall within a few pixels of q, or -1.
  function wallAt(q) {
    return ConvexPolygon.edges(poly).findIndex((e) => {
      const t = (q.x - e.ax) * e.ux + (q.y - e.ay) * e.uy;
      return t > 0 && t < e.len && Math.abs(e.nx * q.x + e.ny * q.y - e.d) * k() < 9;
    });
  }

  function accept(trial) {
    const on = (p) => Math.abs(p.x) <= HALF && Math.abs(p.y) <= HALF;
    if (trial.every(on) && ConvexPolygon.isConvex(trial)
      && ConvexPolygon.inside(trial, start) && ConvexPolygon.inside(trial, goal)) poly = trial;
  }

  // Wall i moves parallel to itself to pass through q. Its ends slide along the
  // lines of the two neighboring walls.
  function moveWall(i, q) {
    const E = ConvexPolygon.edges(poly), n = E.length, e = E[i];
    const d = e.nx * q.x + e.ny * q.y;
    const meet = (f) => {
      const det = e.nx * f.ny - e.ny * f.nx;
      return { x: (d * f.ny - f.d * e.ny) / det, y: (e.nx * f.d - f.nx * d) / det };
    };
    const a = meet(E[(i + n - 1) % n]), b = meet(E[(i + 1) % n]);
    // The wall must keep its direction.
    if ((b.x - a.x) * e.ux + (b.y - a.y) * e.uy <= 0.05) return;
    const trial = poly.slice();
    trial[i] = a;
    trial[(i + 1) % n] = b;
    accept(trial);
  }

  canvas.addEventListener('pointerdown', (ev) => {
    const q = pointer(ev);
    const vertex = poly.findIndex((v) => near(q, v, 14));
    if (near(q, handle(start), 14)) drag = { kind: 'heading', pose: start };
    else if (near(q, handle(goal), 14)) drag = { kind: 'heading', pose: goal };
    else if (near(q, start, 14)) drag = { kind: 'point', pose: start };
    else if (near(q, goal, 14)) drag = { kind: 'point', pose: goal };
    else if (vertex >= 0) drag = { kind: 'vertex', i: vertex };
    else if (wallAt(q) >= 0) drag = { kind: 'wall', i: wallAt(q) };
    else return;
    canvas.setPointerCapture(ev.pointerId);
    ev.preventDefault();
  });
  canvas.addEventListener('pointermove', (ev) => {
    if (!drag) return;
    const q = pointer(ev);
    if (drag.kind === 'heading') drag.pose.th = Math.atan2(q.y - drag.pose.y, q.x - drag.pose.x);
    else if (drag.kind === 'point') {
      // The start and the goal remain inside the polygon.
      if (ConvexPolygon.inside(poly, q)) Object.assign(drag.pose, q);
    } else if (drag.kind === 'vertex') accept(poly.map((v, i) => (i === drag.i ? q : v)));
    else moveWall(drag.i, q);
    schedule();
  });
  ['pointerup', 'pointercancel'].forEach((t) => canvas.addEventListener(t, () => {
    if (drag) { drag = null; schedule(); }
  }));
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', schedule);
  $('show-open').addEventListener('change', render);
  if ($('show-reach')) $('show-reach').addEventListener('change', update);
  $('shape').addEventListener('change', () => { load(); update(); });
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    $('shape').value = 'pentagon';
    load(); update();
  });

  load();
  resize();
  update();
})();
