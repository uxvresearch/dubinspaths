// Multi-vehicle Dubins TSP visualizer. The algorithm is in js/multi-tsp.js.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const HALF = 6;
  const COLORS = ['#2f6fdf', '#d9480f', '#2b8a3e', '#9c36b5', '#b08800'];
  const START_DEPOTS = [{ x: -4, y: -4 }, { x: 4, y: 4 }, { x: 4, y: -4 }, { x: -4, y: 4 }, { x: 0, y: 0 }];
  const ctl = {
    objective: $('objective'), vehicles: $('vehicles'), depots: $('depots'), count: $('count'),
    radius: $('radius'), animate: $('animate'),
  };

  let seed = 3, targets = [], depots = [], sol = null, paths = [], last = {};
  let drag = null, timer = 0, travelled = 0, then = 0;

  // Seeded random numbers (mulberry32).
  function random() {
    seed = (seed + 0x6D2B79F5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t ^= t + Math.imul(t ^ (t >>> 7), 61 | t);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  const newTarget = () => ({ x: 10 * random() - 5, y: 10 * random() - 5 });

  function setCount(n) {
    while (targets.length < n) targets.push(newTarget());
    targets.length = n;
  }
  function setDepots(n) {
    while (depots.length < n) depots.push({ ...START_DEPOTS[depots.length] });
    depots.length = n;
  }

  const r = () => parseFloat(ctl.radius.value);
  const vehicles = () => +ctl.vehicles.value;

  function compute(quick) {
    if (quick) sol = MultiTSP.reheading(depots, targets, sol.routes, r());
    else {
      // The previous routes for this objective or the other one are also
      // tried as starting points, if they visit the same nodes.
      const key = [targets.length, depots.length, vehicles()].join();
      if (last.key !== key) last = { key };
      const extra = ['max', 'sum'].map((o) => last[o]).filter(Boolean);
      sol = MultiTSP.solve(depots, targets, vehicles(), r(), ctl.objective.value, 6, extra);
      last[ctl.objective.value] = sol.routes;
    }
    paths = sol.tours.map((configs) => {
      if (!configs.length) return { pts: [], cum: [0] };
      const pts = DubinsTSP.sampleTour(configs, r());
      const cum = [0];
      for (let i = 1; i < pts.length; i++) cum.push(cum[i - 1] + Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y));
      return { pts, cum };
    });
    readout();
    draw();
  }

  function schedule() {
    $('len-out').textContent = 'computing';
    clearTimeout(timer);
    timer = setTimeout(() => compute(false), 30);
  }

  function readout() {
    const max = ctl.objective.value === 'max';
    $('word-out').textContent = max ? 'longest tour' : 'total length';
    $('len-out').textContent = (max ? sol.longest : sol.total).toFixed(2);
    $('other-out').textContent = (max ? 'total length: ' + sol.total.toFixed(2) : 'longest tour: ' + sol.longest.toFixed(2));
    const list = $('tours-out');
    list.textContent = '';
    sol.lengths.forEach((L, k) => {
      const row = document.createElement('div');
      row.style.color = COLORS[k];
      const n = sol.routes[k].length - 1;
      row.textContent = 'vehicle ' + (k + 1) + ' (depot ' + String.fromCharCode(65 + (k % depots.length)) + '): ' +
        (n ? L.toFixed(2) + ', ' + n + (n > 1 ? ' targets' : ' target') : 'not used');
      list.appendChild(row);
    });
  }

  // ---------- drawing ----------
  const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const scale = () => canvas.getBoundingClientRect().width / (2 * HALF);
  const toScreen = (p) => ({ x: (p.x + HALF) * scale(), y: (HALF - p.y) * scale() });
  const toWorld = (p) => ({ x: p.x / scale() - HALF, y: HALF - p.y / scale() });

  function polyline(pts, color, width) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    pts.forEach((p, i) => {
      const q = toScreen(p);
      if (i) ctx.lineTo(q.x, q.y); else ctx.moveTo(q.x, q.y);
    });
    ctx.stroke();
  }

  function arrow(cfg, size, color) {
    const p = toScreen(cfg), s = size * scale();
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(s, 0);
    ctx.lineTo(-0.6 * s, 0.6 * s);
    ctx.lineTo(-0.3 * s, 0);
    ctx.lineTo(-0.6 * s, -0.6 * s);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function draw() {
    const w = canvas.getBoundingClientRect().width;
    ctx.clearRect(0, 0, w, w);
    for (let g = -HALF; g <= HALF; g++) {
      polyline([{ x: g, y: -HALF }, { x: g, y: HALF }], css('--panel-border'), g ? 0.5 : 1.2);
      polyline([{ x: -HALF, y: g }, { x: HALF, y: g }], css('--panel-border'), g ? 0.5 : 1.2);
    }
    paths.forEach((path, k) => { if (path.pts.length) polyline(path.pts, COLORS[k], 2.5); });
    sol.tours.forEach((configs, k) => configs.forEach((c) => arrow(c, 0.22, COLORS[k])));
    ctx.font = '600 15px sans-serif';
    targets.forEach((t, i) => {
      const p = toScreen(t);
      ctx.fillStyle = css('--ink');
      ctx.beginPath();
      ctx.arc(p.x, p.y, 5, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillText(String(i + 1), p.x + 7, p.y - 7);
    });
    depots.forEach((d, i) => {
      const p = toScreen(d);
      ctx.fillStyle = css('--ink');
      ctx.fillRect(p.x - 7, p.y - 7, 14, 14);
      ctx.fillText(String.fromCharCode(65 + i), p.x + 10, p.y + 16);
    });
    if (ctl.animate.checked) {
      // All vehicles move at the same speed and repeat their own tours.
      paths.forEach(({ pts, cum }, k) => {
        if (pts.length < 2) return;
        const s = travelled % cum[cum.length - 1];
        let i = 1;
        while (i < cum.length - 1 && cum[i] < s) i++;
        const a = pts[i - 1], b = pts[i], f = cum[i] > cum[i - 1] ? (s - cum[i - 1]) / (cum[i] - cum[i - 1]) : 0;
        arrow({ x: a.x + f * (b.x - a.x), y: a.y + f * (b.y - a.y), th: b.th }, 0.4, COLORS[k]);
      });
    }
  }

  function frame(now) {
    if (!ctl.animate.checked) return;
    travelled += 3 * Math.max(0, Math.min(0.05, (now - then) / 1000));
    then = now;
    draw();
    requestAnimationFrame(frame);
  }

  // ---------- pointer input ----------
  function pointer(evt) {
    const rect = canvas.getBoundingClientRect();
    return { x: evt.clientX - rect.left, y: evt.clientY - rect.top };
  }
  const hit = (list, pt) => list.findIndex((t) => {
    const p = toScreen(t);
    return Math.hypot(pt.x - p.x, pt.y - p.y) < 14;
  });

  function syncCount() {
    ctl.count.value = targets.length;
    $('count-val').textContent = targets.length;
  }

  canvas.addEventListener('pointerdown', (evt) => {
    // Finish a pending solve so that the routes match the nodes.
    if (sol.routes.length !== vehicles() || $('len-out').textContent === 'computing') {
      clearTimeout(timer);
      compute(false);
    }
    const pt = pointer(evt), d = hit(depots, pt), i = hit(targets, pt);
    if (evt.shiftKey) {
      if (i >= 0 && targets.length > 3) { targets.splice(i, 1); syncCount(); schedule(); }
      return;
    }
    if (d >= 0 || i >= 0) {
      drag = d >= 0 ? { list: depots, i: d } : { list: targets, i };
      canvas.setPointerCapture(evt.pointerId);
    } else if (targets.length < 20) {
      targets.push(toWorld(pt));
      syncCount();
      schedule();
    }
  });
  canvas.addEventListener('pointermove', (evt) => {
    if (drag === null) return;
    const w = toWorld(pointer(evt));
    drag.list[drag.i] = { x: Math.max(-HALF, Math.min(HALF, w.x)), y: Math.max(-HALF, Math.min(HALF, w.y)) };
    clearTimeout(timer);
    compute(true);
  });
  const release = () => { if (drag !== null) { drag = null; schedule(); } };
  canvas.addEventListener('pointerup', release);
  canvas.addEventListener('pointercancel', release);

  // ---------- controls ----------
  function labels() {
    $('radius-val').textContent = r().toFixed(2);
    $('count-val').textContent = ctl.count.value;
    $('vehicles-val').textContent = ctl.vehicles.value;
    $('depots-val').textContent = ctl.depots.value;
  }
  // There are never more depots than vehicles.
  function fleet() {
    ctl.depots.value = Math.min(+ctl.depots.value, vehicles());
    setDepots(+ctl.depots.value);
  }
  ctl.count.addEventListener('input', () => { setCount(+ctl.count.value); labels(); schedule(); });
  ctl.vehicles.addEventListener('input', () => { fleet(); labels(); schedule(); });
  ctl.depots.addEventListener('input', () => { fleet(); labels(); schedule(); });
  ctl.radius.addEventListener('input', () => { labels(); schedule(); });
  ctl.objective.addEventListener('change', schedule);
  ctl.animate.addEventListener('change', () => {
    if (ctl.animate.checked) { then = performance.now(); requestAnimationFrame(frame); } else draw();
  });
  $('new-btn').addEventListener('click', () => {
    const n = targets.length;
    targets = [];
    setCount(n);
    schedule();
  });
  function reset() {
    seed = 3;
    targets = [];
    depots = [];
    last = {};
    ctl.objective.value = 'max';
    ctl.vehicles.value = 3;
    ctl.depots.value = 2;
    ctl.count.value = 10;
    ctl.radius.value = 0.8;
    fleet();
    setCount(10);
    labels();
  }
  $('reset-btn').addEventListener('click', () => { reset(); schedule(); });

  function resize() {
    const w = canvas.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr;
    canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (sol) draw();
  }
  window.addEventListener('resize', resize);

  reset();
  resize();
  compute(false);
})();
