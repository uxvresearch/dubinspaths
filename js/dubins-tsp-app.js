// Dubins TSP visualizer. The algorithms are in js/dubins-tsp.js.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const HALF = 6, K = 8;
  const METHODS = ['aa', 'nn', 'fixed', 'joint', 'nbhd'];
  const ctl = {
    count: $('count'), radius: $('radius'), delta: $('delta'), method: $('method'),
    euclid: $('show-euclid'), animate: $('animate'),
    wind: $('wind-mode'), windSpeed: $('wind-speed'), windDir: $('wind-dir'),
  };

  let seed = 3, targets = [], results = {}, tour = [], cum = [], cumT = [], shown = null;
  let drag = null, timer = 0, travelled = 0, last = 0;

  const isWind = () => !!(ctl.wind && ctl.wind.checked);
  function windVec() {
    if (!isWind()) return { wx: 0, wy: 0, W: 0, deg: 0 };
    const W = parseFloat(ctl.windSpeed.value);
    const deg = parseFloat(ctl.windDir.value);
    const a = (deg * Math.PI) / 180;
    return { wx: W * Math.cos(a), wy: W * Math.sin(a), W, deg };
  }
  function syncWindUi() {
    const on = isWind();
    if ($('wind-controls')) $('wind-controls').hidden = !on;
    if ($('ground-len-row')) $('ground-len-row').hidden = !on;
    if ($('metric-label')) $('metric-label').textContent = on ? 'tour time: ' : 'tour length: ';
    if ($('euclid-label')) $('euclid-label').textContent = on ? 'Euclidean (still air): ' : 'Euclidean: ';
  }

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

  const r = () => parseFloat(ctl.radius.value);
  const delta = () => parseFloat(ctl.delta.value);

  // While dragging, only the selected method is computed, and the order search
  // is replaced by the faster heading optimization.
  function compute(quick) {
    syncWindUi();
    const sel = ctl.method.value;
    const want = quick ? [sel === 'joint' ? 'fixed' : sel] : METHODS;
    const E = DubinsTSP.etsp(targets);
    const w = windVec();
    const activeWind = w.W > 1e-12;
    const extra = activeWind
      ? DubinsTSP.windAlternatingHeadings(targets, E.order, w.wx, w.wy)
      : DubinsTSP.alternatingHeadings(targets, E.order);
    const sets = DubinsTSP.samples(targets, K, extra);
    const table = activeWind
      ? DubinsTSP.windLengthTable(sets, r(), w.wx, w.wy)
      : DubinsTSP.lengthTable(sets, r());
    results = { etsp: E };
    const need = (m) => want.includes(m);
    if (need('aa')) {
      results.aa = activeWind
        ? DubinsTSP.windAlternating(targets, E.order, r(), w.wx, w.wy)
        : DubinsTSP.alternating(targets, E.order, r());
    }
    if (need('nn') || need('joint')) {
      results.nn = activeWind
        ? DubinsTSP.windNearestNeighbor(targets, r(), w.wx, w.wy, 36)
        : DubinsTSP.nearestNeighbor(targets, r());
    }
    if (need('fixed') || need('joint')) results.fixed = DubinsTSP.bestHeadings(sets, table, E.order);
    if (need('joint')) {
      const starts = activeWind
        ? [E.order, E.order.slice(0, 1).concat(E.order.slice(1).reverse()), results.nn.order]
        : [E.order, results.nn.order];
      results.joint = DubinsTSP.searchOrder(sets, table, starts);
    }
    if (need('nbhd')) {
      const nbPts = activeWind ? 4 : 8;
      const disks = DubinsTSP.samples(targets, K, extra, delta(), nbPts);
      const dTable = activeWind
        ? DubinsTSP.windLengthTable(disks, r(), w.wx, w.wy)
        : DubinsTSP.lengthTable(disks, r());
      results.nbhd = DubinsTSP.bestHeadings(disks, dTable, E.order);
    }
    shown = results[want.includes(sel) ? sel : 'fixed'];
    tour = activeWind
      ? DubinsTSP.sampleWindTour(shown.configs, r(), w.wx, w.wy)
      : DubinsTSP.sampleTour(shown.configs, r());
    cum = [0];
    cumT = [0];
    for (let i = 1; i < tour.length; i++) {
      cum.push(cum[i - 1] + Math.hypot(tour[i].x - tour[i - 1].x, tour[i].y - tour[i - 1].y));
      cumT.push(activeWind ? tour[i].t : cum[i]);
    }
    readout(quick);
    draw();
  }

  function schedule() {
    $('len-out').textContent = 'computing';
    clearTimeout(timer);
    timer = setTimeout(() => compute(false), 30);
  }

  function readout(quick) {
    $('len-out').textContent = shown.length.toFixed(2);
    if ($('ground-len-out') && isWind()) {
      $('ground-len-out').textContent = (cum.length ? cum[cum.length - 1] : 0).toFixed(2);
    }
    $('word-out').textContent = ctl.method.options[ctl.method.selectedIndex].text;
    $('euclid-out').textContent = results.etsp.length.toFixed(2) + (results.etsp.exact ? ' (lower bound)' : ' (heuristic)');
    for (const m of METHODS) $('t-' + m).textContent = !quick && results[m] ? results[m].length.toFixed(2) : '–';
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
    const wv = windVec();
    if (wv.W > 1e-12) {
      ctx.save();
      ctx.strokeStyle = css('--accent2');
      ctx.globalAlpha = 0.34;
      ctx.lineWidth = 1.4;
      const sc = scale(), L = (0.35 + 0.8 * wv.W) * sc, ang = Math.atan2(-wv.wy, wv.wx);
      for (let gx = -5; gx <= 5; gx += 2) {
        for (let gy = -5; gy <= 5; gy += 2) {
          const p = toScreen({ x: gx, y: gy });
          ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(ang);
          ctx.beginPath();
          ctx.moveTo(-L / 2, 0); ctx.lineTo(L / 2, 0);
          ctx.moveTo(L / 2 - 5, -3.5); ctx.lineTo(L / 2, 0); ctx.lineTo(L / 2 - 5, 3.5);
          ctx.stroke(); ctx.restore();
        }
      }
      ctx.restore();
    }
    if (ctl.euclid.checked) {
      ctx.setLineDash([6, 5]);
      const loop = results.etsp.order.map((i) => targets[i]);
      polyline(loop.concat([loop[0]]), css('--accent2'), 1.2);
      ctx.setLineDash([]);
    }
    if (ctl.method.value === 'nbhd') {
      ctx.strokeStyle = css('--accent2');
      ctx.lineWidth = 1;
      for (const t of targets) {
        const p = toScreen(t);
        ctx.beginPath();
        ctx.arc(p.x, p.y, delta() * scale(), 0, 2 * Math.PI);
        ctx.stroke();
      }
    }
    polyline(tour, css('--accent'), 2.5);
    shown.configs.forEach((c) => arrow(c, 0.22, css('--ink-dim')));
    targets.forEach((t, i) => {
      const p = toScreen(t);
      ctx.fillStyle = css('--ink');
      ctx.beginPath();
      ctx.arc(p.x, p.y, 5, 0, 2 * Math.PI);
      ctx.fill();
      ctx.font = '600 15px sans-serif';
      ctx.fillText(String(i + 1), p.x + 7, p.y - 7);
    });
    if (ctl.animate.checked && tour.length > 1) {
      const prog = isWind() && cumT.length === tour.length ? cumT : cum;
      const total = prog[prog.length - 1] || 1;
      const s = travelled % total;
      let i = 1;
      while (i < prog.length - 1 && prog[i] < s) i++;
      const a = tour[i - 1], b = tour[i], f = prog[i] > prog[i - 1] ? (s - prog[i - 1]) / (prog[i] - prog[i - 1]) : 0;
      arrow({ x: a.x + f * (b.x - a.x), y: a.y + f * (b.y - a.y), th: b.th }, 0.4, css('--ok'));
    }
  }

  function frame(now) {
    if (!ctl.animate.checked) return;
    travelled += 3 * Math.min(0.05, (now - last) / 1000);
    last = now;
    draw();
    requestAnimationFrame(frame);
  }

  // ---------- pointer input ----------
  function pointer(evt) {
    const rect = canvas.getBoundingClientRect();
    return { x: evt.clientX - rect.left, y: evt.clientY - rect.top };
  }
  const hit = (pt) => targets.findIndex((t) => {
    const p = toScreen(t);
    return Math.hypot(pt.x - p.x, pt.y - p.y) < 14;
  });

  function syncCount() {
    ctl.count.value = targets.length;
    $('count-val').textContent = targets.length;
  }

  canvas.addEventListener('pointerdown', (evt) => {
    const pt = pointer(evt), i = hit(pt);
    if (evt.shiftKey) {
      if (i >= 0 && targets.length > 3) { targets.splice(i, 1); syncCount(); schedule(); }
      return;
    }
    if (i >= 0) {
      drag = i;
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
    targets[drag] = { x: Math.max(-HALF, Math.min(HALF, w.x)), y: Math.max(-HALF, Math.min(HALF, w.y)) };
    clearTimeout(timer);
    compute(true);
  });
  const release = () => { if (drag !== null) { drag = null; schedule(); } };
  canvas.addEventListener('pointerup', release);
  canvas.addEventListener('pointercancel', release);

  // ---------- controls ----------
  function labels() {
    $('radius-val').textContent = r().toFixed(2);
    $('delta-val').textContent = delta().toFixed(2);
    $('count-val').textContent = ctl.count.value;
    if (ctl.windSpeed && $('wind-speed-val')) $('wind-speed-val').textContent = parseFloat(ctl.windSpeed.value).toFixed(2);
    if (ctl.windDir && $('wind-dir-val')) $('wind-dir-val').textContent = ctl.windDir.value + ' deg';
  }
  ctl.count.addEventListener('input', () => { setCount(+ctl.count.value); labels(); schedule(); });
  ctl.radius.addEventListener('input', () => { labels(); schedule(); });
  ctl.delta.addEventListener('input', () => { labels(); schedule(); });
  ctl.method.addEventListener('change', schedule);
  ctl.euclid.addEventListener('change', draw);
  if (ctl.wind) ctl.wind.addEventListener('change', () => { syncWindUi(); labels(); schedule(); });
  if (ctl.windSpeed) ctl.windSpeed.addEventListener('input', () => { labels(); schedule(); });
  if (ctl.windDir) ctl.windDir.addEventListener('input', () => { labels(); schedule(); });
  ctl.animate.addEventListener('change', () => {
    if (ctl.animate.checked) { last = performance.now(); requestAnimationFrame(frame); } else draw();
  });
  $('new-btn').addEventListener('click', () => {
    const n = targets.length;
    targets = [];
    setCount(n);
    schedule();
  });
  $('reset-btn').addEventListener('click', () => {
    seed = 3;
    targets = [];
    ctl.count.value = 10;
    ctl.radius.value = 0.8;
    ctl.delta.value = 0.5;
    ctl.method.value = 'joint';
    if (ctl.windSpeed) ctl.windSpeed.value = ctl.windSpeed.defaultValue;
    if (ctl.windDir) ctl.windDir.value = ctl.windDir.defaultValue;
    setCount(10);
    labels();
    schedule();
  });

  function resize() {
    const w = canvas.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr;
    canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (shown) draw();
  }
  window.addEventListener('resize', resize);

  setCount(+ctl.count.value);
  labels();
  resize();
  compute(false);
})();
