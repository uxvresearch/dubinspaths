// Visualizer for the shortest path that brings a polygon-shaped car into contact.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI, HANDLE = 1.3;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const scr = ([x, y]) => [width() / 2 + x * k(), width() / 2 - y * k()];

  // Corners in the body frame (origin at the midpoint of the rear axle, x forward).
  const SHAPES = {
    car: [[-0.3, -0.45], [1.2, -0.45], [1.2, 0.45], [-0.3, 0.45]],
    irregular: [[1.3, -0.3], [-0.2, 0.9], [-0.7, 0], [0.1, -0.7]],
    point: [[0, 0]],
    triangle: [[1.4, 0], [-0.4, 0.7], [-0.4, -0.7]],
  };
  const initObstacles = () => [
    [[2, 1.2], [3.6, 0.6], [4.4, 2], [3, 3]],
    [[0.5, -4.2], [2.6, -3.6], [1.4, -2.3]],
    [[-3.4, 2.6], [-1.6, 3.4], [-2.4, 4.8], [-3.9, 4]],
  ];
  const initPose = () => [-3.5, -1, 0];

  let pose = initPose(), obstacles = initObstacles(), result = null, drag = null;
  const rho = () => parseFloat($('radius').value);
  const shape = () => SHAPES[$('shape').value];

  function line(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = scr(q); if (i) ctx.lineTo(...p); else ctx.moveTo(...p); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  function dot(q, r, color) {
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(...scr(q), r, 0, TAU); ctx.fill();
  }
  function polygon(pts, stroke, fill, lw, dash) {
    ctx.beginPath();
    pts.forEach((q, i) => { const p = scr(q); if (i) ctx.lineTo(...p); else ctx.moveTo(...p); });
    ctx.closePath();
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    ctx.strokeStyle = stroke; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.stroke(); ctx.setLineDash([]);
  }
  function car(at, stroke, fill, lw) {
    const pts = shape().map((v) => PolygonCar.bodyToWorld(v, at));
    if (pts.length > 1) polygon(pts, stroke, fill, lw);
    else dot(pts[0], 4, stroke);
  }

  function grid() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([[g, -HALF], [g, HALF]], g ? '#dddddd' : '#bbbbbb', 1);
      line([[-HALF, g], [HALF, g]], g ? '#dddddd' : '#bbbbbb', 1);
    }
  }

  // Segments cut at arc length s.
  function cut(segments, s) {
    const out = [];
    for (const [c, len] of segments) {
      if (s <= 0) break;
      out.push([c, Math.min(len, s)]);
      s -= len;
    }
    return out;
  }
  const at = (segments, s) => PolygonCar.endPose(cut(segments, s), pose, rho());
  function trace(segments, length) {
    const n = Math.max(2, Math.ceil(length / 0.04));
    return Array.from({ length: n + 1 }, (_, i) => at(segments, length * i / n));
  }

  // The line D0 of the final path, where defined by the path.
  function d0(res) {
    const moving = res.segments.filter(([, len]) => len > 1e-6);
    if (res.segments.length === 2 || res.segments.length === 3) {
      const [first, second] = res.segments;
      const a = at(res.segments, first[1]);
      const b = second[0] === 'S'
        ? [a[0] + Math.cos(a[2]), a[1] + Math.sin(a[2])]
        : res.point;
      const dx = b[0] - a[0], dy = b[1] - a[1], n = Math.hypot(dx, dy);
      if (n > 1e-6 && moving.length) {
        line([[a[0] - 20 * dx / n, a[1] - 20 * dy / n], [a[0] + 20 * dx / n, a[1] + 20 * dy / n]], '#777777', 1, [3, 4]);
      }
    }
  }

  function describe(res) {
    return {
      VV: 'car corner on obstacle corner',
      VE: 'car corner on obstacle side',
      EV: 'car side on obstacle corner',
      overlap: 'overlap at the start',
    }[res.kind];
  }

  function render() {
    grid();
    const { paper } = result;
    obstacles.forEach((o, j) => polygon(o, '#555555', paper && paper.obstacle === j ? '#cfc7b8' : '#e4e0d8', 1.5));
    if (paper && paper.length > 0) {
      const total = paper.length, s = total * parseFloat($('progress').value);
      if ($('show-d0').checked) d0(paper);
      if ($('show-swept').checked) {
        const n = Math.max(1, Math.round(total / 0.6));
        for (let i = 1; i < n; i++) car(at(paper.segments, total * i / n), 'rgba(164,68,15,0.3)', null, 1);
      }
      line(trace(paper.segments, total), '#a4440f', 3);
      car(at(paper.segments, total), '#a4440f', 'rgba(164,68,15,0.16)', 2);
      if (s < total - 1e-9) car(at(paper.segments, s), '#222222', 'rgba(0,0,0,0.12)', 2);
      dot(paper.point, 5, '#0b5394');
    }
    car(pose, '#222222', 'rgba(0,0,0,0.12)', 2);
    const tip = [pose[0] + HANDLE * Math.cos(pose[2]), pose[1] + HANDLE * Math.sin(pose[2])];
    line([pose, tip], '#0b5394', 2);
    dot(tip, 6, '#0b5394'); dot(pose, 6, '#222222');

    if (paper) {
      $('len-out').textContent = paper.length.toFixed(3) + ' units';
      $('word-out').textContent = paper.word;
      $('kind-out').textContent = describe(paper);
      $('note-out').textContent = '';
    } else {
      ['len-out', 'word-out', 'kind-out'].forEach((id) => { $(id).textContent = 'none'; });
      $('note-out').textContent = 'No path of the checked types reaches an obstacle.';
    }
  }

  function update() {
    result = PolygonCar.shortest(shape(), obstacles, rho(), pose);
    $('radius-val').textContent = rho().toFixed(2);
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
    if (result) render();
  }

  function world(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return [(t.clientX - rect.left - width() / 2) / k(), (width() / 2 - t.clientY + rect.top) / k()];
  }
  const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
  const close = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1]) * k() < 16;
  function down(e) {
    const p = world(e);
    const tip = [pose[0] + HANDLE * Math.cos(pose[2]), pose[1] + HANDLE * Math.sin(pose[2])];
    if (close(p, tip)) drag = { type: 'heading' };
    else if (close(p, pose)) drag = { type: 'start' };
    else {
      // Dragging an obstacle corner changes its shape, whereas dragging its interior translates it.
      for (let j = 0; j < obstacles.length && !drag; j++) {
        const i = obstacles[j].findIndex((q) => close(p, q));
        if (i >= 0) drag = { type: 'corner', j, i };
      }
      for (let j = 0; j < obstacles.length && !drag; j++) {
        if (PolygonCar.overlap([p], obstacles[j])) drag = { type: 'obstacle', j, last: p };
      }
    }
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = world(e).map(clamp);
    if (drag.type === 'heading') pose[2] = Math.atan2(p[1] - pose[1], p[0] - pose[0]);
    else if (drag.type === 'start') pose = [p[0], p[1], pose[2]];
    else if (drag.type === 'corner') obstacles[drag.j][drag.i] = p;
    else {
      const dx = p[0] - drag.last[0], dy = p[1] - drag.last[1];
      obstacles[drag.j] = obstacles[drag.j].map(([x, y]) => [x + dx, y + dy]);
      drag.last = p;
    }
    schedule();
  }
  function up() { drag = null; }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', schedule);
  $('shape').addEventListener('change', update);
  $('progress').addEventListener('input', render);
  $('show-swept').addEventListener('change', render);
  $('show-d0').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    $('shape').value = 'car';
    $('progress').value = '1';
    pose = initPose(); obstacles = initObstacles(); update();
  });

  resize(); update();
})();
