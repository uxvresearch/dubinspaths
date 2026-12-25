// Front-page visualization: one view for the 2D and 3D planners, with planner
// selection and candidate-solution toggles. 2D paths lie in the plane z = 0.
(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d'), H = 6, SR = 4.5;
  const COLORS = ['#a4450f', '#0b5394', '#2e6b30', '#6a3d9a', '#b8860b', '#555555', '#c2185b', '#00838f'];
  const hidden = new Set();
  const rad = d => d * Math.PI / 180;
  const start = { x: -3, y: -1.5, th: 0.3 }, goal = { x: 3, y: 2, th: 2.36 };
  const s0 = { lat: 0, lon: rad(-25), th: 0 }, s1 = { lat: rad(30), lon: rad(45), th: rad(120) };
  const cam = { az: 0, el: Math.PI / 2, zoom: 1 };
  let drag = null, size = 0, sols = [], pending = false, view = '';

  const sel = $('planner');
  for (const dim of [2, 3]) {
    const group = document.createElement('optgroup');
    group.label = dim + 'D';
    Object.entries(window.Planners).filter(([, p]) => (p.dim || 2) === dim)
      .sort(([, a], [, b]) => a.label.localeCompare(b.label))
      .forEach(([id, p]) => group.append(new Option(p.label, id)));
    sel.append(group);
  }
  sel.value = 'dubins';
  const planner = () => window.Planners[sel.value];
  const viewKind = () => planner().sphere ? 'sphere' : planner().dim === 3 ? '3d' : '2d';
  function setCamera(kind) {
    Object.assign(cam, kind === '2d' ? { az: 0, el: Math.PI / 2 } :
      kind === '3d' ? { az: -0.5, el: 0.5 } : { az: -Math.PI / 2, el: 0.35 }, { zoom: 1 });
  }

  // Orthographic projection. At az = 0 and el = 90 deg it is the plan view.
  const scale = () => cam.zoom * size / (2 * H);
  function proj(x, y, z) {
    const ca = Math.cos(cam.az), sa = Math.sin(cam.az);
    const xr = x * ca - y * sa, yr = x * sa + y * ca;
    return {
      x: size / 2 + scale() * xr,
      y: size / 2 - scale() * ((z || 0) * Math.cos(cam.el) + yr * Math.sin(cam.el)),
    };
  }
  // Point of the horizontal plane at altitude z under a screen point.
  function unproj(px, py, z) {
    const ca = Math.cos(cam.az), sa = Math.sin(cam.az), se = Math.sin(cam.el);
    if (se < 0.25) return null;
    const xr = (px - size / 2) / scale(), yr = ((size / 2 - py) / scale() - z * Math.cos(cam.el)) / se;
    return { x: xr * ca + yr * sa, y: -xr * sa + yr * ca };
  }
  // Screen right, screen up, and toward-viewer unit vectors.
  function basis() {
    const ca = Math.cos(cam.az), sa = Math.sin(cam.az), ce = Math.cos(cam.el), se = Math.sin(cam.el);
    return { right: [ca, -sa, 0], up: [sa * se, ca * se, ce], out: [-sa * ce, -ca * ce, se] };
  }
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const unit = (lat, lon) => [Math.cos(lat) * Math.cos(lon), Math.cos(lat) * Math.sin(lon), Math.sin(lat)];
  const tangents = c => ({
    east: [-Math.sin(c.lon), Math.cos(c.lon), 0],
    north: [-Math.sin(c.lat) * Math.cos(c.lon), -Math.sin(c.lat) * Math.sin(c.lon), Math.cos(c.lat)],
  });

  const colorOf = word => {
    let h = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'].indexOf(word);
    if (h < 0) h = [...word].reduce((a, c) => a + c.charCodeAt(0), 0);
    return COLORS[h % COLORS.length];
  };

  function path(pts, color, width) {
    ctx.strokeStyle = color; ctx.lineWidth = width;
    ctx.beginPath();
    pts.forEach((p, i) => i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y));
    ctx.stroke();
  }
  function dotAt(p, radius, color) {
    ctx.fillStyle = color;
    ctx.beginPath(); ctx.arc(p.x, p.y, radius, 0, 7); ctx.fill();
  }

  // Sphere curve, drawn faint on the far side.
  function onSphere(pts, color, width) {
    const out = basis().out;
    for (const front of [false, true]) {
      ctx.globalAlpha = front ? 1 : 0.2;
      let run = [];
      for (const q of pts) {
        if ((dot([q.x, q.y, q.z], out) >= 0) === front) run.push(proj(SR * q.x, SR * q.y, SR * q.z));
        else { if (run.length > 1) path(run, color, width); run = []; }
      }
      if (run.length > 1) path(run, color, width);
    }
    ctx.globalAlpha = 1;
  }

  function drawGround(W, a) {
    for (let g = -H; g <= H; g++) {
      path([proj(g, -H), proj(g, H)], '#e3e3e3', 1);
      path([proj(-H, g), proj(H, g)], '#e3e3e3', 1);
    }
    if (!(W > 0) || planner().noField) return;
    const L = 0.25 + 0.6 * W, u = Math.cos(a) * L / 2, v = Math.sin(a) * L / 2;
    for (let x = -5.5; x <= 5.5; x++) for (let y = -5.5; y <= 5.5; y++) {
      const tip = proj(x + u, y + v), tail = proj(x - u, y - v);
      const t = Math.atan2(tip.y - tail.y, tip.x - tail.x);
      const barb = o => ({ x: tip.x - 6 * Math.cos(t + o), y: tip.y - 6 * Math.sin(t + o) });
      path([tail, tip], '#6f93b8', 1);
      path([barb(0.5), tip, barb(-0.5)], '#6f93b8', 1);
    }
  }

  function marker(c, z, label) {
    const at = (d, side) => proj(c.x + d * Math.cos(c.th) - side * Math.sin(c.th),
      c.y + d * Math.sin(c.th) + side * Math.cos(c.th), z);
    if (z) { const g = proj(c.x, c.y, 0); path([g, at(0, 0)], '#999999', 1); dotAt(g, 2.5, '#999999'); }
    ctx.fillStyle = '#1c1c1c';
    ctx.beginPath();
    [at(0.55, 0), at(-0.33, 0.25), at(-0.33, -0.25)].forEach((p, i) => i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y));
    ctx.fill();
    c._p = at(0, 0); c._h = at(0.95, 0);
    dotAt(c._h, 6, '#888888');
    ctx.fillStyle = '#1c1c1c'; ctx.fillText(label, c._p.x + 8, c._p.y - 10);
  }

  function sphereMarker(c, label) {
    const X = unit(c.lat, c.lon), { east, north } = tangents(c), out = basis().out;
    const tip = X.map((x, i) => x + 0.22 * (Math.cos(c.th) * east[i] + Math.sin(c.th) * north[i]));
    c._p = proj(SR * X[0], SR * X[1], SR * X[2]);
    c._h = proj(SR * tip[0], SR * tip[1], SR * tip[2]);
    ctx.globalAlpha = dot(X, out) >= 0 ? 1 : 0.35;
    path([c._p, c._h], '#1c1c1c', 2);
    dotAt(c._p, 5, '#1c1c1c'); dotAt(c._h, 6, '#888888');
    ctx.fillStyle = '#1c1c1c'; ctx.fillText(label, c._p.x + 8, c._p.y - 10);
    ctx.globalAlpha = 1;
  }

  function options() {
    const W = planner().usesWind ? parseFloat($('wind-speed').value) : 0, a = rad(parseFloat($('wind-dir').value));
    return {
      W, a,
      r: parseFloat($(planner().sphere ? 'sphere-radius' : 'radius').value),
      wind: { x: W * Math.cos(a), y: W * Math.sin(a) },
      z: parseFloat($('goal-alt').value),
      gmax: rad(parseFloat($('pitch-max').value)),
    };
  }

  // Recompute the candidate paths and the list, then draw.
  function update() {
    const kind = viewKind();
    if (kind !== view) { view = kind; setCamera(kind); }
    const o = options();
    const show = (id, yes) => { $(id).style.display = yes ? '' : 'none'; };
    show('wind-controls', planner().usesWind);
    show('radius-control', kind !== 'sphere');
    show('sphere-controls', kind === 'sphere');
    show('alt-controls', kind === '3d');
    for (const id of ['radius', 'sphere-radius', 'wind-speed', 'goal-alt']) {
      $(id + '-val').textContent = parseFloat($(id).value).toFixed(2);
    }
    $('wind-dir-val').textContent = $('wind-dir').value + ' deg';
    $('pitch-max-val').textContent = $('pitch-max').value + ' deg';
    document.querySelectorAll('[data-ref]').forEach(e => { e.hidden = e.dataset.ref !== sel.value; });
    const info = window.PlannerInfo[sel.value];
    $('info-how').textContent = info.how;
    $('info-params').textContent = info.params;

    let failed = false;
    try {
      sols = kind === 'sphere' ? planner().solutions(s0, s1, o.r) : planner().solutions(start, goal, o.r, o.wind, o);
    } catch (err) {
      console.error(err);
      sols = []; failed = true;
    }
    const list = $('solutions');
    list.textContent = sols.length ? '' : failed ? 'The solver failed. Please reload the page.' : 'no feasible path found';
    sols.forEach((s, i) => {
      const lab = document.createElement('label'), box = document.createElement('input'), txt = document.createElement('span');
      box.type = 'checkbox'; box.checked = !hidden.has(s.word);
      box.addEventListener('change', () => { box.checked ? hidden.delete(s.word) : hidden.add(s.word); draw(); });
      txt.textContent = ' ' + s.word + ': ' + s.cost.toFixed(2) + (i === 0 ? ' (' + (planner().bestLabel || 'shortest') + ')' : '');
      txt.style.color = colorOf(s.word); txt.style.fontWeight = i === 0 ? '600' : '400';
      lab.style.display = 'block';
      lab.append(box, txt); list.append(lab);
    });
    draw();
  }

  function draw() {
    const o = options(), sphere = view === 'sphere';
    ctx.clearRect(0, 0, size, size);
    ctx.font = '15px serif';
    if (sphere) {
      ctx.strokeStyle = '#bbbbbb'; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.arc(size / 2, size / 2, SR * scale(), 0, 7); ctx.stroke();
      const ring = f => Array.from({ length: 73 }, (_, i) => { const v = f(rad(5 * i)); return { x: v[0], y: v[1], z: v[2] }; });
      for (let lon = 0; lon < 180; lon += 30) onSphere(ring(t => unit(t, rad(lon))), '#dddddd', 1);
      for (let lat = -60; lat <= 60; lat += 30) onSphere(ring(t => unit(rad(lat), t)), '#dddddd', 1);
    } else {
      drawGround(o.W, o.a);
    }
    // draw the best solution last so that it is on top
    sols.map((s, i) => ({ s, i })).reverse().forEach(({ s, i }) => {
      if (hidden.has(s.word)) return;
      const color = colorOf(s.word), width = i === 0 ? 4 : 1.5;
      if (sphere) { onSphere(s.points, color, width); return; }
      if (view === '3d' && i === 0) {
        path(s.points.map(q => proj(q.x, q.y, 0)), '#c4c4c4', 1.5);
        const stride = Math.max(1, Math.floor(s.points.length / 24));
        for (let k = 0; k < s.points.length; k += stride) {
          const q = s.points[k];
          path([proj(q.x, q.y, 0), proj(q.x, q.y, q.z)], '#d6d6d6', 1);
        }
      }
      ctx.globalAlpha = view === '3d' && i ? 0.35 : 1;
      path(s.points.map(q => proj(q.x, q.y, q.z || 0)), color, width);
      ctx.globalAlpha = 1;
    });
    if (sphere) { sphereMarker(s0, 'start'); sphereMarker(s1, 'goal'); }
    else { marker(start, 0, 'start'); marker(goal, view === '3d' ? o.z : 0, 'goal'); }
  }

  // At most one solution per frame while a marker or slider is moving.
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function resize() {
    size = canvas.getBoundingClientRect().width;
    const d = window.devicePixelRatio || 1;
    canvas.width = canvas.height = size * d;
    ctx.setTransform(d, 0, 0, d, 0, 0);
    update();
  }

  const pos = e => { const b = canvas.getBoundingClientRect(); return { x: e.clientX - b.left, y: e.clientY - b.top }; };
  canvas.addEventListener('pointerdown', e => {
    const p = pos(e), near = (q, d) => Math.hypot(p.x - q.x, p.y - q.y) < d;
    drag = { last: p };
    for (const c of view === 'sphere' ? [s0, s1] : [start, goal]) {
      if (near(c._h, 12)) drag = { c, turn: true };
      else if (near(c._p, 20)) drag = { c };
      if (drag.c) break;
    }
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    const p = pos(e), c = drag.c;
    if (!c) { // rotate the view
      cam.az += (p.x - drag.last.x) * 0.008;
      cam.el = Math.max(0, Math.min(Math.PI / 2, cam.el + (p.y - drag.last.y) * 0.008));
      drag.last = p;
      draw();
      return;
    }
    if (view === 'sphere') {
      let a = (p.x - size / 2) / (SR * scale()), b = (size / 2 - p.y) / (SR * scale());
      const len = Math.hypot(a, b);
      if (len > 1) { a /= len; b /= len; }
      const d = Math.sqrt(Math.max(0, 1 - a * a - b * b)), m = basis();
      const q = [0, 1, 2].map(i => a * m.right[i] + b * m.up[i] + d * m.out[i]);
      if (drag.turn) {
        const t = tangents(c);
        c.th = Math.atan2(dot(q, t.north), dot(q, t.east));
      } else {
        c.lat = Math.asin(Math.max(-1, Math.min(1, q[2])));
        c.lon = Math.atan2(q[1], q[0]);
      }
    } else {
      const z = view === '3d' && c === goal ? options().z : 0, w = unproj(p.x, p.y, z);
      if (!w) return;
      if (drag.turn) c.th = Math.atan2(w.y - c.y, w.x - c.x);
      else { c.x = w.x; c.y = w.y; }
    }
    schedule();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });
  canvas.addEventListener('wheel', e => {
    if (view === '2d') return;
    e.preventDefault();
    cam.zoom = Math.max(0.4, Math.min(3, cam.zoom * Math.exp(-e.deltaY * 0.001)));
    draw();
  }, { passive: false });

  sel.addEventListener('change', () => { hidden.clear(); update(); });
  ['radius', 'sphere-radius', 'wind-speed', 'wind-dir', 'goal-alt', 'pitch-max']
    .forEach(id => $(id).addEventListener('input', schedule));
  $('view-top').addEventListener('click', () => { cam.az = 0; cam.el = Math.PI / 2; draw(); });
  $('view-3d').addEventListener('click', () => { setCamera(view === 'sphere' ? 'sphere' : '3d'); draw(); });
  $('all-on').addEventListener('click', () => { hidden.clear(); update(); });
  $('only-best').addEventListener('click', () => {
    sols.forEach((s, i) => { i ? hidden.add(s.word) : hidden.delete(s.word); });
    update();
  });
  window.addEventListener('resize', resize);
  resize();
})();
