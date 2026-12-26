// Visualizer for Reeds-Shepp paths on a sphere (orthographic projection).

(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const COLORS = { 1: '#a4450f', '-1': '#0b5394', 0: '#2e6b30' };
  const IDS = ['umax', 'start-head', 'goal-lat', 'goal-lon', 'goal-head'];
  const DEFAULTS = IDS.map(id => $(id).defaultValue);
  const rad = d => d * Math.PI / 180, deg = a => a * 180 / Math.PI;
  const SHOWN = 8;
  // Example of Sec. VIII of the paper: goal matrix R(T) of Eq. (63).
  const PAPER = (() => {
    const R = [[0.804977, -0.59221622, 0.03594413],
      [-0.56946107, -0.75420323, 0.32694278],
      [-0.16651164, -0.2836502, -0.94436033]];
    const X = [R[0][0], R[1][0], R[2][0]], T = [R[0][1], R[1][1], R[2][1]];
    const lat = Math.asin(X[2]), lon = Math.atan2(X[1], X[0]);
    const east = [-Math.sin(lon), Math.cos(lon), 0];
    const north = [-Math.sin(lat) * Math.cos(lon), -Math.sin(lat) * Math.sin(lon), Math.cos(lat)];
    const along = e => T[0] * e[0] + T[1] * e[1] + T[2] * e[2];
    return [3, 0, deg(lat), deg(lon), deg(Math.atan2(along(north), along(east)))];
  })();
  const EXAMPLES = { 'ex-paper': PAPER, 'ex-turn': [3, 0, 0, 0, 90] };
  let yaw = rad(30), pitch = rad(20), size = 0, drag = null, travel = null, playing = null;
  // selected is null while the fastest candidate is followed.
  let selected = null, sols = [], solved = '';

  // Returns screen coordinates and whether the point faces the viewer.
  function project(p) {
    const c = Math.cos(yaw), s = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
    const depth = c * p[0] + s * p[1], right = -s * p[0] + c * p[1];
    const up = cp * p[2] - sp * depth, k = 0.46 * size;
    return { x: size / 2 + k * right, y: size / 2 - k * up, front: cp * depth + sp * p[2] >= 0 };
  }

  function curve(points, color, width) {
    const q = points.map(project);
    ctx.strokeStyle = color; ctx.lineWidth = width;
    for (const front of [false, true]) {
      ctx.globalAlpha = front ? 1 : 0.25;
      ctx.beginPath();
      for (let i = 1; i < q.length; i++) {
        if (q[i].front !== front) continue;
        ctx.moveTo(q[i - 1].x, q[i - 1].y); ctx.lineTo(q[i].x, q[i].y);
      }
      ctx.stroke();
    }
    ctx.globalAlpha = 1;
  }

  function graticule() {
    ctx.strokeStyle = '#999'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.arc(size / 2, size / 2, 0.46 * size, 0, 7); ctx.stroke();
    const pt = (lat, lon) => [Math.cos(lat) * Math.cos(lon), Math.cos(lat) * Math.sin(lon), Math.sin(lat)];
    for (let lat = -60; lat <= 60; lat += 30) curve(Array.from({ length: 121 }, (_, i) => pt(rad(lat), rad(3 * i))), '#cccccc', 1);
    for (let lon = 0; lon < 360; lon += 30) curve(Array.from({ length: 61 }, (_, i) => pt(rad(3 * i - 90), rad(lon))), '#cccccc', 1);
  }

  function dot(p, radius, fill, stroke, width) {
    const q = project(p);
    ctx.globalAlpha = q.front ? 1 : 0.3;
    ctx.beginPath(); ctx.arc(q.x, q.y, radius, 0, 7);
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    ctx.strokeStyle = stroke || fill; ctx.lineWidth = width || 1.5; ctx.stroke();
    ctx.globalAlpha = 1;
    return q;
  }

  const position = R => [R[0][0], R[1][0], R[2][0]];
  // Point a short great circle distance from R along its heading.
  const ahead = (R, d) => [0, 1, 2].map(j => Math.cos(d) * R[j][0] + Math.sin(d) * R[j][1]);
  const headingLine = (R, len, color) => curve(Array.from({ length: 11 }, (_, i) => ahead(R, len * i / 10)), color, 3);

  function marker(R, label) {
    headingLine(R, 0.2, '#1c1c1c');
    const p = dot(position(R), 5, '#1c1c1c');
    ctx.globalAlpha = p.front ? 1 : 0.3;
    ctx.fillStyle = '#1c1c1c';
    ctx.font = '15px serif';
    ctx.fillText(label, p.x + 8, p.y + 16);
    ctx.globalAlpha = 1;
  }

  const step = (R, [u, v], phi, umax) => SphereRS.mul(R, SphereRS.rot(SphereRS.axis(u, v, umax), phi));

  // Positions along one segment from R, and the configuration at its end.
  function segment(R, seg, umax) {
    const n = Math.max(1, Math.ceil(seg[2] / 0.04)), points = [position(R)];
    for (let k = 1; k <= n; k++) points.push(position(step(R, seg, seg[2] * k / n, umax)));
    return { points, end: step(R, seg, seg[2], umax) };
  }

  // Configuration after the time t along a path.
  function along(R, segs, umax, t) {
    for (const [u, v, phi] of segs) {
      const rate = Math.hypot(u * umax, v), a = Math.min(phi, t * rate);
      R = step(R, [u, v], a, umax);
      t -= a / rate;
      if (t <= 1e-12) break;
    }
    return R;
  }

  // LaTeX for a path word, with a bar at each cusp.
  function word(segs) {
    if (!segs.length) return 'no motion';
    let out = '', last = 0;
    for (const [u, v] of segs) {
      if (v && last && v !== last) out += '|';
      out += '\\mathrm{' + (u > 0 ? 'L' : u < 0 ? 'R' : 'G') + '}^{' + (v > 0 ? '+' : v < 0 ? '-' : '0') + '}';
      last = v;
    }
    return '\\(' + out + '\\)';
  }

  function stop() {
    if (playing) cancelAnimationFrame(playing);
    playing = null; travel = null;
    $('play-btn').textContent = 'Animate';
  }

  const values = () => IDS.map(id => parseFloat($(id).value));
  const chosen = () => sols.find(s => s.key === selected) || sols[0];

  // Solves for the candidates and fills the text outputs.
  function update() {
    const [umax, h0, lat, lon, h1] = values();
    $('umax-val').textContent = umax.toFixed(2);
    IDS.slice(1).forEach(id => { $(id + '-val').textContent = Math.round(parseFloat($(id).value)) + ' deg'; });
    const key = values().join();
    if (key !== solved) {
      solved = key;
      sols = SphereRS.candidates(SphereRS.frame(0, 0, rad(h0)), SphereRS.frame(rad(lat), rad(lon), rad(h1)), umax);
    }
    const pick = chosen();
    const list = $('cand-list');
    list.textContent = '';
    sols.slice(0, SHOWN).forEach((s, i) => {
      const lab = document.createElement('label'), box = document.createElement('input'), txt = document.createElement('span');
      box.type = 'radio'; box.name = 'cand'; box.checked = s === pick;
      box.addEventListener('change', () => { selected = i === 0 ? null : s.key; stop(); update(); });
      txt.textContent = ' ' + word(s.segs) + ': ' + s.time.toFixed(4) + (i === 0 ? ' (fastest)' : '');
      txt.style.fontWeight = s === pick ? '600' : '400';
      lab.style.display = 'block';
      lab.append(box, txt); list.append(lab);
    });
    $('word-out').textContent = pick ? word(pick.segs) : '–';
    $('time-out').textContent = pick ? pick.time.toFixed(4) : '–';
    $('seg-out').textContent = pick && pick.segs.length
      ? 'arc angles (deg): ' + pick.segs.map(s => deg(s[2]).toFixed(1)).join(', ') : '';
    draw();
  }

  function draw() {
    const [umax, h0, lat, lon, h1] = values();
    const R0 = SphereRS.frame(0, 0, rad(h0)), R1 = SphereRS.frame(rad(lat), rad(lon), rad(h1));
    const pick = chosen();
    ctx.clearRect(0, 0, size, size);
    graticule();
    if ($('show-all').checked) sols.slice(0, SHOWN).forEach(s => {
      let R = R0;
      if (s !== pick) s.segs.forEach(seg => { const g = segment(R, seg, umax); curve(g.points, '#8a8a8a', 1.2); R = g.end; });
    });
    if (pick) {
      let R = R0;
      const joints = [];
      pick.segs.forEach((seg, i) => {
        const g = segment(R, seg, umax);
        if (seg[1]) curve(g.points, COLORS[seg[1]], 4);
        if (i) joints.push(position(R));
        R = g.end;
      });
      joints.forEach(p => dot(p, 3.5, '#ffffff', '#1c1c1c'));
      R = R0;
      pick.segs.forEach(seg => {
        if (!seg[1]) dot(position(R), 9, null, COLORS[0], 3);
        R = step(R, seg, seg[2], umax);
      });
    }
    marker(R0, 'start'); marker(R1, 'goal');
    if (pick && travel !== null) {
      const R = along(R0, pick.segs, umax, travel * pick.time);
      headingLine(R, 0.14, '#d32f2f');
      dot(position(R), 6, '#d32f2f');
    }
  }

  // In the animation, one unit of time takes 1.25 seconds.
  function play() {
    if (playing) { stop(); draw(); return; }
    const pick = chosen();
    if (!pick || !pick.time) return;
    let last = null;
    travel = 0;
    $('play-btn').textContent = 'Stop';
    const tick = t => {
      if (last !== null) travel = Math.min(1, travel + 0.8 * (t - last) / 1000 / pick.time);
      last = t;
      draw();
      if (travel < 1) playing = requestAnimationFrame(tick);
      else { playing = null; $('play-btn').textContent = 'Animate'; }
    };
    playing = requestAnimationFrame(tick);
  }

  function set(v) {
    IDS.forEach((id, i) => { $(id).value = v[i]; });
    yaw = rad(30); pitch = rad(20); selected = null;
    stop();
    update();
  }

  function resize() {
    size = canvas.getBoundingClientRect().width;
    const d = window.devicePixelRatio || 1;
    canvas.width = canvas.height = size * d;
    ctx.setTransform(d, 0, 0, d, 0, 0);
    update();
  }

  canvas.addEventListener('pointerdown', e => { drag = { x: e.clientX, y: e.clientY }; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    yaw -= (e.clientX - drag.x) * 0.01;
    pitch = Math.max(-1.5, Math.min(1.5, pitch + (e.clientY - drag.y) * 0.01));
    drag = { x: e.clientX, y: e.clientY };
    draw();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });

  IDS.forEach(id => $(id).addEventListener('input', () => { selected = null; stop(); update(); }));
  $('show-all').addEventListener('change', draw);
  $('play-btn').addEventListener('click', play);
  Object.keys(EXAMPLES).forEach(id => $(id).addEventListener('click', () => set(EXAMPLES[id])));
  $('reset-btn').addEventListener('click', () => { $('show-all').checked = false; set(DEFAULTS); });
  window.addEventListener('resize', resize);
  resize();
})();
