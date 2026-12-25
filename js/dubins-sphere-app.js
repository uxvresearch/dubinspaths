// Visualizer for Dubins paths on a sphere (orthographic projection).

(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const COLORS = { LGL: '#a4450f', RGR: '#0b5394', LGR: '#2e6b30', RGL: '#6a3d9a', LRL: '#b8860b', RLR: '#c2185b' };
  const IDS = ['radius', 'start-head', 'goal-lat', 'goal-lon', 'goal-head'];
  const DEFAULTS = IDS.map(id => $(id).defaultValue);
  const hidden = new Set();
  const rad = d => d * Math.PI / 180;
  let yaw = rad(30), pitch = rad(20), size = 0, drag = null;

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

  // Position marker with a short great circle arc along the heading.
  function marker(R, label) {
    const X = [R[0][0], R[1][0], R[2][0]], T = [R[0][1], R[1][1], R[2][1]];
    const tip = Array.from({ length: 11 }, (_, i) => X.map((x, j) => Math.cos(0.02 * i) * x + Math.sin(0.02 * i) * T[j]));
    curve(tip, '#1c1c1c', 3);
    const p = project(X);
    ctx.globalAlpha = p.front ? 1 : 0.3;
    ctx.fillStyle = '#1c1c1c';
    ctx.beginPath(); ctx.arc(p.x, p.y, 5, 0, 7); ctx.fill();
    ctx.font = '13px serif';
    ctx.fillText(label, p.x + 8, p.y + 16);
    ctx.globalAlpha = 1;
  }

  function draw() {
    const [r, h0, lat, lon, h1] = IDS.map(id => parseFloat($(id).value));
    $('radius-val').textContent = r.toFixed(2);
    IDS.slice(1).forEach(id => { $(id + '-val').textContent = $(id).value + ' deg'; });
    const R0 = DubinsSphere.frame(0, 0, rad(h0)), R1 = DubinsSphere.frame(rad(lat), rad(lon), rad(h1));
    const sols = DubinsSphere.candidates(R0, R1, r);

    ctx.clearRect(0, 0, size, size);
    graticule();
    const list = $('solutions');
    list.textContent = '';
    sols.forEach((s, i) => {
      const lab = document.createElement('label'), box = document.createElement('input'), txt = document.createElement('span');
      box.type = 'checkbox'; box.checked = !hidden.has(s.word);
      box.addEventListener('change', () => { box.checked ? hidden.delete(s.word) : hidden.add(s.word); draw(); });
      txt.textContent = ' ' + s.word + ': ' + s.cost.toFixed(3) + (i === 0 ? ' (shortest)' : '');
      txt.style.color = COLORS[s.word]; txt.style.fontWeight = i === 0 ? '600' : '400';
      lab.style.display = 'block';
      lab.append(box, txt); list.append(lab);
    });
    sols.map((s, i) => ({ s, i })).reverse().forEach(({ s, i }) => {
      if (!hidden.has(s.word)) curve(DubinsSphere.sample(R0, s.word, s.angles, r, 0.02), COLORS[s.word], i === 0 ? 4 : 1.5);
    });
    $('detail').textContent = sols.length
      ? 'shortest path arc angles: ' + sols[0].angles.map((a, i) => sols[0].word[i] + ' ' + (a * 180 / Math.PI).toFixed(1) + ' deg').join(', ')
      : '';
    marker(R0, 'start'); marker(R1, 'goal');
  }

  function resize() {
    size = canvas.getBoundingClientRect().width;
    const d = window.devicePixelRatio || 1;
    canvas.width = canvas.height = size * d;
    ctx.setTransform(d, 0, 0, d, 0, 0);
    draw();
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

  IDS.forEach(id => $(id).addEventListener('input', draw));
  $('reset-btn').addEventListener('click', () => {
    IDS.forEach((id, i) => { $(id).value = DEFAULTS[i]; });
    yaw = rad(30); pitch = rad(20);
    hidden.clear();
    draw();
  });
  window.addEventListener('resize', resize);
  resize();
})();
