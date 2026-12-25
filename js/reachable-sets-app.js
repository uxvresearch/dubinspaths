// Animated display for reachable-sets.html.
(function () {
  const RS = ReachableSets, $ = id => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const SIZE = 640;
  canvas.width = canvas.height = SIZE;

  const PLANE_T = 10, SPHERE_T = 6;
  const BG = [14, 16, 32], WHITE = [255, 255, 255];
  // color by minimum time
  const STOPS = [[0, [252, 231, 130]], [0.25, [245, 130, 80]], [0.5, [190, 70, 150]], [0.75, [95, 90, 200]], [1, [50, 170, 190]]];
  const PALETTE = Array.from({ length: 256 }, (_, i) => {
    const u = i / 255;
    let k = 1;
    while (STOPS[k][0] < u) k++;
    const [a, ca] = STOPS[k - 1], [b, cb] = STOPS[k], f = (u - a) / (b - a);
    return ca.map((c, j) => c + f * (cb[j] - c));
  });

  const state = { t: 4, playing: true, phi: 35 * Math.PI / 180, dirty: true, lon: -0.55, lat: -0.35 };
  const value = id => +$(id).value;
  const type = () => $('model').value;
  const tMax = () => type() === 'sphere' ? SPHERE_T : PLANE_T;
  const exact = () => $('mode-exact').checked && (type() === 'dubins' || type() === 'asym' || type() === 'wind');

  function model() {
    const m = { type: type() };
    if (m.type === 'asym') { m.rL = value('rl'); m.rR = value('rr'); }
    else if (m.type === 'sphere') m.r = value('rs');
    else m.r = value('r');
    if (m.type === 'wind') {
      const w = value('wind'), a = value('wind-dir') * Math.PI / 180;
      m.wx = w * Math.cos(a); m.wy = w * Math.sin(a);
    }
    return m;
  }

  // ---------- plane ----------
  let grid = null; // {key, n, box, T, image, canvas}

  function view(m) {
    const wx = m.wx || 0, wy = m.wy || 0, cx = wx * PLANE_T / 2, cy = wy * PLANE_T / 2;
    const H = PLANE_T * (1 + Math.hypot(wx, wy) / 2) + 0.4;
    return [cx - H, cx + H, cy - H, cy + H];
  }

  function field(m, coarse) {
    const n = coarse ? (m.type === 'wind' ? 90 : 140) : m.type === 'rs' ? 320 : m.type === 'wind' ? 240 : 520;
    const key = JSON.stringify(m) + n;
    if (grid && grid.key === key) return grid;
    const box = view(m), c = document.createElement('canvas');
    c.width = c.height = n;
    grid = { key, n, box, T: RS.timeField(m, box, n, n), canvas: c, image: c.getContext('2d').createImageData(n, n) };
    return grid;
  }

  function paintField(g, t, faint) {
    const { n, T, image } = g, d = image.data;
    for (let j = 0; j < n; j++) {
      for (let i = 0; i < n; i++) {
        const p = j * n + i, v = T[p], o = 4 * ((n - 1 - j) * n + i);
        let base = BG, mix = 0;
        if (v <= t) {
          const edge = !faint && i > 0 && j > 0 && i < n - 1 && j < n - 1 &&
            !(T[p - 1] <= t && T[p + 1] <= t && T[p - n] <= t && T[p + n] <= t);
          const band = i < n - 1 && j < n - 1 && (Math.floor(T[p + 1]) !== Math.floor(v) || Math.floor(T[p + n]) !== Math.floor(v));
          base = edge ? WHITE : PALETTE[Math.min(255, Math.floor(255 * v / PLANE_T))];
          mix = faint ? 0.28 : edge ? 1 : band ? 0.95 : 0.55 + 0.2 * (v - Math.floor(v));
        }
        d[o] = BG[0] + mix * (base[0] - BG[0]);
        d[o + 1] = BG[1] + mix * (base[1] - BG[1]);
        d[o + 2] = BG[2] + mix * (base[2] - BG[2]);
        d[o + 3] = 255;
      }
    }
    g.canvas.getContext('2d').putImageData(image, 0, 0);
  }

  function toScreen(box) {
    const k = SIZE / (box[1] - box[0]);
    return (x, y) => [(x - box[0]) * k, SIZE - (y - box[2]) * k];
  }

  // Farthest point along the ray at angle phi with minimum time at most t.
  function rim(g, phi, t) {
    const { n, box, T } = g, dx = Math.cos(phi), dy = Math.sin(phi), W = box[1] - box[0];
    let last = 0;
    for (let s = 0; s < W; s += W / n / 2) {
      const i = Math.floor((s * dx - box[0]) / W * n), j = Math.floor((s * dy - box[2]) / W * n);
      if (i < 0 || j < 0 || i >= n || j >= n) break;
      if (T[j * n + i] <= t) last = s;
    }
    return [last * dx, last * dy];
  }

  function line(pts, map, color, width) {
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    ctx.beginPath();
    pts.forEach((p, i) => { const q = map(p); i ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); });
    ctx.stroke();
  }

  function dot(q, radius, color) {
    ctx.fillStyle = color;
    ctx.beginPath(); ctx.arc(q[0], q[1], radius, 0, 2 * Math.PI); ctx.fill();
  }

  const describe = (m, segs) => segs.filter(s => Math.abs(s[1]) > 0.005).map(([k, len]) =>
    (k > 0 ? 'L' : k < 0 ? 'R' : 'S') + (m.type === 'rs' ? (len > 0 ? '+' : '−') : '')).join(' ');

  function drawPlane(coarse) {
    const m = model(), t = state.t, g = field(m, coarse), scr = toScreen(g.box), map = p => scr(p.x, p.y);
    paintField(g, t, exact());
    ctx.imageSmoothingEnabled = true;
    ctx.drawImage(g.canvas, 0, 0, SIZE, SIZE);
    if (exact()) RS.paint(ctx, RS.exactTriangles(m, t, 40), scr, 'rgba(245,158,66,0.82)', '#ffffff', 1.6);

    if ($('fan').checked) {
      for (let i = 0; i < 24; i++) {
        const p = rim(g, i * Math.PI / 12, t), q = RS.minTime(m, p[0], p[1]);
        if (q.T <= t + 0.2) line(RS.trace(m, q.segs, 0.1), map, 'rgba(255,255,255,0.28)', 1);
      }
    }
    const p = rim(g, state.phi, t), q = RS.minTime(m, p[0], p[1]);
    if (q.T <= t + 0.2) {
      const pts = RS.trace(m, q.segs, 0.05);
      line(pts, map, '#10121f', 7);
      line(pts, map, '#7cf6e4', 3.5);
      dot(map(pts[pts.length - 1]), 6, '#7cf6e4');
      $('word-out').textContent = describe(m, q.segs) || '–';
      $('len-out').textContent = q.T.toFixed(2);
    }
    // start, heading along +x
    const o = scr(0, 0);
    ctx.fillStyle = '#ffffff'; ctx.strokeStyle = '#10121f'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(o[0] + 13, o[1]); ctx.lineTo(o[0] - 8, o[1] - 8); ctx.lineTo(o[0] - 8, o[1] + 8); ctx.closePath(); ctx.fill(); ctx.stroke();
    if (m.type === 'wind' && value('wind') > 0) {
      const a = value('wind-dir') * Math.PI / 180, len = 30 + 50 * value('wind');
      ctx.save(); ctx.translate(SIZE - 70, 70); ctx.rotate(-a);
      ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(-len / 2, 0); ctx.lineTo(len / 2, 0); ctx.moveTo(len / 2 - 10, -7); ctx.lineTo(len / 2, 0); ctx.lineTo(len / 2 - 10, 7); ctx.stroke();
      ctx.restore();
    }
    // scale bar: 5 length units
    const k = SIZE / (g.box[1] - g.box[0]);
    line([[20, SIZE - 20], [20 + 5 * k, SIZE - 20]], p => p, '#ffffff', 2);
    ctx.fillStyle = '#ffffff'; ctx.font = '16px Georgia, serif'; ctx.fillText('5 units', 20, SIZE - 28);
  }

  // ---------- sphere ----------
  const NLON = 360, NLAT = 181;
  let table = null; // {r, T}
  const unit = (lat, lon) => [Math.cos(lat) * Math.cos(lon), Math.cos(lat) * Math.sin(lon), Math.sin(lat)];

  function sphereTable(r) {
    if (table && table.r === r) return table;
    const T = new Float32Array(NLON * NLAT);
    for (let j = 0; j < NLAT; j++) {
      for (let i = 0; i < NLON; i++) {
        T[j * NLON + i] = RS.sphereTime(r, unit((j / (NLAT - 1) - 0.5) * Math.PI, i / NLON * 2 * Math.PI - Math.PI)).T;
      }
    }
    table = { r, T };
    return table;
  }

  function lookup(T, p) {
    const lat = Math.asin(Math.max(-1, Math.min(1, p[2]))), lon = Math.atan2(p[1], p[0]);
    const x = (lon + Math.PI) / (2 * Math.PI) * NLON, y = (lat / Math.PI + 0.5) * (NLAT - 1);
    const i = Math.floor(x), j = Math.min(NLAT - 2, Math.floor(y)), fx = x - i, fy = y - j;
    const v = (a, b) => T[b * NLON + (a % NLON)];
    const q = [v(i, j), v(i + 1, j), v(i, j + 1), v(i + 1, j + 1)];
    // do not interpolate across a jump in the minimum time
    if (Math.max(...q) - Math.min(...q) > 0.3) return v(Math.round(x), Math.round(y));
    return (q[0] * (1 - fx) + q[1] * fx) * (1 - fy) + (q[2] * (1 - fx) + q[3] * fx) * fy;
  }

  // Orthographic view. The view direction is at longitude -lon, latitude -lat.
  function basis() {
    const lon = -state.lon, lat = -state.lat;
    const f = unit(lat, lon), right = [-Math.sin(lon), Math.cos(lon), 0];
    const up = [-Math.sin(lat) * Math.cos(lon), -Math.sin(lat) * Math.sin(lon), Math.cos(lat)];
    return { f, right, up };
  }
  const RAD = SIZE * 0.46;
  const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

  const globe = document.createElement('canvas');
  const G = 480;
  globe.width = globe.height = G;
  const globeImage = globe.getContext('2d').createImageData(G, G);
  let pixels = null; // {key, T}

  function drawSphere() {
    const r = value('rs'), tab = sphereTable(r), { f, right, up } = basis(), t = state.t;
    const key = r + ',' + state.lon + ',' + state.lat;
    const R = RAD * G / SIZE;
    if (!pixels || pixels.key !== key) {
      pixels = { key, T: new Float32Array(G * G).fill(NaN), shade: new Float32Array(G * G) };
      for (let j = 0; j < G; j++) {
        for (let i = 0; i < G; i++) {
          const x = (i + 0.5 - G / 2) / R, y = (G / 2 - j - 0.5) / R, z2 = 1 - x * x - y * y;
          if (z2 < 0) continue;
          const z = Math.sqrt(z2);
          pixels.T[j * G + i] = lookup(tab.T, [0, 1, 2].map(k => x * right[k] + y * up[k] + z * f[k]));
          pixels.shade[j * G + i] = 0.55 + 0.45 * z;
        }
      }
    }
    const d = globeImage.data, T = pixels.T;
    for (let p = 0; p < G * G; p++) {
      const v = T[p], o = 4 * p;
      let c = BG;
      if (v === v) {
        const sh = pixels.shade[p];
        if (v <= t) {
          const edge = !(T[p - 1] <= t && T[p + 1] <= t && T[p - G] <= t && T[p + G] <= t) &&
            T[p - 1] === T[p - 1] && T[p + 1] === T[p + 1] && T[p - G] === T[p - G] && T[p + G] === T[p + G];
          const base = PALETTE[Math.min(255, Math.floor(255 * v / SPHERE_T))];
          const band = Math.floor(2 * T[p + 1]) !== Math.floor(2 * v) || Math.floor(2 * T[p + G]) !== Math.floor(2 * v);
          const k = (band ? 1.15 : 0.85) * sh;
          c = edge ? [255, 255, 255] : [Math.min(255, base[0] * k), Math.min(255, base[1] * k), Math.min(255, base[2] * k)];
        } else c = [52 * sh, 58 * sh, 92 * sh];
      }
      d[o] = c[0]; d[o + 1] = c[1]; d[o + 2] = c[2]; d[o + 3] = 255;
    }
    globe.getContext('2d').putImageData(globeImage, 0, 0);
    ctx.drawImage(globe, 0, 0, SIZE, SIZE);

    const scr = p => [SIZE / 2 + RAD * dot3(p, right), SIZE / 2 - RAD * dot3(p, up)];
    // path drawn faint where it is on the far side
    const path = (pts, color, width) => {
      for (let i = 1; i < pts.length; i++) {
        ctx.globalAlpha = dot3(pts[i].p, f) < 0 ? 0.25 : 1;
        line([pts[i - 1].p, pts[i].p], scr, color, width);
      }
      ctx.globalAlpha = 1;
    };
    // farthest point along the great circle that leaves the start at angle phi
    const rimPoint = phi => {
      let best = 0;
      for (let s = 0; s <= Math.PI; s += 0.01) if (lookup(tab.T, geodesic(phi, s)) <= t) best = s;
      return geodesic(phi, best);
    };
    if ($('fan').checked) {
      for (let i = 0; i < 24; i++) {
        const q = RS.sphereTime(r, rimPoint(i * Math.PI / 12));
        if (q.T <= t + 0.1) path(RS.traceSphere(r, q.segs), 'rgba(255,255,255,0.35)', 1);
      }
    }
    const q = RS.sphereTime(r, rimPoint(state.phi));
    if (q.T <= t + 0.1) {
      const pts = RS.traceSphere(r, q.segs);
      path(pts, '#10121f', 7);
      path(pts, '#7cf6e4', 3.5);
      dot(scr(pts[pts.length - 1].p), 6, '#7cf6e4');
      $('word-out').textContent = q.segs.filter(s => s[1] > 0.005).map(s => s[0] > 0 ? 'L' : s[0] < 0 ? 'R' : 'G').join(' ') || '–';
      $('len-out').textContent = q.T.toFixed(2);
    }
    if (f[0] > 0) {
      dot(scr([1, 0, 0]), 7, '#ffffff');
      path([{ p: [1, 0, 0] }, { p: unit(0, 0.14) }], '#ffffff', 3);
    }
  }
  // Point at distance s from the start, at angle phi to the left of the heading.
  const geodesic = (phi, s) => [Math.cos(s), Math.sin(s) * Math.cos(phi), Math.sin(s) * Math.sin(phi)];

  // ---------- controls ----------
  let coarse = false;
  function draw() {
    if (type() === 'sphere') drawSphere(); else drawPlane(coarse);
    $('t').value = state.t;
    $('t-val').textContent = state.t.toFixed(2);
  }

  function labels() {
    const m = type();
    document.querySelectorAll('[data-for]').forEach(e => { e.hidden = !e.dataset.for.split(' ').includes(m); });
    $('t').max = tMax();
    state.t = Math.min(state.t, tMax());
    $('mode-exact').disabled = m === 'sphere';
    if (m === 'sphere') $('mode-within').checked = true;
    $('mode-note').textContent = m === 'rs' ? 'With reverse motion, the two sets are the same.' :
      m === 'sphere' ? 'Only the set within time t is shown on the sphere.' : '';
    for (const id of ['r', 'rl', 'rr', 'rs', 'wind']) $(id + '-val').textContent = value(id).toFixed(2);
    $('wind-dir-val').textContent = $('wind-dir').value + ' deg';
    $('phi-val').textContent = Math.round(state.phi * 180 / Math.PI) + ' deg';
    $('phi').value = Math.round(state.phi * 180 / Math.PI);
  }

  function refresh() { labels(); state.dirty = true; }

  $('model').addEventListener('change', refresh);
  for (const id of ['r', 'rl', 'rr', 'rs', 'wind', 'wind-dir']) {
    // a coarse grid while a slider moves, the fine grid on release
    $(id).addEventListener('input', () => { coarse = id !== 'rs'; refresh(); });
    $(id).addEventListener('change', () => { coarse = false; refresh(); });
  }
  for (const id of ['mode-within', 'mode-exact', 'fan']) $(id).addEventListener('change', refresh);
  const setPlaying = on => { state.playing = on; $('play').textContent = on ? 'Pause' : 'Play'; };
  $('play').addEventListener('click', () => {
    if (!state.playing && state.t >= tMax()) state.t = 0;
    setPlaying(!state.playing);
  });
  $('t').addEventListener('input', () => { setPlaying(false); state.t = value('t'); state.dirty = true; });
  $('phi').addEventListener('input', () => { state.phi = value('phi') * Math.PI / 180; refresh(); });

  // plane: click or drag sets the path direction; sphere: drag rotates, click sets it
  let drag = null;
  const pointer = e => {
    const b = canvas.getBoundingClientRect();
    return [(e.clientX - b.left) * SIZE / b.width, (e.clientY - b.top) * SIZE / b.height];
  };
  function aim([px, py]) {
    if (type() === 'sphere') {
      const x = (px - SIZE / 2) / RAD, y = (SIZE / 2 - py) / RAD, z2 = 1 - x * x - y * y;
      if (z2 < 0) return;
      const { f, right, up } = basis();
      const p = [0, 1, 2].map(k => x * right[k] + y * up[k] + Math.sqrt(z2) * f[k]);
      state.phi = Math.atan2(p[2], p[1]);
    } else if (grid) {
      const k = SIZE / (grid.box[1] - grid.box[0]);
      state.phi = Math.atan2(grid.box[2] + (SIZE - py) / k, grid.box[0] + px / k);
    }
    refresh();
  }
  canvas.addEventListener('pointerdown', e => {
    canvas.setPointerCapture(e.pointerId);
    drag = { from: pointer(e), last: pointer(e), moved: false };
    if (type() !== 'sphere') aim(drag.from);
  });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    const p = pointer(e);
    if (type() !== 'sphere') { aim(p); return; }
    if (Math.hypot(p[0] - drag.from[0], p[1] - drag.from[1]) > 5) drag.moved = true;
    if (drag.moved) {
      state.lon += (p[0] - drag.last[0]) / RAD;
      state.lat = Math.max(-1.5, Math.min(1.5, state.lat - (p[1] - drag.last[1]) / RAD));
      state.dirty = true;
    }
    drag.last = p;
  });
  canvas.addEventListener('pointerup', () => { if (drag && !drag.moved && type() === 'sphere') aim(drag.from); drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });

  let before = null, hold = 0;
  function tick(now) {
    const dt = before === null ? 0 : Math.min(0.05, (now - before) / 1000);
    before = now;
    if (state.playing) {
      if (state.t >= tMax()) {
        hold += dt;
        if (hold > 1.5) { state.t = 0; hold = 0; }
      } else state.t = Math.min(tMax(), state.t + dt * tMax() / 12);
      state.dirty = true;
    }
    if (state.dirty) { state.dirty = false; draw(); }
    requestAnimationFrame(tick);
  }
  labels();
  setPlaying(!window.matchMedia('(prefers-reduced-motion: reduce)').matches);
  requestAnimationFrame(tick);
})();
