// Convected Dubins visualizer: Dubins car in a steady, uniform wind.

(function () {
  const canvas = document.getElementById('canvas');
  const ctx = canvas.getContext('2d');
  const radiusSlider = document.getElementById('radius');
  const radiusVal = document.getElementById('radius-val');
  const wordOut = document.getElementById('word-out');
  const lenOut = document.getElementById('len-out');
  const segOut = document.getElementById('seg-out');
  const resetBtn = document.getElementById('reset-btn');

  // World coordinates: origin center, +x right, +y up. World units ~ meters.
  const WORLD_HALF = 6; // world spans [-6,6] in both axes by default

  let state = {
    start: { x: -3, y: -1.5, th: 0.3 },
    goal: { x: 3, y: 2, th: Math.PI * 0.75 },
    r: 1.2,
    wx: 0.4,
    wy: 0,
  };

  function resizeCanvas() {
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    canvas.width = rect.width * dpr;
    canvas.height = rect.width * dpr; // square
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
  }

  function worldToScreen(x, y) {
    const rect = canvas.getBoundingClientRect();
    const s = rect.width / (2 * WORLD_HALF);
    return { x: rect.width / 2 + x * s, y: rect.width / 2 - y * s };
  }
  function screenToWorld(px, py) {
    const rect = canvas.getBoundingClientRect();
    const s = rect.width / (2 * WORLD_HALF);
    return { x: (px - rect.width / 2) / s, y: -(py - rect.width / 2) / s };
  }
  function worldScale() {
    const rect = canvas.getBoundingClientRect();
    return rect.width / (2 * WORLD_HALF);
  }

  function cssVar(name) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  }

  function drawGrid() {
    const rect = canvas.getBoundingClientRect();
    ctx.clearRect(0, 0, rect.width, rect.width);
    ctx.strokeStyle = cssVar('--panel-border') || 'rgba(255,255,255,0.1)';
    ctx.lineWidth = 1;
    for (let gx = -WORLD_HALF; gx <= WORLD_HALF; gx++) {
      const a = worldToScreen(gx, -WORLD_HALF);
      const b = worldToScreen(gx, WORLD_HALF);
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
    }
    for (let gy = -WORLD_HALF; gy <= WORLD_HALF; gy++) {
      const a = worldToScreen(-WORLD_HALF, gy);
      const b = worldToScreen(WORLD_HALF, gy);
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
    }
    // axes
    ctx.strokeStyle = cssVar('--ink-faint') || '#555';
    ctx.lineWidth = 1.2;
    const o1 = worldToScreen(-WORLD_HALF, 0), o2 = worldToScreen(WORLD_HALF, 0);
    ctx.beginPath(); ctx.moveTo(o1.x, o1.y); ctx.lineTo(o2.x, o2.y); ctx.stroke();
    const o3 = worldToScreen(0, -WORLD_HALF), o4 = worldToScreen(0, WORLD_HALF);
    ctx.beginPath(); ctx.moveTo(o3.x, o3.y); ctx.lineTo(o4.x, o4.y); ctx.stroke();
  }

  function drawCar(cfg, color, label) {
    const p = worldToScreen(cfg.x, cfg.y);
    const scale = worldScale();
    const len = 0.6 * scale;
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    // body
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.6, len * 0.42);
    ctx.lineTo(-len * 0.3, 0);
    ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    // heading handle (small circle at the tip, draggable to rotate)
    const handleDist = 0.95 * scale;
    const hx = p.x + handleDist * Math.cos(-cfg.th);
    const hy = p.y + handleDist * Math.sin(-cfg.th);
    ctx.beginPath();
    ctx.arc(hx, hy, 6, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.globalAlpha = 0.55;
    ctx.fill();
    ctx.globalAlpha = 1;

    ctx.fillStyle = cssVar('--ink') || '#fff';
    ctx.font = '600 15px var(--font-body), sans-serif';
    ctx.fillText(label, p.x + 10, p.y - 10);

    cfg._screen = p;
    cfg._handle = { x: hx, y: hy };
  }

  function drawPath(pts, color) {
    if (!pts.length) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = 3;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.beginPath();
    const p0 = worldToScreen(pts[0].x, pts[0].y);
    ctx.moveTo(p0.x, p0.y);
    for (let i = 1; i < pts.length; i++) {
      const p = worldToScreen(pts[i].x, pts[i].y);
      ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
  }

  // Convected Dubins: solve L_word(goal - wind*T) = T for the smallest T.
  function wordRes(T, k) {
    const s = state.start, g = state.goal, r = state.r;
    const dx = g.x - state.wx * T - s.x, dy = g.y - state.wy * T - s.y;
    const th = Math.atan2(dy, dx);
    const tpq = DubinsCore.candidates(DubinsCore.mod2pi(s.th - th), DubinsCore.mod2pi(g.th - th), Math.hypot(dx, dy) / r)[k];
    return tpq ? { f: (tpq[0] + tpq[1] + tpq[2]) * r - T, tpq } : null;
  }

  // One arc that reaches the goal, or null. L(T) jumps at such a time, so the
  // sign test below can miss it.
  function singleArc() {
    const s = state.start, g = state.goal, r = state.r;
    let best = null;
    for (const [sigma, word] of [[1, 'LSL'], [-1, 'RSR']]) {
      const a = DubinsCore.mod2pi(sigma * (g.th - s.th));
      const x = s.x + sigma * r * (Math.sin(g.th) - Math.sin(s.th)) + state.wx * r * a;
      const y = s.y - sigma * r * (Math.cos(g.th) - Math.cos(s.th)) + state.wy * r * a;
      if (a > 0 && Math.hypot(x - g.x, y - g.y) < 1e-9 * r && (!best || r * a < best.length)) {
        best = { word, length: r * a, tpq: [a, 0, 0] };
      }
    }
    return best;
  }

  function convectedPath() {
    const s = state.start, g = state.goal, step = 0.05;
    const words = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
    const arc = singleArc();
    const Tmax = (Math.hypot(g.x - s.x, g.y - s.y) + 8 * Math.PI * state.r) / (1 - Math.hypot(state.wx, state.wy));
    const prev = {};
    words.forEach(k => { const a = wordRes(0, k); prev[k] = a ? a.f : null; });
    for (let T = step; T < Tmax; T += step) {
      let best = null;
      for (const k of words) {
        const c = wordRes(T, k), a = prev[k];
        prev[k] = c ? c.f : null;
        if (!c || a === null || (c.f > 0) === (a > 0)) continue;
        let lo = T - step, hi = T;
        for (let i = 0; i < 50; i++) {
          const mid = (lo + hi) / 2, m = wordRes(mid, k);
          if (!m || (m.f > 0) !== (a > 0)) hi = mid; else lo = mid;
        }
        const e = wordRes(hi, k);
        if (e && Math.abs(e.f) < 1e-6 && (!best || hi < best.length)) best = { word: k, length: hi, tpq: e.tpq };
      }
      if (best) return arc && arc.length < best.length ? arc : best;
    }
    return arc;
  }

  // Ground position = air-relative position + wind * elapsed time.
  function drift(pts, T) {
    let total = 0;
    const s = [0];
    for (let i = 1; i < pts.length; i++) {
      const a = Math.abs(pts[i].th - pts[i - 1].th);
      total += a > 1e-12 ? state.r * a : Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
      s.push(total);
    }
    return pts.map((p, i) => ({ x: p.x + state.wx * s[i], y: p.y + state.wy * s[i], th: p.th }));
  }

  function drawField() {
    const W = Math.hypot(state.wx, state.wy);
    if (!document.getElementById('show-field').checked || W === 0) return;
    ctx.strokeStyle = cssVar('--accent2') || '#3fc1be';
    ctx.globalAlpha = 0.4;
    ctx.lineWidth = 1.5;
    const k = worldScale(), L = (0.25 + 0.7 * W) * k, ang = Math.atan2(-state.wy, state.wx);
    for (let x = -5.5; x <= 5.5; x++) {
      for (let y = -5.5; y <= 5.5; y++) {
        const p = worldToScreen(x, y);
        ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(ang);
        ctx.beginPath();
        ctx.moveTo(-L / 2, 0); ctx.lineTo(L / 2, 0);
        ctx.moveTo(L / 2 - 5, -3.5); ctx.lineTo(L / 2, 0); ctx.lineTo(L / 2 - 5, 3.5);
        ctx.stroke(); ctx.restore();
      }
    }
    ctx.globalAlpha = 1;
  }

  function draw() {
    drawGrid();
    drawField();
    const best = convectedPath();
    const accent = cssVar('--accent') || '#e8792f';
    const accent2 = cssVar('--accent2') || '#3fc1be';

    if (best) {
      const pts = DubinsCore.samplePath(state.start, best.word, best.tpq, state.r, 0.03);
      drawPath(drift(pts, best.length), accent);
      wordOut.textContent = best.word;
      lenOut.textContent = best.length.toFixed(2) + ' time units';
      const letters = best.word.split('');
      segOut.textContent = letters
        .map((l, i) => `${l}:${(l === 'S' ? best.tpq[i] * state.r : best.tpq[i]).toFixed(2)}${l === 'S' ? '' : 'rad'}`)
        .join('  ');
    } else {
      wordOut.textContent = '--';
      lenOut.textContent = '--';
      segOut.textContent = '';
    }

    drawCar(state.start, accent2, 'start');
    drawCar(state.goal, accent, 'goal');
  }

  // ---------- dragging ----------
  let drag = null; // {which: 'start'|'goal', mode: 'move'|'rotate'}

  function pointerPos(evt) {
    const rect = canvas.getBoundingClientRect();
    const t = evt.touches ? evt.touches[0] : evt;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }

  function hitTest(pt) {
    const dHandleStart = Math.hypot(pt.x - state.start._handle.x, pt.y - state.start._handle.y);
    const dHandleGoal = Math.hypot(pt.x - state.goal._handle.x, pt.y - state.goal._handle.y);
    if (dHandleStart < 12) return { which: 'start', mode: 'rotate' };
    if (dHandleGoal < 12) return { which: 'goal', mode: 'rotate' };
    const dStart = Math.hypot(pt.x - state.start._screen.x, pt.y - state.start._screen.y);
    const dGoal = Math.hypot(pt.x - state.goal._screen.x, pt.y - state.goal._screen.y);
    const scale = worldScale();
    if (dStart < 0.7 * scale) return { which: 'start', mode: 'move' };
    if (dGoal < 0.7 * scale) return { which: 'goal', mode: 'move' };
    return null;
  }

  function onDown(evt) {
    const pt = pointerPos(evt);
    const hit = hitTest(pt);
    if (hit) {
      drag = hit;
      evt.preventDefault();
    }
  }
  function onMove(evt) {
    if (!drag) return;
    evt.preventDefault();
    const pt = pointerPos(evt);
    const w = screenToWorld(pt.x, pt.y);
    const cfg = state[drag.which];
    if (drag.mode === 'move') {
      cfg.x = w.x; cfg.y = w.y;
    } else {
      cfg.th = Math.atan2(w.y - cfg.y, w.x - cfg.x);
    }
    draw();
  }
  function onUp() { drag = null; }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);

  radiusSlider.addEventListener('input', () => {
    state.r = parseFloat(radiusSlider.value);
    radiusVal.textContent = state.r.toFixed(2);
    draw();
  });

  resetBtn.addEventListener('click', () => {
    state.start = { x: -3, y: -1.5, th: 0.3 };
    state.goal = { x: 3, y: 2, th: Math.PI * 0.75 };
    state.r = 1.2;
    radiusSlider.value = state.r;
    radiusVal.textContent = state.r.toFixed(2);
    draw();
  });

  const spd = document.getElementById('wind-speed'), dir = document.getElementById('wind-dir');
  function setWind() {
    const W = parseFloat(spd.value), a = parseFloat(dir.value) * Math.PI / 180;
    state.wx = W * Math.cos(a); state.wy = W * Math.sin(a);
    document.getElementById('wind-speed-val').textContent = W.toFixed(2);
    document.getElementById('wind-dir-val').textContent = dir.value + ' deg';
    draw();
  }
  spd.addEventListener('input', setWind);
  dir.addEventListener('input', setWind);
  document.getElementById('show-field').addEventListener('change', draw);
  resetBtn.addEventListener('click', () => { spd.value = 0.4; dir.value = 0; setWind(); });
  window.addEventListener('resize', resizeCanvas);
  radiusVal.textContent = state.r.toFixed(2);
  resizeCanvas();
})();
