// Visualization for variable-speed.html: candidate toggles, speed along the
// selected path, and a speed profile.

(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const profile = $('profile'), pctx = profile.getContext('2d');
  const planner = window.Planners.variable;
  planner.maxSolutions = 16;
  const H = 6, FAST = '#0b5394', SLOW = '#d9480f', OTHER = '#9a9a9a';
  const start = {}, goal = {};
  const isEnergyMode = () => !!($('energy-mode') && $('energy-mode').checked);
  let hidden = new Set(), sols = [], energySol = null, drag = null, size = 0, pending = false;

  function speedColor(v, vMax) {
    const t = Math.max(0, Math.min(1, v / Math.max(1e-6, vMax)));
    // Smooth blend from warm orange (#d9480f, slow) through amber to deep blue (#0b5394, cruise).
    let r, g, b;
    if (t < 0.5) {
      const u = t * 2;
      r = Math.round(217 + (180 - 217) * u);
      g = Math.round(72 + (120 - 72) * u);
      b = Math.round(15 + (40 - 15) * u);
    } else {
      const u = (t - 0.5) * 2;
      r = Math.round(180 + (11 - 180) * u);
      g = Math.round(120 + (83 - 120) * u);
      b = Math.round(40 + (148 - 40) * u);
    }
    return 'rgb(' + r + ',' + g + ',' + b + ')';
  }

  function syncModeUi() {
    const en = isEnergyMode();
    if ($('radius-label-time')) $('radius-label-time').hidden = en;
    if ($('radius-label-energy')) $('radius-label-energy').hidden = !en;
    if ($('ratio-control')) $('ratio-control').hidden = en;
    if ($('show-others-label')) $('show-others-label').hidden = en;
    if ($('energy-controls')) $('energy-controls').hidden = !en;
    if ($('time-readout')) $('time-readout').hidden = en;
    if ($('energy-readout')) $('energy-readout').hidden = !en;
    if ($('solutions')) $('solutions').hidden = en;
    if ($('all-on')) $('all-on').hidden = en;
    if ($('only-best')) $('only-best').hidden = en;
    if ($('energy-example')) $('energy-example').hidden = !en;
    if ($('time-hint')) $('time-hint').hidden = en;
    if ($('energy-hint')) $('energy-hint').hidden = !en;
    if ($('show-dubins-text')) {
      $('show-dubins-text').textContent = en
        ? ' Min-length Dubins path (dashed)'
        : ' Max-speed Dubins path (dashed)';
    }
  }

  const scr = (x, y) => ({ x: size / 2 + x * size / (2 * H), y: size / 2 - y * size / (2 * H) });
  const world = p => ({ x: (p.x - size / 2) * 2 * H / size, y: -(p.y - size / 2) * 2 * H / size });

  function line(c, a, b) { c.beginPath(); c.moveTo(a.x, a.y); c.lineTo(b.x, b.y); c.stroke(); }

  function car(c, label) {
    const p = scr(c.x, c.y), L = 0.45 * size / (2 * H);
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-c.th);
    ctx.fillStyle = '#1c1c1c';
    ctx.beginPath(); ctx.moveTo(L, 0); ctx.lineTo(-L * 0.6, L * 0.45); ctx.lineTo(-L * 0.6, -L * 0.45); ctx.fill();
    ctx.restore();
    const h = scr(c.x + 0.95 * Math.cos(c.th), c.y + 0.95 * Math.sin(c.th));
    ctx.beginPath(); ctx.arc(h.x, h.y, 6, 0, 7); ctx.fillStyle = '#888'; ctx.fill();
    ctx.fillStyle = '#1c1c1c'; ctx.font = '15px serif'; ctx.fillText(label, p.x + 8, p.y - 10);
    c._p = p; c._h = h;
  }

  function path(pts) {
    ctx.beginPath();
    pts.forEach((q, i) => { const p = scr(q.x, q.y); i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y); });
    ctx.stroke();
  }

  // Selected path: color and width indicate the speed. The speed stored at
  // point i applies to the piece from point i to point i + 1.
  function speedPath(pts) {
    ctx.lineCap = 'round';
    let i = 0;
    while (i < pts.length - 1) {
      let j = i;
      while (j < pts.length - 1 && pts[j].v === pts[i].v) j++;
      const slow = pts[i].v < 1;
      ctx.strokeStyle = slow ? SLOW : FAST; ctx.lineWidth = slow ? 7 : 4;
      path(pts.slice(i, j + 1));
      i = j;
    }
  }

  // Open circles at the switching points.
  function switches(s, R) {
    let q = { ...start };
    const rho = planner.ratio;
    ctx.lineWidth = 1.5; ctx.strokeStyle = '#1c1c1c';
    s.segments.slice(0, -1).forEach(seg => {
      const pts = window.VariableSpeed.sample(q, [seg], R, rho, 0.5);
      q = pts[pts.length - 1];
      const p = scr(q.x, q.y);
      ctx.beginPath(); ctx.arc(p.x, p.y, 4, 0, 7); ctx.fillStyle = '#fff'; ctx.fill(); ctx.stroke();
    });
  }

  function drawProfile(s, R) {
    const w = profile.getBoundingClientRect().width, h = 110, d = window.devicePixelRatio || 1;
    profile.width = w * d; profile.height = h * d;
    pctx.setTransform(d, 0, 0, d, 0, 0);
    pctx.font = '15px serif'; pctx.fillStyle = '#1c1c1c';
    const x0 = 34, x1 = w - 8, y0 = h - 26, y1 = 22;
    const Y = v => y0 - v * (y0 - y1);
    pctx.strokeStyle = '#999'; pctx.lineWidth = 1;
    line(pctx, { x: x0, y: y0 }, { x: x1, y: y0 }); line(pctx, { x: x0, y: y0 }, { x: x0, y: y1 });
    pctx.fillText('speed', 2, 12); pctx.fillText('1', x0 - 12, Y(1) + 4); pctx.fillText('0', x0 - 12, y0 + 4);
    pctx.fillText('time', (x0 + x1) / 2 - 10, h - 4); pctx.fillText('0', x0, y0 + 14);
    if (!s) return;
    pctx.fillText(s.cost.toFixed(2), x1 - 30, y0 + 14);
    let t = 0;
    s.segments.forEach(seg => {
      const dur = seg.a * R, v = seg.type === 'C' ? planner.ratio : 1;
      const xa = x0 + (x1 - x0) * t / s.cost, xb = x0 + (x1 - x0) * (t + dur) / s.cost;
      pctx.strokeStyle = v < 1 ? SLOW : FAST; pctx.lineWidth = 3;
      line(pctx, { x: xa, y: Y(v) }, { x: xb, y: Y(v) });
      pctx.fillStyle = v < 1 ? SLOW : FAST;
      if (xb - xa > 9) pctx.fillText(seg.type, (xa + xb) / 2 - 4, Y(v) + (v > 0.85 ? 14 : -6));
      pctx.fillStyle = '#1c1c1c';
      t += dur;
    });
  }

  function energyParams() {
    const aLat = $('alat') ? parseFloat($('alat').value) : 0.05;
    const c1 = $('c1-weight') ? parseFloat($('c1-weight').value) : 1.0;
    return { c1, c2: 1.0, c3: 1.0, c4: 1.0, aLat };
  }

  function energySpeedPath(pts, vScale) {
    ctx.lineCap = 'round';
    ctx.lineWidth = 4.5;
    for (let i = 0; i < pts.length - 1; i++) {
      const vm = 0.5 * (pts[i].v + pts[i + 1].v);
      ctx.strokeStyle = speedColor(vm, vScale);
      line(ctx, scr(pts[i].x, pts[i].y), scr(pts[i + 1].x, pts[i + 1].y));
    }
  }

  function energySwitches(opt) {
    let q = { ...start };
    ctx.lineWidth = 1.5; ctx.strokeStyle = '#1c1c1c';
    for (let i = 0; i < opt.segments.length - 1; i++) {
      q = window.VariableSpeed.energy.pathEndpoint(q, [opt.segments[i]]);
      const p = scr(q.x, q.y);
      ctx.beginPath(); ctx.arc(p.x, p.y, 4, 0, 7); ctx.fillStyle = '#fff'; ctx.fill(); ctx.stroke();
    }
  }

  function drawEnergyProfile(sol) {
    const w = profile.getBoundingClientRect().width, h = 110, d = window.devicePixelRatio || 1;
    profile.width = w * d; profile.height = h * d;
    pctx.setTransform(d, 0, 0, d, 0, 0);
    pctx.font = '15px serif'; pctx.fillStyle = '#1c1c1c';
    const x0 = 34, x1 = w - 8, y0 = h - 26, y1 = 22;
    const vScale = 1.0;
    const Y = v => y0 - Math.min(1, Math.max(0, v / vScale)) * (y0 - y1);
    pctx.strokeStyle = '#999'; pctx.lineWidth = 1;
    line(pctx, { x: x0, y: y0 }, { x: x1, y: y0 }); line(pctx, { x: x0, y: y0 }, { x: x0, y: y1 });
    pctx.fillText('speed', 2, 12); pctx.fillText('1', x0 - 12, Y(1) + 4); pctx.fillText('0', x0 - 12, y0 + 4);
    pctx.fillText('time', (x0 + x1) / 2 - 10, h - 4); pctx.fillText('0', x0, y0 + 14);
    if (!sol || !sol.optimal || !(sol.optimal.tf > 0)) return;
    const opt = sol.optimal, dub = sol.dubins;
    const showDub = $('show-dubins').checked && dub && dub.tf > 0 && dub !== opt;
    const tMax = showDub ? Math.max(opt.tf, dub.tf) : opt.tf;
    const X = t => x0 + (x1 - x0) * (t / tMax);
    const lbl = tMax.toFixed(1);
    pctx.fillText(lbl, x1 - Math.max(26, lbl.length * 8), y0 + 14);

    // Dotted reference line for minimum-radius speed bound vm(r_min).
    const vmMin = Math.sqrt(sol.params.aLat * sol.rMin);
    if (vmMin < 0.98) {
      pctx.save();
      pctx.setLineDash([3, 3]); pctx.strokeStyle = '#9a9a9a'; pctx.lineWidth = 1;
      line(pctx, { x: x0, y: Y(vmMin) }, { x: x1, y: Y(vmMin) });
      pctx.restore();
    }

    // Optional dashed Dubins velocity profile.
    if (showDub) {
      pctx.save();
      pctx.setLineDash([5, 4]); pctx.strokeStyle = '#444'; pctx.lineWidth = 1.5;
      pctx.beginPath();
      const nD = 120;
      for (let i = 0; i <= nD; i++) {
        const t = (dub.tf * i) / nD;
        const st = dub.profile.evalAt(t);
        if (i === 0) pctx.moveTo(X(t), Y(st.v)); else pctx.lineTo(X(t), Y(st.v));
      }
      pctx.stroke();
      pctx.restore();
    }

    // Energy-optimal velocity profile colored by speed.
    const nS = 140;
    pctx.lineWidth = 2.8;
    let prev = { x: X(0), y: Y(opt.profile.evalAt(0).v), v: opt.profile.evalAt(0).v };
    for (let i = 1; i <= nS; i++) {
      const t = (opt.tf * i) / nS;
      const st = opt.profile.evalAt(t);
      const cur = { x: X(t), y: Y(st.v), v: st.v };
      pctx.strokeStyle = speedColor(0.5 * (prev.v + cur.v), vScale);
      line(pctx, prev, cur);
      prev = cur;
    }
  }

  function compute() {
    const R = parseFloat($('radius').value);
    if (isEnergyMode()) {
      energySol = window.VariableSpeed.energy.solvePath(start, goal, R, energyParams());
    } else {
      sols = planner.solutions(start, goal, R, { x: 0, y: 0 });
    }
  }

  function draw() {
    const R = parseFloat($('radius').value);
    ctx.clearRect(0, 0, size, size);
    ctx.strokeStyle = '#e3e3e3'; ctx.lineWidth = 1;
    for (let g = -H; g <= H; g++) { line(ctx, scr(g, -H), scr(g, H)); line(ctx, scr(-H, g), scr(H, g)); }
    if (isEnergyMode()) {
      const sol = energySol;
      if (sol) {
        if ($('show-dubins').checked && sol.dubins && sol.dubins.points.length > 1) {
          ctx.setLineDash([6, 5]); ctx.strokeStyle = '#1c1c1c'; ctx.lineWidth = 1.6;
          path(sol.dubins.points);
          ctx.setLineDash([]);
        }
        if (sol.optimal && sol.optimal.points.length > 1) {
          energySpeedPath(sol.optimal.points, sol.params.vc);
          energySwitches(sol.optimal);
        }
      }
      car(start, 'start'); car(goal, 'goal');
      drawEnergyProfile(sol);
      if (sol && sol.optimal) {
        const opt = sol.optimal, dub = sol.dubins;
        const savePct = dub.E > 1e-9 ? Math.max(0, (1 - opt.E / dub.E) * 100) : 0;
        $('e-word-out').textContent = opt.word;
        $('e-opt-out').textContent = opt.E.toFixed(2) + ' J';
        $('e-dub-out').textContent = dub.E.toFixed(2) + ' J' + (savePct > 0.05 ? ' (-' + savePct.toFixed(1) + '%)' : '');
        $('e-time-out').textContent = opt.tf.toFixed(2) + ' s';
        $('e-len-out').textContent = opt.length.toFixed(2);
        const rList = opt.turnRadii.length
          ? opt.turnRadii.map(v => v.toFixed(2)).join(', ')
          : (opt.length > 1e-9 ? 'straight' : '\u2013');
        $('e-rad-out').textContent = rList;
        const vmMin = Math.sqrt(sol.params.aLat * R);
        $('e-vm-out').textContent = vmMin.toFixed(3);
      }
      return;
    }
    const best = sols.find(s => !hidden.has(s.word));
    ctx.lineWidth = 1.2; ctx.strokeStyle = OTHER;
    if ($('show-others').checked) sols.forEach(s => { if (s !== best && !hidden.has(s.word)) path(s.points); });
    const full = sols.find(s => s.maxSpeed);
    if ($('show-dubins').checked && full) {
      ctx.setLineDash([6, 5]); ctx.strokeStyle = '#1c1c1c'; ctx.lineWidth = 1.6; path(full.points); ctx.setLineDash([]);
    }
    if (best) { speedPath(best.points); switches(best, R); }
    car(start, 'start'); car(goal, 'goal');

    drawProfile(best, R);
    $('word-out').textContent = best ? best.word : 'none';
    $('len-out').textContent = best ? best.cost.toFixed(3) : 'none';
    $('full-out').textContent = full ? full.cost.toFixed(3) : 'none';
  }

  function list() {
    const box = $('solutions');
    box.textContent = '';
    sols.forEach((s, i) => {
      const lab = document.createElement('label'), chk = document.createElement('input'), txt = document.createElement('span');
      chk.type = 'checkbox'; chk.checked = !hidden.has(s.word);
      chk.addEventListener('change', () => { chk.checked ? hidden.delete(s.word) : hidden.add(s.word); draw(); });
      txt.textContent = ' ' + s.word + ': ' + s.cost.toFixed(3) + (s.maxSpeed ? ' (max-speed Dubins)' : '');
      txt.style.fontWeight = i === 0 ? '600' : '400';
      lab.style.display = 'block';
      lab.append(chk, txt); box.append(lab);
    });
  }

  // At most one solve per animation frame while dragging.
  function update() {
    syncModeUi();
    planner.ratio = parseFloat($('ratio').value);
    $('radius-val').textContent = parseFloat($('radius').value).toFixed(2);
    $('ratio-val').textContent = planner.ratio.toFixed(2);
    if ($('alat') && $('alat-val')) $('alat-val').textContent = parseFloat($('alat').value).toFixed(2);
    if ($('c1-weight') && $('c1-val')) $('c1-val').textContent = parseFloat($('c1-weight').value).toFixed(1);
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; compute(); if (!isEnergyMode()) list(); draw(); });
  }

  // The example of Sec. VIII of the paper: R = 1, vmin/vmax = 0.3, and a
  // terminal state (0, 2, 2 pi / 3) relative to the initial state (0, 0, 0).
  function preset() {
    Object.assign(start, { x: 0, y: -1, th: 0 });
    Object.assign(goal, { x: 0, y: 1, th: 2 * Math.PI / 3 });
    $('radius').value = 1; $('ratio').value = 0.3;
    if ($('alat')) $('alat').value = 0.05;
    if ($('c1-weight')) $('c1-weight').value = 1;
    hidden = new Set();
    update();
  }

  // Figure 13(c) of Tokekar, Karnad, and Isler (2014), centered in the canvas:
  // relative goal (4.5, 1.0, pi/4) with r_min = 1, a_lat = 0.05, c1..c4 = 1.
  function energyPreset() {
    Object.assign(start, { x: -2.25, y: -0.5, th: 0 });
    Object.assign(goal, { x: 2.25, y: 0.5, th: Math.PI / 4 });
    $('radius').value = 1;
    if ($('alat')) $('alat').value = 0.05;
    if ($('c1-weight')) $('c1-weight').value = 1;
    update();
  }

  function resize() {
    size = canvas.getBoundingClientRect().width;
    const d = window.devicePixelRatio || 1;
    canvas.width = canvas.height = size * d;
    ctx.setTransform(d, 0, 0, d, 0, 0);
    draw();
  }

  const pos = e => { const b = canvas.getBoundingClientRect(); return { x: e.clientX - b.left, y: e.clientY - b.top }; };
  canvas.addEventListener('pointerdown', e => {
    const p = pos(e), near = (q, d) => Math.hypot(p.x - q.x, p.y - q.y) < d;
    for (const c of [start, goal]) {
      if (near(c._h, 12)) drag = { c, turn: true };
      else if (near(c._p, 20)) drag = { c };
      if (drag) { canvas.setPointerCapture(e.pointerId); break; }
    }
  });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    const w = world(pos(e));
    if (drag.turn) drag.c.th = Math.atan2(w.y - drag.c.y, w.x - drag.c.x);
    else { drag.c.x = w.x; drag.c.y = w.y; }
    update();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });
  ['radius', 'ratio', 'alat', 'c1-weight'].forEach(id => { if ($(id)) $(id).addEventListener('input', update); });
  if ($('energy-mode')) $('energy-mode').addEventListener('change', update);
  ['show-others', 'show-dubins'].forEach(id => $(id).addEventListener('change', draw));
  $('all-on').addEventListener('click', () => { hidden.clear(); list(); draw(); });
  $('only-best').addEventListener('click', () => {
    hidden = new Set(sols.slice(1).map(s => s.word)); list(); draw();
  });
  $('example').addEventListener('click', preset);
  if ($('energy-example')) $('energy-example').addEventListener('click', energyPreset);
  window.addEventListener('resize', resize);

  Object.assign(start, { x: 0, y: -1, th: 0 });
  Object.assign(goal, { x: 0, y: 1, th: 2 * Math.PI / 3 });
  resize();
  preset();
})();
