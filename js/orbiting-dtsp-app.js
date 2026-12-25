// Orbiting Dubins TSP visualizer: draggable targets, sensing controls, animation.

(function () {
  const canvas = document.getElementById('canvas');
  const ctx = canvas.getContext('2d');
  const $ = (id) => document.getElementById(id);
  const HALF = 8, MAX_TARGETS = 12, DEG = Math.PI / 180;
  const DEFAULT_TARGETS = () => [
    { x: -5.2, y: 3.6 }, { x: -3.6, y: 4.4 }, { x: 3.4, y: 4.0 }, { x: 5.0, y: -1.2 },
    { x: 3.6, y: -2.4 }, { x: 4.6, y: -2.8 }, { x: -1.0, y: -4.6 }, { x: -5.0, y: -1.4 },
  ];
  const SLIDERS = ['radius', 'angle', 'smax', 'phi', 'flow', 'flow-dir'];
  const METHODS = {
    max: 'MaxCluster', single: 'NoCluster', sym: 'SymAngle',
    points: 'Dubins TSP, sampled headings', alternating: 'Alternating algorithm',
  };
  let targets = DEFAULT_TARGETS();
  let sol = null, path = [], now = 0, playing = true, last = null, drag = null, seed = 11;

  const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  const params = () => ({
    R: +$('radius').value, theta: +$('angle').value * DEG, smin: 1, smax: +$('smax').value,
    phi: +$('phi').value * DEG, ne: +$('entries').value,
    eps: +$('flow').value, dir: +$('flow-dir').value * DEG,
  });

  function labels() {
    $('radius-val').textContent = (+$('radius').value).toFixed(2);
    $('angle-val').textContent = $('angle').value + ' deg';
    $('smax-val').textContent = (+$('smax').value).toFixed(1);
    $('phi-val').textContent = $('phi').value + ' deg';
    $('flow-val').textContent = (+$('flow').value).toFixed(2);
    $('flow-dir-val').textContent = $('flow-dir').value + ' deg';
  }

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const scr = (p) => ({ x: width() / 2 + p.x * scale(), y: width() / 2 - p.y * scale() });
  const clamp = (v) => Math.max(-HALF + 0.3, Math.min(HALF - 0.3, v));

  // Recompute the tour. While dragging, the order search skips its restarts.
  function compute(quick) {
    labels();
    const p = params();
    const res = OrbitingDTSP.solve(targets, p, $('method').value, 1, quick ? 0 : 12);
    sol = res.ok ? res : null;
    path = sol ? OrbitingDTSP.samplePath(sol, 0.05) : [];
    if (!sol) {
      $('word-out').textContent = 'no tour';
      $('len-out').textContent = '–';
      $('seg-out').textContent = res.reason;
    } else {
      const points = sol.method === 'points' || sol.method === 'alternating';
      $('word-out').textContent = METHODS[sol.method];
      $('len-out').textContent = sol.cost.toFixed(2) + ' time units';
      $('seg-out').textContent = points
        ? targets.length + ' targets visited; no orbit is flown and the sensing limits are not enforced'
        : sol.tour.length + (sol.tour.length === 1 ? ' orbit for ' : ' orbits for ') + targets.length + ' targets; \\(r_{\\max} = ' + sol.limits.rmax.toFixed(2) + '\\)';
    }
    $('compare-out').textContent = '';
    draw();
  }

  function compare() {
    const p = params();
    $('compare-out').innerHTML = Object.keys(METHODS).map((m) => {
      const r = OrbitingDTSP.solve(targets, p, m);
      return '<div>' + METHODS[m] + ': ' + (r.ok ? r.cost.toFixed(2) : 'no tour') + '</div>';
    }).join('');
  }

  function line(a, b) { ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke(); }
  function circle(c, r) { ctx.beginPath(); ctx.arc(c.x, c.y, r, 0, 2 * Math.PI); }

  function arrow(p, ang, size) {
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-ang);
    ctx.beginPath(); ctx.moveTo(size, 0); ctx.lineTo(-size * 0.6, size * 0.55);
    ctx.lineTo(-size * 0.3, 0); ctx.lineTo(-size * 0.6, -size * 0.55); ctx.closePath(); ctx.fill();
    ctx.restore();
  }

  // Pieces of the path drawn in one color: orbit arcs or legs between orbits.
  function drawPath() {
    for (let i = 1; i < path.length; i++) {
      const orbit = path[i].orbit >= 0 && path[i - 1].orbit === path[i].orbit;
      ctx.strokeStyle = orbit ? css('--ink-faint') : css('--accent');
      ctx.lineWidth = orbit ? 4 : 2.5;
      line(scr(path[i - 1]), scr(path[i]));
    }
    ctx.fillStyle = css('--accent');
    let acc = 0;
    for (let i = 1; i < path.length; i++) {
      acc += Math.hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
      if (acc > 2.5 && path[i].orbit < 0) { arrow(scr(path[i]), path[i].th, 7); acc = 0; }
    }
  }

  function vehicleAt(t) {
    let lo = 0, hi = path.length - 1;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (path[m].t <= t) lo = m; else hi = m; }
    const a = path[lo], b = path[hi], f = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0;
    const d = Math.atan2(Math.sin(b.th - a.th), Math.cos(b.th - a.th));
    return { x: a.x + f * (b.x - a.x), y: a.y + f * (b.y - a.y), th: a.th + f * d, orbit: b.orbit, w: b.w };
  }

  // Sensor footprint: annular sector about the broadside direction on the orbit side.
  function drawFootprint(v, psi) {
    const p = sol.params, c = scr(v), beta = psi + v.w * Math.PI / 2;
    ctx.beginPath();
    ctx.arc(c.x, c.y, p.smax * scale(), -(beta + p.phi), -(beta - p.phi), false);
    ctx.arc(c.x, c.y, p.smin * scale(), -(beta - p.phi), -(beta + p.phi), true);
    ctx.closePath();
    ctx.fillStyle = css('--accent2');
    ctx.globalAlpha = 0.14; ctx.fill(); ctx.globalAlpha = 0.6;
    ctx.strokeStyle = css('--accent2'); ctx.lineWidth = 1; ctx.stroke();
    ctx.globalAlpha = 1;
  }

  function draw() {
    const W = width();
    ctx.clearRect(0, 0, W, W);
    ctx.strokeStyle = css('--panel-border');
    ctx.lineWidth = 0.6;
    for (let g = -HALF; g <= HALF; g += 2) {
      line(scr({ x: g, y: -HALF }), scr({ x: g, y: HALF }));
      line(scr({ x: -HALF, y: g }), scr({ x: HALF, y: g }));
    }
    const p = params();
    if (+$('flow').value > 0) {
      ctx.fillStyle = ctx.strokeStyle = css('--accent2');
      ctx.globalAlpha = 0.45; ctx.lineWidth = 1.5;
      for (let x = -6; x <= 6; x += 4) {
        for (let y = -6; y <= 6; y += 4) {
          const a = { x, y }, b = { x: x + 3 * p.eps * Math.cos(p.dir), y: y + 3 * p.eps * Math.sin(p.dir) };
          line(scr(a), scr(b));
          arrow(scr(b), p.dir, 5);
        }
      }
      ctx.globalAlpha = 1;
    }
    if ($('show-disks').checked) {
      const rmax = OrbitingDTSP.limits(p).rmax;
      ctx.strokeStyle = css('--accent2'); ctx.lineWidth = 1; ctx.setLineDash([4, 4]);
      targets.forEach((t) => { circle(scr(t), rmax * scale()); ctx.stroke(); });
      ctx.setLineDash([]);
    }
    if (sol) {
      // full orbit circles and centers
      sol.orbits.forEach((o) => {
        ctx.strokeStyle = css('--panel-border'); ctx.lineWidth = 1;
        circle(scr(o), o.rho * scale()); ctx.stroke();
      });
      drawPath();
    }
    ctx.font = '15px serif';
    targets.forEach((t, i) => {
      const s = scr(t);
      ctx.fillStyle = css('--accent2');
      circle(s, 5); ctx.fill();
      ctx.fillStyle = css('--ink');
      ctx.fillText(String(i + 1), s.x + 7, s.y - 6);
    });
    if (sol && path.length) {
      const v = vehicleAt(now % path[path.length - 1].t);
      const psi = OrbitingDTSP.heading(v.th, p.eps, p.dir);
      if (v.orbit >= 0 && $('show-fov').checked) {
        drawFootprint(v, psi);
        ctx.strokeStyle = css('--accent2'); ctx.lineWidth = 1.2;
        sol.tour[v.orbit].orbit.members.forEach((i) => line(scr(v), scr(targets[i])));
      }
      ctx.fillStyle = css('--ink');
      arrow(scr(v), psi, 11);
    }
  }

  function tick(ts) {
    if (playing && last !== null && !drag) now += Math.min(0.05, (ts - last) / 1000) * 3;
    last = ts;
    if (playing && !drag) draw();
    requestAnimationFrame(tick);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    canvas.width = width() * dpr;
    canvas.height = width() * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
  }

  function world(evt) {
    const r = canvas.getBoundingClientRect();
    return { x: (evt.clientX - r.left - r.width / 2) / scale(), y: -(evt.clientY - r.top - r.width / 2) / scale() };
  }
  const hit = (w) => targets.findIndex((t) => Math.hypot(t.x - w.x, t.y - w.y) < 12 / scale());

  canvas.addEventListener('pointerdown', (evt) => {
    const w = world(evt), i = hit(w);
    if (i >= 0 && evt.shiftKey) { remove(i); return; }
    if (i >= 0) { drag = { i, moved: false }; canvas.setPointerCapture(evt.pointerId); }
    else if (targets.length < MAX_TARGETS) { targets.push({ x: clamp(w.x), y: clamp(w.y) }); now = 0; compute(); }
  });
  let pending = false;
  canvas.addEventListener('pointermove', (evt) => {
    if (!drag) return;
    const w = world(evt);
    targets[drag.i] = { x: clamp(w.x), y: clamp(w.y) };
    drag.moved = true;
    if (!pending) {
      pending = true;
      requestAnimationFrame(() => { pending = false; if (drag) compute(true); });
    }
  });
  function release() {
    if (!drag) return;
    const moved = drag.moved;
    drag = null;
    if (moved) { now = 0; compute(); }
  }
  canvas.addEventListener('pointerup', release);
  canvas.addEventListener('pointercancel', release);

  function remove(i) {
    if (targets.length <= 2) return;
    targets.splice(i, 1);
    now = 0;
    compute();
  }

  SLIDERS.forEach((id) => {
    $(id).addEventListener('input', () => { now = 0; compute(true); });
    $(id).addEventListener('change', () => compute());
  });
  $('method').addEventListener('change', () => { now = 0; compute(); });
  $('entries').addEventListener('change', () => { now = 0; compute(); });
  $('show-disks').addEventListener('change', draw);
  $('show-fov').addEventListener('change', draw);
  $('play-btn').addEventListener('click', () => {
    playing = !playing;
    $('play-btn').textContent = playing ? 'Pause' : 'Play';
  });
  $('compare-btn').addEventListener('click', compare);
  $('remove-btn').addEventListener('click', () => remove(targets.length - 1));
  $('random-btn').addEventListener('click', () => {
    const r = OrbitingDTSP.rng(++seed), n = targets.length;
    targets = Array.from({ length: n }, () => ({ x: 12 * r() - 6, y: 12 * r() - 6 }));
    now = 0;
    compute();
  });
  $('reset-btn').addEventListener('click', () => {
    targets = DEFAULT_TARGETS();
    SLIDERS.concat(['method', 'entries']).forEach((id) => {
      const el = $(id);
      el.value = el.dataset.default;
    });
    now = 0;
    compute();
  });

  window.addEventListener('resize', resize);
  compute();
  resize();
  requestAnimationFrame(tick);
})();
