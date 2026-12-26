// Visualizer for the Dubins TSP with disk neighborhoods, plus optional
// field-of-view heading cones with reversible Reeds-Shepp motion
// (Rathinam, Manyam, and Zhang, IEEE RA-L, 2019).

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI, CONE_R = 1.05;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => [{ x: -3.5, y: -2.5 }, { x: 3, y: -3 }, { x: 3.5, y: 2 }, { x: 0, y: 0.5 }, { x: -3, y: 3 }];
  const initCones = () => [0.9, -2.1, 1.2, -0.8, 2.6];
  let centers = init(), cones = initCones(), sol, plain, fovSol, r, rho, fovHalf = Math.PI / 4;
  const isFov = () => !!($('fov-mode') && $('fov-mode').checked);
  const fovWaypoints = () => centers.map((c, i) => ({ x: c.x, y: c.y, th: cones[i] }));

  function line(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  const tour = (s) => s.legs.flatMap((l) => DubinsCore.samplePath(l.start, l.word, l.tpq, r, 0.05));

  function drawReedsShepp(pts, color, lw, alpha) {
    ctx.save();
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.globalAlpha = alpha; ctx.lineCap = 'round';
    for (let i = 1; i < pts.length; i++) {
      const rev = !!pts[i].rev;
      ctx.setLineDash(rev ? [6, 5] : []);
      ctx.beginPath();
      let p = toScreen(pts[i - 1]);
      ctx.moveTo(p.x, p.y);
      for (; i < pts.length && !!pts[i].rev === rev; i++) { p = toScreen(pts[i]); ctx.lineTo(p.x, p.y); }
      i--;
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawCone(c, th, half, idx) {
    const p = toScreen(c), rad = CONE_R * k();
    ctx.save();
    if (half >= Math.PI - 1e-6) {
      ctx.fillStyle = 'rgba(46, 107, 48, 0.10)';
      ctx.strokeStyle = 'rgba(46, 107, 48, 0.55)';
      ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.arc(p.x, p.y, rad, 0, TAU); ctx.fill(); ctx.stroke();
    } else if (half <= 1e-6) {
      ctx.strokeStyle = '#2e6b30'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(p.x, p.y);
      ctx.lineTo(p.x + rad * Math.cos(th), p.y - rad * Math.sin(th));
      ctx.stroke();
    } else {
      ctx.fillStyle = 'rgba(46, 107, 48, 0.16)';
      ctx.strokeStyle = '#2e6b30'; ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(p.x, p.y);
      ctx.arc(p.x, p.y, rad, -(th - half), -(th + half), true);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    // Cone bisector handle for interactive cone rotation.
    if (half < Math.PI - 1e-6) {
      const hx = p.x + rad * Math.cos(th), hy = p.y - rad * Math.sin(th);
      ctx.fillStyle = 'rgba(46, 107, 48, 0.65)';
      ctx.beginPath(); ctx.arc(hx, hy, 4.5, 0, TAU); ctx.fill();
    }
    ctx.fillStyle = '#2e6b30'; ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, TAU); ctx.fill();
    ctx.font = '600 15px serif'; ctx.fillText(String(idx + 1), p.x + 9, p.y - 9);
    ctx.restore();
  }

  function drawHeadingArrow(q) {
    const p = toScreen(q), len = Math.max(11, 0.45 * k());
    ctx.save();
    ctx.translate(p.x, p.y); ctx.rotate(-q.th);
    ctx.fillStyle = '#a4450f';
    ctx.strokeStyle = '#faf8f2'; ctx.lineWidth = 1.5; ctx.lineJoin = 'round';
    ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.45, len * 0.38); ctx.lineTo(-len * 0.18, 0); ctx.lineTo(-len * 0.45, -len * 0.38);
    ctx.closePath(); ctx.fill(); ctx.stroke();
    ctx.restore();
  }

  function syncModeUi() {
    const fov = isFov();
    if ($('rho-control')) $('rho-control').hidden = fov;
    if ($('show-center-control')) $('show-center-control').hidden = fov;
    if ($('fov-controls')) $('fov-controls').hidden = !fov;
    if ($('plain-row')) $('plain-row').hidden = fov;
    if ($('lb-row')) $('lb-row').hidden = !fov;
    if ($('gap-row')) $('gap-row').hidden = !fov;
    if ($('cusps-row')) $('cusps-row').hidden = !fov;
  }

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    if (isFov()) {
      centers.forEach((c, i) => drawCone(c, cones[i], fovHalf, i));
      if (fovSol && $('show-lb') && $('show-lb').checked) {
        fovSol.lbLegs.forEach((l) => {
          const pts = ReedsShepp.samplePath(l.start, l.segs, r, 0.05);
          drawReedsShepp(pts, '#0b5394', 1.6, 0.55);
        });
      }
      if (fovSol) {
        fovSol.legs.forEach((l) => {
          const pts = ReedsShepp.samplePath(l.start, l.segs, r, 0.04);
          drawReedsShepp(pts, '#a4450f', 3, 1);
        });
        fovSol.cuspPoints.forEach((cp) => {
          const p = toScreen(cp);
          ctx.fillStyle = '#faf8f2'; ctx.strokeStyle = '#a4450f'; ctx.lineWidth = 2;
          ctx.beginPath(); ctx.arc(p.x, p.y, 4.5, 0, TAU); ctx.fill(); ctx.stroke();
        });
        fovSol.poses.forEach((q) => drawHeadingArrow(q));
      }
      $('len-out').textContent = fovSol ? fovSol.length.toFixed(2) : '...';
      if ($('lb-out')) $('lb-out').textContent = fovSol ? fovSol.lowerBound.toFixed(2) : '...';
      if ($('gap-out')) {
        if (fovSol) {
          const gap = fovSol.lowerBound > 1e-9 ? Math.max(0, 100 * (fovSol.length - fovSol.lowerBound) / fovSol.lowerBound) : 0;
          $('gap-out').textContent = gap.toFixed(1) + '%';
        } else {
          $('gap-out').textContent = '...';
        }
      }
      if ($('cusps-out')) $('cusps-out').textContent = fovSol ? String(fovSol.cusps) : '...';
      $('order-out').textContent = fovSol ? fovSol.order.map((i) => i + 1).join(', ') : '...';
      return;
    }
    if (plain && $('show-center').checked) line(tour(plain), '#7a9cc0', 1.5, [6, 5]);
    if (sol) line(tour(sol), '#a4450f', 3);
    centers.forEach((c, i) => {
      const p = toScreen(c);
      ctx.strokeStyle = '#2e6b30'; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(p.x, p.y, rho * k(), 0, TAU); ctx.stroke();
      ctx.fillStyle = '#2e6b30'; ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, TAU); ctx.fill();
      ctx.font = '600 15px serif'; ctx.fillText(String(i + 1), p.x + 9, p.y - 9);
    });
    if (sol) sol.poses.forEach((q) => { const p = toScreen(q); ctx.fillStyle = '#a4450f'; ctx.beginPath(); ctx.arc(p.x, p.y, 4, 0, TAU); ctx.fill(); });
    $('len-out').textContent = sol ? sol.length.toFixed(2) : '...';
    $('plain-out').textContent = plain ? plain.length.toFixed(2) : '...';
    $('order-out').textContent = sol ? sol.order.map((i) => i + 1).join(', ') : '...';
  }

  function read() {
    r = parseFloat($('radius').value); rho = parseFloat($('rho').value);
    $('radius-val').textContent = r.toFixed(2); $('rho-val').textContent = rho.toFixed(2);
    if ($('fov-half')) {
      const deg = parseFloat($('fov-half').value);
      fovHalf = deg * Math.PI / 180;
      if ($('fov-half-val')) $('fov-half-val').textContent = deg.toFixed(0) + '\u00B0';
    }
  }

  // The tour is computed after a change is complete, since it takes a moment.
  let solveTimer = 0;
  function update() {
    syncModeUi(); read(); sol = plain = fovSol = null; render();
    clearTimeout(solveTimer);
    solveTimer = setTimeout(() => {
      if (isFov()) {
        fovSol = DTSPN.solveFovTour(fovWaypoints(), fovHalf, r);
      } else {
        sol = DTSPN.solve(centers, rho, r); plain = DTSPN.solve(centers, 0, r);
      }
      render();
    }, 30);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  let drag = -1, dragKind = 'move';
  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: (t.clientX - b.left - width() / 2) / k(), y: (width() / 2 - t.clientY + b.top) / k() }; };
  function down(e) {
    const p = at(e);
    if (isFov() && fovHalf < Math.PI - 1e-6) {
      const hIdx = centers.findIndex((c, i) => Math.hypot(p.x - (c.x + CONE_R * Math.cos(cones[i])), p.y - (c.y + CONE_R * Math.sin(cones[i]))) < 0.42);
      if (hIdx >= 0) { drag = hIdx; dragKind = 'cone'; e.preventDefault(); return; }
    }
    drag = centers.findIndex((c) => Math.hypot(p.x - c.x, p.y - c.y) < 0.45);
    dragKind = 'move';
    if (drag >= 0) e.preventDefault();
  }
  function move(e) {
    if (drag < 0) return;
    e.preventDefault();
    const p = at(e);
    if (dragKind === 'cone') {
      cones[drag] = Math.atan2(p.y - centers[drag].y, p.x - centers[drag].x);
    } else {
      centers[drag] = { x: Math.max(-HALF, Math.min(HALF, p.x)), y: Math.max(-HALF, Math.min(HALF, p.y)) };
    }
    sol = plain = fovSol = null; render();
  }
  function up() { if (drag >= 0) { drag = -1; update(); } }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('touchcancel', up);
  window.addEventListener('resize', resize);
  ['radius', 'rho'].forEach((id) => { $(id).addEventListener('input', () => { read(); sol = plain = fovSol = null; render(); }); $(id).addEventListener('change', update); });
  if ($('fov-half')) {
    $('fov-half').addEventListener('input', () => { read(); fovSol = null; render(); });
    $('fov-half').addEventListener('change', update);
  }
  if ($('fov-mode')) $('fov-mode').addEventListener('change', update);
  if ($('show-lb')) $('show-lb').addEventListener('change', render);
  $('show-center').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    $('rho').value = $('rho').defaultValue;
    if ($('fov-half')) $('fov-half').value = $('fov-half').defaultValue;
    centers = init(); cones = initCones(); update();
  });

  read(); resize(); update();
})();
