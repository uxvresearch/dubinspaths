// Interactive visualizer for smooth cubic Bezier inspection tours through disk neighborhoods
// (Faigl and Vana, IEEE RA-L 2018, doi:10.1109/LRA.2018.2789844).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const HALF = 6.0;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const profCanvas = $('profile');
  const pCtx = profCanvas.getContext('2d');

  const INIT_TARGETS = () => [
    { x: -4.2, y: -2.5 },
    { x: 1.8, y: -3.4 },
    { x: 4.4, y: -0.3 },
    { x: 2.2, y: 3.2 },
    { x: -2.6, y: 3.0 },
    { x: -4.0, y: 0.5 },
  ];

  let targets = INIT_TARGETS();
  let result = null;
  let dragIdx = null;

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() * 0.5 + p.x * scale(), y: width() * 0.5 - p.y * scale() });

  function speedColor(v, vMax) {
    const f = Math.max(0, Math.min(1, v / Math.max(1e-6, vMax)));
    const r = Math.round(164 + (11 - 164) * f);
    const g = Math.round(69 + (83 - 69) * f);
    const b = Math.round(15 + (148 - 15) * f);
    return `rgb(${r},${g},${b})`;
  }

  function drawProfile() {
    const w = profCanvas.getBoundingClientRect().width;
    const h = profCanvas.getBoundingClientRect().height;
    pCtx.clearRect(0, 0, w, h);
    if (!result) return;
    const pts = result.profile.points;
    const vMax = result.vMax, tTot = result.profile.time;
    const padL = 44, padR = 14, padT = 12, padB = 22;
    const pw = w - padL - padR, ph = h - padT - padB;

    pCtx.strokeStyle = '#c9c3b5';
    pCtx.lineWidth = 1;
    pCtx.strokeRect(padL, padT, pw, ph);

    pCtx.fillStyle = '#555';
    pCtx.font = '11px sans-serif';
    pCtx.fillText(vMax.toFixed(0) + ' m/s', 2, padT + 10);
    pCtx.fillText('0 m/s', 8, padT + ph);
    pCtx.fillText('0 s', padL, h - 5);
    pCtx.fillText(tTot.toFixed(2) + ' s', padL + pw - 38, h - 5);

    pCtx.lineWidth = 2.4;
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i];
      const x1 = padL + (a.t / tTot) * pw, y1 = padT + ph - (a.v / vMax) * ph;
      const x2 = padL + (b.t / tTot) * pw, y2 = padT + ph - (b.v / vMax) * ph;
      pCtx.strokeStyle = speedColor(0.5 * (a.v + b.v), vMax);
      pCtx.beginPath(); pCtx.moveTo(x1, y1); pCtx.lineTo(x2, y2); pCtx.stroke();
    }
  }

  function render() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    const s = scale();
    const diskR = parseFloat($('disk-r').value);

    // Background grid
    for (let g = -HALF; g <= HALF; g++) {
      const p1 = toScreen({ x: g, y: -HALF }), p2 = toScreen({ x: g, y: HALF });
      ctx.strokeStyle = g === 0 ? '#a8a296' : '#e4dfd4';
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
      const q1 = toScreen({ x: -HALF, y: g }), q2 = toScreen({ x: HALF, y: g });
      ctx.beginPath(); ctx.moveTo(q1.x, q1.y); ctx.lineTo(q2.x, q2.y); ctx.stroke();
    }

    // Target monitoring disks
    targets.forEach((t, idx) => {
      const sp = toScreen(t);
      if (diskR > 0.01) {
        ctx.fillStyle = 'rgba(11, 83, 148, 0.08)';
        ctx.strokeStyle = 'rgba(11, 83, 148, 0.45)';
        ctx.lineWidth = 1.4;
        ctx.beginPath(); ctx.arc(sp.x, sp.y, diskR * s, 0, TAU); ctx.fill(); ctx.stroke();
      }
      ctx.fillStyle = '#0b5394';
      ctx.beginPath(); ctx.arc(sp.x, sp.y, 4.5, 0, TAU); ctx.fill();
      ctx.font = '600 13px serif';
      ctx.fillText(String(idx + 1), sp.x + 7, sp.y - 7);
    });

    if (!result) return;

    // Optional center-visiting Bezier baseline
    if ($('show-centers').checked) {
      const cPts = result.centerProfile.points;
      ctx.strokeStyle = '#666666';
      ctx.lineWidth = 1.8;
      ctx.setLineDash([6, 5]);
      ctx.beginPath();
      cPts.forEach((pt, i) => {
        const sp = toScreen(pt);
        if (i) ctx.lineTo(sp.x, sp.y);
        else ctx.moveTo(sp.x, sp.y);
      });
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // Optional cubic Bezier control polygon handles
    if ($('show-handles').checked) {
      ctx.strokeStyle = 'rgba(116, 27, 71, 0.45)';
      ctx.lineWidth = 1.2;
      result.segments.forEach((seg) => {
        const a = toScreen(seg.p0), b = toScreen(seg.p1);
        const c = toScreen(seg.p2), d = toScreen(seg.p3);
        ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(c.x, c.y); ctx.lineTo(d.x, d.y); ctx.stroke();
        ctx.fillStyle = '#741b47';
        ctx.beginPath(); ctx.arc(b.x, b.y, 3, 0, TAU); ctx.fill();
        ctx.beginPath(); ctx.arc(c.x, c.y, 3, 0, TAU); ctx.fill();
      });
    }

    // Main smooth cubic Bezier tour colored by instantaneous speed
    const pts = result.profile.points;
    ctx.lineCap = 'round';
    for (let i = 1; i < pts.length; i++) {
      const a = toScreen(pts[i - 1]), b = toScreen(pts[i]);
      ctx.strokeStyle = speedColor(0.5 * (pts[i - 1].v + pts[i].v), result.vMax);
      ctx.lineWidth = 3.4;
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
    }

    // Chosen disk waypoints
    result.waypoints.forEach((wp) => {
      const sp = toScreen(wp);
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = '#a4450f';
      ctx.lineWidth = 2.2;
      ctx.beginPath(); ctx.arc(sp.x, sp.y, 4.5, 0, TAU); ctx.fill(); ctx.stroke();
    });

    drawProfile();
  }

  function solveAndRender() {
    const diskRadius = parseFloat($('disk-r').value);
    const vMax = parseFloat($('vmax').value);
    const aMax = parseFloat($('amax').value);

    $('disk-r-val').textContent = diskRadius.toFixed(2) + ' m';
    $('vmax-val').textContent = vMax.toFixed(1) + ' m/s';
    $('amax-val').textContent = '\\(' + aMax.toFixed(1) + '\\,\\mathrm{m/s^2}\\)';

    result = BezierSurveillance.solveBezierTour({
      targets, diskRadius, vMax, aMax,
      refineSweeps: dragIdx !== null ? 2 : 6,
    });

    if (result) {
      $('time-out').textContent = `${result.profile.time.toFixed(2)} s (${result.profile.length.toFixed(1)} m)`;
      $('center-out').textContent = `${result.centerProfile.time.toFixed(2)} s (${result.centerProfile.length.toFixed(1)} m)`;
      const sav = result.centerProfile.time > 0
        ? 100 * (result.centerProfile.time - result.profile.time) / result.centerProfile.time : 0;
      $('sav-out').textContent = `${sav.toFixed(1)}% faster with disks`;
      $('spd-out').textContent = `${result.profile.minSpeed.toFixed(2)} to ${result.profile.maxSpeed.toFixed(2)} m/s`;
      $('kap-out').textContent = `${result.profile.maxCurvature.toFixed(3)} rad/m (handle ${result.handleScale.toFixed(2)})`;
    }
    render();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const pw = profCanvas.getBoundingClientRect().width;
    const ph = profCanvas.getBoundingClientRect().height;
    profCanvas.width = pw * dpr;
    profCanvas.height = ph * dpr;
    pCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function pointerWorld(e) {
    const rect = canvas.getBoundingClientRect();
    const pt = e.touches ? e.touches[0] : e;
    return {
      x: (pt.clientX - rect.left - width() * 0.5) / scale(),
      y: (width() * 0.5 - (pt.clientY - rect.top)) / scale(),
    };
  }

  function onDown(e) {
    const q = pointerWorld(e);
    const idx = targets.findIndex((t) => Math.hypot(t.x - q.x, t.y - q.y) * scale() < 20);
    if (idx >= 0) { dragIdx = idx; e.preventDefault(); }
  }
  function onMove(e) {
    if (dragIdx === null) return;
    e.preventDefault();
    const q = pointerWorld(e);
    const clamp = (v) => Math.max(-HALF * 0.88, Math.min(HALF * 0.88, v));
    targets[dragIdx] = { x: clamp(q.x), y: clamp(q.y) };
    solveAndRender();
  }
  function onUp() {
    if (dragIdx !== null) { dragIdx = null; solveAndRender(); }
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  $('disk-r').addEventListener('input', solveAndRender);
  $('vmax').addEventListener('input', solveAndRender);
  $('amax').addEventListener('input', solveAndRender);
  $('show-centers').addEventListener('change', render);
  $('show-handles').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    targets = INIT_TARGETS();
    $('disk-r').value = '1.0';
    $('vmax').value = '8.0';
    $('amax').value = '3.0';
    solveAndRender();
  });

  resize();
  solveAndRender();
})();
