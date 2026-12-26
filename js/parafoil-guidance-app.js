// Interactive visualizer for autonomous parafoil terminal guidance
// (Rademacher, Lu, Strahan, and Cerimele, JGCD 2009, doi:10.2514/1.44862).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const HALF = 700;
  const HANDLE = 95;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const profCanvas = $('profile');
  const pCtx = profCanvas.getContext('2d');

  let start = { x: -420, y: 260, psi: -0.6 };
  let plan = null;
  let pts = [];
  let drag = null;

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() * 0.5 + p.x * scale(), y: width() * 0.5 - p.y * scale() });
  const handleOf = (p) => ({ x: p.x + HANDLE * Math.cos(p.psi), y: p.y + HANDLE * Math.sin(p.psi) });

  function drawLine(arr, color, lw, dash) {
    if (arr.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    arr.forEach((pt, i) => {
      const sp = toScreen(pt);
      if (i) ctx.lineTo(sp.x, sp.y);
      else ctx.moveTo(sp.x, sp.y);
    });
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawProfile() {
    const w = profCanvas.getBoundingClientRect().width;
    const h = profCanvas.getBoundingClientRect().height;
    pCtx.clearRect(0, 0, w, h);
    if (!plan || !plan.feasible || !pts.length) return;
    const padL = 48, padR = 14, padT = 12, padB = 22;
    const pw = w - padL - padR, ph = h - padT - padB;
    const hMax = Math.max(10, plan.h0);
    const tTot = plan.flightTime;

    pCtx.strokeStyle = '#c9c3b5';
    pCtx.lineWidth = 1;
    pCtx.strokeRect(padL, padT, pw, ph);

    pCtx.fillStyle = '#555';
    pCtx.font = '11px sans-serif';
    pCtx.fillText(hMax.toFixed(0) + ' m', 2, padT + 10);
    pCtx.fillText('0 m', 14, padT + ph);
    pCtx.fillText('0 s', padL, h - 5);
    pCtx.fillText(tTot.toFixed(1) + ' s', padL + pw - 36, h - 5);

    pCtx.strokeStyle = '#a4450f';
    pCtx.lineWidth = 2.4;
    pCtx.beginPath();
    pts.forEach((pt, i) => {
      const x = padL + (pt.t / tTot) * pw;
      const y = padT + ph - (pt.h / hMax) * ph;
      if (i) pCtx.lineTo(x, y);
      else pCtx.moveTo(x, y);
    });
    pCtx.stroke();
  }

  function render() {
    const w = width();
    ctx.clearRect(0, 0, w, w);

    // Coordinate grid every 100 m
    for (let g = -600; g <= 600; g += 100) {
      drawLine([{ x: g, y: -HALF }, { x: g, y: HALF }], g === 0 ? '#a8a296' : '#e4dfd4', 1);
      drawLine([{ x: -HALF, y: g }, { x: HALF, y: g }], g === 0 ? '#a8a296' : '#e4dfd4', 1);
    }

    // Wind arrow in top-right corner
    const windSpd = parseFloat($('wind').value);
    if (windSpd > 0.05) {
      const wx = -windSpd, wy = 0; // Wind blows along -x so landing along +x is into the wind
      const cx = w - 70, cy = 44;
      const len = 14 + windSpd * 4.2;
      ctx.strokeStyle = '#0b5394';
      ctx.fillStyle = '#0b5394';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(cx + len * 0.5, cy);
      ctx.lineTo(cx - len * 0.5, cy);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(cx - len * 0.5, cy);
      ctx.lineTo(cx - len * 0.5 + 8, cy - 4);
      ctx.lineTo(cx - len * 0.5 + 8, cy + 4);
      ctx.closePath();
      ctx.fill();
      ctx.font = '12px sans-serif';
      ctx.fillText('wind ' + windSpd.toFixed(1) + ' m/s', cx - 34, cy - 12);
    }

    // Wind-fixed trajectory (dashed gray) and ground-track trajectory (solid orange)
    if (plan && plan.feasible && pts.length) {
      if ($('show-wind-frame').checked) {
        drawLine(pts.map((pt) => ({ x: pt.xw, y: pt.yw })), '#777777', 1.8, [6, 5]);
        const ws = toScreen({ x: plan.xw0, y: plan.yw0 });
        ctx.fillStyle = '#777777';
        ctx.beginPath(); ctx.arc(ws.x, ws.y, 4, 0, TAU); ctx.fill();
      }
      drawLine(pts, '#a4450f', 3.2);
    }

    // Target landing point at (0, 0) facing +x (into wind)
    const tg = toScreen({ x: 0, y: 0 });
    const tgH = toScreen({ x: 80, y: 0 });
    ctx.strokeStyle = '#2e6b30';
    ctx.lineWidth = 2.4;
    ctx.beginPath(); ctx.moveTo(tg.x, tg.y); ctx.lineTo(tgH.x, tgH.y); ctx.stroke();
    ctx.fillStyle = '#2e6b30';
    ctx.beginPath(); ctx.arc(tg.x, tg.y, 6.5, 0, TAU); ctx.fill();
    ctx.font = '600 13px serif';
    ctx.fillText('landing site', tg.x + 10, tg.y + 18);

    // Draggable release pose
    const sp = toScreen(start), sh = toScreen(handleOf(start));
    ctx.strokeStyle = '#0b5394';
    ctx.lineWidth = 2.4;
    ctx.beginPath(); ctx.moveTo(sp.x, sp.y); ctx.lineTo(sh.x, sh.y); ctx.stroke();
    ctx.fillStyle = '#0b5394';
    ctx.beginPath(); ctx.arc(sp.x, sp.y, 6.5, 0, TAU); ctx.fill();
    ctx.beginPath(); ctx.arc(sh.x, sh.y, 4.5, 0, TAU); ctx.fill();
    ctx.font = '600 13px serif';
    ctx.fillText('release', sp.x + 9, sp.y - 9);

    drawProfile();
  }

  function solveAndRender() {
    const h0 = parseFloat($('alt').value);
    const windSpeed = parseFloat($('wind').value);
    const glideRatio = parseFloat($('glide').value);
    const sigmaMaxDeg = parseFloat($('sigma-max').value);

    $('alt-val').textContent = h0.toFixed(0) + ' m';
    $('wind-val').textContent = windSpeed.toFixed(1) + ' m/s';
    $('glide-val').textContent = glideRatio.toFixed(1);
    $('sigma-max-val').textContent = sigmaMaxDeg.toFixed(0) + ' deg';

    plan = ParafoilGuidance.planParafoil({
      x0: start.x, y0: start.y, psi0: start.psi, h0,
      vG: 12.0, glideRatio, sigmaMaxDeg, windSpeed, windDirDeg: 180.0,
    });
    pts = plan.feasible ? ParafoilGuidance.sampleParafoilTrajectory(plan, 28) : [];

    if (plan.feasible) {
      $('word-out').textContent = plan.extraCircles > 0
        ? `${plan.word} + ${plan.extraCircles} holding turn${plan.extraCircles > 1 ? 's' : ''}`
        : plan.word;
      $('bank-out').textContent = `${plan.sigmaDeg.toFixed(1)} deg (radius ${plan.radius.toFixed(1)} m)`;
      $('margin-out').textContent = `+${plan.altMargin.toFixed(1)} m`;
      $('eta-out').textContent = plan.eta.toFixed(2);
      $('time-out').textContent = `${plan.flightTime.toFixed(1)} s`;
    } else {
      $('word-out').textContent = plan.altMargin < -1e-6
        ? 'unreachable (insufficient altitude)'
        : 'no constant-bank Modified Dubins root';
      $('bank-out').textContent = '\u2013';
      $('margin-out').textContent = `${plan.altMargin.toFixed(1)} m`;
      $('eta-out').textContent = plan.eta.toFixed(2);
      $('time-out').textContent = '\u2013';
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
  const near = (a, b, px) => Math.hypot(a.x - b.x, a.y - b.y) * scale() < px;

  function onDown(e) {
    const q = pointerWorld(e);
    if (near(q, handleOf(start), 16)) drag = 'th';
    else if (near(q, start, 18)) drag = 'pos';
    if (drag) e.preventDefault();
  }
  function onMove(e) {
    if (!drag) return;
    e.preventDefault();
    const q = pointerWorld(e);
    const clamp = (v) => Math.max(-HALF * 0.9, Math.min(HALF * 0.9, v));
    if (drag === 'pos') { start.x = clamp(q.x); start.y = clamp(q.y); }
    else if (drag === 'th') { start.psi = Math.atan2(q.y - start.y, q.x - start.x); }
    solveAndRender();
  }
  function onUp() { drag = null; }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  $('alt').addEventListener('input', solveAndRender);
  $('wind').addEventListener('input', solveAndRender);
  $('glide').addEventListener('input', solveAndRender);
  $('sigma-max').addEventListener('input', solveAndRender);
  $('show-wind-frame').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    start = { x: -420, y: 260, psi: -0.6 };
    $('alt').value = '320';
    $('wind').value = '3.5';
    $('glide').value = '3.0';
    $('sigma-max').value = '45';
    solveAndRender();
  });

  resize();
  solveAndRender();
})();
