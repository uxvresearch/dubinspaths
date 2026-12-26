// Interactive visualizer for the Variable-Speed Traveling Salesman Problem
// (Kucerova, Vana, and Faigl, IROS 2021, doi:10.1109/IROS51168.2021.9636762).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const HALF = 550;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const profCanvas = $('profile');
  const pCtx = profCanvas.getContext('2d');

  const INIT_TARGETS = () => [
    { x: -380, y: -240 },
    { x: 260, y: -290 },
    { x: 410, y: 90 },
    { x: 70, y: 320 },
    { x: -340, y: 210 },
  ];

  let targets = INIT_TARGETS();
  let resVar = null, resMin = null, resMax = null;
  let dragIdx = null;

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() * 0.5 + p.x * scale(), y: width() * 0.5 - p.y * scale() });

  function speedColor(v, vMin, vMax) {
    const f = Math.max(0, Math.min(1, (v - vMin) / Math.max(1e-6, vMax - vMin)));
    // Slow = warm orange (#a4450f), fast = deep blue (#0b5394)
    const r = Math.round(164 + (11 - 164) * f);
    const g = Math.round(69 + (83 - 69) * f);
    const b = Math.round(15 + (148 - 15) * f);
    return `rgb(${r},${g},${b})`;
  }

  function drawProfile() {
    const w = profCanvas.getBoundingClientRect().width;
    const h = profCanvas.getBoundingClientRect().height;
    pCtx.clearRect(0, 0, w, h);
    if (!resVar) return;
    const padL = 42, padR = 14, padT = 12, padB = 22;
    const pw = w - padL - padR, ph = h - padT - padB;
    const vMin = resVar.vMin, vMax = resVar.vMax;
    const tTot = resVar.totalTime;

    pCtx.strokeStyle = '#c9c3b5';
    pCtx.lineWidth = 1;
    pCtx.strokeRect(padL, padT, pw, ph);

    pCtx.fillStyle = '#555';
    pCtx.font = '11px sans-serif';
    pCtx.fillText(vMax.toFixed(0) + ' m/s', 2, padT + 10);
    pCtx.fillText(vMin.toFixed(0) + ' m/s', 2, padT + ph);
    pCtx.fillText('0 s', padL, h - 5);
    pCtx.fillText(tTot.toFixed(1) + ' s', padL + pw - 34, h - 5);

    let tOff = 0;
    const allPts = [];
    resVar.legs.forEach((leg) => {
      const pts = VariableSpeedTSP.sampleLegWithSpeed(leg.p0, leg.path, leg.profile, resVar.aMax, resVar.dMax, 14);
      pts.forEach((pt) => allPts.push({ t: tOff + pt.t, v: pt.v }));
      tOff += leg.time;
    });

    const tDen = tTot > 1e-9 ? tTot : 1;
    pCtx.lineWidth = 2.4;
    for (let i = 1; i < allPts.length; i++) {
      const a = allPts[i - 1], b = allPts[i];
      const x1 = padL + (a.t / tDen) * pw;
      const y1 = padT + ph - ((a.v - vMin) / Math.max(1e-6, vMax - vMin)) * ph;
      const x2 = padL + (b.t / tDen) * pw;
      const y2 = padT + ph - ((b.v - vMin) / Math.max(1e-6, vMax - vMin)) * ph;
      pCtx.strokeStyle = speedColor(0.5 * (a.v + b.v), vMin, vMax);
      pCtx.beginPath(); pCtx.moveTo(x1, y1); pCtx.lineTo(x2, y2); pCtx.stroke();
    }
  }

  function render() {
    const w = width();
    ctx.clearRect(0, 0, w, w);

    // Background grid every 100 m
    for (let g = -500; g <= 500; g += 100) {
      const p1 = toScreen({ x: g, y: -HALF }), p2 = toScreen({ x: g, y: HALF });
      ctx.strokeStyle = g === 0 ? '#a8a296' : '#e4dfd4';
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
      const q1 = toScreen({ x: -HALF, y: g }), q2 = toScreen({ x: HALF, y: g });
      ctx.beginPath(); ctx.moveTo(q1.x, q1.y); ctx.lineTo(q2.x, q2.y); ctx.stroke();
    }

    // Optional constant-speed baseline overlay
    const baseChoice = $('baseline').value;
    const baseRes = baseChoice === 'fixed_min' ? resMin : (baseChoice === 'fixed_max' ? resMax : null);
    if (baseRes) {
      ctx.strokeStyle = '#666666';
      ctx.lineWidth = 1.8;
      ctx.setLineDash([6, 5]);
      baseRes.legs.forEach((leg) => {
        const pts = VariableSpeedTSP.sampleLegWithSpeed(leg.p0, leg.path, leg.profile, baseRes.aMax, baseRes.dMax, 16);
        ctx.beginPath();
        pts.forEach((pt, i) => {
          const sp = toScreen(pt);
          if (i) ctx.lineTo(sp.x, sp.y);
          else ctx.moveTo(sp.x, sp.y);
        });
        ctx.stroke();
      });
      ctx.setLineDash([]);
    }

    // Variable-speed tour colored by instantaneous speed
    if (resVar) {
      resVar.legs.forEach((leg) => {
        const pts = VariableSpeedTSP.sampleLegWithSpeed(leg.p0, leg.path, leg.profile, resVar.aMax, resVar.dMax, 18);
        ctx.lineCap = 'round';
        for (let i = 1; i < pts.length; i++) {
          const a = toScreen(pts[i - 1]), b = toScreen(pts[i]);
          ctx.strokeStyle = speedColor(0.5 * (pts[i - 1].v + pts[i].v), resVar.vMin, resVar.vMax);
          ctx.lineWidth = 3.4;
          ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
        }
      });
    }

    // Targets
    targets.forEach((pt, idx) => {
      const sp = toScreen(pt);
      ctx.fillStyle = '#1c1c1c';
      ctx.strokeStyle = '#faf8f2';
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(sp.x, sp.y, 6, 0, TAU); ctx.fill(); ctx.stroke();
      ctx.fillStyle = '#1c1c1c';
      ctx.font = '600 14px serif';
      ctx.fillText(String(idx + 1), sp.x + 8, sp.y - 8);
    });

    drawProfile();
  }

  function syncLabels() {
    const vMin = parseFloat($('vmin').value);
    const vMax = Math.max(vMin + 5, parseFloat($('vmax').value));
    const aMax = parseFloat($('amax').value);
    const phiDeg = parseFloat($('phimax').value);
    $('vmin-val').textContent = vMin.toFixed(0) + ' m/s';
    $('vmax-val').textContent = vMax.toFixed(0) + ' m/s';
    $('amax-val').textContent = aMax.toFixed(1) + ' m/s^2';
    $('phimax-val').textContent = phiDeg.toFixed(0) + ' deg';
    return { vMin, vMax, aMax, phiDeg };
  }

  function solveAndRender() {
    const { vMin, vMax, aMax, phiDeg } = syncLabels();

    const nH = dragIdx !== null ? 4 : 6;
    const nR = dragIdx !== null ? 3 : 4;
    const common = { targets, vMin, vMax, aMax, dMax: 1.5 * aMax, phiMaxDeg: phiDeg, nHeadings: nH, nSpeeds: 3, nRadii: nR };
    resVar = VariableSpeedTSP.solveVsTsp({ ...common, mode: 'variable' });
    resMin = VariableSpeedTSP.solveVsTsp({ ...common, mode: 'fixed_min' });
    resMax = VariableSpeedTSP.solveVsTsp({ ...common, mode: 'fixed_max' });

    if (resVar) {
      $('var-out').textContent = `${resVar.totalTime.toFixed(2)} s (${resVar.totalLength.toFixed(0)} m)`;
      $('min-out').textContent = `${resMin.totalTime.toFixed(2)} s (${resMin.totalLength.toFixed(0)} m)`;
      $('max-out').textContent = `${resMax.totalTime.toFixed(2)} s (${resMax.totalLength.toFixed(0)} m)`;
      const bestFixed = Math.min(resMin.totalTime, resMax.totalTime);
      const gain = bestFixed > 0 ? 100 * (bestFixed - resVar.totalTime) / bestFixed : 0;
      $('gain-out').textContent = `${gain >= 0 ? gain.toFixed(1) + '% faster' : (-gain).toFixed(1) + '% slower'} than best fixed speed`;
      $('radii-out').textContent = `${resVar.rMin.toFixed(1)} m to ${resVar.rMax.toFixed(1)} m`;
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
    const idx = targets.findIndex((t) => Math.hypot(t.x - q.x, t.y - q.y) * scale() < 18);
    if (idx >= 0) { dragIdx = idx; e.preventDefault(); }
  }
  function onMove(e) {
    if (dragIdx === null) return;
    e.preventDefault();
    const q = pointerWorld(e);
    const clamp = (v) => Math.max(-HALF * 0.9, Math.min(HALF * 0.9, v));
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

  $('vmin').addEventListener('input', syncLabels);
  $('vmax').addEventListener('input', syncLabels);
  $('amax').addEventListener('input', syncLabels);
  $('phimax').addEventListener('input', syncLabels);
  $('vmin').addEventListener('change', solveAndRender);
  $('vmax').addEventListener('change', solveAndRender);
  $('amax').addEventListener('change', solveAndRender);
  $('phimax').addEventListener('change', solveAndRender);
  $('baseline').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    targets = INIT_TARGETS();
    $('vmin').value = '30';
    $('vmax').value = '67';
    $('amax').value = '2';
    $('phimax').value = '60';
    $('baseline').value = 'fixed_max';
    solveAndRender();
  });

  resize();
  solveAndRender();
})();
