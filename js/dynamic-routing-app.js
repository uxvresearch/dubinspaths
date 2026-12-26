// Interactive visualizer for dynamic routing of a Dubins vehicle
// (Savla, Frazzoli, and Bullo, IEEE TAC 2008, doi:10.1109/TAC.2008.925814).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const W = 10.0, H = 8.0, HORIZON = 80.0;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');

  let sim = null;
  let curT = 30.0;
  let playing = false;
  let rafId = null;
  let lastTs = 0;

  const width = () => canvas.getBoundingClientRect().width;
  const pad = 28;
  const scale = () => Math.min((width() - 2 * pad) / W, (width() - 2 * pad) / H);
  const origin = () => ({
    x: (width() - W * scale()) * 0.5,
    y: (width() + H * scale()) * 0.5,
  });
  const toScreen = (p) => {
    const o = origin(), s = scale();
    return { x: o.x + p.x * s, y: o.y - p.y * s };
  };

  function drawBeadCell(x0, y0, cw, rh) {
    const cx = x0 + cw * 0.5, cy = y0 + rh * 0.5;
    const pL = toScreen({ x: x0, y: cy });
    const pR = toScreen({ x: x0 + cw, y: cy });
    const pT = toScreen({ x: cx, y: y0 + rh });
    const pB = toScreen({ x: cx, y: y0 });
    ctx.beginPath();
    ctx.moveTo(pL.x, pL.y);
    ctx.quadraticCurveTo(pT.x, pT.y, pR.x, pR.y);
    ctx.quadraticCurveTo(pB.x, pB.y, pL.x, pL.y);
    ctx.closePath();
    ctx.fillStyle = 'rgba(11, 83, 148, 0.05)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(11, 83, 148, 0.25)';
    ctx.lineWidth = 1;
    ctx.stroke();
  }

  function render() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    if (!sim) return;

    // Region boundary [0, W] x [0, H]
    const bTL = toScreen({ x: 0, y: H }), bBR = toScreen({ x: W, y: 0 });
    ctx.fillStyle = '#faf8f2';
    ctx.fillRect(bTL.x, bTL.y, bBR.x - bTL.x, bBR.y - bTL.y);
    ctx.strokeStyle = '#888276';
    ctx.lineWidth = 1.6;
    ctx.strokeRect(bTL.x, bTL.y, bBR.x - bTL.x, bBR.y - bTL.y);

    // Bead tiling grid (shown when BTA or toggled)
    if ($('show-beads').checked) {
      const bt = sim.bead;
      for (let r = 0; r < bt.nRows; r++) {
        for (let c = 0; c < bt.nCols; c++) {
          drawBeadCell(c * bt.colW, r * bt.rowH, bt.colW, bt.rowH);
        }
      }
    }

    // Draw Dubins vehicle path up to curT (recent trail solid, older trail faint)
    let vehiclePose = { x: 0.5 * sim.bead.colW, y: 0.5 * sim.bead.rowH, th: 0 };
    for (let i = 0; i < sim.segments.length; i++) {
      const seg = sim.segments[i];
      if (seg.t0 > curT) break;
      const isRecent = curT - seg.t1 < 18.0;
      const pts = DynamicRouting.sampleDubins(seg.p0, seg.path, 0.14);
      const frac = seg.t1 > seg.t0 ? Math.min(1, Math.max(0, (curT - seg.t0) / (seg.t1 - seg.t0))) : 1;
      const maxIdx = Math.max(1, Math.floor(frac * (pts.length - 1)));
      ctx.strokeStyle = isRecent ? '#a4450f' : 'rgba(164, 69, 15, 0.22)';
      ctx.lineWidth = isRecent ? 2.4 : 1.2;
      ctx.beginPath();
      for (let k = 0; k <= maxIdx; k++) {
        const sp = toScreen(pts[k]);
        if (k) ctx.lineTo(sp.x, sp.y);
        else ctx.moveTo(sp.x, sp.y);
      }
      ctx.stroke();
      if (seg.t1 >= curT) {
        vehiclePose = DynamicRouting.poseAtDistance(seg.p0, seg.path, curT - seg.t0);
        break;
      } else {
        vehiclePose = pts[pts.length - 1];
      }
    }

    // Build served map up to curT
    const servedMap = new Map();
    let servedCount = 0, waitSum = 0;
    for (let i = 0; i < sim.served.length; i++) {
      const s = sim.served[i];
      if (s.tSrv <= curT) {
        servedMap.set(s.id, s);
        servedCount++;
        waitSum += s.wait;
      }
    }

    // Draw targets arrived by curT
    let activeQueue = 0;
    for (let i = 0; i < sim.arrivals.length; i++) {
      const a = sim.arrivals[i];
      if (a.tArr > curT) break;
      const sp = toScreen(a);
      if (servedMap.has(a.id)) {
        ctx.fillStyle = 'rgba(46, 107, 48, 0.35)';
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, 3.8, 0, TAU);
        ctx.fill();
      } else {
        activeQueue++;
        ctx.fillStyle = '#0b5394';
        ctx.strokeStyle = '#faf8f2';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, 5.5, 0, TAU);
        ctx.fill();
        ctx.stroke();
      }
    }

    // Draw vehicle triangle at vehiclePose
    const vp = toScreen(vehiclePose);
    ctx.save();
    ctx.translate(vp.x, vp.y);
    ctx.rotate(-vehiclePose.th);
    ctx.fillStyle = '#a4450f';
    ctx.strokeStyle = '#1c1c1c';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(11, 0);
    ctx.lineTo(-7, -6);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-7, 6);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    // Update readouts
    $('time-val').textContent = curT.toFixed(1) + ' s';
    $('served-out').textContent = `${servedCount} served, ${activeQueue} waiting`;
    const avgW = servedCount > 0 ? waitSum / servedCount : 0;
    $('wait-out').textContent = servedCount > 0 ? avgW.toFixed(2) + ' s' : '\u2013';
    $('total-wait-out').textContent = sim.meanWait.toFixed(2) + ' s (' + sim.served.length + ' / ' + sim.arrivals.length + ')';
    $('bead-out').textContent = '\\(\\ell = ' + sim.bead.ell.toFixed(2) + ',\\; w = ' + sim.bead.w.toFixed(2) + '\\) (\\(' + sim.bead.nCols + ' \\times ' + sim.bead.nRows + '\\))';
    $('lb-out').textContent = sim.bead.lowerBound.toFixed(2) + ' s';
  }

  function runSim() {
    const policy = $('policy').value;
    const rho = parseFloat($('rho').value);
    const lam = parseFloat($('lambda').value);
    const seed = parseInt($('seed').value, 10);
    $('rho-val').textContent = rho.toFixed(2);
    $('lambda-val').textContent = lam.toFixed(2);
    sim = DynamicRouting.simulate({ W, H, rho, lam, horizon: HORIZON, policy, seed });
    render();
  }

  function stopAnim() {
    playing = false;
    if (rafId !== null) { cancelAnimationFrame(rafId); rafId = null; }
    $('play-btn').textContent = 'Animate';
  }

  function tick(ts) {
    if (!playing) return;
    const dt = lastTs ? Math.min(0.05, (ts - lastTs) / 1000) : 0;
    lastTs = ts;
    curT += dt * 4.0;
    if (curT >= HORIZON) {
      curT = HORIZON;
      $('time-slider').value = curT.toFixed(1);
      render();
      stopAnim();
      return;
    }
    $('time-slider').value = curT.toFixed(1);
    render();
    rafId = requestAnimationFrame(tick);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  window.addEventListener('resize', resize);
  $('policy').addEventListener('change', runSim);
  $('rho').addEventListener('input', runSim);
  $('lambda').addEventListener('input', runSim);
  $('seed').addEventListener('change', runSim);
  $('show-beads').addEventListener('change', render);
  $('time-slider').addEventListener('input', () => {
    stopAnim();
    curT = parseFloat($('time-slider').value);
    render();
  });
  $('play-btn').addEventListener('click', () => {
    if (playing) { stopAnim(); return; }
    if (curT >= HORIZON - 0.1) curT = 0;
    playing = true;
    lastTs = 0;
    $('play-btn').textContent = 'Pause';
    rafId = requestAnimationFrame(tick);
  });
  $('reset-btn').addEventListener('click', () => {
    stopAnim();
    $('policy').value = 'bta';
    $('rho').value = '1.0';
    $('lambda').value = '0.35';
    $('seed').value = '42';
    curT = 30.0;
    $('time-slider').value = '30';
    runSim();
  });

  resize();
  runSim();
})();
