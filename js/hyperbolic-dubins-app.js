// Interactive Poincare disk visualizer for Dubins paths on the hyperbolic plane
// (Sigalotti and Chitour, SIAM J. Control Optim., 2006, doi:10.1137/040619739;
// Mittenhuber, 1998; Monroy-Perez, 1998).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const MAX_DISK_R = 0.92;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');

  const COLORS = {
    LGL: '#a4450f',
    RGR: '#0b5394',
    LGR: '#2e6b30',
    RGL: '#6a3d9a',
    LRL: '#b8860b',
    RLR: '#c2185b',
  };

  const rad = (deg) => (deg * Math.PI) / 180;

  const PRESETS = {
    'circles-cgc': {
      eps: 1.60,
      start: { x: -0.38, y: -0.18, th: rad(25) },
      goal: { x: 0.42, y: 0.22, th: rad(-50) },
    },
    'circles-ccc': {
      eps: 2.00,
      start: { x: -0.10, y: 0.00, th: rad(0) },
      goal: { x: 0.10, y: 0.04, th: rad(170) },
    },
    'horo-reach': {
      eps: 1.00,
      start: { x: -0.48, y: 0.00, th: rad(0) },
      goal: { x: 0.38, y: 0.22, th: rad(25) },
    },
    'horo-unreach-head': {
      eps: 1.00,
      start: { x: -0.25, y: 0.00, th: rad(0) },
      goal: { x: 0.32, y: 0.08, th: rad(160) },
    },
    'hyper-reach': {
      eps: 0.60,
      start: { x: -0.52, y: 0.00, th: rad(0) },
      goal: { x: 0.42, y: 0.10, th: rad(12) },
    },
    'hyper-unreach-pos': {
      eps: 0.60,
      start: { x: -0.25, y: 0.00, th: rad(0) },
      goal: { x: -0.08, y: 0.55, th: rad(55) },
    },
  };

  let eps = PRESETS['circles-cgc'].eps;
  let start = { ...PRESETS['circles-cgc'].start };
  let goal = { ...PRESETS['circles-cgc'].goal };
  let size = 0;
  let selectedWord = null; // null tracks shortest candidate
  let drag = null;
  let travel = null;
  let playing = null;
  let sols = [];

  const diskR = () => 0.45 * size;
  const cx = () => 0.5 * size;
  const cy = () => 0.5 * size;
  const toScreen = (p) => ({ x: cx() + diskR() * p.x, y: cy() - diskR() * p.y });
  const toDisk = (sx, sy) => ({ x: (sx - cx()) / diskR(), y: (cy() - sy) / diskR() });
  const handleDist = () => 0.14;
  const handleOf = (pose) => ({
    x: pose.x + handleDist() * Math.cos(pose.th),
    y: pose.y + handleDist() * Math.sin(pose.th),
  });

  function stopAnim() {
    if (playing) cancelAnimationFrame(playing);
    playing = null;
    travel = null;
    $('play-btn').textContent = 'Animate';
  }

  function drawPolyline(pts, color, lw, dash, alpha) {
    if (pts.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.globalAlpha = alpha !== undefined ? alpha : 1;
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const q = toScreen(pts[i]);
      if (i) ctx.lineTo(q.x, q.y);
      else ctx.moveTo(q.x, q.y);
    }
    ctx.stroke();
    ctx.restore();
  }

  function drawDiskBackground() {
    ctx.clearRect(0, 0, size, size);
    const R = diskR();
    const x0 = cx();
    const y0 = cy();

    // Disk fill
    ctx.save();
    ctx.beginPath();
    ctx.arc(x0, y0, R, 0, TAU);
    ctx.fillStyle = '#faf8f2';
    ctx.fill();
    ctx.clip();

    // Subtle hyperbolic coordinate grid: concentric hyperbolic circles d = 1, 2, 3
    ctx.strokeStyle = '#e3ded2';
    ctx.lineWidth = 1;
    for (const d of [1, 2, 3]) {
      const rd = Math.tanh(0.5 * d) * R;
      ctx.beginPath();
      ctx.arc(x0, y0, rd, 0, TAU);
      ctx.stroke();
    }
    // Radial geodesics every 30 degrees
    for (let deg = 0; deg < 180; deg += 30) {
      const a = rad(deg);
      ctx.beginPath();
      ctx.moveTo(x0 - R * Math.cos(a), y0 + R * Math.sin(a));
      ctx.lineTo(x0 + R * Math.cos(a), y0 - R * Math.sin(a));
      ctx.stroke();
    }
    ctx.restore();

    // Ideal boundary circle
    ctx.strokeStyle = '#6b6b6b';
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.arc(x0, y0, R, 0, TAU);
    ctx.stroke();
  }

  function drawPose(pose, color, label) {
    const p = toScreen(pose);
    const h = toScreen(handleOf(pose));
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(h.x, h.y);
    ctx.stroke();

    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(p.x, p.y, 6, 0, TAU);
    ctx.fill();

    ctx.beginPath();
    ctx.arc(h.x, h.y, 4, 0, TAU);
    ctx.fill();

    ctx.font = '600 14px serif';
    const lx = p.x - 16 * Math.cos(pose.th);
    const ly = p.y + 16 * Math.sin(pose.th);
    ctx.save();
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.strokeStyle = '#faf8f2';
    ctx.lineWidth = 4;
    ctx.lineJoin = 'round';
    ctx.strokeText(label, lx, ly);
    ctx.fillStyle = color;
    ctx.fillText(label, lx, ly);
    ctx.restore();
  }

  function regimeText(e) {
    if (e > 1 + 1e-9) return 'hyperbolic circles (controllable)';
    if (Math.abs(e - 1) <= 1e-9) return 'horocycles (not controllable)';
    return 'hypercycles (not controllable)';
  }

  function render() {
    const HD = HyperbolicDubins;
    const F0 = HD.diskToFrame(start.x, start.y, start.th);
    const F1 = HD.diskToFrame(goal.x, goal.y, goal.th);
    sols = HD.candidates(F0, F1, eps);
    const chosen = sols.find((s) => s.word === selectedWord) || sols[0] || null;
    const showAll = $('show-all').checked;
    const showCurves = $('show-curves').checked;

    drawDiskBackground();

    // Clip interior overlays to the Poincare disk
    ctx.save();
    ctx.beginPath();
    ctx.arc(cx(), cy(), diskR() - 0.5, 0, TAU);
    ctx.clip();

    if (showCurves) {
      if (eps > 1 + 1e-9) {
        drawPolyline(HD.turningCurve(F0, eps, 90), '#2b5d8a', 1.4, [5, 5], 0.55);
        drawPolyline(HD.turningCurve(F0, -eps, 90), '#2b5d8a', 1.4, [5, 5], 0.55);
      } else {
        const wedge = HD.spatialWedge(F0, eps, 72);
        // Shade spatial reachable wedge
        ctx.fillStyle = 'rgba(43, 93, 138, 0.11)';
        ctx.beginPath();
        wedge.polygon.forEach((pt, idx) => {
          const q = toScreen(pt);
          if (idx) ctx.lineTo(q.x, q.y);
          else ctx.moveTo(q.x, q.y);
        });
        ctx.closePath();
        ctx.fill();
        drawPolyline(wedge.arcL, '#2b5d8a', 1.8, [6, 5], 0.85);
        drawPolyline(wedge.arcR, '#2b5d8a', 1.8, [6, 5], 0.85);

        // If goal point is inside the spatial wedge, draw the reachable heading fan at goal
        if (!drag) {
          const cone = HD.reachableHeadingInterval(F0, goal.x, goal.y, eps);
          if (cone) {
            const gp = toScreen(goal);
            const fanR = handleDist() * diskR() * 1.15;
            ctx.fillStyle = 'rgba(46, 107, 48, 0.18)';
            ctx.strokeStyle = 'rgba(46, 107, 48, 0.55)';
            ctx.lineWidth = 1.2;
            ctx.beginPath();
            ctx.moveTo(gp.x, gp.y);
            // Canvas y-axis points down, so canvas angle is -theta.
            ctx.arc(gp.x, gp.y, fanR, -cone.hi, -cone.lo);
            ctx.closePath();
            ctx.fill();
            ctx.stroke();
          }
        }
      }
    }

    if (showAll) {
      sols.forEach((s) => {
        if (s !== chosen) {
          drawPolyline(HD.sample(F0, s.word, s.lengths, eps, 0.03), COLORS[s.word], 1.6, null, 0.55);
        }
      });
    }

    if (chosen) {
      drawPolyline(HD.sample(F0, chosen.word, chosen.lengths, eps, 0.025), COLORS[chosen.word], 3.8);
      // Open circles at switching points
      let acc = 0;
      for (let i = 0; i < chosen.lengths.length - 1; i++) {
        acc += chosen.lengths[i];
        const sw = HD.frameToDisk(HD.along(F0, chosen.word, chosen.lengths, eps, acc));
        const sp = toScreen(sw);
        ctx.fillStyle = '#faf8f2';
        ctx.strokeStyle = '#1c1c1c';
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, 4.2, 0, TAU);
        ctx.fill();
        ctx.stroke();
      }
    }

    // Animated vehicle
    if (chosen && travel !== null) {
      const Fv = HD.along(F0, chosen.word, chosen.lengths, eps, travel * chosen.cost);
      const pv = HD.frameToDisk(Fv);
      const sv = toScreen(pv);
      const hv = toScreen({ x: pv.x + 0.08 * Math.cos(pv.th), y: pv.y + 0.08 * Math.sin(pv.th) });
      ctx.strokeStyle = '#d32f2f';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(sv.x, sv.y);
      ctx.lineTo(hv.x, hv.y);
      ctx.stroke();
      ctx.fillStyle = '#d32f2f';
      ctx.beginPath();
      ctx.arc(sv.x, sv.y, 6, 0, TAU);
      ctx.fill();
    }

    ctx.restore();

    drawPose(start, '#0b5394', 'start');
    drawPose(goal, '#741b47', 'goal');

    // Update readouts & candidate list
    $('eps-val').textContent = eps.toFixed(2);
    $('regime-out').textContent = regimeText(eps);
    const dGeo = HD.hyperbolicDistance(F0, F1);
    $('dist-out').textContent = dGeo.toFixed(4);
    if (eps > 1 + 1e-9) {
      const rHyp = 0.5 * Math.log((eps + 1) / (eps - 1));
      $('rad-out').textContent = rHyp.toFixed(4);
    } else {
      $('rad-out').textContent = '\u2013 (curves do not close)';
    }

    if (chosen) {
      $('word-out').textContent = chosen.word;
      $('len-out').textContent = chosen.cost.toFixed(4);
      $('seg-out').textContent = chosen.lengths
        .map((v, i) => `${chosen.word[i]} ${v.toFixed(3)}`)
        .join(', ');
    } else {
      const spatialOk = HD.inSpatialReachable(F0, F1, eps);
      $('word-out').textContent = spatialOk
        ? 'unreachable heading'
        : 'unreachable position';
      $('len-out').textContent = '\u2013';
      $('seg-out').textContent = 'no admissible path for this curvature bound';
    }

    const list = $('cand-list');
    list.textContent = '';
    if (!sols.length) {
      const msg = document.createElement('div');
      msg.className = 'hint';
      msg.textContent = 'No candidate path reaches this goal pose.';
      list.append(msg);
    } else {
      sols.forEach((s, idx) => {
        const lab = document.createElement('label');
        const box = document.createElement('input');
        const txt = document.createElement('span');
        box.type = 'radio';
        box.name = 'cand';
        box.checked = s === chosen;
        box.addEventListener('change', () => {
          selectedWord = idx === 0 ? null : s.word;
          stopAnim();
          render();
        });
        txt.textContent = ' ' + s.word + ': ' + s.cost.toFixed(3) + (idx === 0 ? ' (shortest)' : '');
        txt.style.color = COLORS[s.word];
        txt.style.fontWeight = s === chosen ? '600' : '400';
        lab.style.display = 'block';
        lab.append(box, txt);
        list.append(lab);
      });
    }
  }

  function play() {
    if (playing) {
      stopAnim();
      render();
      return;
    }
    if (!sols.length) return;
    let last = null;
    travel = 0;
    $('play-btn').textContent = 'Stop';
    const tick = (t) => {
      const chosen = sols.find((s) => s.word === selectedWord) || sols[0];
      const totalLen = chosen ? chosen.cost : 1;
      if (last !== null && totalLen > 1e-6) {
        travel = Math.min(1, travel + (0.8 * (t - last)) / 1000 / totalLen);
      }
      last = t;
      render();
      if (travel < 1) playing = requestAnimationFrame(tick);
      else {
        playing = null;
        $('play-btn').textContent = 'Animate';
      }
    };
    playing = requestAnimationFrame(tick);
  }

  function loadPreset(key) {
    const p = PRESETS[key];
    eps = p.eps;
    start = { ...p.start };
    goal = { ...p.goal };
    selectedWord = null;
    $('eps-slider').value = eps.toFixed(2);
    stopAnim();
    render();
  }

  function resize() {
    size = canvas.getBoundingClientRect().width;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = canvas.height = size * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function pointerDisk(e) {
    const rect = canvas.getBoundingClientRect();
    const pt = e.touches ? e.touches[0] : e;
    return toDisk(pt.clientX - rect.left, pt.clientY - rect.top);
  }

  function near(a, b, px) {
    return Math.hypot(a.x - b.x, a.y - b.y) * diskR() < px;
  }

  function clampDisk(p) {
    const r = Math.hypot(p.x, p.y);
    if (r <= MAX_DISK_R) return p;
    return { x: (p.x * MAX_DISK_R) / r, y: (p.y * MAX_DISK_R) / r };
  }

  function onDown(e) {
    const q = pointerDisk(e);
    if (near(q, handleOf(start), 16)) drag = 'start-th';
    else if (near(q, start, 18)) drag = 'start-pos';
    else if (near(q, handleOf(goal), 16)) drag = 'goal-th';
    else if (near(q, goal, 18)) drag = 'goal-pos';
    if (drag) {
      stopAnim();
      e.preventDefault();
    }
  }

  function onMove(e) {
    if (!drag) return;
    e.preventDefault();
    const q = pointerDisk(e);
    if (drag === 'start-pos') {
      const c = clampDisk(q);
      start.x = c.x;
      start.y = c.y;
    } else if (drag === 'start-th') {
      start.th = Math.atan2(q.y - start.y, q.x - start.x);
    } else if (drag === 'goal-pos') {
      const c = clampDisk(q);
      goal.x = c.x;
      goal.y = c.y;
    } else if (drag === 'goal-th') {
      goal.th = Math.atan2(q.y - goal.y, q.x - goal.x);
    }
    render();
  }

  function onUp() {
    if (!drag) return;
    drag = null;
    render();
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  $('preset').addEventListener('change', () => loadPreset($('preset').value));
  $('eps-slider').addEventListener('input', () => {
    eps = parseFloat($('eps-slider').value);
    stopAnim();
    render();
  });
  $('show-all').addEventListener('change', render);
  $('show-curves').addEventListener('change', render);
  $('play-btn').addEventListener('click', play);
  $('reset-btn').addEventListener('click', () => loadPreset($('preset').value));

  resize();
  loadPreset($('preset').value);
})();
