// Interactive 3D visualizer for shortest 3D paths with a prescribed curvature
// bound (Sussmann, IEEE CDC 1995): rotatable 3D view plus curvature and
// torsion profile panels.

(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('canvas');
  const profile = $('profile');
  const DEG = Math.PI / 180;
  const VIEWS = { oblique: [-52, 24], side: [-90, 0], top: [-90, 90] };

  const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const val = id => parseFloat($(id).value);
  const unit = v => {
    const n = Math.hypot(v[0], v[1], v[2]);
    return n > 0 ? v.map(a => a / n) : [0, 0, 1];
  };

  function makePresets() {
    const p07 = Curvature3D.sussmannCounterexample(0.7, 1.0);
    const p10 = Curvature3D.sussmannCounterexample(1.0, 1.0);
    const ct = Curvature3D.constantTorsionPose(0.6, 2.0, 1.0, 0.4);
    const wy = 0.15;
    return {
      'prop21-07': {
        goal: p07.goal,
        dir: p07.dir,
        r: 1.0,
        note: 'Sussmann Prop. 2.1 helix endpoints at \\(t = 0.7\\): the nonplanarity exceeds \\(t^3 / 8\\), so no CSC path of length \\(\\le 0.7\\) exists. The varying-torsion helicoidal arc is shorter than the constant-torsion helix (\\(0.700\\)).',
      },
      'prop21-10': {
        goal: p10.goal,
        dir: p10.dir,
        r: 1.0,
        note: 'Sussmann Prop. 2.1 helix endpoints at \\(t = 1.0\\): the helicoidal minimizer is shorter than both the constant-torsion helix (\\(1.000\\)) and every 3D CSC path.',
      },
      'const-torsion': {
        goal: ct.goal,
        dir: ct.dir,
        r: 1.0,
        note: 'Constant-torsion helix with \\(|\\tau| = 0.6 \\le 1/r\\) (Sussmann Remark 3.1): a local strict minimizer with constant torsion and \\(\\zeta > 0\\).',
      },
      'near-ccc': {
        goal: [0.5, 0.0, 0.5],
        dir: [0.0, wy, -Math.sqrt(1 - wy * wy)],
        r: 1.0,
        note: 'Nonplanar perturbation of a close planar U-turn: a smooth helicoidal arc with two sharp torsion peaks replaces the planar CCC path and is shorter than the 3D CSC path.',
      },
      'planar-ccc': {
        goal: [0.5, 0.0, 0.5],
        dir: [0.0, 0.0, -1.0],
        r: 1.0,
        note: 'Planar close U-turn (\\(N(P) = 0\\)): a planar CCC path with middle arc in \\([\\pi, 2\\pi)\\) is shorter than every 3D CSC path.',
      },
      'long-csc': {
        goal: [2.64101, -1.78042, -0.371051],
        dir: unit([-0.323321, 0.729589, 0.602631]),
        r: 1.0,
        note: 'Long-range 3D pose (also shown on the 3D CSC page): a 3D CSC path is the shortest candidate found.',
      },
    };
  }

  const PRESETS = makePresets();
  let az = -52, el = 24, zoom = 1.0;
  let goal = [0, 0, 1], dir = [0, 0, 1], radius = 1.0;
  let result = null, drag = null, pending = false, presetNote = '';

  function labelPath(p, idx) {
    const tag = p.type === 'H'
      ? 'H (helicoidal)'
      : p.type === 'CCC'
        ? 'CCC (' + p.word + ', planar)'
        : 'CSC (3D)';
    return (idx === 0 ? 'shortest: ' : (idx + 1) + ': ') + tag + ', L = ' + p.length.toFixed(4);
  }

  function solve(fast) {
    radius = val('rho');
    for (const id of ['gx', 'gy', 'gz', 'rho']) $(id + '-val').textContent = val(id).toFixed(2);
    for (const id of ['gaz', 'gel']) $(id + '-val').textContent = val(id).toFixed(1);

    result = Curvature3D.solve(goal, dir, radius, !!fast);
    for (const p of result.paths) p.points = Curvature3D.sample(p, radius, 220);

    const sel = $('solution');
    sel.innerHTML = '';
    result.paths.forEach((p, i) => sel.add(new Option(labelPath(p, i), i)));
    if (result.paths.length) sel.value = 0;

    const best = result.shortest;
    $('best-out').textContent = best
      ? best.type + ', \\(L = ' + best.length.toFixed(4) + '\\)'
      : 'none';
    const parts = [];
    if (result.bestH) parts.push('H: ' + result.bestH.length.toFixed(4));
    if (result.bestCSC) parts.push('CSC: ' + result.bestCSC.length.toFixed(4));
    if (result.bestCCC) parts.push('CCC: ' + result.bestCCC.length.toFixed(4));
    $('families-out').textContent = parts.length ? parts.join(' | ') : 'none';

    const N = result.nonplanarity;
    let npText = '\\(N(P) = ' + N.toFixed(5) + '\\)';
    if (result.bestH) {
      const bound = Math.pow(result.bestH.length, 3) / (8 * radius * radius);
      npText += ' (CSC bound at \\(L_H\\): \\(' + bound.toFixed(5) + '\\)';
      npText += N > bound ? ', exceeds CSC bound)' : ')';
    }
    $('nonplan-out').textContent = npText;
    $('message').textContent = presetNote;
    show();
  }

  function show() {
    if (!result || !result.paths.length) {
      $('readout').textContent = 'No feasible path found.';
      draw();
      return;
    }
    const p = result.paths[+$('solution').value] || result.paths[0];
    const lines = [];
    if (p.type === 'H') {
      const taus = p.points.map(q => q.tau);
      const tMin = Math.min(...taus), tMax = Math.max(...taus);
      lines.push('type: helicoidal arc \\(H\\), curvature \\(\\kappa = ' + (1 / radius).toFixed(3) + '\\)');
      lines.push('length: \\(L = ' + p.length.toFixed(4) + '\\)');
      lines.push('torsion range: \\(\\tau \\in [' + tMin.toFixed(3) + ',\\, ' + tMax.toFixed(3) + ']\\)');
      lines.push('invariants: \\(C = ' + p.C.toFixed(4) + '\\), \\(\\nu = ' + p.nu.toFixed(4) + '\\), \\(\\zeta = ' + p.zeta.toFixed(3) + '\\)');
      const [mant, exp] = p.error.toExponential(1).split('e');
      lines.push('endpoint residual: \\(' + mant + ' \\times 10^{' + parseInt(exp, 10) + '}\\)');
    } else if (p.type === 'CCC') {
      const deg = a => (a / DEG).toFixed(1) + '^\\circ';
      lines.push('type: planar \\(\\mathrm{' + p.word + '}\\), curvature \\(\\kappa = ' + (1 / radius).toFixed(3) + '\\)');
      lines.push('arc angles: \\(' + deg(p.angles[0]) + ',\\, ' + deg(p.angles[1]) + ',\\, ' + deg(p.angles[2]) + '\\)');
      lines.push('plane azimuth: \\(' + deg(p.phi) + '\\), torsion \\(\\tau = 0\\)');
      lines.push('length: \\(L = ' + p.length.toFixed(4) + '\\)');
    } else {
      const deg = a => (a / DEG).toFixed(1) + '^\\circ';
      lines.push('type: 3D \\(\\mathrm{CSC}\\)');
      lines.push('first arc: \\(\\psi_1 = ' + deg(p.psi1) + '\\), \\(\\phi_1 = ' + deg(p.phi1) + '\\)');
      lines.push('straight segment: \\(d = ' + p.d.toFixed(4) + '\\)');
      lines.push('second arc: \\(\\psi_2 = ' + deg(p.psi2) + '\\), \\(\\phi_2 = ' + deg(p.phi2) + '\\)');
      lines.push('length: \\(L = ' + p.length.toFixed(4) + '\\)');
    }
    $('readout').textContent = lines.join('\n');
    draw();
  }

  function setupCanvas(elCanvas, aspect, minH) {
    const rect = elCanvas.getBoundingClientRect();
    const w = rect.width || 500;
    const h = aspect ? Math.max(minH || 0, Math.round(w * aspect)) : (rect.height || 400);
    if (aspect) {
      elCanvas.style.aspectRatio = 'auto';
      elCanvas.style.height = h + 'px';
    }
    const dpr = window.devicePixelRatio || 1;
    elCanvas.width = Math.round(w * dpr);
    elCanvas.height = Math.round(h * dpr);
    const ctx = elCanvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return { ctx, w, h };
  }

  function strokePolyline(ctx, pts, color, width, dash) {
    if (!pts.length) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function draw3D(chosen) {
    const { ctx, w, h } = setupCanvas(canvas, 0.78);
    ctx.font = '14px sans-serif';
    if (!result || !chosen) return;

    const showCompare = $('show-compare').checked;
    // Highlight primary comparison path (shortest from a different family)
    let comparePath = null;
    if (showCompare) {
      if (chosen.type === 'H') comparePath = result.bestCSC || result.bestCCC;
      else if (chosen.type === 'CSC') comparePath = result.bestH || result.bestCCC;
      else comparePath = result.bestCSC || result.bestH;
    }

    const fitPaths = [chosen];
    if (comparePath && comparePath !== chosen) fitPaths.push(comparePath);
    const pts = fitPaths.flatMap(p => p.points.map(q => q.x)).concat([[0, 0, 0], goal]);
    const lo = [0, 1, 2].map(i => Math.min(...pts.map(p => p[i])));
    const hi = [0, 1, 2].map(i => Math.max(...pts.map(p => p[i])));
    const mid = lo.map((v, i) => 0.5 * (v + hi[i]));
    const span = Math.max(0.5, 0.5 * Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]));
    const k = zoom * 0.44 * Math.min(w, h) / span;
    const ca = Math.cos(az * DEG), sa = Math.sin(az * DEG);
    const ce = Math.cos(el * DEG), se = Math.sin(el * DEG);
    const project = p => {
      const x = p[0] - mid[0], y = p[1] - mid[1], z = p[2] - mid[2];
      return [
        w / 2 + k * (-sa * x + ca * y),
        h / 2 - k * (-se * (ca * x + sa * y) + ce * z),
      ];
    };

    // Floor grid
    const floor = lo[2] - 0.15 * span;
    const rawStep = Math.max(hi[0] - lo[0], hi[1] - lo[1], 0.5) / 5;
    const mag = Math.pow(10, Math.floor(Math.log10(rawStep)));
    const step = mag * (rawStep / mag < 2 ? 1 : rawStep / mag < 5 ? 2 : 5);
    const x0 = Math.floor(lo[0] / step) * step, x1 = Math.ceil(hi[0] / step) * step;
    const y0 = Math.floor(lo[1] / step) * step, y1 = Math.ceil(hi[1] / step) * step;
    for (let x = x0; x <= x1 + 1e-9; x += step) {
      strokePolyline(ctx, [project([x, y0, floor]), project([x, y1, floor])], '#e4e0d6', 1);
    }
    for (let y = y0; y <= y1 + 1e-9; y += step) {
      strokePolyline(ctx, [project([x0, y, floor]), project([x1, y, floor])], '#e4e0d6', 1);
    }
    ['x', 'y', 'z'].forEach((name, i) => {
      const end = [x0, y0, floor];
      end[i] += 1.5 * step;
      const q = project(end);
      strokePolyline(ctx, [project([x0, y0, floor]), q], css('--ink-faint'), 1.3);
      ctx.fillStyle = css('--ink-faint');
      ctx.fillText(name, q[0] + 4, q[1] - 3);
    });
    ctx.fillStyle = css('--ink-faint');
    ctx.fillText('grid spacing: ' + +step.toPrecision(2), 8, h - 8);

    // Other candidates in faint gray
    if (showCompare) {
      for (const p of result.paths) {
        if (p === chosen || p === comparePath) continue;
        strokePolyline(ctx, p.points.map(q => project(q.x)), '#c9c4b8', 1.1);
      }
      if (comparePath && comparePath !== chosen) {
        strokePolyline(ctx, comparePath.points.map(q => project(q.x)), css('--accent2'), 2.2, [7, 5]);
      }
    }

    // Ground projection and drop lines for chosen path
    strokePolyline(ctx, chosen.points.map(q => project([q.x[0], q.x[1], floor])), '#9a9a9a', 1, [4, 3]);
    const stride = Math.max(1, Math.floor(chosen.points.length / 18));
    for (let i = 0; i < chosen.points.length; i += stride) {
      const p = chosen.points[i].x;
      strokePolyline(ctx, [project(p), project([p[0], p[1], floor])], '#dedad0', 1);
    }
    strokePolyline(ctx, chosen.points.map(q => project(q.x)), css('--accent'), 3.2);

    // Start and goal pose arrows
    const arrowLen = 32 / k;
    for (const [x, v, color, label] of [
      [[0, 0, 0], [0, 0, 1], css('--accent2'), 'start'],
      [goal, dir, css('--ok'), 'goal'],
    ]) {
      const a = project(x);
      const b = project([x[0] + arrowLen * v[0], x[1] + arrowLen * v[1], x[2] + arrowLen * v[2]]);
      strokePolyline(ctx, [a, b], color, 2.5);
      const t = Math.atan2(b[1] - a[1], b[0] - a[0]);
      strokePolyline(ctx, [
        [b[0] - 8 * Math.cos(t - 0.45), b[1] - 8 * Math.sin(t - 0.45)],
        b,
        [b[0] - 8 * Math.cos(t + 0.45), b[1] - 8 * Math.sin(t + 0.45)],
      ], color, 2.5);
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(a[0], a[1], 4.5, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillText(label, a[0] + 7, a[1] + 15);
    }
  }

  function drawPlot(ctx, box, pts, getter, color, title, refLines, fixedRange) {
    const sMax = Math.max(pts[pts.length - 1].s, 1e-9);
    let lo, hi;
    if (fixedRange) {
      [lo, hi] = fixedRange;
    } else {
      const vals = pts.map(getter).concat(refLines);
      lo = Math.min(...vals);
      hi = Math.max(...vals);
      if (hi - lo < 1e-6) { lo -= 0.5; hi += 0.5; }
      const pad = 0.12 * (hi - lo);
      lo -= pad;
      hi += pad;
    }
    const X = s => box.x + box.w * s / sMax;
    const Y = v => box.y + box.h * (1 - (v - lo) / (hi - lo));

    ctx.strokeStyle = css('--panel-border');
    ctx.lineWidth = 1;
    ctx.strokeRect(box.x, box.y, box.w, box.h);
    for (const r of refLines) {
      if (r >= lo && r <= hi) {
        strokePolyline(ctx, [[box.x, Y(r)], [box.x + box.w, Y(r)]], css('--ink-faint'), 1, [5, 4]);
      }
    }
    strokePolyline(ctx, pts.map(p => [X(p.s), Y(getter(p))]), color, 2.2);

    ctx.fillStyle = css('--ink-faint');
    ctx.font = '13px sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText(title, box.x + 4, box.y - 5);
    ctx.textAlign = 'right';
    ctx.fillText(hi.toFixed(2), box.x - 5, box.y + 10);
    ctx.fillText(lo.toFixed(2), box.x - 5, box.y + box.h);
    ctx.fillText('arc length s = ' + sMax.toFixed(3), box.x + box.w, box.y + box.h + 13);
    ctx.textAlign = 'left';
  }

  function drawProfile(chosen) {
    const { ctx, w, h } = setupCanvas(profile, 0.50, 220);
    if (!chosen) return;
    const x = 52, width = w - x - 10, panelH = h / 2 - 34;
    const kMax = 1 / radius;
    drawPlot(
      ctx,
      { x, y: 18, w: width, h: panelH },
      chosen.points,
      p => p.kappa,
      css('--accent'),
      'curvature (dashed line at bound 1/r)',
      [kMax],
      [-0.08 * kMax, 1.18 * kMax]
    );
    drawPlot(
      ctx,
      { x, y: h / 2 + 16, w: width, h: panelH },
      chosen.points,
      p => p.tau,
      css('--accent2'),
      'torsion along the path (dashed line at 0)',
      [0],
      null
    );
  }

  function draw() {
    if (!result) return;
    const chosen = result.paths[+$('solution').value] || result.paths[0];
    draw3D(chosen);
    drawProfile(chosen);
  }

  function schedule(fast) {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => {
      pending = false;
      solve(fast);
    });
  }

  function applyPreset() {
    const key = $('preset').value;
    const p = PRESETS[key];
    if (!p) return;
    goal = p.goal.slice();
    dir = unit(p.dir);
    presetNote = p.note || '';
    ['gx', 'gy', 'gz'].forEach((id, i) => { $(id).value = goal[i]; });
    $('gaz').value = Math.atan2(dir[1], dir[0]) / DEG;
    $('gel').value = Math.asin(Math.max(-1, Math.min(1, dir[2]))) / DEG;
    $('rho').value = p.r;
    zoom = 1.0;
    solve(false);
  }

  $('preset').addEventListener('change', applyPreset);
  ['gx', 'gy', 'gz'].forEach((id, i) => {
    $(id).addEventListener('input', () => {
      $('preset').value = 'custom';
      presetNote = '';
      goal[i] = val(id);
      schedule(true);
    });
    $(id).addEventListener('change', () => solve(false));
  });
  for (const id of ['gaz', 'gel']) {
    $(id).addEventListener('input', () => {
      $('preset').value = 'custom';
      presetNote = '';
      const a = val('gaz') * DEG, e = val('gel') * DEG, c = Math.cos(e);
      dir = Math.abs(c) < 1e-9 ? [0, 0, Math.sign(e)] : [c * Math.cos(a), c * Math.sin(a), Math.sin(e)];
      schedule(true);
    });
    $(id).addEventListener('change', () => solve(false));
  }
  $('rho').addEventListener('input', () => {
    $('preset').value = 'custom';
    presetNote = '';
    schedule(true);
  });
  $('rho').addEventListener('change', () => solve(false));
  $('solution').addEventListener('change', show);
  $('show-compare').addEventListener('change', draw);
  $('view-select').addEventListener('change', () => {
    [az, el] = VIEWS[$('view-select').value];
    draw();
  });
  $('reset-btn').addEventListener('click', () => {
    if ($('preset').value === 'custom') $('preset').value = 'prop21-07';
    [az, el] = VIEWS.oblique;
    $('view-select').value = 'oblique';
    zoom = 1.0;
    applyPreset();
  });

  canvas.addEventListener('pointerdown', e => {
    drag = [e.clientX, e.clientY];
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    az -= 0.5 * (e.clientX - drag[0]);
    el = Math.max(-90, Math.min(90, el + 0.5 * (e.clientY - drag[1])));
    drag = [e.clientX, e.clientY];
    draw();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });
  canvas.addEventListener('wheel', e => {
    e.preventDefault();
    zoom = Math.max(0.35, Math.min(4.0, zoom * Math.exp(-e.deltaY * 0.001)));
    draw();
  }, { passive: false });
  window.addEventListener('resize', draw);

  applyPreset();
})();
