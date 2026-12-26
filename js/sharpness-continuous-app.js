// Interactive visualizer for sharpness-continuous (SC) Dubins-like paths,
// with curvature, sharpness, and steering actuator plots.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const chartCurv = $('chart-curv');
  const ctxCurv = chartCurv.getContext('2d');
  const chartSharp = $('chart-sharp');
  const ctxSharp = chartSharp.getContext('2d');

  const HALF = 35; // canvas spans +-35 m
  const WHEELBASE = 4.0; // m
  const SPEED = 5.0; // m/s
  const ORANGE = '#a4450f';
  const BLUE = '#0b5394';
  const GREEN = '#2e6b30';
  const GRAY = '#555555';
  const COLORS = ['#0b5394', '#38761d', '#741b47', '#7f6000', '#134f5c', '#674ea7', '#783f04', '#555555'];

  const PRESETS = {
    'default': {
      start: { x: -23, y: -4, th: -80 * Math.PI / 180 },
      goal: { x: 23, y: 4, th: -100 * Math.PI / 180 },
      phiMax: 0.45,
      phiDotMax: 0.45,
      phiDdotMax: 0.70,
      ksFrac: 0.0,
      kgFrac: 0.0,
      allowReverse: false,
    },
    'fig4': {
      start: { x: -25, y: 0, th: -Math.PI / 2 },
      goal: { x: 25, y: 0, th: -Math.PI / 2 },
      phiMax: 0.38,
      phiDotMax: 0.35,
      phiDdotMax: 0.45,
      ksFrac: 0.0,
      kgFrac: 0.0,
      allowReverse: false,
    },
    'nonzero': {
      start: { x: -22, y: -10, th: 15 * Math.PI / 180 },
      goal: { x: 22, y: 10, th: -40 * Math.PI / 180 },
      phiMax: 0.45,
      phiDotMax: 0.45,
      phiDdotMax: 0.70,
      ksFrac: 0.75,
      kgFrac: -0.75,
      allowReverse: false,
    },
    'reverse': {
      start: { x: -10, y: -6, th: 15 * Math.PI / 180 },
      goal: { x: 10, y: 8, th: 175 * Math.PI / 180 },
      phiMax: 0.45,
      phiDotMax: 0.45,
      phiDdotMax: 0.70,
      ksFrac: 0.0,
      kgFrac: 0.0,
      allowReverse: true,
    },
  };

  let state = {
    preset: 'default',
    start: { ...PRESETS.default.start },
    goal: { ...PRESETS.default.goal },
    phiMax: PRESETS.default.phiMax,
    phiDotMax: PRESETS.default.phiDotMax,
    phiDdotMax: PRESETS.default.phiDdotMax,
    ksFrac: 0,
    kgFrac: 0,
    allowReverse: false,
  };

  let sols = [];
  let pickedWord = null;
  let dubinsSol = null;
  let ccSol = null;
  let ccPts = null;
  let drag = null;

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (x, y) => ({ x: width() / 2 + x * scale(), y: width() / 2 - y * scale() });

  function getParams() {
    return {
      wheelbase: WHEELBASE,
      speed: SPEED,
      phiMax: state.phiMax,
      phiDotMax: state.phiDotMax,
      phiDdotMax: state.phiDdotMax,
    };
  }

  function getConfigs() {
    const kmax = SharpnessContinuous.maxCurvature(WHEELBASE, state.phiMax);
    return {
      kmax,
      qs: { x: state.start.x, y: state.start.y, th: state.start.th, k: state.ksFrac * kmax },
      qg: { x: state.goal.x, y: state.goal.y, th: state.goal.th, k: state.kgFrac * kmax },
    };
  }

  function applyPreset(name) {
    const p = PRESETS[name] || PRESETS.default;
    state.preset = name;
    state.start = { ...p.start };
    state.goal = { ...p.goal };
    state.phiMax = p.phiMax;
    state.phiDotMax = p.phiDotMax;
    state.phiDdotMax = p.phiDdotMax;
    state.ksFrac = p.ksFrac;
    state.kgFrac = p.kgFrac;
    state.allowReverse = p.allowReverse;
    pickedWord = null;

    $('phi-max').value = p.phiMax;
    $('phi-dot-max').value = p.phiDotMax;
    $('phi-ddot-max').value = p.phiDdotMax;
    $('ks-frac').value = p.ksFrac;
    $('kg-frac').value = p.kgFrac;
    $('allow-reverse').checked = p.allowReverse;
    syncSliderLabels();
  }

  function syncSliderLabels() {
    $('phi-max-val').textContent = state.phiMax.toFixed(2) + ' rad';
    $('phi-dot-max-val').textContent = state.phiDotMax.toFixed(2) + ' rad/s';
    $('phi-ddot-max-val').textContent = state.phiDdotMax.toFixed(2) + ' rad/s^2';
    $('ks-frac-val').textContent = (state.ksFrac >= 0 ? '+' : '') + state.ksFrac.toFixed(2);
    $('kg-frac-val').textContent = (state.kgFrac >= 0 ? '+' : '') + state.kgFrac.toFixed(2);
  }

  function solve() {
    const params = getParams();
    const { kmax, qs, qg } = getConfigs();
    const R = 1 / kmax;
    const raw = SharpnessContinuous.candidates(qs, qg, params, state.allowReverse);
    sols = raw.map((c) => {
      const sampled = SharpnessContinuous.samplePath(qs, c.segments, params, 0.35);
      return { ...c, points: sampled.points, transitions: sampled.transitions };
    });

    const zeroEndCurv = Math.abs(state.ksFrac) < 1e-6 && Math.abs(state.kgFrac) < 1e-6;
    if (zeroEndCurv && typeof DubinsCore !== 'undefined') {
      dubinsSol = DubinsCore.shortestPath(state.start, state.goal, R);
    } else {
      dubinsSol = null;
    }

    if (zeroEndCurv && typeof Clothoid !== 'undefined') {
      const smax = state.phiDotMax / (SPEED * WHEELBASE);
      const ccCands = Clothoid.candidates(state.start, state.goal, kmax, smax);
      ccSol = ccCands.length ? ccCands[0] : null;
      ccPts = ccSol ? sampleClothoidWithSharpness(state.start, ccSol.segments, 0.35) : null;
    } else {
      ccSol = null;
      ccPts = null;
    }
  }

  function sampleClothoidWithSharpness(p0, segments, step) {
    let q = { x: p0.x, y: p0.y, th: p0.th };
    let s = 0;
    const pts = [];
    for (const g of segments) {
      if (g.len <= 1e-12) continue;
      const n = Math.max(2, Math.ceil(g.len / step));
      const h = g.len / n;
      pts.push({ x: q.x, y: q.y, th: q.th, s, k: g.k, alpha: g.c });
      for (let i = 0; i < n; i++) {
        q = Clothoid.advance(q, g.k + g.c * i * h, g.c, h);
        s += h;
        pts.push({ x: q.x, y: q.y, th: q.th, s, k: g.k + g.c * (i + 1) * h, alpha: g.c });
      }
    }
    return pts;
  }

  function selected() {
    if (!sols.length) return null;
    if (pickedWord) {
      const found = sols.find((s) => s.word === pickedWord);
      if (found) return found;
    }
    return sols[0];
  }

  function drawLine(pts, color, lw, alpha, forceDash = null) {
    if (!pts || pts.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.globalAlpha = alpha;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    for (let i = 1; i < pts.length; i++) {
      const rev = !!pts[i].rev;
      ctx.setLineDash(forceDash ? forceDash : (rev ? [7, 5] : []));
      ctx.beginPath();
      let p = toScreen(pts[i - 1].x, pts[i - 1].y);
      ctx.moveTo(p.x, p.y);
      for (; i < pts.length && (!!forceDash || !!pts[i].rev === rev); i++) {
        p = toScreen(pts[i].x, pts[i].y);
        ctx.lineTo(p.x, p.y);
      }
      i--;
      ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.globalAlpha = 1;
  }

  function drawGrid() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    for (let g = -35; g <= 35; g += 5) {
      const isAxis = g === 0;
      const isMajor = g % 10 === 0;
      const col = isAxis ? '#999999' : (isMajor ? '#d8d3c8' : '#e9e4da');
      drawLine([{ x: g, y: -HALF }, { x: g, y: HALF }], col, isAxis ? 1.2 : 1, 1);
      drawLine([{ x: -HALF, y: g }, { x: HALF, y: g }], col, isAxis ? 1.2 : 1, 1);
    }
    ctx.fillStyle = '#777777';
    ctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    for (const g of [-30, -20, -10, 10, 20, 30]) {
      const p = toScreen(g, 0);
      ctx.fillText(g + 'm', p.x + 2, p.y - 4);
    }
  }

  function drawVehicle(cfg, color, label, kFrac) {
    const p = toScreen(cfg.x, cfg.y);
    const sc = scale();
    const len = 3.2 * sc;
    const h = 5.2 * sc;
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.6, len * 0.44);
    ctx.lineTo(-len * 0.3, 0);
    ctx.lineTo(-len * 0.6, -len * 0.44);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    // Heading drag handle
    const hx = p.x + h * Math.cos(cfg.th);
    const hy = p.y - h * Math.sin(cfg.th);
    ctx.strokeStyle = color;
    ctx.globalAlpha = 0.45;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(hx, hy);
    ctx.stroke();

    ctx.fillStyle = color;
    ctx.globalAlpha = 0.65;
    ctx.beginPath();
    ctx.arc(hx, hy, 6, 0, 2 * Math.PI);
    ctx.fill();
    ctx.globalAlpha = 1;

    ctx.fillStyle = '#1c1c1c';
    ctx.font = '600 14px serif';
    const kTag = Math.abs(kFrac) > 1e-4 ? ' (' + (kFrac > 0 ? '+' : '') + kFrac.toFixed(2) + ')' : '';
    ctx.fillText(label + kTag, p.x + 10, p.y - 10);
  }

  function renderCanvas() {
    drawGrid();
    const sel = selected();
    const { kmax } = getConfigs();
    const R = 1 / kmax;

    // Optional SC turn circles (start and goal)
    if ($('show-circles').checked && sel) {
      const sc = scale();
      for (const [c, col] of [[sel.circles.start, BLUE], [sel.circles.goal, ORANGE]]) {
        const p = toScreen(c.xc, c.yc);
        ctx.save();
        ctx.strokeStyle = col;
        ctx.globalAlpha = 0.35;
        ctx.lineWidth = 1.4;
        ctx.setLineDash([4, 5]);
        ctx.beginPath();
        ctx.arc(p.x, p.y, c.r * sc, 0, 2 * Math.PI);
        ctx.stroke();
        ctx.restore();
      }
    }

    // Optional other SC candidates
    if ($('show-all').checked) {
      sols.forEach((s, i) => {
        if (s !== sel) drawLine(s.points, COLORS[i % COLORS.length], 1.3, 0.45);
      });
    }

    // Optional CC-Dubins (clothoid) overlay
    if ($('show-cc').checked && ccPts) {
      drawLine(ccPts, GREEN, 2.0, 0.9);
    }

    // Optional Dubins overlay
    if ($('show-dubins').checked && dubinsSol) {
      const dPts = DubinsCore.samplePath(state.start, dubinsSol.word, dubinsSol.tpq, R, 0.35);
      drawLine(dPts, GRAY, 1.8, 0.9, [6, 5]);
    }

    // Selected SC path
    if (sel) {
      drawLine(sel.points, ORANGE, 3.2, 1);
      // Open circles at segment transitions
      for (const tr of sel.transitions) {
        const p = toScreen(tr.x, tr.y);
        ctx.fillStyle = '#faf8f2';
        ctx.strokeStyle = ORANGE;
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.arc(p.x, p.y, 3.6, 0, 2 * Math.PI);
        ctx.fill();
        ctx.stroke();
      }
    }

    drawVehicle(state.start, BLUE, 'start', state.ksFrac);
    drawVehicle(state.goal, ORANGE, 'goal', state.kgFrac);
  }

  function dubinsProfile(path, R) {
    const pts = [];
    let s = 0;
    path.word.split('').forEach((letter, i) => {
      const k = letter === 'L' ? 1 / R : (letter === 'R' ? -1 / R : 0);
      pts.push({ s, k });
      s += path.tpq[i] * R;
      pts.push({ s, k });
    });
    return pts;
  }

  function setupChart(canvasEl, ctxEl) {
    const w = canvasEl.clientWidth || 640;
    const h = canvasEl.clientHeight || 200;
    const dpr = window.devicePixelRatio || 1;
    canvasEl.width = Math.round(w * dpr);
    canvasEl.height = Math.round(h * dpr);
    ctxEl.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctxEl.clearRect(0, 0, w, h);
    return { w, h };
  }

  function renderCurvatureChart(sel) {
    const { w, h } = setupChart(chartCurv, ctxCurv);
    const { kmax } = getConfigs();
    const R = 1 / kmax;
    const lim = 1.35 * kmax;
    const curves = [];
    if ($('show-dubins').checked && dubinsSol) {
      curves.push({ pts: dubinsProfile(dubinsSol, R), color: GRAY, dash: [6, 5], lw: 1.5 });
    }
    if ($('show-cc').checked && ccPts) {
      curves.push({ pts: ccPts, color: GREEN, dash: [], lw: 1.8 });
    }
    if (sel) {
      curves.push({ pts: sel.points, color: ORANGE, dash: [], lw: 2.5 });
    }
    const S = Math.max(1e-6, ...curves.map((c) => c.pts.length ? c.pts[c.pts.length - 1].s : 0));
    const padL = 56, padR = 14, padT = 22, padB = 22;
    const x = (s) => padL + (w - padL - padR) * (s / S);
    const y = (k) => padT + (h - padT - padB) * (0.5 - 0.5 * Math.max(-lim, Math.min(lim, k)) / lim);

    ctxCurv.font = '12px ui-monospace, Menlo, Consolas, monospace';
    ctxCurv.fillStyle = '#444444';
    ctxCurv.lineWidth = 1;
    [[0, '0'], [kmax, '+' + kmax.toFixed(2)], [-kmax, '-' + kmax.toFixed(2)]].forEach(([val, lbl]) => {
      ctxCurv.strokeStyle = val ? '#999999' : '#cccccc';
      ctxCurv.setLineDash(val ? [3, 4] : []);
      ctxCurv.beginPath();
      ctxCurv.moveTo(x(0), y(val));
      ctxCurv.lineTo(x(S), y(val));
      ctxCurv.stroke();
      ctxCurv.fillText(lbl, 6, y(val) + 4);
    });

    for (const c of curves) {
      ctxCurv.strokeStyle = c.color;
      ctxCurv.lineWidth = c.lw;
      ctxCurv.setLineDash(c.dash);
      ctxCurv.beginPath();
      c.pts.forEach((p, i) => (i ? ctxCurv.lineTo(x(p.s), y(p.k)) : ctxCurv.moveTo(x(p.s), y(p.k))));
      ctxCurv.stroke();
    }
    ctxCurv.setLineDash([]);
    ctxCurv.font = '600 12px serif';
    ctxCurv.fillStyle = '#1c1c1c';
    ctxCurv.fillText('Curvature (1/m)', padL, 14);
    ctxCurv.font = '12px serif';
    ctxCurv.fillStyle = '#555555';
    ctxCurv.fillText('arc length: 0 to ' + S.toFixed(1) + ' m', Math.max(padL, w - 155), h - 6);
  }

  function renderSharpnessOrActuatorChart(sel) {
    const { w, h } = setupChart(chartSharp, ctxSharp);
    const mode = $('plot2-mode').value;
    const padL = 56, padR = 14, padT = 22, padB = 22;

    if (mode === 'sharpness') {
      const curves = [];
      let peakA = 1e-4;
      if ($('show-cc').checked && ccPts) {
        curves.push({ pts: ccPts, color: GREEN, dash: [], lw: 1.8 });
        for (const p of ccPts) peakA = Math.max(peakA, Math.abs(p.alpha));
      }
      if (sel) {
        curves.push({ pts: sel.points, color: ORANGE, dash: [], lw: 2.5 });
        for (const p of sel.points) peakA = Math.max(peakA, Math.abs(p.alpha));
      }
      const lim = 1.25 * peakA;
      const S = Math.max(1e-6, ...curves.map((c) => c.pts.length ? c.pts[c.pts.length - 1].s : 0));
      const x = (s) => padL + (w - padL - padR) * (s / S);
      const y = (a) => padT + (h - padT - padB) * (0.5 - 0.5 * Math.max(-lim, Math.min(lim, a)) / lim);

      ctxSharp.font = '12px ui-monospace, Menlo, Consolas, monospace';
      ctxSharp.fillStyle = '#444444';
      ctxSharp.lineWidth = 1;
      [[0, '0'], [peakA, '+' + peakA.toFixed(3)], [-peakA, '-' + peakA.toFixed(3)]].forEach(([val, lbl]) => {
        ctxSharp.strokeStyle = val ? '#aaaaaa' : '#cccccc';
        ctxSharp.setLineDash(val ? [3, 4] : []);
        ctxSharp.beginPath();
        ctxSharp.moveTo(x(0), y(val));
        ctxSharp.lineTo(x(S), y(val));
        ctxSharp.stroke();
        ctxSharp.fillText(lbl, 4, y(val) + 4);
      });

      for (const c of curves) {
        ctxSharp.strokeStyle = c.color;
        ctxSharp.lineWidth = c.lw;
        ctxSharp.setLineDash(c.dash);
        ctxSharp.beginPath();
        c.pts.forEach((p, i) => (i ? ctxSharp.lineTo(x(p.s), y(p.alpha)) : ctxSharp.moveTo(x(p.s), y(p.alpha))));
        ctxSharp.stroke();
      }
      ctxSharp.setLineDash([]);
      ctxSharp.font = '600 12px serif';
      ctxSharp.fillStyle = '#1c1c1c';
      ctxSharp.fillText('Sharpness dk/ds (1/m^2) — SC (orange) vs CC clothoid (green)', padL, 14);
      ctxSharp.font = '12px serif';
      ctxSharp.fillStyle = '#555555';
      ctxSharp.fillText('arc length: 0 to ' + S.toFixed(1) + ' m', Math.max(padL, w - 155), h - 6);
    } else {
      // Normalized steering rate and steering acceleration for the selected SC path
      const pts = sel ? sel.points : [];
      const S = Math.max(1e-6, pts.length ? pts[pts.length - 1].s : 1);
      const lim = 1.25;
      const x = (s) => padL + (w - padL - padR) * (s / S);
      const y = (v) => padT + (h - padT - padB) * (0.5 - 0.5 * Math.max(-lim, Math.min(lim, v)) / lim);

      ctxSharp.font = '12px ui-monospace, Menlo, Consolas, monospace';
      ctxSharp.fillStyle = '#444444';
      ctxSharp.lineWidth = 1;
      [[0, '0'], [1, '+1.0'], [-1, '-1.0']].forEach(([val, lbl]) => {
        ctxSharp.strokeStyle = val ? '#999999' : '#cccccc';
        ctxSharp.setLineDash(val ? [3, 4] : []);
        ctxSharp.beginPath();
        ctxSharp.moveTo(x(0), y(val));
        ctxSharp.lineTo(x(S), y(val));
        ctxSharp.stroke();
        ctxSharp.fillText(lbl, 14, y(val) + 4);
      });
      ctxSharp.setLineDash([]);

      if (pts.length > 1) {
        // Steering rate normalized by phiDotMax (blue)
        ctxSharp.strokeStyle = BLUE;
        ctxSharp.lineWidth = 2.2;
        ctxSharp.beginPath();
        pts.forEach((p, i) => {
          const val = p.phiDot / state.phiDotMax;
          if (i) ctxSharp.lineTo(x(p.s), y(val));
          else ctxSharp.moveTo(x(p.s), y(val));
        });
        ctxSharp.stroke();

        // Steering acceleration normalized by phiDdotMax (orange)
        ctxSharp.strokeStyle = ORANGE;
        ctxSharp.lineWidth = 1.9;
        ctxSharp.beginPath();
        pts.forEach((p, i) => {
          const val = p.phiDdot / state.phiDdotMax;
          if (i) ctxSharp.lineTo(x(p.s), y(val));
          else ctxSharp.moveTo(x(p.s), y(val));
        });
        ctxSharp.stroke();
      }
      ctxSharp.font = '600 12px serif';
      ctxSharp.fillStyle = '#1c1c1c';
      ctxSharp.fillText('Normalized steering rate (blue) and steering accel (orange) — limits at +-1', padL, 14);
      ctxSharp.font = '12px serif';
      ctxSharp.fillStyle = '#555555';
      ctxSharp.fillText('arc length: 0 to ' + S.toFixed(1) + ' m', Math.max(padL, w - 155), h - 6);
    }
  }

  function updateReadout() {
    const sel = selected();
    const { kmax } = getConfigs();
    const R = 1 / kmax;
    const zeroEndCurv = Math.abs(state.ksFrac) < 1e-6 && Math.abs(state.kgFrac) < 1e-6;

    if (!sel) {
      $('word-out').textContent = 'none (poses too close)';
      $('len-out').textContent = '--';
      $('radii-out').textContent = 'R = ' + R.toFixed(2) + ' m';
      $('limit-out').textContent = '--';
      $('seg-out').textContent = 'Enable reversing or increase separation.';
    } else {
      $('word-out').textContent = sel.word;
      $('len-out').textContent = sel.length.toFixed(2) + ' m';
      $('radii-out').textContent = 'arc R = ' + R.toFixed(2) + ' m, turn r = ' + sel.circles.start.r.toFixed(2) + ' m';
      let peakRate = 0, peakAcc = 0;
      for (const p of sel.points) {
        if (Math.abs(p.phiDot) > peakRate) peakRate = Math.abs(p.phiDot);
        if (Math.abs(p.phiDdot) > peakAcc) peakAcc = Math.abs(p.phiDdot);
      }
      const limText = sel.limiting === 'accel' ? 'accel-limited' : (sel.limiting === 'rate' ? 'rate-limited' : 'none');
      $('limit-out').textContent = limText + ' (' + (100 * peakRate / state.phiDotMax).toFixed(0) + '% rate, ' + (100 * peakAcc / state.phiDdotMax).toFixed(0) + '% accel)';
      $('seg-out').textContent = sel.segments
        .filter((s) => s.len > 1e-4)
        .map((s) => s.kind + ' ' + s.len.toFixed(1))
        .join(', ');
    }

    if (!zeroEndCurv) {
      $('dubins-out').textContent = 'requires zero end curvature';
      $('cc-out').textContent = 'requires zero end curvature';
    } else {
      $('dubins-out').textContent = dubinsSol ? dubinsSol.word + ', ' + dubinsSol.length.toFixed(2) + ' m' : '--';
      $('cc-out').textContent = ccSol ? ccSol.word + ', ' + ccSol.length.toFixed(2) + ' m' : '--';
    }
  }

  function renderCandList() {
    const box = $('cand-list');
    const sel = selected();
    box.textContent = '';
    if (!sols.length) {
      const msg = document.createElement('div');
      msg.className = 'hint';
      msg.textContent = 'No feasible turn-line-turn path.';
      box.appendChild(msg);
      return;
    }
    sols.forEach((s, i) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'btn secondary';
      b.style.cssText = 'display:flex;justify-content:space-between;gap:8px;width:100%;padding:2px 8px;font-family:var(--font-mono);font-size:0.75rem;'
        + (s === sel ? 'border-color:#a4450f;color:#a4450f;' : '');
      const left = document.createElement('span');
      const mark = document.createElement('span');
      mark.textContent = '\u25A0 ';
      mark.style.color = s === sel ? ORANGE : COLORS[i % COLORS.length];
      left.append(mark, s.word);
      const right = document.createElement('span');
      right.textContent = s.length.toFixed(2) + ' m';
      b.append(left, right);
      b.addEventListener('click', () => {
        pickedWord = s.word;
        renderCandList();
        renderAll();
      });
      box.appendChild(b);
    });
  }

  function renderAll() {
    const sel = selected();
    renderCanvas();
    updateReadout();
    renderCurvatureChart(sel);
    renderSharpnessOrActuatorChart(sel);
  }

  function update() {
    solve();
    renderCandList();
    renderAll();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(w * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    renderAll();
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect();
    const t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }

  function onDown(e) {
    const pt = pointer(e);
    const sc = scale();
    const h = 5.2 * sc;
    for (const [mode, reach] of [['rotate', 14], ['move', 3.8 * sc]]) {
      for (const which of ['start', 'goal']) {
        const c = state[which];
        const p = toScreen(c.x, c.y);
        const tx = mode === 'rotate' ? p.x + h * Math.cos(c.th) : p.x;
        const ty = mode === 'rotate' ? p.y - h * Math.sin(c.th) : p.y;
        if (Math.hypot(pt.x - tx, pt.y - ty) < reach) {
          drag = { which, mode };
          pickedWord = null;
          e.preventDefault();
          return;
        }
      }
    }
  }

  function onMove(e) {
    if (!drag) return;
    e.preventDefault();
    const pt = pointer(e);
    const c = state[drag.which];
    const x = (pt.x - width() / 2) / scale();
    const y = (width() / 2 - pt.y) / scale();
    if (drag.mode === 'move') {
      c.x = Math.max(-HALF + 2, Math.min(HALF - 2, x));
      c.y = Math.max(-HALF + 2, Math.min(HALF - 2, y));
    } else {
      c.th = Math.atan2(y - c.y, x - c.x);
    }
    update();
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);

  $('preset').addEventListener('change', (e) => {
    applyPreset(e.target.value);
    update();
  });
  $('phi-max').addEventListener('input', (e) => {
    state.phiMax = parseFloat(e.target.value);
    syncSliderLabels();
    pickedWord = null;
    update();
  });
  $('phi-dot-max').addEventListener('input', (e) => {
    state.phiDotMax = parseFloat(e.target.value);
    syncSliderLabels();
    pickedWord = null;
    update();
  });
  $('phi-ddot-max').addEventListener('input', (e) => {
    state.phiDdotMax = parseFloat(e.target.value);
    syncSliderLabels();
    pickedWord = null;
    update();
  });
  $('ks-frac').addEventListener('input', (e) => {
    state.ksFrac = parseFloat(e.target.value);
    syncSliderLabels();
    pickedWord = null;
    update();
  });
  $('kg-frac').addEventListener('input', (e) => {
    state.kgFrac = parseFloat(e.target.value);
    syncSliderLabels();
    pickedWord = null;
    update();
  });
  $('allow-reverse').addEventListener('change', (e) => {
    state.allowReverse = e.target.checked;
    pickedWord = null;
    update();
  });
  for (const id of ['show-dubins', 'show-cc', 'show-circles', 'show-all']) {
    $(id).addEventListener('change', () => renderAll());
  }
  $('plot2-mode').addEventListener('change', () => renderAll());
  $('reset-btn').addEventListener('click', () => {
    applyPreset($('preset').value);
    update();
  });

  // Expose state helper for automated verification if needed.
  window.__scViz = {
    getState: () => state,
    getSolutions: () => sols,
    applyPreset: (name) => { $('preset').value = name; applyPreset(name); update(); },
  };

  applyPreset('default');
  solve();
  renderCandList();
  resize();
})();
