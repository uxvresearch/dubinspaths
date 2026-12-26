// Interactive browser interface for the planar maneuver automaton planner.
(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const graphCanvas = $('automaton-canvas');
  const primCanvas = $('prim-canvas');
  const HALF = 6;

  const defaults = () => ({
    start: { x: -4.6, y: -3.4, th: 0.2 },
    goal: { x: 4.5, y: 3.4, th: 0.1 },
    obstacles: [
      { x: -1.3, y: -0.9, rad: 1.25 },
      { x: 1.5, y: 1.1, rad: 1.35 },
      { x: 2.3, y: -2.6, rad: 1.0 },
    ],
    seed: 2002,
  });

  let scene = defaults();
  let selected = null;
  let lib = null;
  let libKey = '';
  let result = null;
  let elapsed = 0;
  let frame = 0;
  let dragging = false;

  const params = () => ({
    mode: $('lib-mode').value,
    aLat: parseFloat($('alat').value),
    alphaMax: parseFloat($('alpha').value),
    aMax: parseFloat($('amax').value),
    clearance: parseFloat($('clearance').value),
  });

  const world = () => ({
    obstacles: scene.obstacles,
    clearance: params().clearance,
    half: HALF,
  });

  const cssVar = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const scale = () => canvas.getBoundingClientRect().width / (2 * HALF);
  const toScreen = (x, y) => ({ x: (x + HALF) * scale(), y: (HALF - y) * scale() });

  function fillTrimMenus() {
    const sorted = [...lib.trims].sort((a, b) => a.label.localeCompare(b.label));
    const defaultName = lib.mode === 'two-speed' ? 'FS' : 'S';
    const defId = lib.trims.find((q) => q.name === defaultName).id;

    for (const id of ['start-trim', 'goal-trim']) {
      const sel = $(id);
      const prev = sel.dataset.trimName;
      sel.innerHTML = '';
      sorted.forEach((q) => sel.add(new Option(q.label + ' (' + q.name + ')', String(q.id))));
      const match = prev && lib.trims.find((q) => q.name === prev);
      const chosen = match ? match.id : defId;
      sel.value = String(chosen);
      sel.dataset.trimName = lib.trims[chosen].name;
    }

    const psel = $('prim-trim');
    const pprev = psel.dataset.trimName;
    psel.innerHTML = '';
    psel.add(new Option('All trim states', 'all'));
    sorted.forEach((q) => psel.add(new Option(q.label + ' (' + q.name + ')', String(q.id))));
    const pmatch = pprev && lib.trims.find((q) => q.name === pprev);
    psel.value = pprev === 'all' ? 'all' : String(pmatch ? pmatch.id : defId);
    psel.dataset.trimName = psel.value === 'all' ? 'all' : lib.trims[parseInt(psel.value, 10)].name;
  }

  function replan() {
    const p = params();
    const key = [p.mode, p.aLat, p.alphaMax, p.aMax].join('|');
    if (key !== libKey) {
      lib = ManeuverAutomaton.buildLibrary({
        mode: p.mode,
        vSlow: 1.0,
        vFast: 2.0,
        aLat: p.aLat,
        aMax: p.aMax,
        alphaMax: p.alphaMax,
      });
      libKey = key;
      fillTrimMenus();
      $('amax').disabled = p.mode !== 'two-speed';
    }
    const q0 = parseInt($('start-trim').value, 10);
    const qf = parseInt($('goal-trim').value, 10);
    const start = { x: scene.start.x, y: scene.start.y, th: scene.start.th, q: q0 };
    const goal = { x: scene.goal.x, y: scene.goal.y, th: scene.goal.th, q: qf };

    const t0 = performance.now();
    result = ManeuverAutomaton.planWithObstacles(start, goal, world(), lib, {
      maxIter: dragging ? 60 : 140,
      seed: scene.seed,
    });
    elapsed = performance.now() - t0;
    draw();
    drawAutomatonGraph();
    drawPrimitives();
  }

  function schedule() {
    if (!frame) frame = requestAnimationFrame(() => { frame = 0; replan(); });
  }

  // ---------- Main canvas rendering ----------

  function drawPolyline(c, pts, color, width, alpha, mapFn) {
    if (pts.length < 2) return;
    c.save();
    c.strokeStyle = color;
    c.lineWidth = width;
    c.globalAlpha = alpha;
    c.lineCap = 'round';
    c.lineJoin = 'round';
    c.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const q = mapFn(pts[i].x, pts[i].y);
      if (i === 0) c.moveTo(q.x, q.y); else c.lineTo(q.x, q.y);
    }
    c.stroke();
    c.restore();
  }

  function dot(c, q, rad, fill, alpha = 1) {
    c.save();
    c.beginPath();
    c.arc(q.x, q.y, rad, 0, 2 * Math.PI);
    c.fillStyle = fill;
    c.globalAlpha = alpha;
    c.fill();
    c.restore();
  }

  function drawVehicle(cfg, color, label) {
    const p = toScreen(cfg.x, cfg.y);
    const len = 0.55 * scale();
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.6, len * 0.42);
    ctx.lineTo(-len * 0.3, 0);
    ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    const h = {
      x: p.x + 0.95 * scale() * Math.cos(cfg.th),
      y: p.y - 0.95 * scale() * Math.sin(cfg.th),
    };
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.6;
    ctx.globalAlpha = 0.65;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(h.x, h.y);
    ctx.stroke();
    ctx.restore();
    dot(ctx, h, 5.5, color, 0.7);

    ctx.fillStyle = cssVar('--ink');
    ctx.font = '600 15px serif';
    const lx = p.x - 18 * Math.sin(cfg.th);
    const ly = p.y - 18 * Math.cos(cfg.th) - 6;
    ctx.textAlign = 'center';
    ctx.fillText(label, lx, ly);
    ctx.textAlign = 'left';
    cfg._screen = p;
    cfg._handle = h;
  }

  function draw() {
    const w = canvas.getBoundingClientRect().width;
    const p = params();
    const s = scale();
    const accent = cssVar('--accent');
    const accent2 = cssVar('--accent2');
    const ink = cssVar('--ink');
    const inkFaint = cssVar('--ink-faint');

    ctx.clearRect(0, 0, w, w);

    // Light coordinate grid every 2 units.
    ctx.save();
    ctx.strokeStyle = '#d7d1c3';
    ctx.lineWidth = 1;
    for (let v = -HALF + 2; v <= HALF - 2; v += 2) {
      const a = toScreen(v, -HALF), b = toScreen(v, HALF);
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
      const c = toScreen(-HALF, v), d = toScreen(HALF, v);
      ctx.beginPath(); ctx.moveTo(c.x, c.y); ctx.lineTo(d.x, d.y); ctx.stroke();
    }
    ctx.restore();

    // Obstacles and clearance rings.
    scene.obstacles.forEach((o) => {
      const q = toScreen(o.x, o.y);
      if (p.clearance > 0) dot(ctx, q, (o.rad + p.clearance) * s, '#888888', 0.18);
      dot(ctx, q, o.rad * s, o === selected ? '#555555' : '#888888', 0.62);
    });

    // Optional search tree overlay (primary squares, secondary circles, matching Frazzoli et al.).
    if ($('show-tree').checked && result.treeEdges.length > 0) {
      result.treeEdges.forEach((e) => {
        const pts = ManeuverAutomaton.samplePath(e.segs, 0.22);
        drawPolyline(ctx, pts, e.alive ? accent2 : '#999999', 1.1, e.alive ? 0.3 : 0.12, toScreen);
      });
      result.treeNodes.forEach((nd, idx) => {
        if (idx === 0) return;
        const q = toScreen(nd.x, nd.y);
        ctx.save();
        ctx.fillStyle = nd.onGoal ? accent : (nd.alive ? accent2 : '#999999');
        ctx.globalAlpha = nd.alive ? 0.65 : 0.25;
        if (nd.isPrimary) {
          ctx.fillRect(q.x - 2.6, q.y - 2.6, 5.2, 5.2);
        } else {
          ctx.beginPath();
          ctx.arc(q.x, q.y, 2.3, 0, 2 * Math.PI);
          ctx.fill();
        }
        ctx.restore();
      });
    }

    // Planned maneuver-automaton trajectory: trims in orange, maneuvers in blue.
    const sol = result.solution;
    if (sol) {
      for (const seg of sol.segments) {
        const pts = ManeuverAutomaton.sampleSegment(seg, 0.05);
        const col = seg.kind === 'trim' ? accent : accent2;
        drawPolyline(ctx, pts, col, 3.8, 1.0, toScreen);
      }
      // Mark every trim/maneuver junction with a clean ring dot.
      for (let i = 1; i < sol.segments.length; i++) {
        const j = toScreen(sol.segments[i].startPose.x, sol.segments[i].startPose.y);
        dot(ctx, j, 4.0, '#faf8f2', 1.0);
        ctx.save();
        ctx.beginPath();
        ctx.arc(j.x, j.y, 4.0, 0, 2 * Math.PI);
        ctx.strokeStyle = ink;
        ctx.lineWidth = 1.6;
        ctx.stroke();
        ctx.restore();
      }
    }

    drawVehicle(scene.start, accent2, 'start');
    drawVehicle(scene.goal, accent, 'goal');

    // Update numeric readout.
    if (sol) {
      $('time-out').textContent = sol.cost.toFixed(2) + ' s';
      $('len-out').textContent = sol.length.toFixed(2) + ' units';
      $('counts-out').textContent = sol.nTrims + ' trim' + (sol.nTrims === 1 ? '' : 's') +
        ', ' + sol.nManeuvers + ' maneuver' + (sol.nManeuvers === 1 ? '' : 's');
      const modeStr = result.direct
        ? 'direct obstacle-free optimum'
        : 'tree search (' + result.treeNodes.length + ' milestones, ' + result.prunedCount + ' pruned)';
      $('meta-out').textContent = modeStr + ', ' + elapsed.toFixed(0) + ' ms';

      const tokens = sol.segments.map((seg) =>
        seg.kind === 'trim'
          ? seg.name + '(' + seg.T.toFixed(2) + 's)'
          : '[' + seg.name + ']'
      );
      $('seq-out').textContent = tokens.length ? tokens.join(' \u2022 ') : 'already at goal';
    } else {
      $('time-out').textContent = '\u2013';
      $('len-out').textContent = result.blocked ? 'start or goal is inside an obstacle' : 'no feasible path found';
      $('counts-out').textContent = '\u2013';
      $('meta-out').textContent = result.treeNodes.length + ' milestones, ' + elapsed.toFixed(0) + ' ms';
      $('seq-out').textContent = 'try re-seeding or moving obstacles';
    }
    void inkFaint;
  }

  // ---------- Automaton graph visualization ----------

  function drawAutomatonGraph() {
    const rect = graphCanvas.getBoundingClientRect();
    const w = rect.width, h = rect.height;
    const dpr = window.devicePixelRatio || 1;
    graphCanvas.width = w * dpr;
    graphCanvas.height = h * dpr;
    const c = graphCanvas.getContext('2d');
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, w, h);

    const accent = cssVar('--accent');
    const accent2 = cssVar('--accent2');
    const ink = cssVar('--ink');

    // Collect active trims and maneuvers from the current solution.
    const activeTrims = new Set();
    const activeManeuvers = new Set();
    if (result && result.solution) {
      activeTrims.add(result.solution.q0);
      activeTrims.add(result.solution.qf);
      for (const seg of result.solution.segments) {
        if (seg.kind === 'trim') activeTrims.add(seg.trimId);
        else {
          activeManeuvers.add(seg.fromId + '-' + seg.toId);
          activeTrims.add(seg.fromId);
          activeTrims.add(seg.toId);
        }
      }
    }

    const isTwo = lib.mode === 'two-speed';
    const pos = lib.trims.map((q) => {
      const px = w * (0.2 + q.col * 0.3);
      const py = isTwo ? h * (q.row === 0 ? 0.3 : 0.74) : h * 0.52;
      return { x: px, y: py };
    });

    // Row speed labels.
    c.fillStyle = '#6b6b6b';
    c.font = '13px serif';
    c.textAlign = 'left';
    if (isTwo) {
      c.fillText('Fast (v = 2)', 10, h * 0.12);
      c.fillText('Slow (v = 1)', 10, h * 0.94);
    } else {
      c.fillText('Constant speed (v = 1)', 10, h * 0.14);
    }

    const nodeR = isTwo ? 22 : 26;

    // Draw maneuver edges (inactive first, active on top).
    const drawEdge = (m, isActive) => {
      const p1 = pos[m.from], p2 = pos[m.to];
      const dx = p2.x - p1.x, dy = p2.y - p1.y;
      const d = Math.hypot(dx, dy);
      if (d < 1) return;
      const ux = dx / d, uy = dy / d;
      // Offset curve to separate bidirectional pairs.
      const nx = -uy, ny = ux;
      const bend = 13;
      const sx = p1.x + ux * (nodeR + 2) + nx * 4;
      const sy = p1.y + uy * (nodeR + 2) + ny * 4;
      const ex = p2.x - ux * (nodeR + 4) + nx * 4;
      const ey = p2.y - uy * (nodeR + 4) + ny * 4;
      const cx = 0.5 * (sx + ex) + nx * bend;
      const cy = 0.5 * (sy + ey) + ny * bend;

      c.save();
      c.strokeStyle = isActive ? accent2 : '#bfb9aa';
      c.lineWidth = isActive ? 2.6 : 1.1;
      c.globalAlpha = isActive ? 0.95 : 0.6;
      c.beginPath();
      c.moveTo(sx, sy);
      c.quadraticCurveTo(cx, cy, ex, ey);
      c.stroke();

      // Arrowhead at target end.
      const tx = ex - cx, ty = ey - cy;
      const tl = Math.hypot(tx, ty) || 1;
      const ax = tx / tl, ay = ty / tl;
      const head = isActive ? 7.5 : 5;
      c.fillStyle = isActive ? accent2 : '#bfb9aa';
      c.beginPath();
      c.moveTo(ex, ey);
      c.lineTo(ex - head * ax + 0.45 * head * ay, ey - head * ay - 0.45 * head * ax);
      c.lineTo(ex - head * ax - 0.45 * head * ay, ey - head * ay + 0.45 * head * ax);
      c.closePath();
      c.fill();
      c.restore();
    };

    lib.maneuvers.forEach((m) => {
      if (!activeManeuvers.has(m.from + '-' + m.to)) drawEdge(m, false);
    });
    lib.maneuvers.forEach((m) => {
      if (activeManeuvers.has(m.from + '-' + m.to)) drawEdge(m, true);
    });

    // Draw trim nodes with self-loop indicators for coasting.
    lib.trims.forEach((q, idx) => {
      const p = pos[idx];
      const active = activeTrims.has(q.id);

      // Small self-loop above top row or below bottom row indicating arbitrary coasting time.
      const loopDir = (!isTwo || q.row === 0) ? -1 : 1;
      c.save();
      c.strokeStyle = active ? accent : '#c5bfb0';
      c.lineWidth = active ? 2.2 : 1.2;
      c.beginPath();
      c.arc(p.x, p.y + loopDir * (nodeR + 7), 8, 0, 2 * Math.PI);
      c.stroke();
      c.restore();

      c.save();
      c.beginPath();
      c.arc(p.x, p.y, nodeR, 0, 2 * Math.PI);
      c.fillStyle = active ? accent : '#faf8f2';
      c.fill();
      c.lineWidth = active ? 2.2 : 1.6;
      c.strokeStyle = active ? accent : '#555555';
      c.stroke();

      c.fillStyle = active ? '#ffffff' : ink;
      c.font = '600 14px ui-monospace, monospace';
      c.textAlign = 'center';
      c.textBaseline = 'middle';
      c.fillText(q.name, p.x, p.y);
      c.restore();
    });
  }

  // ---------- Body-frame primitive library plot ----------

  function drawPrimitives() {
    const rect = primCanvas.getBoundingClientRect();
    const w = rect.width, h = rect.height;
    const dpr = window.devicePixelRatio || 1;
    primCanvas.width = w * dpr;
    primCanvas.height = h * dpr;
    const c = primCanvas.getContext('2d');
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, w, h);

    const accent = cssVar('--accent');
    const accent2 = cssVar('--accent2');
    const ink = cssVar('--ink');

    const val = $('prim-trim').value;
    const ids = val === 'all' ? lib.trims.map((q) => q.id) : [parseInt(val, 10)];

    const trimCurves = [];
    const manCurves = [];
    const contCurves = [];
    let minX = -0.3, maxX = 1.6, minY = -1.1, maxY = 1.1;

    const bump = (p) => {
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
    };

    const coastT = ids.length === 1 ? 1.1 : 0.9;
    const contT = 0.65;

    ids.forEach((id) => {
      const q = lib.trims[id];
      const tPts = [];
      for (let i = 0; i <= 36; i++) {
        const p = ManeuverAutomaton.trimDisp(q.v, q.w, (i / 36) * coastT);
        tPts.push(p);
        bump(p);
      }
      trimCurves.push({ q, pts: tPts });

      lib.maneuvers.forEach((m) => {
        if (m.from !== id) return;
        manCurves.push({ m, pts: m.bodyPts });
        m.bodyPts.forEach(bump);
        // Short continuation along the destination trim shows how each maneuver fans out.
        if (ids.length === 1) {
          const qt = lib.trims[m.to];
          const cPts = [];
          for (let i = 0; i <= 20; i++) {
            const p = ManeuverAutomaton.se2Compose(m.disp, ManeuverAutomaton.trimDisp(qt.v, qt.w, (i / 20) * contT));
            cPts.push(p);
            bump(p);
          }
          contCurves.push({ m, qt, pts: cPts });
        }
      });
    });

    const pad = 0.45;
    minX -= pad; maxX += pad + 0.35;
    minY -= pad; maxY += pad;
    const sc = Math.min((w - 24) / (maxX - minX), (h - 24) / (maxY - minY));
    const cxW = 0.5 * (minX + maxX);
    const cyW = 0.5 * (minY + maxY);
    const map = (x, y) => ({ x: w * 0.5 + (x - cxW) * sc, y: h * 0.5 - (y - cyW) * sc });

    // Body-frame axes through (0, 0).
    const orig = map(0, 0);
    c.save();
    c.strokeStyle = '#d7d1c3';
    c.lineWidth = 1;
    c.beginPath(); c.moveTo(10, orig.y); c.lineTo(w - 10, orig.y); c.stroke();
    c.beginPath(); c.moveTo(orig.x, 10); c.lineTo(orig.x, h - 10); c.stroke();
    c.restore();

    // Draw destination-trim continuations (dashed orange), maneuvers (blue), and current trim (orange).
    contCurves.forEach(({ m, qt, pts }) => {
      c.save();
      c.setLineDash([4, 4]);
      drawPolyline(c, pts, accent, 1.8, 0.7, map);
      c.restore();
      const end = pts[pts.length - 1];
      const ep = map(end.x, end.y);
      const tx = Math.cos(end.th), ty = -Math.sin(end.th);
      const yBump = Math.abs(end.y) < 0.08 ? 13 : 0;
      c.save();
      c.fillStyle = ink;
      c.font = '600 12px ui-monospace, monospace';
      c.textAlign = 'center';
      c.textBaseline = 'middle';
      c.fillText(qt.name, ep.x + tx * 15, ep.y + ty * 15 + yBump);
      c.restore();
      void m;
    });

    manCurves.forEach(({ pts }) => {
      drawPolyline(c, pts, accent2, 2.6, 0.92, map);
      const end = pts[pts.length - 1];
      dot(c, map(end.x, end.y), 3.3, accent2, 1.0);
    });

    trimCurves.forEach(({ q, pts }) => {
      drawPolyline(c, pts, accent, 3.0, 0.95, map);
      if (ids.length === 1) {
        const end = pts[pts.length - 1];
        const ep = map(end.x, end.y);
        c.save();
        c.fillStyle = accent;
        c.font = '600 12px ui-monospace, monospace';
        c.textAlign = 'left';
        c.textBaseline = 'middle';
        c.fillText(q.name + ' trim', ep.x + 6, ep.y - 10);
        c.restore();
      }
    });

    dot(c, orig, 4.5, ink, 1.0);
    c.fillStyle = '#6b6b6b';
    c.font = '12px serif';
    c.textAlign = 'right';
    c.fillText('body forward (+x)', w - 10, h - 10);
    c.textAlign = 'left';
  }

  // ---------- Pointer interaction ----------

  let drag = null;
  function pointer(evt) {
    const rect = canvas.getBoundingClientRect();
    const t = evt.touches ? evt.touches[0] : evt;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  const toWorld = (pt) => ({ x: pt.x / scale() - HALF, y: HALF - pt.y / scale() });
  const obstacleAt = (w) => [...scene.obstacles].reverse().find((o) => Math.hypot(w.x - o.x, w.y - o.y) <= o.rad);

  function select(o) {
    selected = o || null;
    if (selected) $('obs-radius').value = selected.rad;
    $('obs-radius').disabled = $('remove-btn').disabled = !selected;
    $('obs-radius-val').textContent = selected ? selected.rad.toFixed(2) : 'none selected';
  }

  function onDown(evt) {
    const pt = pointer(evt), w = toWorld(pt);
    const near = (q, d) => q && Math.hypot(pt.x - q.x, pt.y - q.y) < d;
    for (const which of ['start', 'goal']) {
      if (near(scene[which]._handle, 13)) drag = { which, mode: 'rotate' };
      else if (near(scene[which]._screen, 0.65 * scale())) drag = { which, mode: 'move' };
      if (drag) break;
    }
    if (!drag) {
      const o = obstacleAt(w);
      select(o);
      drag = o
        ? { mode: 'obstacle', o, dx: o.x - w.x, dy: o.y - w.y }
        : { mode: 'new', at: w, o: null };
      draw();
    }
    dragging = true;
    evt.preventDefault();
  }

  function onMove(evt) {
    if (!drag) return;
    evt.preventDefault();
    const w = toWorld(pointer(evt));
    const clamp = (v) => Math.max(-HALF + 0.1, Math.min(HALF - 0.1, v));
    if (drag.mode === 'new') {
      const rad = Math.min(2.5, Math.hypot(w.x - drag.at.x, w.y - drag.at.y));
      if (!drag.o) {
        if (rad < 0.3) return;
        drag.o = { x: drag.at.x, y: drag.at.y, rad };
        scene.obstacles.push(drag.o);
      }
      drag.o.rad = Math.max(0.3, rad);
      select(drag.o);
    } else if (drag.mode === 'obstacle') {
      drag.o.x = clamp(w.x + drag.dx);
      drag.o.y = clamp(w.y + drag.dy);
    } else {
      const cfg = scene[drag.which];
      if (drag.mode === 'move') {
        cfg.x = clamp(w.x);
        cfg.y = clamp(w.y);
      } else {
        cfg.th = Math.atan2(w.y - cfg.y, w.x - cfg.x);
      }
    }
    schedule();
  }

  function onUp() {
    if (!drag) return;
    drag = null;
    dragging = false;
    replan();
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);

  // ---------- Controls wiring ----------

  function updateLabels() {
    const p = params();
    $('alat-val').textContent = p.aLat.toFixed(2);
    $('alpha-val').textContent = p.alphaMax.toFixed(2);
    $('amax-val').textContent = p.aMax.toFixed(2);
    $('clearance-val').textContent = p.clearance.toFixed(2);
  }

  ['lib-mode', 'alat', 'alpha', 'amax', 'clearance'].forEach((id) => {
    $(id).addEventListener('input', () => { updateLabels(); schedule(); });
    $(id).addEventListener('change', () => { updateLabels(); replan(); });
  });
  ['start-trim', 'goal-trim'].forEach((id) => {
    $(id).addEventListener('change', () => {
      const sel = $(id);
      sel.dataset.trimName = lib.trims[parseInt(sel.value, 10)].name;
      replan();
    });
  });
  $('prim-trim').addEventListener('change', () => {
    const sel = $('prim-trim');
    sel.dataset.trimName = sel.value === 'all' ? 'all' : lib.trims[parseInt(sel.value, 10)].name;
    drawPrimitives();
  });
  $('show-tree').addEventListener('change', draw);
  $('obs-radius').addEventListener('input', () => {
    if (!selected) return;
    selected.rad = parseFloat($('obs-radius').value);
    $('obs-radius-val').textContent = selected.rad.toFixed(2);
    schedule();
  });
  $('add-btn').addEventListener('click', () => {
    const o = { x: 0, y: 0, rad: 0.9 };
    scene.obstacles.push(o);
    select(o);
    replan();
  });
  $('remove-btn').addEventListener('click', () => {
    scene.obstacles = scene.obstacles.filter((o) => o !== selected);
    select(null);
    replan();
  });
  $('clear-btn').addEventListener('click', () => {
    scene.obstacles = [];
    select(null);
    replan();
  });
  $('reseed-btn').addEventListener('click', () => {
    scene.seed = ((scene.seed * 1664525 + 1013904223) >>> 0) % 99991 + 1;
    replan();
  });
  $('reset-btn').addEventListener('click', () => {
    scene = defaults();
    $('lib-mode').value = 'two-speed';
    $('alat').value = '1';
    $('alpha').value = '2';
    $('amax').value = '1.5';
    $('clearance').value = '0.1';
    $('start-trim').dataset.trimName = 'FS';
    $('goal-trim').dataset.trimName = 'FS';
    $('prim-trim').dataset.trimName = 'FS';
    libKey = '';
    select(null);
    updateLabels();
    replan();
  });

  function resize() {
    const w = canvas.getBoundingClientRect().width;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr;
    canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (result) {
      draw();
      drawAutomatonGraph();
      drawPrimitives();
    }
  }
  window.addEventListener('resize', resize);

  updateLabels();
  select(null);
  resize();
  replan();
})();
