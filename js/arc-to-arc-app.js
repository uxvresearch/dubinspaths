// Visualizer for the shortest arc-to-arc Dubins path.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI, RAD = Math.PI / 180;
  const COLORS = ['#0b5394', '#38761d', '#741b47', '#7f6000', '#134f5c', '#674ea7'];
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const deg = (a) => (DubinsCore.mod2pi(a) / RAD).toFixed(1) + ' deg';

  const init = () => [
    { x: -3, y: -1, from: -30 * RAD, span: 150 * RAD },
    { x: 2.5, y: 1, from: 150 * RAD, span: 150 * RAD },
  ];
  let arcs = init(), sols = [], picked = null, drag = null;

  function line(pts, color, lw, alpha = 1) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.globalAlpha = alpha; ctx.lineCap = 'round';
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.globalAlpha = 1;
  }

  function grid() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
  }

  const at = (arc, a) => ({ x: arc.x + arc.radius * Math.cos(a), y: arc.y + arc.radius * Math.sin(a) });
  const points = (arc, from, span) => Array.from({ length: 121 }, (_, i) => at(arc, from + span * i / 120));

  function dot(point, color, size) {
    const p = toScreen(point);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, size, 0, TAU); ctx.fill();
  }

  // Arrowhead showing the direction of travel at the middle of an arc.
  function arrow(arc, dir, color) {
    const q = ArcToArc.pose(arc, dir, arc.from + arc.span / 2), p = toScreen(q);
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-q.th);
    ctx.fillStyle = color; ctx.beginPath(); ctx.moveTo(9, 0); ctx.lineTo(-6, 6); ctx.lineTo(-6, -6); ctx.fill();
    ctx.restore();
  }

  const r = () => parseFloat($('radius').value);
  const dirs = () => [Number($('dir1').value), Number($('dir2').value)];
  const selected = () => sols.find((s) => s.word === picked) || sols[0];
  const path = (s) => DubinsCore.samplePath(s.start, s.word, s.tpq, r(), 0.05);

  function render() {
    grid();
    const sel = selected(), color = ['#0b5394', '#2e6b30'], d = dirs();
    arcs.forEach((arc, i) => {
      line(points(arc, 0, TAU), color[i], 1, 0.25);
      line(points(arc, arc.from, arc.span), color[i], 4);
      arrow(arc, d[i], color[i]);
      dot(arc, color[i], 6);
      [arc.from, arc.from + arc.span].forEach((a) => {
        dot(at(arc, a), color[i], 7); dot(at(arc, a), '#ffffff', 4);
      });
      const p = toScreen(arc);
      ctx.fillStyle = color[i]; ctx.font = '600 15px serif'; ctx.fillText('arc ' + (i + 1), p.x + 10, p.y - 10);
    });
    if ($('show-all').checked) sols.forEach((s, i) => { if (s !== sel) line(path(s), COLORS[i % COLORS.length], 1.4, 0.55); });
    if (sel) {
      line(path(sel), '#a4450f', 3);
      dot(sel.start, '#a4450f', 5); dot(sel.end, '#a4450f', 5);
    }
    $('word-out').textContent = sel ? sel.word : '--';
    $('len-out').textContent = sel ? sel.length.toFixed(3) + ' units' : '--';
    $('a1-out').textContent = sel ? deg(sel.angles[0]) : '--';
    $('a2-out').textContent = sel ? deg(sel.angles[1]) : '--';
  }

  // Candidates are listed alphabetically by word.
  function list() {
    const box = $('cand-list'), sel = selected();
    box.textContent = '';
    sols.map((s, i) => ({ s, i })).sort((a, b) => a.s.word.localeCompare(b.s.word)).forEach(({ s, i }) => {
      const b = document.createElement('button');
      b.type = 'button'; b.className = 'btn secondary';
      b.style.cssText = 'display:flex;justify-content:space-between;gap:8px;width:100%;padding:2px 8px;font-family:var(--font-mono);font-size:0.75rem;'
        + (s === sel ? 'border-color:#a4450f;color:#a4450f;' : '');
      const name = document.createElement('span'), mark = document.createElement('span'), cost = document.createElement('span');
      mark.textContent = '\u25A0 ';
      mark.style.color = s === sel ? '#a4450f' : COLORS[i % COLORS.length];
      name.append(mark, s.word);
      cost.textContent = s.length.toFixed(3);
      b.append(name, cost);
      b.addEventListener('click', () => { picked = s.word; list(); render(); });
      box.appendChild(b);
    });
  }

  function update() {
    ['radius', 'rho1', 'rho2'].forEach((id) => { $(id + '-val').textContent = parseFloat($(id).value).toFixed(2); });
    arcs[0].radius = parseFloat($('rho1').value);
    arcs[1].radius = parseFloat($('rho2').value);
    const [d1, d2] = dirs();
    // A coarser grid is used while an arc is dragged.
    sols = ArcToArc.candidates(arcs[0], d1, arcs[1], d2, r(), drag ? ArcToArc.DRAG_GRID : ArcToArc.GRID);
    list(); render();
  }

  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  const near = (pt, q) => { const p = toScreen(q); return Math.hypot(pt.x - p.x, pt.y - p.y) < 13; };
  function down(e) {
    const pt = pointer(e);
    for (const arc of arcs) {
      // The end handle is tested first, so that a full circle can be shortened.
      if (near(pt, at(arc, arc.from + arc.span))) drag = { arc, mode: 'end' };
      else if (near(pt, at(arc, arc.from))) drag = { arc, mode: 'start' };
      else if (near(pt, arc)) drag = { arc, mode: 'move' };
      if (drag) { picked = null; e.preventDefault(); return; }
    }
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const pt = pointer(e), arc = drag.arc, clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    const x = (pt.x - width() / 2) / k(), y = (width() / 2 - pt.y) / k();
    if (drag.mode === 'move') { arc.x = clamp(x); arc.y = clamp(y); }
    else {
      const a = Math.atan2(y - arc.y, x - arc.x);
      if (drag.mode === 'end') arc.span = DubinsCore.mod2pi(a - arc.from);
      else {
        const end = arc.from + arc.span;
        arc.from = a; arc.span = DubinsCore.mod2pi(end - a);
      }
    }
    schedule();
  }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  const release = () => { if (drag) { drag = null; schedule(); } };
  window.addEventListener('mouseup', release);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', release);
  window.addEventListener('resize', resize);
  document.querySelectorAll('.controls input[type=range]').forEach((s) => s.addEventListener('input', () => { picked = null; schedule(); }));
  document.querySelectorAll('.controls select').forEach((c) => c.addEventListener('change', () => { picked = null; update(); }));
  $('show-all').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    document.querySelectorAll('.controls input[type=range]').forEach((s) => { s.value = s.defaultValue; });
    $('dir1').value = '-1'; $('dir2').value = '-1';
    arcs = init(); picked = null; update();
  });

  update(); resize();
})();
