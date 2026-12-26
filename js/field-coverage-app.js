// Visualizer for field coverage with headland turns.

(function () {
  const $ = (id) => document.getElementById(id);
  const SIZE = 150, TAU = 2 * Math.PI, DEG = Math.PI / 180;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / SIZE;
  const toScreen = (p) => ({ x: p.x * k(), y: width() - p.y * k() });

  // About 1 ha.
  const init = () => [{ x: 22, y: 30 }, { x: 122, y: 20 }, { x: 134, y: 100 }, { x: 72, y: 126 }, { x: 16, y: 92 }];
  let field = init(), result = null, drag = null;

  const num = (id) => parseFloat($(id).value);

  function trace(pts, close) {
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    if (close) ctx.closePath();
  }

  function line(pts, color, lw, dashed) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    ctx.setLineDash(dashed ? [5, 4] : []);
    trace(pts); ctx.stroke(); ctx.setLineDash([]);
  }

  function dot(q, color, size) {
    const p = toScreen(q);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, size, 0, TAU); ctx.fill();
  }

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = 25; g < SIZE; g += 25) {
      line([{ x: g, y: 0 }, { x: g, y: SIZE }], '#dddddd', 1);
      line([{ x: 0, y: g }, { x: SIZE, y: g }], '#dddddd', 1);
    }
    // Headland shaded, mainland light.
    ctx.fillStyle = '#e3dcc8'; trace(field, true); ctx.fill();
    if (result.inner.length) { ctx.fillStyle = '#fbfaf6'; trace(result.inner, true); ctx.fill(); }
    line([...field, field[0]], '#1c1c1c', 1.6);

    if ($('show-width').checked) {
      ctx.globalAlpha = 0.14;
      result.swaths.forEach((s) => {
        ctx.strokeStyle = '#0b5394'; ctx.lineWidth = num('width') * k() * 0.92; ctx.lineCap = 'butt';
        trace([s.start, s.end]); ctx.stroke();
      });
      ctx.globalAlpha = 1;
    }
    result.swaths.forEach((s) => line([s.start, s.end], '#0b5394', 1.5));
    result.turns.forEach((t) => {
      // Reverse motion is dashed.
      let from = 0;
      for (let i = 1; i <= t.points.length; i++) {
        if (i === t.points.length || (i > 1 && t.points[i].rev !== t.points[i - 1].rev)) {
          line(t.points.slice(from, i), '#a4450f', 2, !!t.points[i - 1].rev);
          from = i - 1;
        }
      }
    });
    if (result.swaths.length) {
      const first = result.swaths[0].start, last = result.swaths[result.swaths.length - 1].end;
      ctx.font = '600 13px serif';
      [[first, 'start', '#2e6b30'], [last, 'end', '#a4450f']].forEach(([q, text, color]) => {
        dot(q, color, 4.5);
        const p = toScreen(q);
        ctx.fillStyle = color; ctx.fillText(text, p.x + 6, p.y - 6);
      });
    }
    field.forEach((q) => dot(q, '#1c1c1c', 6));
  }

  function readout() {
    const has = result.swaths.length > 0;
    const set = (id, text) => { $(id).textContent = has ? text : '\u2013'; };
    set('angle-out', (result.angle / DEG).toFixed(0) + '\u00b0');
    set('count-out', String(result.swaths.length));
    if (has) {
      set('swath-out', result.swathLength.toFixed(1) + ' m');
      set('turn-out', result.turnLength.toFixed(1) + ' m');
      set('path-out', result.pathLength.toFixed(1) + ' m');
      set('inplace-out', result.inPlaceLength.toFixed(1) + ' m');
      set('coverage-out', (100 * result.coverage).toFixed(1) + '%');
      set('ratio-out', (100 * result.mainlandRatio).toFixed(1) + '%');
      set('outside-out', result.outside + ' of ' + result.turns.length);
    } else {
      ['swath-out', 'turn-out', 'path-out', 'inplace-out', 'coverage-out', 'ratio-out', 'outside-out'].forEach((id) => set(id, ''));
    }
    $('status-out').textContent = has ? '' : 'No swaths: the headland fills the field.';
  }

  // While a corner is dragged, the angle is searched in steps of 3 degrees.
  function update() {
    const objective = $('objective').value;
    $('angle').disabled = objective !== 'manual';
    result = FieldCoverage.plan(field, {
      width: num('width'), headland: num('headland'), radius: num('radius'),
      objective, angle: num('angle') * DEG,
      pattern: $('pattern').value, turns: $('turns').value,
      angleStep: (drag === null ? 1 : 3) * DEG,
    });
    if (objective !== 'manual' && result.angle !== undefined) $('angle').value = Math.round(result.angle / DEG);
    $('width-val').textContent = num('width').toFixed(1) + ' m';
    $('headland-val').textContent = num('headland').toFixed(1) + ' m';
    $('radius-val').textContent = num('radius').toFixed(1) + ' m';
    $('angle-val').textContent = num('angle').toFixed(0) + '\u00b0';
    render();
    readout();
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
    if (result) render();
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  function down(e) {
    const pt = pointer(e);
    const i = field.findIndex((q) => { const p = toScreen(q); return Math.hypot(pt.x - p.x, pt.y - p.y) < 16; });
    if (i >= 0) { drag = i; e.preventDefault(); }
  }
  // A move that would make the field nonconvex is ignored.
  function move(e) {
    if (drag === null) return;
    e.preventDefault();
    const pt = pointer(e), clamp = (v) => Math.max(2, Math.min(SIZE - 2, v));
    const next = field.slice();
    next[drag] = { x: clamp(pt.x / k()), y: clamp((width() - pt.y) / k()) };
    if (FieldCoverage.isConvex(next)) { field = next; schedule(); }
  }
  function up() { if (drag !== null) { drag = null; schedule(); } }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  ['width', 'headland', 'radius', 'angle'].forEach((id) => $(id).addEventListener('input', schedule));
  ['objective', 'pattern', 'turns'].forEach((id) => $(id).addEventListener('change', update));
  $('show-width').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    ['width', 'headland', 'radius', 'angle'].forEach((id) => { $(id).value = $(id).defaultValue; });
    $('objective').value = 'count';
    $('pattern').value = 'snake';
    $('turns').value = 'dubins';
    field = init(); update();
  });

  resize(); update();
})();
