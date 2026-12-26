// Visualizer for coverage with several Dubins cars.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI, CY = 0.75;
  const COLORS = ['#a4450f', '#0b5394', '#38761d', '#741b47', '#7f6000'];
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const value = (id) => parseFloat($(id).value);
  const init = () => ({ x: 0, y: -4.5, th: Math.PI / 2 });
  let start = init(), result = null, drag = null, rect = null;

  function line(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  const handle = () => ({ x: start.x + Math.cos(start.th), y: start.y + Math.sin(start.th) });
  function dot(q, color, radius) {
    const p = toScreen(q);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, radius, 0, TAU); ctx.fill();
  }

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], '#dddddd', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], '#dddddd', 1);
    }
    const corner = toScreen({ x: rect.x0, y: rect.y0 + rect.h });
    ctx.fillStyle = 'rgba(120, 120, 120, 0.14)';
    ctx.fillRect(corner.x, corner.y, rect.w * k(), rect.h * k());
    const shown = $('show').value;
    result.routes.forEach((c, i) => {
      if (shown !== 'all' && shown !== String(i)) return;
      for (const leg of MultiCoverage.legs(result.passes, start, value('radius'), c)) {
        line(leg.points, COLORS[i], leg.covering ? 3 : 1.2, leg.covering ? [] : [5, 4]);
      }
    });
    line([start, handle()], '#999999', 1);
    dot(handle(), '#999999', 5);
    dot(start, '#222222', 7);
    $('count-out').textContent = result.passes.length;
    $('max-out').textContent = result.max.toFixed(2) + ' units';
    $('ideal-out').textContent = result.ideal.toFixed(2) + ' units';
    $('ratio-out').textContent = (result.max / result.ideal).toFixed(2);
    $('table-out').innerHTML = result.routes.map((c, i) =>
      `<div style="color:${COLORS[i]}">vehicle ${i + 1}: ${c.order.length} ${c.order.length === 1 ? 'pass' : 'passes'}, length ${c.length.toFixed(2)}</div>`).join('');
  }

  function update() {
    rect = { x0: -value('w') / 2, y0: CY - value('h') / 2, w: value('w'), h: value('h') };
    const n = parseInt($('count').value, 10);
    result = MultiCoverage.plan({ rect, s: value('footprint'), r: value('radius'), k: n, start, method: $('method').value });
    const shown = $('show').value;
    $('show').innerHTML = '<option value="all">All vehicles</option>' +
      Array.from({ length: n }, (_, i) => `<option value="${i}">Vehicle ${i + 1}</option>`).join('');
    $('show').value = shown !== 'all' && Number(shown) < n ? shown : 'all';
    for (const id of ['radius', 'footprint', 'w', 'h']) $(id + '-val').textContent = value(id).toFixed(2);
    render();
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

  function world(e) {
    const box = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    return { x: clamp((t.clientX - box.left - width() / 2) / k()), y: clamp((width() / 2 - t.clientY + box.top) / k()) };
  }
  function down(e) {
    const q = world(e), reach = Math.max(14 / k(), 0.3);
    const near = (p) => Math.hypot(q.x - p.x, q.y - p.y) < reach;
    drag = near(start) ? 'start' : near(handle()) ? 'turn' : null;
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const q = world(e);
    if (drag === 'start') Object.assign(start, q);
    else start.th = Math.atan2(q.y - start.y, q.x - start.x);
    schedule();
  }
  function up() { drag = null; }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  for (const id of ['radius', 'footprint', 'w', 'h']) $(id).addEventListener('input', schedule);
  $('count').addEventListener('change', update);
  $('method').addEventListener('change', update);
  $('show').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    for (const id of ['radius', 'footprint', 'w', 'h']) $(id).value = $(id).defaultValue;
    $('count').value = '3';
    $('method').value = 'dcrc';
    $('show').value = 'all';
    start = init(); update();
  });

  resize(); update();
})();
