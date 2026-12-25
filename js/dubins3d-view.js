// Shared drawing and controls for the 3D planner pages: a rotatable
// orthographic view, an altitude profile, and the candidate selector.

const Dubins3DView = (() => {
  const $ = id => document.getElementById(id);
  const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

  function setup(canvas, aspect) {
    const w = canvas.getBoundingClientRect().width, h = w * aspect;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr;
    canvas.height = h * dpr;
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return { ctx, w, h };
  }

  function line(ctx, pts, color, width, dash) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  const DEFAULT_CAMERA = { az: -0.6, el: 0.55, zoom: 1 };

  // config: {solve(values) -> {items, message}, limits(values) -> [lo, hi]}
  // An item is {label, points, readout}; points are {x, y, z, th, pitch, s}.
  function run(config) {
    const view = $('canvas'), profile = $('profile'), select = $('solution');
    const inputs = Array.from(document.querySelectorAll('input[data-key]'));
    const initial = inputs.map(i => i.value);
    let cam = { ...DEFAULT_CAMERA }, items = [], values = {}, chosen = null, pending = false;

    function read() {
      values = {};
      for (const i of inputs) {
        const v = i.type === 'checkbox' ? i.checked : parseFloat(i.value);
        values[i.dataset.key] = v;
        const out = $(i.id + '-val');
        if (out) out.textContent = v + (i.dataset.unit || '');
      }
    }

    function solve() {
      read();
      const result = config.solve(values);
      items = result.items;
      $('message').textContent = result.message || '';
      select.innerHTML = '';
      items.forEach((it, i) => select.add(new Option((i ? '' : 'shortest: ') + it.label, i)));
      const keep = items.findIndex(it => it.id === chosen);
      select.value = keep > 0 ? keep : 0;
      draw();
    }

    function draw() {
      const it = items[+select.value];
      $('readout').textContent = it ? it.readout.join('\n') : 'no feasible path found';
      draw3d(it);
      drawProfile(it);
    }

    function draw3d(it) {
      const { ctx, w, h } = setup(view, 0.8);
      if (!it) return;
      const all = $('show-all').checked ? items.flatMap(q => q.points) : it.points;
      const lo = {}, hi = {};
      for (const k of ['x', 'y', 'z']) {
        lo[k] = Math.min(...all.map(p => p[k]));
        hi[k] = Math.max(...all.map(p => p[k]));
      }
      const mid = { x: (lo.x + hi.x) / 2, y: (lo.y + hi.y) / 2, z: (lo.z + hi.z) / 2 };
      const size = Math.max(Math.hypot(hi.x - lo.x, hi.y - lo.y, hi.z - lo.z), 1e-6);
      const scale = cam.zoom * 0.92 * Math.min(w, h / 0.8) / size;
      const ca = Math.cos(cam.az), sa = Math.sin(cam.az), ce = Math.cos(cam.el), se = Math.sin(cam.el);
      // equal scale on all axes (no vertical exaggeration)
      const proj = (x, y, z) => {
        const u = x - mid.x, v = y - mid.y, t = z - mid.z;
        const xr = u * ca - v * sa, yr = u * sa + v * ca;
        return [w / 2 + scale * xr, h / 2 - scale * (t * ce + yr * se)];
      };
      const pt = p => proj(p.x, p.y, p.z);

      // ground grid at the lowest altitude
      const raw = size / 8, mag = Math.pow(10, Math.floor(Math.log10(raw)));
      const d = mag * (raw / mag < 2 ? 2 : raw / mag < 5 ? 5 : 10);
      const x0 = Math.floor(lo.x / d) * d, x1 = Math.ceil(hi.x / d) * d;
      const y0 = Math.floor(lo.y / d) * d, y1 = Math.ceil(hi.y / d) * d;
      for (let x = x0; x <= x1 + d / 2; x += d) line(ctx, [proj(x, y0, lo.z), proj(x, y1, lo.z)], css('--panel-border'), 1);
      for (let y = y0; y <= y1 + d / 2; y += d) line(ctx, [proj(x0, y, lo.z), proj(x1, y, lo.z)], css('--panel-border'), 1);
      ctx.font = '15px serif';
      ctx.fillStyle = css('--ink-faint');
      for (const [name, v] of [['x', [d, 0, 0]], ['y', [0, d, 0]], ['z', [0, 0, d]]]) {
        const end = proj(x0 + v[0], y0 + v[1], lo.z + v[2]);
        line(ctx, [proj(x0, y0, lo.z), end], css('--ink'), 1.5);
        ctx.fillText(name, end[0] + 4, end[1] - 4);
      }
      ctx.fillText('grid spacing ' + +d.toPrecision(2), 8, h - 8);

      if ($('show-all').checked)
        for (const q of items) if (q !== it) line(ctx, q.points.map(pt), css('--panel-border'), 1.2);
      line(ctx, it.points.map(p => proj(p.x, p.y, lo.z)), css('--ink-faint'), 1, [4, 3]); // ground track
      const stride = Math.max(1, Math.floor(it.points.length / 24));
      for (let i = 0; i < it.points.length; i += stride) {
        const p = it.points[i];
        line(ctx, [pt(p), proj(p.x, p.y, lo.z)], css('--panel-border'), 1);
      }
      line(ctx, it.points.map(pt), css('--accent'), 3);

      const ends = [[it.points[0], css('--accent2'), 'start'], [it.points[it.points.length - 1], css('--ok'), 'goal']];
      for (const [p, color, label] of ends) {
        const L = 0.07 * size, c = Math.cos(p.pitch);
        const tip = proj(p.x + L * c * Math.cos(p.th), p.y + L * c * Math.sin(p.th), p.z + L * Math.sin(p.pitch));
        const base = pt(p), a = Math.atan2(tip[1] - base[1], tip[0] - base[0]);
        line(ctx, [base, tip], color, 2.5);
        line(ctx, [[tip[0] - 8 * Math.cos(a - 0.45), tip[1] - 8 * Math.sin(a - 0.45)], tip,
                   [tip[0] - 8 * Math.cos(a + 0.45), tip[1] - 8 * Math.sin(a + 0.45)]], color, 2.5);
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(base[0], base[1], 4, 0, 2 * Math.PI);
        ctx.fill();
        ctx.fillText(label, base[0] + 8, base[1] + 14);
      }
    }

    function panel(ctx, box, pts, key, color, label, marks) {
      const smax = Math.max(pts[pts.length - 1].s, 1e-9);
      const vals = pts.map(key).concat(marks);
      let lo = Math.min(...vals), hi = Math.max(...vals);
      if (hi - lo < 1e-9) { lo -= 1; hi += 1; }
      const pad = 0.1 * (hi - lo);
      lo -= pad; hi += pad;
      const X = s => box.x + box.w * s / smax, Y = v => box.y + box.h * (1 - (v - lo) / (hi - lo));
      ctx.strokeStyle = css('--panel-border');
      ctx.lineWidth = 1;
      ctx.strokeRect(box.x, box.y, box.w, box.h);
      for (const m of marks) line(ctx, [[box.x, Y(m)], [box.x + box.w, Y(m)]], css('--ink-faint'), 1, [5, 4]);
      line(ctx, pts.map(p => [X(p.s), Y(key(p))]), color, 2);
      ctx.fillStyle = css('--ink-faint');
      ctx.font = '15px serif';
      ctx.fillText(label, box.x + 4, box.y - 4);
      ctx.textAlign = 'right';
      ctx.fillText((hi - pad).toFixed(1), box.x - 4, Y(hi - pad) + 4);
      ctx.fillText((lo + pad).toFixed(1), box.x - 4, Y(lo + pad) + 4);
      ctx.fillText('horizontal distance ' + smax.toFixed(2), box.x + box.w, box.y + box.h + 13);
      ctx.textAlign = 'left';
    }

    function drawProfile(it) {
      const { ctx, w, h } = setup(profile, 0.55);
      if (!it) return;
      const x = 46, width = w - x - 8, height = h / 2 - 36;
      panel(ctx, { x, y: 18, w: width, h: height }, it.points, p => p.z, css('--accent'), 'altitude z', []);
      const deg = 180 / Math.PI;
      panel(ctx, { x, y: h / 2 + 14, w: width, h: height }, it.points, p => p.pitch * deg,
            css('--accent2'), 'pitch angle (deg), dashed lines at the limits',
            config.limits(values).map(v => v * deg));
    }

    // At most one solution per frame while a slider is moving.
    function schedule() {
      if (pending) return;
      pending = true;
      requestAnimationFrame(() => { pending = false; solve(); });
    }
    inputs.forEach(i => i.addEventListener('input', schedule));
    select.addEventListener('change', () => { chosen = items[+select.value].id; draw(); });
    $('show-all').addEventListener('change', draw);
    $('reset-btn').addEventListener('click', () => {
      inputs.forEach((i, k) => { i.value = initial[k]; if (i.type === 'checkbox') i.checked = i.defaultChecked; });
      cam = { ...DEFAULT_CAMERA };
      chosen = null;
      solve();
    });
    const setView = (az, el) => { cam.az = az; cam.el = el; draw(); };
    $('view-3d').addEventListener('click', () => setView(DEFAULT_CAMERA.az, DEFAULT_CAMERA.el));
    $('view-top').addEventListener('click', () => setView(0, Math.PI / 2));
    $('view-side').addEventListener('click', () => setView(0, 0));

    let last = null;
    view.addEventListener('pointerdown', e => { last = [e.clientX, e.clientY]; view.setPointerCapture(e.pointerId); });
    view.addEventListener('pointermove', e => {
      if (!last) return;
      cam.az += (e.clientX - last[0]) * 0.008;
      cam.el = Math.max(0, Math.min(Math.PI / 2, cam.el + (e.clientY - last[1]) * 0.008));
      last = [e.clientX, e.clientY];
      draw();
    });
    view.addEventListener('pointerup', () => { last = null; });
    view.addEventListener('pointercancel', () => { last = null; });
    view.addEventListener('wheel', e => {
      e.preventDefault();
      cam.zoom = Math.max(0.3, Math.min(5, cam.zoom * Math.exp(-e.deltaY * 0.001)));
      draw();
    }, { passive: false });
    window.addEventListener('resize', draw);
    solve();
  }

  return { run };
})();
