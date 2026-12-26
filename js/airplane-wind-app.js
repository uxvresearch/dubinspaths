// Page script for the Dubins airplane in wind (airplane-wind.html).
// Start position is the origin. Requires airplane-wind.js and dubins3d-view.js.
(function () {
  const rad = d => d * Math.PI / 180, deg = a => a * 180 / Math.PI;
  const $ = id => document.getElementById(id);
  const mode = $('mode'), select = $('solution');
  const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  let items = [], limits = [];

  const range = (pts, key) => [Math.min(...pts.map(p => p[key])), Math.max(...pts.map(p => p[key]))];
  const span = (r, d) => r[0].toFixed(d) + ' to ' + r[1].toFixed(d);

  function showControls() {
    for (const el of document.querySelectorAll('[data-modes]'))
      el.style.display = el.dataset.modes.split(' ').includes(mode.value) ? '' : 'none';
    $('v1-label').textContent = mode.value === 'thrust' || mode.value === 'descent' ? 'Initial airspeed (m/s)' : 'Airspeed (m/s)';
  }

  function solve(v) {
    const m = mode.value;
    const p0 = { x: 0, y: 0, h: 0, chi: rad(v.c0) };
    const p1 = { x: v.x, y: v.y, h: v.h, chi: rad(v.c1) };
    const w = AirplaneWind.makeWind(v.ws, rad(v.wd));
    const o = { mode: m, V1: v.v1, V2: m === 'descent' ? v.vmax : v.v2, n: v.n, wmax: v.wmax };
    $('wind-arrow').setAttribute('transform', 'rotate(' + (-v.wd) + ' 30 30)');
    $('wind-arrow').style.display = v.ws > 0 ? '' : 'none';
    limits = m === 'circle' || m === 'trochoid' ? [-Math.asin(v.wmax / v.v1), Math.asin(v.wmax / v.v1)] : [];

    const paths = AirplaneWind.plan(p0, p1, o, w);
    items = paths.map(P => {
      const pts = AirplaneWind.sample(p0, P, w, Math.max(0.05, P.time / 1500))
        .map(q => ({ ...q, z: q.h, th: q.chi, pitch: q.gamma }));
      const rounds = P.k0 ? P.k0 + ' at the start' : P.kf ? P.kf + ' at the end' : 'none';
      const T = range(pts, 'T'), CL = range(pts, 'CL')[1];
      const readout = [
        'path type: ' + P.word,
        'flight time: ' + P.time.toFixed(2) + ' s',
        'ground distance: ' + pts[pts.length - 1].s.toFixed(0) + ' m',
        'added full turns: ' + rounds,
        'climb rate (m/s): ' + span(range(pts, 'hdot'), 2),
        'airspeed (m/s): ' + span(range(pts, 'V'), 1),
        'thrust (N): ' + span(T, 1),
        'largest load factor: ' + range(pts, 'n')[1].toFixed(2),
        'largest lift coefficient: ' + CL.toFixed(2)
      ];
      if (P.thrust !== undefined) readout.push('planned thrust: ' + P.thrust.toFixed(2) + ' N');
      if (P.Vf !== undefined) readout.push('final airspeed: ' + P.Vf.toFixed(2) + ' m/s',
                                           'final air-path angle: ' + deg(P.gamma).toFixed(1) + ' deg');
      if (T[0] < AirplaneWind.AC.Tmin - 0.3 || T[1] > AirplaneWind.AC.Tmax + 0.3)
        readout.push('warning: thrust leaves the range 0 to 30 N');
      if (CL > AirplaneWind.AC.CLmax) readout.push('warning: lift coefficient exceeds 1.2 (stall)');
      return { id: P.word, label: P.word + ', time ' + P.time.toFixed(2) + ' s', points: pts, readout };
    });

    let message = '';
    const slow = v.v1 <= 1.05 * v.ws || (m === 'thrust' && v.v2 <= 1.05 * v.ws);
    if (slow) message = 'The airspeed must exceed the wind speed by at least 5%.';
    else if (m === 'descent' && v.h >= 0) message = 'A rapid descent requires a goal altitude below the start.';
    else if (!items.length) message = 'No path was found for these values.';
    requestAnimationFrame(timelines);
    return { items, message };
  }

  // Airspeed, climb rate, thrust, and load factor against time.
  function timelines() {
    const canvas = $('timelines'), it = items[+select.value];
    const width = canvas.getBoundingClientRect().width, height = width * 0.9;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = width * dpr;
    canvas.height = height * dpr;
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (!it) return;
    const pts = it.points, tmax = pts[pts.length - 1].t;
    const rows = [['V', 'airspeed (m/s)'], ['hdot', 'climb rate (m/s)'], ['T', 'thrust (N)'], ['n', 'load factor']];
    const x0 = 46, w = width - x0 - 8, rowH = height / rows.length;
    ctx.font = '15px serif';
    rows.forEach(([key, label], i) => {
      const top = i * rowH + 18, h = rowH - 34;
      let [lo, hi] = range(pts, key);
      const least = key === 'n' ? 0.2 : 1;
      if (hi - lo < least) { const mid = (lo + hi) / 2; lo = mid - least / 2; hi = mid + least / 2; }
      const Y = q => top + h * (1 - (q - lo) / (hi - lo));
      ctx.strokeStyle = css('--panel-border');
      ctx.lineWidth = 1;
      ctx.strokeRect(x0, top, w, h);
      ctx.strokeStyle = css(i % 2 ? '--accent2' : '--accent');
      ctx.lineWidth = 2;
      ctx.beginPath();
      pts.forEach((p, k) => ctx[k ? 'lineTo' : 'moveTo'](x0 + (tmax > 0 ? w * p.t / tmax : 0), Y(p[key])));
      ctx.stroke();
      ctx.fillStyle = css('--ink-faint');
      ctx.fillText(label, x0 + 4, top - 4);
      ctx.textAlign = 'right';
      ctx.fillText(hi.toFixed(1), x0 - 4, top + 10);
      ctx.fillText(lo.toFixed(1), x0 - 4, top + h);
      if (i === rows.length - 1) ctx.fillText('time ' + tmax.toFixed(1) + ' s', x0 + w, top + h + 14);
      ctx.textAlign = 'left';
    });
  }

  // Changes of the path type are passed to the shared view through a slider event.
  const poke = () => $('x').dispatchEvent(new Event('input'));
  const initialMode = mode.value;
  mode.addEventListener('change', () => {
    // A rapid descent is defined only for goals below the start.
    if (mode.value === 'descent' && +$('h').value >= 0) $('h').value = -100;
    showControls();
    poke();
  });
  $('reset-btn').addEventListener('click', () => { mode.value = initialMode; showControls(); }, true);
  showControls();
  Dubins3DView.run({ limits: () => limits, solve });
  select.addEventListener('change', timelines);
  window.addEventListener('resize', timelines);
})();
