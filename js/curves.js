// Animated gallery of plane curves. Each curve is sampled at the same number of
// points, so that one curve can be morphed into the next point by point.
(function () {
  const N = 900, TAU = 2 * Math.PI, $ = id => document.getElementById(id);
  const sample = f => Array.from({ length: N }, (_, i) => f(i / (N - 1)));
  // epitrochoid (s = +1) or hypotrochoid (s = -1) with its rolling circle
  const trochoid = (R, r, d, turns, s) => u => {
    const t = u * turns * TAU, c = R + s * r, q = c / r * t;
    return [c * Math.cos(t) - s * d * Math.cos(q), c * Math.sin(t) - d * Math.sin(q), c * Math.cos(t), c * Math.sin(t)];
  };
  const euler = () => {
    const L = 5, p = [[0, 0]];
    for (let i = 1; i < N; i++) {
      const s = -L + 2 * L * (i - 0.5) / (N - 1), h = 2 * L / (N - 1), a = Math.PI * s * s / 2;
      p.push([p[i - 1][0] + h * Math.cos(a), p[i - 1][1] + h * Math.sin(a)]);
    }
    return p;
  };

  const CURVES = [
    { name: 'Circle', eq: 'x = r cos t,  y = r sin t', pts: sample(u => [Math.cos(u * TAU), Math.sin(u * TAU)]),
      notes: ['The curvature is constant and equal to 1/r.', 'The turns of a Dubins path are arcs of the circle with the minimum turning radius.'] },
    { name: 'Trochoid', eq: 'x = w t + r sin t,  y = r (1 − cos t)', pts: sample(u => { const t = u * 3 * TAU; return [0.45 * t + Math.sin(t), 1 - Math.cos(t), 0.45 * t, 1]; }), roll: 1,
      notes: ['A point carried by a circle that rolls along a line traces this curve.', 'A vehicle that turns at a constant rate in a steady wind of speed w follows a trochoid over the ground.'] },
    { name: 'Cardioid', eq: 'epicycloid with R = r', pts: sample(trochoid(1, 1, 1, 1, 1)), roll: 1,
      notes: ['A circle rolls around the outside of a fixed circle of the same radius.', 'The curve has one cusp.'] },
    { name: 'Deltoid', eq: 'hypocycloid with R = 3r', pts: sample(trochoid(3, 1, 1, 1, -1)), roll: 1,
      notes: ['A circle rolls inside a fixed circle with three times its radius.', 'The curve has three cusps.'] },
    { name: 'Astroid', eq: 'x^(2/3) + y^(2/3) = R^(2/3)', pts: sample(trochoid(4, 1, 1, 1, -1)), roll: 1,
      notes: ['The radius of the fixed circle is four times that of the rolling circle.', 'The curve has four cusps.'] },
    { name: 'Epitrochoid', eq: 'R = 5,  r = 3,  d = 5', pts: sample(trochoid(5, 3, 5, 3, 1)), roll: 3,
      notes: ['The pen is at the distance d from the center of a circle that rolls outside the fixed circle.'] },
    { name: 'Hypotrochoid', eq: 'R = 8,  r = 3,  d = 5', pts: sample(trochoid(8, 3, 5, 3, -1)), roll: 3,
      notes: ['The pen is carried by a circle that rolls inside the fixed circle, as in the Spirograph toy.'] },
    { name: 'Rose', eq: 'ρ = cos 4θ', pts: sample(u => { const t = u * TAU, p = Math.cos(4 * t); return [p * Math.cos(t), p * Math.sin(t)]; }),
      notes: ['For an even multiplier k, the rose ρ = cos kθ has 2k petals.'] },
    { name: 'Lissajous curve', eq: 'x = sin 3t,  y = sin 4t', pts: sample(u => [Math.sin(3 * u * TAU), Math.sin(4 * u * TAU)]),
      notes: ['Two perpendicular oscillations with frequencies in the ratio 3 to 4 are combined.'] },
    { name: 'Archimedean spiral', eq: 'ρ = a θ', pts: sample(u => { const t = u * 5 * TAU; return [t * Math.cos(t), t * Math.sin(t)]; }),
      notes: ['The distance between successive turns, measured along a ray, is constant.'] },
    { name: 'Logarithmic spiral', eq: 'ρ = a e^(bθ)', pts: sample(u => { const t = u * 4 * TAU, p = Math.exp(0.16 * t); return [p * Math.cos(t), p * Math.sin(t)]; }),
      notes: ['The angle between the tangent and the ray from the origin is the same at every point.'] },
    { name: 'Euler spiral (clothoid)', eq: 'κ(s) = c s', pts: euler(),
      notes: ['The curvature grows in proportion to the arc length.', 'Clothoid arcs join straight lines and turns in continuous-curvature path planning.'] },
  ];
  // center each curve and scale it into the square [-1, 1]
  CURVES.forEach(c => {
    const xs = c.pts.map(p => p[0]), ys = c.pts.map(p => p[1]);
    const cx = (Math.min(...xs) + Math.max(...xs)) / 2, cy = (Math.min(...ys) + Math.max(...ys)) / 2;
    const k = 1 / Math.max(...c.pts.map(p => Math.max(Math.abs(p[0] - cx), Math.abs(p[1] - cy))), 1e-9);
    c.k = k;
    c.pts = c.pts.map(p => [(p[0] - cx) * k, (p[1] - cy) * k].concat(p.length > 2 ? [(p[2] - cx) * k, (p[3] - cy) * k] : []));
  });

  const canvas = $('curve-canvas'), ctx = canvas.getContext('2d'), select = $('curve-select');
  const MORPH = 2, DRAW = 5, HOLD = 4;
  let index = 0, from = CURVES[0], t = MORPH, last = null, playing = true;
  CURVES.forEach((c, i) => select.append(new Option(c.name, i)));

  function go(i) {
    from = CURVES[index];
    index = (i + CURVES.length) % CURVES.length;
    select.value = index;
    t = 0;
    const c = CURVES[index];
    $('curve-labels').replaceChildren(...[c.name, c.eq, ...c.notes].map((text, j) => {
      const p = document.createElement('p');
      p.textContent = text;
      p.className = 'curve-label' + (j === 0 ? ' title' : j === 1 ? ' eq' : '');
      p.style.animationDelay = (MORPH + 1.3 * j) + 's';
      return p;
    }));
  }
  function line(pts, n, color, width) {
    ctx.beginPath();
    for (let i = 0; i < n; i++) ctx.lineTo(pts[i][0], -pts[i][1]);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();
  }
  function frame(now) {
    if (last !== null && playing) t += Math.min((now - last) / 1000, 0.1);
    last = now;
    const size = canvas.clientWidth, d = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(size * d)) canvas.width = canvas.height = Math.round(size * d);
    const s = canvas.width / 2.4, px = 1 / s;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = '#0e1020';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.setTransform(s, 0, 0, s, canvas.width / 2, canvas.height / 2);
    const c = CURVES[index], hue = (index * 47 + now / 120) % 360, color = `hsl(${hue}, 85%, 66%)`;
    ctx.shadowColor = color;
    ctx.shadowBlur = 14 * d;
    if (t < MORPH) {
      const u = t / MORPH, e = u * u * (3 - 2 * u);
      line(c.pts.map((p, i) => [(1 - e) * from.pts[i][0] + e * p[0], (1 - e) * from.pts[i][1] + e * p[1]]), N, color, 2.4 * d * px);
    } else {
      const u = Math.min((t - MORPH) / DRAW, 1), n = Math.max(2, Math.round(u * N));
      line(c.pts, N, 'rgba(255,255,255,0.14)', 1.2 * d * px);
      line(c.pts, n, color, 2.6 * d * px);
      const p = c.pts[n - 1];
      if (c.roll && u < 1) {  // rolling circle and pen arm
        const r = c === CURVES[1] ? c.k : c.k * ({ Cardioid: 1, Deltoid: 1, Astroid: 1, Epitrochoid: 3, Hypotrochoid: 3 })[c.name];
        ctx.shadowBlur = 0;
        ctx.strokeStyle = 'rgba(255,255,255,0.55)';
        ctx.lineWidth = d * px;
        ctx.beginPath(); ctx.arc(p[2], -p[3], r, 0, TAU); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(p[2], -p[3]); ctx.lineTo(p[0], -p[1]); ctx.stroke();
      }
      ctx.fillStyle = '#fff';
      ctx.beginPath(); ctx.arc(p[0], -p[1], 4 * d * px, 0, TAU); ctx.fill();
    }
    if (t > MORPH + DRAW + HOLD) go(index + 1);
    requestAnimationFrame(frame);
  }
  $('curve-prev').addEventListener('click', () => go(index - 1));
  $('curve-next').addEventListener('click', () => go(index + 1));
  $('curve-play').addEventListener('click', e => { playing = !playing; e.target.textContent = playing ? 'Pause' : 'Play'; });
  select.addEventListener('change', () => go(+select.value));
  go(0);
  requestAnimationFrame(frame);
})();
